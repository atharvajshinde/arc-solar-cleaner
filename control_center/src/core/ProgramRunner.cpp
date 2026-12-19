#include "ProgramRunner.h"

#include <cmath>

#include "RobotModel.h"

namespace {
constexpr qint64 kStartTimeoutMs = 4000;
constexpr qint64 kSettleBetweenCyclesMs = 1500;
constexpr char kOrigin[] = "program";

qint64 nowMs()
{
    return QDateTime::currentMSecsSinceEpoch();
}
}  // namespace

ProgramRunner::ProgramRunner(RobotConnection *link, RobotModel *model, QObject *parent)
    : QObject(parent)
    , m_link(link)
    , m_model(model)
{
    m_timer.setInterval(250);
    connect(&m_timer, &QTimer::timeout, this, &ProgramRunner::tick);
    connect(model, &RobotModel::stateChanged, this, &ProgramRunner::onState);
    connect(link, &RobotConnection::refused, this, &ProgramRunner::onRefused);
    connect(link, &RobotConnection::commandSent, this, &ProgramRunner::onCommandSent);
    connect(link, &RobotConnection::statusChanged, this,
            [this](RobotConnection::Status s, const QString &) { onLinkStatus(s); });
}

QString ProgramRunner::phaseName(Phase p)
{
    switch (p) {
    case Phase::Idle: return tr("Not running");
    case Phase::WaitingForStart: return tr("Waiting for the start time");
    case Phase::Starting: return tr("Starting");
    case Phase::Running: return tr("Cleaning");
    case Phase::WaitingCooldown: return tr("Waiting for the roller to cool");
    case Phase::WaitingLink: return tr("Link lost: waiting for it to return");
    case Phase::Finished: return tr("Finished");
    case Phase::Aborted: return tr("Stopped");
    }
    return {};
}

bool ProgramRunner::isActive() const
{
    return m_phase != Phase::Idle && m_phase != Phase::Finished && m_phase != Phase::Aborted;
}

qint64 ProgramRunner::nextActionAtMs() const
{
    if (m_phase == Phase::WaitingForStart) return m_program.startAt.toMSecsSinceEpoch();
    if (m_phase == Phase::WaitingCooldown) return m_model->restEndsAtMs();
    return 0;
}

ProgramRunner::Estimate ProgramRunner::estimate(const CleaningProgram &p, double strokeFirmwareMm, int dutyUsedS)
{
    using namespace Protocol::Limits;
    Estimate e;
    const double v = NominalSpeedMps * std::clamp(p.speedPct, SpeedMinPct, SpeedMaxPct) / 100.0;
    if (v <= 0 || strokeFirmwareMm <= 0) return e;
    const double legS = strokeFirmwareMm / 1000.0 / v;
    e.cycleS = 2 * legS + 1.0;  // reversal settle and roller soft start
    double budget = std::max(0, DutyBudgetS - dutyUsedS);
    for (int i = 0; i < std::max(1, p.cycles); ++i) {
        if (budget >= e.cycleS) {
            e.totalS += e.cycleS;
            budget -= e.cycleS;
        } else {
            // Parks part-way, rests, then repeats the pass from home.
            e.totalS += budget + budget / 2 + RestRequiredS + e.cycleS;
            budget = std::max(0.0, double(DutyBudgetS) - e.cycleS);
            ++e.rests;
        }
        if (i + 1 < p.cycles) e.totalS += kSettleBetweenCyclesMs / 1000.0;
    }
    return e;
}

void ProgramRunner::setPhase(Phase p, const QString &status)
{
    const bool changed = p != m_phase;
    m_phase = p;
    m_status = status;
    if (changed) Q_EMIT phaseChanged(p);
    Q_EMIT progressChanged();
}

bool ProgramRunner::start(const CleaningProgram &program, QString *error)
{
    auto fail = [error](const QString &why) {
        if (error) *error = why;
        return false;
    };
    if (isActive()) return fail(tr("A program is already running."));
    if (!m_link->canCommand()) return fail(tr("Connect to the robot first."));
    if (!m_model->hasTelemetry()) return fail(tr("Waiting for the robot's first telemetry."));
    const RobotState s = m_model->state();
    if (m_model->telemetry().fault) return fail(tr("A fault is latched: press Stop to clear it first."));
    if (s == RobotState::Paused) return fail(tr("The robot is paused: resume or stop it first."));
    if (Protocol::isMoving(s)) return fail(tr("The robot is already running."));
    if (s == RobotState::Cooldown && !program.waitForCooldown)
        return fail(tr("The roller is resting. Allow the program to wait for it, or try later."));

    m_program = program;
    m_program.cycles = std::clamp(program.cycles, 1, 99);
    m_completed = 0;
    m_interruptions = 0;
    m_operatorStop = false;
    m_startedMs = nowMs();
    m_timer.start();
    Q_EMIT message(tr("Program started: %n pass(es)", nullptr, m_program.cycles), 0);
    if (m_program.startAtTime && m_program.startAt.toMSecsSinceEpoch() > nowMs()) {
        setPhase(Phase::WaitingForStart,
                 tr("First pass at %1").arg(m_program.startAt.toString(QStringLiteral("ddd HH:mm"))));
    } else {
        beginCycle();
    }
    return true;
}

void ProgramRunner::abort(const QString &reason)
{
    if (!isActive()) return;
    finishProgram(false, reason.isEmpty() ? tr("Stopped by the operator.") : reason);
}

void ProgramRunner::finishProgram(bool success, const QString &summary)
{
    m_timer.stop();
    m_nextCycleAtMs = 0;
    setPhase(success ? Phase::Finished : Phase::Aborted, summary);
    Q_EMIT message(success ? tr("Program finished: %1").arg(summary) : tr("Program stopped: %1").arg(summary),
                   success ? 1 : 2);
    Q_EMIT finished(success, summary);
}

void ProgramRunner::beginCycle()
{
    m_nextCycleAtMs = 0;
    if (!m_link->canCommand()) {
        m_phaseBeforeLink = Phase::Starting;
        setPhase(Phase::WaitingLink, tr("Waiting for the link to start pass %1").arg(currentCycle()));
        return;
    }
    const Telemetry &t = m_model->telemetry();
    if (t.fault) {
        finishProgram(false, tr("A fault is latched (%1).").arg(Protocol::describeFaults(t.fault)));
        return;
    }
    if (t.state == RobotState::Cooldown || (t.warn & arc::WARN_THERMAL_REST)) {
        if (!m_program.waitForCooldown) {
            finishProgram(false, tr("The roller needs its thermal rest."));
            return;
        }
        setPhase(Phase::WaitingCooldown, tr("Pass %1 of %2 starts when the roller has cooled")
                                             .arg(currentCycle()).arg(m_program.cycles));
        return;
    }
    if (t.state != RobotState::Idle) {
        setPhase(Phase::Starting, tr("Waiting for the robot to come to rest"));
        m_startSentMs = 0;
        return;
    }
    const QString blocker = m_model->startBlocker();
    if (!blocker.isEmpty()) {
        finishProgram(false, blocker);
        return;
    }
    sendStart();
}

void ProgramRunner::sendStart()
{
    const Telemetry &t = m_model->telemetry();
    if (m_program.applySetpoints) {
        if (t.setSpeed != m_program.speedPct) m_link->send(Protocol::Cmd::speed(m_program.speedPct), QLatin1String(kOrigin));
        // The proto robot has no blower and refuses BLOWER_PWM: don't ask.
        if (Protocol::Limits::HasBlower && t.setBlower != m_program.blowerPct)
            m_link->send(Protocol::Cmd::blower(m_program.blowerPct), QLatin1String(kOrigin));
    }
    m_cycleSawParking = false;
    m_cycleSawReturn = false;
    m_startSentMs = nowMs();
    if (!m_link->send(Protocol::Cmd::start(), QLatin1String(kOrigin))) {
        m_phaseBeforeLink = Phase::Starting;
        setPhase(Phase::WaitingLink, tr("Waiting for the link to start pass %1").arg(currentCycle()));
        return;
    }
    setPhase(Phase::Starting, tr("Starting pass %1 of %2").arg(currentCycle()).arg(m_program.cycles));
}

void ProgramRunner::tick()
{
    const qint64 now = nowMs();
    switch (m_phase) {
    case Phase::WaitingForStart:
        if (now >= m_program.startAt.toMSecsSinceEpoch()) {
            Q_EMIT message(tr("Start time reached"), 0);
            beginCycle();
        } else {
            Q_EMIT progressChanged();
        }
        break;
    case Phase::Starting:
        if (m_startSentMs == 0) {
            if (m_model->state() == RobotState::Idle || m_model->state() == RobotState::Cooldown) beginCycle();
        } else if (now - m_startSentMs > kStartTimeoutMs && m_model->state() == RobotState::Idle) {
            finishProgram(false, tr("The robot did not start and gave no reason."));
        }
        break;
    case Phase::WaitingCooldown:
        if (m_model->state() == RobotState::Idle && !(m_model->telemetry().warn & arc::WARN_THERMAL_REST)) {
            Q_EMIT message(tr("Thermal rest over"), 1);
            beginCycle();
        } else {
            Q_EMIT progressChanged();
        }
        break;
    case Phase::Running:
        if (m_nextCycleAtMs > 0 && now >= m_nextCycleAtMs) beginCycle();
        break;
    default:
        break;
    }
}

void ProgramRunner::onState(RobotState from, RobotState to, qint64)
{
    if (!isActive()) return;
    if (m_phase == Phase::Starting && to == RobotState::Advance) {
        setPhase(Phase::Running, tr("Pass %1 of %2").arg(currentCycle()).arg(m_program.cycles));
        return;
    }
    if (m_phase != Phase::Running && m_phase != Phase::WaitingLink && m_phase != Phase::Starting) return;
    if (m_phase == Phase::Starting && m_startSentMs == 0) return;  // a run we did not start is finishing

    if (to == RobotState::Parking) m_cycleSawParking = true;
    if (to == RobotState::Return) m_cycleSawReturn = true;
    if (to == RobotState::Paused) {
        setPhase(Phase::Running, tr("Pass %1 of %2 paused: press Start to resume").arg(currentCycle()).arg(m_program.cycles));
        return;
    }
    if (from == RobotState::Paused && Protocol::isLeg(to)) {
        setPhase(Phase::Running, tr("Pass %1 of %2").arg(currentCycle()).arg(m_program.cycles));
        return;
    }
    if (to == RobotState::EStop) {
        finishProgram(false, tr("The robot stopped with a fault: %1.")
                                 .arg(Protocol::describeFaults(m_model->telemetry().fault)));
        return;
    }
    if (to != RobotState::Idle && to != RobotState::Cooldown) return;
    if (!Protocol::isRunInProgress(from) && from != RobotState::Unknown) return;

    if (m_operatorStop) {
        finishProgram(false, tr("Stopped by the operator."));
        return;
    }
    const int warn = m_model->telemetry().warn;
    if (m_cycleSawParking && (warn & arc::WARN_LOW_BATTERY) && !(warn & arc::WARN_THERMAL_REST)) {
        finishProgram(false, tr("The battery ran low after %n completed pass(es).", nullptr, m_completed));
        return;
    }
    if (m_cycleSawParking) {
        // Thermal park part-way: repeat this pass after the rest.
        if (++m_interruptions >= 2) {
            finishProgram(false, tr("One pass needs more than %1 minutes of roller time. Raise the speed or "
                                    "shorten the rail.").arg(Protocol::Limits::DutyBudgetS / 60));
            return;
        }
        Q_EMIT message(tr("Pass %1 was cut short by the thermal rule; it will be repeated").arg(currentCycle()), 2);
        if (!m_program.waitForCooldown) {
            finishProgram(false, tr("The roller needs its thermal rest."));
            return;
        }
        setPhase(Phase::WaitingCooldown, tr("Pass %1 of %2 repeats when the roller has cooled")
                                             .arg(currentCycle()).arg(m_program.cycles));
        return;
    }

    ++m_completed;
    m_interruptions = 0;
    Q_EMIT message(tr("Pass %1 of %2 complete").arg(m_completed).arg(m_program.cycles), 1);
    if (m_completed >= m_program.cycles) {
        const double minutes = (nowMs() - m_startedMs) / 60000.0;
        finishProgram(true, tr("%n pass(es) in %1 min.", nullptr, m_completed).arg(minutes, 0, 'f', 1));
        return;
    }
    if (to == RobotState::Cooldown) {
        if (!m_program.waitForCooldown) {
            finishProgram(false, tr("The roller needs its thermal rest after %n pass(es).", nullptr, m_completed));
            return;
        }
        setPhase(Phase::WaitingCooldown, tr("Pass %1 of %2 starts when the roller has cooled")
                                             .arg(currentCycle()).arg(m_program.cycles));
        return;
    }
    m_nextCycleAtMs = nowMs() + kSettleBetweenCyclesMs;
    setPhase(Phase::Running, tr("Pass %1 of %2 starts in a moment").arg(currentCycle()).arg(m_program.cycles));
}

void ProgramRunner::onRefused(const Refusal &r, qint64)
{
    if (m_phase != Phase::Starting || r.command.compare(Protocol::Cmd::start(), Qt::CaseInsensitive) != 0) return;
    if (r.reason.contains(QLatin1String("thermal")) && m_program.waitForCooldown) {
        setPhase(Phase::WaitingCooldown, tr("Pass %1 of %2 starts when the roller has cooled")
                                             .arg(currentCycle()).arg(m_program.cycles));
        return;
    }
    finishProgram(false, tr("The robot refused to start: %1.").arg(r.reason));
}

void ProgramRunner::onCommandSent(const QString &cmd, const QString &origin, qint64)
{
    if (!isActive() || origin == QLatin1String(kOrigin)) return;
    if (cmd.compare(Protocol::Cmd::stop(), Qt::CaseInsensitive) == 0) {
        m_operatorStop = true;
        if (m_phase != Phase::Running) finishProgram(false, tr("Stopped by the operator."));
    }
}

void ProgramRunner::onLinkStatus(RobotConnection::Status s)
{
    if (!isActive()) return;
    if (s == RobotConnection::Status::Disconnected) {
        finishProgram(false, tr("The Control Center disconnected from the robot."));
        return;
    }
    if (s == RobotConnection::Status::Reconnecting && m_phase != Phase::WaitingLink) {
        m_phaseBeforeLink = m_phase;
        setPhase(Phase::WaitingLink, tr("Link lost. The robot carries on by itself; waiting for the link."));
        Q_EMIT message(tr("Link lost during the program"), 2);
        return;
    }
    if (s == RobotConnection::Status::Live && m_phase == Phase::WaitingLink) {
        Q_EMIT message(tr("Link back"), 1);
        const RobotState st = m_model->state();
        if (Protocol::isRunInProgress(st)) {
            setPhase(Phase::Running, tr("Pass %1 of %2").arg(currentCycle()).arg(m_program.cycles));
        } else if (m_phaseBeforeLink == Phase::Running) {
            // The pass ended while we could not see it.
            onState(RobotState::Return, st, 0);
        } else if (m_phaseBeforeLink == Phase::WaitingForStart) {
            setPhase(Phase::WaitingForStart,
                     tr("First pass at %1").arg(m_program.startAt.toString(QStringLiteral("ddd HH:mm"))));
        } else {
            beginCycle();
        }
    }
}
