#include "Commissioning.h"

#include <QDateTime>

#include <cmath>

#include "AppInfo.h"
#include "RobotConnection.h"
#include "RobotModel.h"

namespace {
constexpr double kEncoderPushMm = 30.0;   // firmware mm the carriage must be pushed
constexpr qint64 kDriveTestMs = 3000;
constexpr char kOrigin[] = "commissioning";

qint64 nowMs()
{
    return QDateTime::currentMSecsSinceEpoch();
}
}  // namespace

Commissioning::Commissioning(RobotConnection *link, RobotModel *model, QObject *parent)
    : QObject(parent)
    , m_link(link)
    , m_model(model)
{
    reset();
    connect(model, &RobotModel::telemetryUpdated, this, &Commissioning::evaluate);
    connect(model, &RobotModel::modelReset, this, [this]() {
        m_firstFrameMs = 0;
        m_encArmed = false;
    });
    connect(model, &RobotModel::stateChanged, this, [this](RobotState, RobotState to, qint64) {
        if (to == RobotState::Idle || to == RobotState::Cooldown) m_encArmed = false;  // pass_mm may restart
        if (m_measuring && to != RobotState::Idle && to != RobotState::Cooldown) {
            m_measuring = false;
            Q_EMIT changed();
        }
    });
    connect(link, &RobotConnection::healthUpdated, this, [this](const RobotHealth &h) {
        const Step *s = step(QStringLiteral("firmware"));
        if (!s || s->status == Status::Passed) return;
        if (Protocol::compareVersions(h.firmware, QStringLiteral("2.1.0")) >= 0)
            finishStep(QStringLiteral("firmware"), Status::Passed,
                       tr("Firmware %1 (%2)").arg(h.firmware, Protocol::otaStateText(h.ota)), h.tMs);
        else
            finishStep(QStringLiteral("firmware"), Status::Failed,
                       tr("Firmware %1 is older than 2.1: flash 2.1 over USB once.").arg(h.firmware), h.tMs);
    });
    connect(link, &RobotConnection::refused, this, [this](const Refusal &r, qint64) {
        if (m_driveTest && r.command == Protocol::Cmd::start()) finishDriveTest(false, tr("Refused: %1").arg(r.reason));
    });

    m_driveTimer.setInterval(100);
    connect(&m_driveTimer, &QTimer::timeout, this, [this]() {
        if (!m_driveTest) return;
        const Telemetry &t = m_model->telemetry();
        if (t.state == RobotState::Advance && t.speedPct >= 5) m_driveSawMotion = true;
        if (t.fault) {
            QString hint;
            if (t.fault & arc::FAULT_DRIVE_STALL)
                hint = tr("The drive did not move as commanded: a motor or an encoder is wired backwards or "
                          "unplugged, or a wheel is blocked.");
            else if (t.fault & arc::FAULT_LIMIT_CONFLICT)
                hint = tr("An end-stop tripped. If the rear switch fired while driving forward, a motor is wired "
                          "backwards.");
            else if (t.fault & arc::FAULT_RACK_SKEW)
                hint = tr("One side ran away from the other: check that both encoders count the same way.");
            else
                hint = Protocol::describeFaults(t.fault);
            finishDriveTest(false, hint);
            return;
        }
        if (nowMs() - m_driveStartMs >= kDriveTestMs) {
            finishDriveTest(m_driveSawMotion, m_driveSawMotion
                                                  ? tr("Both bogies drove forward at %1 % with no fault.").arg(t.speedPct)
                                                  : tr("The wheels did not turn. Check the motor plugs and the battery."));
        }
    });
}

void Commissioning::reset()
{
    m_steps = {
        {QStringLiteral("link"), tr("Telemetry is arriving"),
         tr("Connect to the robot (Wi-Fi or USB). This passes on the first telemetry frame."),
         Status::Waiting, {}, 0, false, false},
        {QStringLiteral("firmware"), tr("Firmware 2.1 or newer"),
         tr("Read from the robot's /health page. Only available over Wi-Fi."), Status::Waiting, {}, 0, false, false},
        {QStringLiteral("sensor"), tr("Current sensor responds"),
         tr("The INA219 must answer for two seconds without a sensor fault."), Status::Waiting, {}, 0, false, false},
        {QStringLiteral("battery"), tr("Battery pack connected and charged"),
         tr("Plug in the %1S pack. It should read %2–%3 V. On USB power alone this step waits.")
             .arg(Protocol::Limits::BatteryCells).arg(Protocol::Limits::BatteryStartMinV, 0, 'f', 1)
             .arg(Protocol::Limits::BatteryFullV, 0, 'f', 1),
         Status::Waiting, {}, 0, false, false},
        {QStringLiteral("front"), tr("Front end-stop"),
         tr("Press the front end-stop switch by hand (the one away from home)."), Status::Waiting, {}, 0, false, false},
        {QStringLiteral("rear"), tr("Rear end-stop (home)"),
         tr("Press the rear end-stop by hand, or leave the carriage parked against it."),
         Status::Waiting, {}, 0, false, false},
        {QStringLiteral("encoders"), tr("Encoders count forward together"),
         tr("With the robot idle (motors coasting), push the carriage away from home by about 10 cm."),
         Status::Waiting, {}, 0, false, false},
        {QStringLiteral("drive"), tr("Drive test, wheels off the rail"),
         tr("Lift the drive wheels off the rail, then run the test: 20 % speed for 3 s, then Stop. The roller and "
            "blower spin too."), Status::Waiting, {}, 0, false, true},
        {QStringLiteral("ota"), tr("Wi-Fi firmware update tested"),
         tr("Before the board goes into the tray, re-upload the same firmware from the Firmware page and check it "
            "is kept."), Status::Waiting, {}, 0, true, false},
    };
    m_encArmed = false;
    m_firstFrameMs = 0;
    Q_EMIT changed();
}

int Commissioning::passedCount() const
{
    int n = 0;
    for (const Step &s : m_steps) n += s.status == Status::Passed ? 1 : 0;
    return n;
}

Commissioning::Step *Commissioning::step(const QString &id)
{
    for (Step &s : m_steps) {
        if (s.id == id) return &s;
    }
    return nullptr;
}

void Commissioning::finishStep(const QString &id, Status st, const QString &result, qint64 tMs)
{
    Step *s = step(id);
    if (!s) return;
    if (s->status == st && s->result == result) return;
    s->status = st;
    s->result = result;
    s->doneAtMs = tMs > 0 ? tMs : nowMs();
    Q_EMIT changed();
    if (st == Status::Passed || st == Status::Failed) Q_EMIT stepFinished(*s);
}

void Commissioning::confirm(const QString &id, bool passed, const QString &note)
{
    finishStep(id, passed ? Status::Passed : Status::Failed,
               note.isEmpty() ? (passed ? tr("Confirmed by the operator") : tr("Marked as failed")) : note, nowMs());
}

void Commissioning::skip(const QString &id)
{
    finishStep(id, Status::Skipped, tr("Skipped"), nowMs());
}

void Commissioning::recheck(const QString &id)
{
    Step *s = step(id);
    if (!s) return;
    s->status = Status::Waiting;
    s->result.clear();
    s->doneAtMs = 0;
    if (id == QLatin1String("encoders")) m_encArmed = false;
    if (id == QLatin1String("sensor")) m_firstFrameMs = 0;
    if (id == QLatin1String("firmware")) m_link->refreshHealth();
    Q_EMIT changed();
}

void Commissioning::evaluate(const Telemetry &t)
{
    using namespace Protocol::Limits;
    auto waiting = [this](const char *id) {
        const Step *s = step(QLatin1String(id));
        return s && (s->status == Status::Waiting || s->status == Status::Failed);
    };

    if (waiting("link")) {
        const QString via = m_link->hasTarget() ? m_link->target().kindName() : QString();
        finishStep(QStringLiteral("link"), Status::Passed, tr("First frame received over %1").arg(via), t.tMs);
    }
    if (m_firstFrameMs == 0) m_firstFrameMs = t.tMs;

    if (waiting("firmware") && m_link->hasTarget() && !m_link->target().hasHttp() &&
        step(QStringLiteral("firmware"))->status == Status::Waiting) {
        finishStep(QStringLiteral("firmware"), Status::Skipped, tr("Not available over USB: check it over Wi-Fi."),
                   t.tMs);
    }

    if (waiting("sensor")) {
        if (t.fault & arc::FAULT_INA219_COMM) {
            finishStep(QStringLiteral("sensor"), Status::Failed,
                       tr("Current sensor fault: check the INA219 plug, then press Stop to retry it."), t.tMs);
            m_firstFrameMs = t.tMs;
        } else if (t.tMs - m_firstFrameMs >= 2000) {
            finishStep(QStringLiteral("sensor"), Status::Passed,
                       tr("Reading %1 V, %2 mA").arg(t.vBat, 0, 'f', 2).arg(t.iMa, 0, 'f', 0), t.tMs);
        }
    }

    if (waiting("battery")) {
        if (t.vBat < NoBatteryV) {
            if (step(QStringLiteral("battery"))->result.isEmpty())
                finishStep(QStringLiteral("battery"), Status::Waiting,
                           tr("No pack: the board runs from USB (%1 V). Plug the pack in.").arg(t.vBat, 0, 'f', 2),
                           t.tMs);
        } else if (t.vBat < BatteryStartMinV) {
            finishStep(QStringLiteral("battery"), Status::Failed,
                       tr("%1 V is below the %2 V needed to start: charge the pack.")
                           .arg(t.vBat, 0, 'f', 2).arg(BatteryStartMinV, 0, 'f', 1), t.tMs);
        } else if (t.vBat > BatteryFullV + 0.2) {
            finishStep(QStringLiteral("battery"), Status::Failed,
                       tr("%1 V is above a full %2S pack (%3 V): check the pack and the charger.")
                           .arg(t.vBat, 0, 'f', 2).arg(BatteryCells).arg(BatteryFullV, 0, 'f', 1),
                       t.tMs);
        } else {
            finishStep(QStringLiteral("battery"), Status::Passed,
                       tr("%1 V, about %2 % charged").arg(t.vBat, 0, 'f', 2)
                           .arg(qRound(m_model->battery().socPct())), t.tMs);
        }
    }

    const bool coasting = t.state == RobotState::Idle || t.state == RobotState::Cooldown;
    if (waiting("front") && t.frontLimit()) {
        finishStep(QStringLiteral("front"), Status::Passed,
                   coasting ? tr("Seen pressed (lim = 1)") : tr("Seen pressed during a run"), t.tMs);
    }
    if (waiting("rear") && t.rearLimit()) {
        finishStep(QStringLiteral("rear"), Status::Passed, tr("Seen pressed (lim = 2)"), t.tMs);
    }
    if (t.frontLimit() && t.rearLimit() && coasting) {
        finishStep(QStringLiteral("front"), Status::Failed,
                   tr("Both end-stops read pressed at once: a switch is stuck or wired to the wrong input."), t.tMs);
    }

    if (waiting("encoders") && coasting) {
        if (!m_encArmed) {
            m_encArmed = true;
            m_encBasePass = t.passMm;
            m_encBaseSkew = t.skewMm;
        } else {
            const double moved = t.passMm - m_encBasePass;
            const double skew = t.skewMm - m_encBaseSkew;
            if (std::fabs(skew) > 10.0 && std::fabs(moved) < 0.5 * std::fabs(skew)) {
                // Mean barely moves while left-minus-right runs away: one side counts backwards.
                finishStep(QStringLiteral("encoders"), Status::Failed,
                           skew > 0 ? tr("The right encoder counts backwards: swap its A and B wires.")
                                    : tr("The left encoder counts backwards: swap its A and B wires."), t.tMs);
            } else if (moved <= -kEncoderPushMm) {
                finishStep(QStringLiteral("encoders"), Status::Failed,
                           tr("Both encoders count backwards (pushed away from home, the count fell). Swap A and B on "
                              "both encoders, or push away from home, not toward it."), t.tMs);
            } else if (moved >= kEncoderPushMm) {
                if (std::fabs(skew) <= std::max(5.0, 0.2 * moved)) {
                    finishStep(QStringLiteral("encoders"), Status::Passed,
                               tr("Counted %1 mm forward, sides within %2 mm")
                                   .arg(m_model->toDisplayMm(moved), 0, 'f', 0)
                                   .arg(std::fabs(m_model->toDisplayMm(skew)), 0, 'f', 1), t.tMs);
                } else {
                    finishStep(QStringLiteral("encoders"), Status::Failed,
                               tr("The sides disagree by %1 mm over %2 mm: one wheel slips or one encoder misses counts.")
                                   .arg(std::fabs(skew), 0, 'f', 1).arg(moved, 0, 'f', 0), t.tMs);
                }
            }
        }
    }

    if (m_measuring) {
        m_measureNow = t.passMm;
        Q_EMIT measurementChanged(measuredFirmwareMm());
    }
}

bool Commissioning::runDriveTest(QString *error)
{
    auto fail = [error](const QString &why) {
        if (error) *error = why;
        return false;
    };
    if (m_driveTest) return fail(tr("The drive test is already running."));
    if (!m_link->canCommand()) return fail(tr("Connect to the robot first."));
    if (m_model->state() != RobotState::Idle) return fail(tr("The robot must be idle."));
    const QString blocker = m_model->startBlocker();
    if (!blocker.isEmpty()) return fail(blocker);

    m_driveSpeedBefore = m_model->telemetry().setSpeed;
    m_driveSawMotion = false;
    m_driveTest = true;
    m_driveStartMs = nowMs();
    m_link->send(Protocol::Cmd::speed(20), QLatin1String(kOrigin));
    m_link->send(Protocol::Cmd::start(), QLatin1String(kOrigin));
    m_driveTimer.start();
    finishStep(QStringLiteral("drive"), Status::Waiting, tr("Running…"), 0);
    return true;
}

void Commissioning::finishDriveTest(bool ok, const QString &result)
{
    if (!m_driveTest) return;
    m_driveTest = false;
    m_driveTimer.stop();
    m_link->send(Protocol::Cmd::stop(), QLatin1String(kOrigin));
    if (m_driveSpeedBefore >= Protocol::Limits::SpeedMinPct && m_driveSpeedBefore != 20)
        m_link->send(Protocol::Cmd::speed(m_driveSpeedBefore), QLatin1String(kOrigin));
    finishStep(QStringLiteral("drive"), ok ? Status::Passed : Status::Failed, result, nowMs());
}

bool Commissioning::beginDistanceMeasurement(QString *error)
{
    if (!m_model->hasTelemetry()) {
        if (error) *error = tr("Connect to the robot first.");
        return false;
    }
    const RobotState s = m_model->state();
    if (s != RobotState::Idle && s != RobotState::Cooldown) {
        if (error) *error = tr("The robot must be idle so the carriage coasts and can be pushed.");
        return false;
    }
    m_measuring = true;
    m_measureBase = m_measureNow = m_model->telemetry().passMm;
    Q_EMIT changed();
    Q_EMIT measurementChanged(0);
    return true;
}

void Commissioning::cancelDistanceMeasurement()
{
    m_measuring = false;
    Q_EMIT changed();
}

double Commissioning::measuredFirmwareMm() const
{
    return m_measureNow - m_measureBase;
}

double Commissioning::scaleFor(double firmwareMm, double realMm)
{
    if (std::fabs(firmwareMm) < 1.0 || realMm <= 0) return 0;
    return realMm / std::fabs(firmwareMm);
}

int Commissioning::recommendedTravelMax(double strokeFirmwareMm)
{
    const double mm = strokeFirmwareMm * 1.10 + 30.0;
    return int(std::ceil(mm / 10.0) * 10.0);
}

QString Commissioning::reportHtml(const QString &robotName) const
{
    QString rows;
    for (const Step &s : m_steps) {
        QString status, color;
        switch (s.status) {
        case Status::Passed: status = tr("Passed"); color = QStringLiteral("#1e8449"); break;
        case Status::Failed: status = tr("Failed"); color = QStringLiteral("#c0392b"); break;
        case Status::Skipped: status = tr("Skipped"); color = QStringLiteral("#7f8c8d"); break;
        case Status::Waiting: status = tr("Not done"); color = QStringLiteral("#7f8c8d"); break;
        }
        rows += QStringLiteral("<tr><td><b>%1</b><br><span style='color:#555'>%2</span></td>"
                               "<td style='color:%3'><b>%4</b></td><td>%5</td><td>%6</td></tr>")
                    .arg(s.title.toHtmlEscaped(), s.instruction.toHtmlEscaped(), color, status,
                         s.result.toHtmlEscaped(),
                         s.doneAtMs ? QDateTime::fromMSecsSinceEpoch(s.doneAtMs).toString(QStringLiteral("dd MMM HH:mm:ss"))
                                    : QString());
    }
    return QStringLiteral("<h1>Commissioning record</h1>"
                          "<p>Robot: <b>%1</b><br>Date: %2<br>Generated by %3</p>"
                          "<p>%4 of %5 checks passed.</p>"
                          "<table width='100%' cellspacing='0' cellpadding='6' border='1' style='border-collapse:collapse'>"
                          "<tr><th align='left'>Check</th><th align='left'>Status</th><th align='left'>Result</th>"
                          "<th align='left'>Time</th></tr>%6</table>")
        .arg(robotName.toHtmlEscaped(), QDateTime::currentDateTime().toString(QStringLiteral("dddd d MMMM yyyy, HH:mm")),
             AppInfo::nameAndVersion())
        .arg(passedCount())
        .arg(m_steps.size())
        .arg(rows);
}
