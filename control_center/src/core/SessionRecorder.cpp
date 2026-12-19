#include "SessionRecorder.h"

#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>

#include <cmath>

#include "AppInfo.h"
#include "RobotModel.h"

namespace {
constexpr qint64 kPrerollMs = 3000;
}

// ---------------------------------------------------------------------------
// SessionSummary
// ---------------------------------------------------------------------------
double SessionSummary::averageCurrentA() const
{
    const double h = durationS() / 3600.0;
    return h > 0 ? chargeMah / 1000.0 / h : 0.0;
}

QString SessionSummary::resultTitle(Result r)
{
    switch (r) {
    case Result::InProgress: return QObject::tr("In progress");
    case Result::Completed: return QObject::tr("Completed");
    case Result::ParkedThermal: return QObject::tr("Parked: thermal rest");
    case Result::ParkedBattery: return QObject::tr("Parked: battery low");
    case Result::Stopped: return QObject::tr("Stopped by operator");
    case Result::Fault: return QObject::tr("Fault");
    case Result::LinkLost: return QObject::tr("Link lost");
    case Result::Ended: return QObject::tr("Ended");
    }
    return {};
}

QString SessionSummary::resultTitle() const
{
    if (result == Result::InProgress && endMs == 0 && !id.isEmpty()) return QObject::tr("Interrupted");
    return resultTitle(result);
}

QJsonObject SessionSummary::toJson() const
{
    QJsonArray ev;
    for (const Event &e : events) {
        ev.append(QJsonObject{{QStringLiteral("t"), e.tMs}, {QStringLiteral("sev"), e.severity},
                              {QStringLiteral("text"), e.text}});
    }
    return QJsonObject{
        {QStringLiteral("format"), QStringLiteral("arc-session")},
        {QStringLiteral("version"), 1},
        {QStringLiteral("id"), id},
        {QStringLiteral("robot"), robotName},
        {QStringLiteral("profile"), profileId},
        {QStringLiteral("link"), link},
        {QStringLiteral("firmware"), firmware},
        {QStringLiteral("app"), AppInfo::nameAndVersion()},
        {QStringLiteral("start_ms"), startMs},
        {QStringLiteral("end_ms"), endMs},
        {QStringLiteral("cycles"), cycles},
        {QStringLiteral("legs"), legs},
        {QStringLiteral("distance_mm"), distanceMm},
        {QStringLiteral("distance_scale"), distanceScale},
        {QStringLiteral("stroke_mm"), strokeMm},
        {QStringLiteral("energy_wh"), energyWh},
        {QStringLiteral("charge_mah"), chargeMah},
        {QStringLiteral("peak_current_a"), peakCurrentA},
        {QStringLiteral("min_v"), minV},
        {QStringLiteral("start_v"), startV},
        {QStringLiteral("end_v"), endV},
        {QStringLiteral("max_skew_mm"), maxSkewMm},
        {QStringLiteral("speed_set"), speedSetPct},
        {QStringLiteral("blower_set"), blowerSetPct},
        {QStringLiteral("roller_s"), rollerS},
        {QStringLiteral("faults"), faultMask},
        {QStringLiteral("warnings"), warnMask},
        {QStringLiteral("refusals"), refusals},
        {QStringLiteral("joined"), joinedInProgress},
        {QStringLiteral("result"), int(result)},
        {QStringLiteral("result_detail"), resultDetail},
        {QStringLiteral("recording"), recordingFile},
        {QStringLiteral("events"), ev},
    };
}

SessionSummary SessionSummary::fromJson(const QJsonObject &o)
{
    SessionSummary s;
    s.id = o.value(QLatin1String("id")).toString();
    s.robotName = o.value(QLatin1String("robot")).toString();
    s.profileId = o.value(QLatin1String("profile")).toString();
    s.link = o.value(QLatin1String("link")).toString();
    s.firmware = o.value(QLatin1String("firmware")).toString();
    s.startMs = qint64(o.value(QLatin1String("start_ms")).toDouble());
    s.endMs = qint64(o.value(QLatin1String("end_ms")).toDouble());
    s.cycles = o.value(QLatin1String("cycles")).toInt();
    s.legs = o.value(QLatin1String("legs")).toInt();
    s.distanceMm = o.value(QLatin1String("distance_mm")).toDouble();
    s.distanceScale = o.value(QLatin1String("distance_scale")).toDouble(1.0);
    s.strokeMm = o.value(QLatin1String("stroke_mm")).toDouble();
    s.energyWh = o.value(QLatin1String("energy_wh")).toDouble();
    s.chargeMah = o.value(QLatin1String("charge_mah")).toDouble();
    s.peakCurrentA = o.value(QLatin1String("peak_current_a")).toDouble();
    s.minV = o.value(QLatin1String("min_v")).toDouble();
    s.startV = o.value(QLatin1String("start_v")).toDouble();
    s.endV = o.value(QLatin1String("end_v")).toDouble();
    s.maxSkewMm = o.value(QLatin1String("max_skew_mm")).toDouble();
    s.speedSetPct = o.value(QLatin1String("speed_set")).toInt(-1);
    s.blowerSetPct = o.value(QLatin1String("blower_set")).toInt(-1);
    s.rollerS = o.value(QLatin1String("roller_s")).toInt();
    s.faultMask = o.value(QLatin1String("faults")).toInt();
    s.warnMask = o.value(QLatin1String("warnings")).toInt();
    s.refusals = o.value(QLatin1String("refusals")).toInt();
    s.joinedInProgress = o.value(QLatin1String("joined")).toBool();
    s.result = Result(std::clamp(o.value(QLatin1String("result")).toInt(), 0, int(Result::Ended)));
    s.resultDetail = o.value(QLatin1String("result_detail")).toString();
    s.recordingFile = o.value(QLatin1String("recording")).toString();
    for (const QJsonValue &v : o.value(QLatin1String("events")).toArray()) {
        const QJsonObject e = v.toObject();
        s.events.append({qint64(e.value(QLatin1String("t")).toDouble()), e.value(QLatin1String("sev")).toInt(),
                         e.value(QLatin1String("text")).toString()});
    }
    return s;
}

// ---------------------------------------------------------------------------
// SessionRecorder
// ---------------------------------------------------------------------------
SessionRecorder::SessionRecorder(RobotConnection *link, RobotModel *model, QObject *parent)
    : QObject(parent)
    , m_link(link)
    , m_model(model)
{
    connect(link, &RobotConnection::frameReceived, this, &SessionRecorder::onFrame);
    connect(model, &RobotModel::telemetryUpdated, this, &SessionRecorder::onTelemetry);
    connect(model, &RobotModel::modelReset, this, [this]() {
        m_hasLast = false;
        m_prevState = RobotState::Unknown;
        m_preroll.clear();
    });
    connect(model, &RobotModel::strokeLearned, this, [this](double mm) {
        if (m_active) m_s.strokeMm = mm;
    });
    connect(model, &RobotModel::faultsChanged, this, [this](int raised, int, int, qint64 t) {
        if (!m_active) return;
        m_s.faultMask |= raised;
        for (const QString &f : Protocol::faultTitles(raised)) addEvent(t, 3, tr("Fault: %1").arg(f));
    });
    connect(model, &RobotModel::warningsChanged, this, [this](int raised, int, int, qint64 t) {
        if (!m_active) return;
        m_s.warnMask |= raised;
        for (const QString &w : Protocol::warningTitles(raised)) addEvent(t, 2, tr("Warning: %1").arg(w));
    });
    connect(link, &RobotConnection::commandSent, this, [this](const QString &cmd, const QString &origin, qint64 t) {
        if (m_writer.isOpen()) m_writer.writeCommand(t, cmd);
        if (m_manual.isOpen()) m_manual.writeCommand(t, cmd);
        if (cmd.compare(Protocol::Cmd::start(), Qt::CaseInsensitive) == 0) m_lastStartMs = t;
        if (!m_active) return;
        if (cmd.compare(Protocol::Cmd::stop(), Qt::CaseInsensitive) == 0) m_stopRequested = true;
        addEvent(t, 0, origin == QLatin1String("operator") ? tr("Sent %1").arg(cmd) : tr("Sent %1 (%2)").arg(cmd, origin));
    });
    connect(link, &RobotConnection::refused, this, [this](const Refusal &r, qint64 t) {
        if (!m_active) return;
        ++m_s.refusals;
        addEvent(t, 2, tr("Refused %1: %2").arg(r.command, r.reason));
    });
    connect(link, &RobotConnection::textReceived, this, [this](const QString &line, qint64 t) {
        if (m_writer.isOpen()) m_writer.writeText(t, line);
        if (m_manual.isOpen()) m_manual.writeText(t, line);
    });
    connect(link, &RobotConnection::healthUpdated, this, [this](const RobotHealth &h) {
        if (m_active && m_s.firmware.isEmpty()) m_s.firmware = h.firmware;
    });
    connect(link, &RobotConnection::statusChanged, this, [this](RobotConnection::Status st, const QString &) {
        if (m_active && (st == RobotConnection::Status::Reconnecting || st == RobotConnection::Status::Disconnected)) {
            finish(SessionSummary::Result::LinkLost,
                   tr("The link dropped while the robot was %1.").arg(Protocol::stateTitle(m_prevState).toLower()),
                   m_hasLast ? m_last.tMs : QDateTime::currentMSecsSinceEpoch());
        }
    });
}

SessionRecorder::~SessionRecorder()
{
    shutdown();
}

void SessionRecorder::setRobotInfo(const QString &name, const QString &profileId, double distanceScale)
{
    m_robotName = name;
    m_profileId = profileId;
    m_scale = distanceScale;
    if (m_active) m_s.distanceScale = distanceScale;
}

void SessionRecorder::shutdown()
{
    if (m_active) {
        finish(SessionSummary::Result::Ended, tr("The Control Center was closed during the run."),
               m_hasLast ? m_last.tMs : QDateTime::currentMSecsSinceEpoch());
    }
    stopManualRecording();
}

QJsonObject SessionRecorder::headerFor(const QString &kind) const
{
    QJsonObject h{{QStringLiteral("kind"), kind},
                  {QStringLiteral("robot"), m_robotName},
                  {QStringLiteral("profile"), m_profileId},
                  {QStringLiteral("distance_scale"), m_scale},
                  {QStringLiteral("stroke_mm"), m_model->position().strokeMm()}};
    if (m_link->hasTarget()) {
        h.insert(QStringLiteral("link"), m_link->target().kindName());
        if (m_link->transport()) h.insert(QStringLiteral("endpoint"), m_link->transport()->endpoint());
    }
    if (const auto health = m_link->health()) h.insert(QStringLiteral("firmware"), health->firmware);
    return h;
}

bool SessionRecorder::startManualRecording(const QString &dir, QString *error)
{
    if (m_manual.isOpen()) return true;
    const QString path = QDir(dir).filePath(
        QStringLiteral("recording-%1.jsonl").arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd-HHmmss"))));
    if (!m_manual.open(path, headerFor(QStringLiteral("manual")), error)) return false;
    Q_EMIT manualRecordingChanged(true);
    return true;
}

void SessionRecorder::stopManualRecording()
{
    if (!m_manual.isOpen()) return;
    m_manual.close();
    Q_EMIT manualRecordingChanged(false);
}

void SessionRecorder::onFrame(const QJsonObject &obj, qint64 tMs)
{
    if (m_manual.isOpen()) m_manual.writeFrame(tMs, obj);
    if (m_writer.isOpen()) {
        m_writer.writeFrame(tMs, obj);
    } else {
        m_preroll.emplace_back(tMs, obj);
        while (!m_preroll.empty() && tMs - m_preroll.front().first > kPrerollMs) m_preroll.pop_front();
    }
}

void SessionRecorder::addEvent(qint64 tMs, int severity, const QString &text)
{
    if (m_s.events.size() < 2000) m_s.events.append({tMs, severity, text});
}

void SessionRecorder::begin(const Telemetry &t, bool joined)
{
    m_s = SessionSummary{};
    m_s.startMs = t.tMs;
    QString id = QDateTime::fromMSecsSinceEpoch(t.tMs).toString(QStringLiteral("yyyyMMdd-HHmmss"));
    if (!m_dir.isEmpty()) {
        const QString base = id;
        for (int n = 2; QFile::exists(QDir(m_dir).filePath(id + QStringLiteral(".json"))); ++n)
            id = QStringLiteral("%1-%2").arg(base).arg(n);
    }
    m_s.id = id;
    m_s.robotName = m_robotName;
    m_s.profileId = m_profileId;
    m_s.link = m_link->hasTarget() ? m_link->target().kindName() : QString();
    if (const auto h = m_link->health()) m_s.firmware = h->firmware;
    m_s.distanceScale = m_scale;
    m_s.startV = m_s.minV = m_s.endV = t.vBat;
    m_s.speedSetPct = t.setSpeed;
    m_s.blowerSetPct = t.setBlower;
    m_s.joinedInProgress = joined;
    m_s.cycles = t.state == RobotState::Advance ? 1 : 0;
    m_s.legs = Protocol::isLeg(t.state) ? 1 : 0;
    m_startDutyS = t.dutyS;
    m_lastPassMm = t.passMm;
    m_stopRequested = false;
    m_sawParking = t.state == RobotState::Parking;
    m_sawReturn = t.state == RobotState::Return;
    m_active = true;
    addEvent(t.tMs, 0, joined ? tr("Joined a run already in progress (%1)").arg(Protocol::stateTitle(t.state))
                              : tr("Run started"));

    if (!m_dir.isEmpty()) {
        m_s.recordingFile = m_s.id + QStringLiteral(".jsonl");
        QJsonObject header = headerFor(QStringLiteral("session"));
        header.insert(QStringLiteral("session"), m_s.id);
        if (m_writer.open(QDir(m_dir).filePath(m_s.recordingFile), header)) {
            for (const auto &[ft, frame] : m_preroll) m_writer.writeFrame(ft, frame);
        }
        m_preroll.clear();
        saveSummary();  // with end 0: shows as "Interrupted" if the app never finishes it
    }
    SessionSummary live = m_s;
    live.endMs = t.tMs;
    Q_EMIT sessionStarted(live);
}

void SessionRecorder::finish(SessionSummary::Result r, const QString &detail, qint64 tMs)
{
    if (!m_active) return;
    m_active = false;
    m_s.endMs = std::max(tMs, m_s.startMs);
    m_s.result = r;
    m_s.resultDetail = detail;
    if (m_hasLast) {
        m_s.endV = m_last.vBat;
        m_s.rollerS = std::max(0, m_last.dutyS - m_startDutyS);
    }
    const int sev = r == SessionSummary::Result::Completed ? 1
                    : (r == SessionSummary::Result::Fault || r == SessionSummary::Result::LinkLost) ? 3
                                                                                                    : 2;
    addEvent(m_s.endMs, sev, tr("Run ended: %1. %2").arg(m_s.resultTitle(), detail));
    m_writer.close();
    saveSummary();
    Q_EMIT sessionFinished(m_s);
}

void SessionRecorder::saveSummary()
{
    if (m_dir.isEmpty() || m_s.id.isEmpty()) return;
    QDir().mkpath(m_dir);
    QFile f(QDir(m_dir).filePath(m_s.id + QStringLiteral(".json")));
    if (f.open(QIODevice::WriteOnly | QIODevice::Truncate)) f.write(QJsonDocument(m_s.toJson()).toJson());
}

void SessionRecorder::onTelemetry(const Telemetry &t)
{
    const RobotState prev = m_hasLast ? m_prevState : RobotState::Unknown;
    const RobotState now = t.state;

    if (m_enabled && !m_active) {
        const bool fromRest = prev == RobotState::Idle || prev == RobotState::Cooldown || prev == RobotState::EStop;
        if (now == RobotState::Advance && fromRest) {
            begin(t, false);
        } else if (prev == RobotState::Unknown && Protocol::isRunInProgress(now)) {
            begin(t, true);
        } else if (now == RobotState::EStop && (prev == RobotState::Idle || prev == RobotState::Cooldown) &&
                   m_lastStartMs > 0 && t.tMs - m_lastStartMs < 3000) {
            // START, then a fault before the first frame of the pass: still a run, and worth keeping.
            begin(t, false);
            m_s.cycles = 1;
            finish(SessionSummary::Result::Fault,
                   tr("%1, right after START.").arg(Protocol::describeFaults(t.fault)), t.tMs);
        }
    } else if (m_active) {
        // Stats for this frame.
        if (m_hasLast) {
            const double dtS = (t.tMs - m_last.tMs) / 1000.0;
            if (dtS > 0 && dtS < 2.0) {
                m_s.energyWh += std::max(0.0, 0.5 * (t.pW + m_last.pW)) * dtS / 3600.0;
                m_s.chargeMah += std::max(0.0, 0.5 * (t.iMa + m_last.iMa)) * dtS / 3600.0;
            }
        }
        m_s.peakCurrentA = std::max(m_s.peakCurrentA, t.iMa / 1000.0);
        if (t.vBat > Protocol::Limits::NoBatteryV) m_s.minV = m_s.minV > 0 ? std::min(m_s.minV, t.vBat) : t.vBat;
        m_s.endV = t.vBat;
        m_s.maxSkewMm = std::max(m_s.maxSkewMm, std::fabs(t.skewMm));
        if (t.setSpeed >= 0) m_s.speedSetPct = t.setSpeed;
        if (t.setBlower >= 0) m_s.blowerSetPct = t.setBlower;
        m_s.rollerS = std::max(0, t.dutyS - m_startDutyS);

        // Distance: pass_mm restarts when a leg starts.
        const bool newLeg = now != prev && Protocol::isLeg(now);
        if (newLeg) m_s.distanceMm += std::fabs(t.passMm);  // driven since the new leg began
        else if (Protocol::isMoving(now)) m_s.distanceMm += std::fabs(t.passMm - m_lastPassMm);
        m_lastPassMm = t.passMm;

        if (now != prev) {
            if (newLeg) {
                ++m_s.legs;
                if (now == RobotState::Advance && prev != RobotState::Paused) ++m_s.cycles;
            }
            if (now == RobotState::Parking) m_sawParking = true;
            if (now == RobotState::Return) m_sawReturn = true;
            addEvent(t.tMs, now == RobotState::EStop ? 3 : (now == RobotState::Parking ? 2 : 0),
                     Protocol::stateTitle(now));
        }

        m_last = t;
        m_hasLast = true;
        m_prevState = now;

        if (now != prev) {
            if (now == RobotState::EStop) {
                finish(SessionSummary::Result::Fault, Protocol::describeFaults(t.fault), t.tMs);
            } else if (now == RobotState::Idle || now == RobotState::Cooldown) {
                const int warn = m_s.warnMask | t.warn;
                if (m_sawParking && (warn & arc::WARN_THERMAL_REST)) {
                    finish(SessionSummary::Result::ParkedThermal,
                           tr("The roller used its %1-minute budget; the robot parked at home.")
                               .arg(Protocol::Limits::DutyBudgetS / 60), t.tMs);
                } else if (m_sawParking && (warn & arc::WARN_LOW_BATTERY)) {
                    finish(SessionSummary::Result::ParkedBattery, tr("The battery ran low; the robot parked at home."),
                           t.tMs);
                } else if (m_stopRequested) {
                    finish(SessionSummary::Result::Stopped,
                           t.rearLimit() ? tr("Stopped at home.") : tr("Stopped away from home."), t.tMs);
                } else if (m_sawReturn && t.rearLimit()) {
                    finish(SessionSummary::Result::Completed, tr("Full pass out and back, home at the rear end-stop."),
                           t.tMs);
                } else {
                    finish(SessionSummary::Result::Ended,
                           t.rearLimit() ? tr("Back at home.") : tr("Came to rest away from home."), t.tMs);
                }
            }
        }
        if (m_active && t.tMs - m_lastProgressMs >= 1000) {
            m_lastProgressMs = t.tMs;
            SessionSummary live = m_s;
            live.endMs = t.tMs;
            Q_EMIT sessionProgress(live);
        }
        return;
    }
    m_last = t;
    m_hasLast = true;
    m_prevState = now;
}
