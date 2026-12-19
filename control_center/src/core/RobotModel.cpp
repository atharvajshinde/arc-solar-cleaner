#include "RobotModel.h"

#include <QCoreApplication>
#include <QDateTime>

#include <algorithm>
#include <cmath>

#include "TelemetryHistory.h"

RobotModel::RobotModel(QObject *parent)
    : QObject(parent)
    , m_coverage(kCoverageBins, 0)
    , m_coverageLeg(kCoverageBins, -1)
{
    m_pos.reset(m_configuredStrokeMm);
}

void RobotModel::reset()
{
    m_t = Telemetry{};
    m_has = false;
    m_stateSince = 0;
    m_pos.reset(m_configuredStrokeMm);
    m_batt.reset();
    m_energyWh = 0;
    m_filteredV = 0;
    clearCoverage();
    if (m_history) m_history->clear();
    Q_EMIT modelReset();
}

void RobotModel::setGeometry(double railMm, double strokeMm, double distanceScale, int batteryMah)
{
    m_railMm = std::max(100.0, railMm);
    m_scale = distanceScale > 0.01 ? distanceScale : 1.0;
    m_configuredStrokeMm = std::max(50.0, strokeMm / m_scale);  // the tracker counts firmware mm
    if (!m_pos.strokeMeasured()) m_pos.setStrokeMm(m_configuredStrokeMm, false);
    m_batt.setCapacityMah(batteryMah);
    Q_EMIT geometryChanged();
}

void RobotModel::clearCoverage()
{
    m_coverage.fill(0);
    m_coverageLeg.fill(-1);
    m_lastCoveragePos = NAN;
}

qint64 RobotModel::stateDurationMs() const
{
    return m_has && m_stateSince > 0 ? std::max<qint64>(0, m_t.tMs - m_stateSince) : 0;
}

double RobotModel::measuredSpeedMps() const
{
    return m_t.speedPct / 100.0 * Protocol::Limits::NominalSpeedMps * m_scale;
}

qint64 RobotModel::restEndsAtMs() const
{
    return m_has && m_t.restS > 0 ? m_t.tMs + qint64(m_t.restS) * 1000 : 0;
}

QString RobotModel::startBlocker() const
{
    using namespace Protocol::Limits;
    if (!m_has) return tr("No telemetry from the robot yet.");
    const Telemetry &t = m_t;
    if (t.fault) return tr("A fault is latched: press Stop to clear it first.");
    if (t.state == RobotState::Paused) return {};
    if (t.state == RobotState::Cooldown || (t.warn & arc::WARN_THERMAL_REST)) {
        return tr("Thermal rest: the roller must cool for %1:%2 more.")
            .arg(t.restS / 60).arg(t.restS % 60, 2, 10, QLatin1Char('0'));
    }
    if (t.state != RobotState::Idle) return tr("Already running.");
    if (m_filteredV < NoBatteryV) return tr("No battery: the board is running from USB.");
    if ((t.warn & arc::WARN_LOW_BATTERY) || m_filteredV < BatteryStartMinV) {
        return tr("Battery low (%1 V, needs %2 V): charge the pack.")
            .arg(m_filteredV, 0, 'f', 2).arg(BatteryStartMinV, 0, 'f', 1);
    }
    return {};
}

void RobotModel::markCoverage(double fromMm, double toMm)
{
    const double stroke = m_pos.strokeMm();
    if (stroke <= 0 || !std::isfinite(fromMm) || !std::isfinite(toMm)) return;
    const double a = std::clamp(std::min(fromMm, toMm) / stroke, 0.0, 1.0);
    const double b = std::clamp(std::max(fromMm, toMm) / stroke, 0.0, 1.0);
    const int i0 = std::clamp(int(a * kCoverageBins), 0, kCoverageBins - 1);
    const int i1 = std::clamp(int(b * kCoverageBins), 0, kCoverageBins - 1);
    for (int i = i0; i <= i1; ++i) {
        if (m_coverageLeg[i] == m_legId) continue;
        m_coverageLeg[i] = m_legId;
        if (m_coverage[i] < 255) ++m_coverage[i];
    }
}

void RobotModel::ingest(const Telemetry &t)
{
    const Telemetry prev = m_t;
    const bool first = !m_has;

    // Energy: integrate power between frames, ignoring link gaps.
    if (!first) {
        const double dtS = (t.tMs - prev.tMs) / 1000.0;
        if (dtS > 0 && dtS < 2.0) m_energyWh += std::max(0.0, 0.5 * (t.pW + prev.pW)) * dtS / 3600.0;
    }

    // The firmware judges the battery on a 2 s low-pass of the bus voltage, not on single readings.
    if (first || m_filteredV <= 0) {
        m_filteredV = t.vBat;
    } else {
        const double dtS = std::clamp((t.tMs - prev.tMs) / 1000.0, 0.0, 5.0);
        m_filteredV += (dtS / (arc::cfg::BATT_FILTER_TAU_S + dtS)) * (t.vBat - m_filteredV);
    }

    const double posBefore = m_pos.positionMm();
    const PositionTracker::Update pu = m_pos.update(t);
    m_batt.update(t.vBat, t.iMa, t.pW, t.tMs);

    if (t.state != prev.state && (t.state == RobotState::Advance || t.state == RobotState::Return)) ++m_legId;
    if (Protocol::isCleaning(t.state) && m_pos.known()) {
        if (t.state != prev.state && prev.state != RobotState::Paused && !Protocol::isCleaning(prev.state)) {
            m_lastCoveragePos = m_pos.positionMm();
        }
        markCoverage(std::isfinite(m_lastCoveragePos) ? m_lastCoveragePos : posBefore, m_pos.positionMm());
        m_lastCoveragePos = m_pos.positionMm();
    } else {
        m_lastCoveragePos = NAN;
    }

    m_t = t;
    m_has = true;
    if (first || t.state != prev.state) m_stateSince = t.tMs;

    if (m_history) {
        HistorySample s;
        s.t = t.tMs;
        s.vBat = float(t.vBat);
        s.iA = float(t.iMa / 1000.0);
        s.pW = float(t.pW);
        s.speedPct = float(t.speedPct);
        s.skewMm = float(t.skewMm);
        s.posMm = m_pos.known() ? float(m_pos.positionMm()) : NAN;
        s.state = t.state;
        s.fault = quint8(t.fault);
        s.warn = quint8(t.warn);
        s.limits = quint8(t.limits);
        m_history->append(s);
    }

    if (pu.strokeLearned) Q_EMIT strokeLearned(pu.strokeMm);
    if (first || t.state != prev.state) Q_EMIT stateChanged(first ? RobotState::Unknown : prev.state, t.state, t.tMs);
    const int oldFault = first ? 0 : prev.fault;
    if (t.fault != oldFault) Q_EMIT faultsChanged(t.fault & ~oldFault, oldFault & ~t.fault, t.fault, t.tMs);
    const int oldWarn = first ? 0 : prev.warn;
    if (t.warn != oldWarn) Q_EMIT warningsChanged(t.warn & ~oldWarn, oldWarn & ~t.warn, t.warn, t.tMs);
    const int oldLim = first ? 0 : prev.limits;
    if (t.limits != oldLim) Q_EMIT limitsChanged(t.limits & ~oldLim, oldLim & ~t.limits, t.limits, t.tMs);
    if (first || t.setSpeed != prev.setSpeed || t.setBlower != prev.setBlower || t.travelMax != prev.travelMax) {
        Q_EMIT setpointsReported(t.setSpeed, t.setBlower, t.travelMax);
    }
    Q_EMIT telemetryUpdated(t);
}
