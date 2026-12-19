#pragma once

#include <QObject>
#include <QVector>

#include "BatteryEstimator.h"
#include "PositionTracker.h"
#include "Protocol.h"

class TelemetryHistory;

// The robot as the operator sees it: the latest telemetry plus everything
// derived from it (position on the rail, battery estimate, energy used, why
// START would be refused, which stretch of panel has been cleaned). Every
// derived value uses the frame's own timestamp, so replays behave like live runs.
class RobotModel : public QObject
{
    Q_OBJECT
public:
    static constexpr int kCoverageBins = 64;

    explicit RobotModel(QObject *parent = nullptr);

    void setHistory(TelemetryHistory *history) { m_history = history; }
    void reset();
    void ingest(const Telemetry &t);

    // Geometry and calibration of the connected robot (from its profile).
    void setGeometry(double railMm, double strokeMm, double distanceScale, int batteryMah);
    double railMm() const { return m_railMm; }               // display mm
    double distanceScale() const { return m_scale; }          // real mm per firmware mm
    double toDisplayMm(double firmwareMm) const { return firmwareMm * m_scale; }
    double strokeDisplayMm() const { return toDisplayMm(m_pos.strokeMm()); }

    bool hasTelemetry() const { return m_has; }
    const Telemetry &telemetry() const { return m_t; }
    RobotState state() const { return m_t.state; }
    qint64 stateSinceMs() const { return m_stateSince; }
    qint64 stateDurationMs() const;
    const PositionTracker &position() const { return m_pos; }
    const BatteryEstimator &battery() const { return m_batt; }
    double energyWh() const { return m_energyWh; }
    double filteredBatteryV() const { return m_filteredV; }
    const QVector<quint8> &coverage() const { return m_coverage; }
    void clearCoverage();
    double measuredSpeedMps() const;  // calibrated

    // The firmware's own START rules, predicted from telemetry. Empty = START
    // should be accepted. The robot always has the final word.
    QString startBlocker() const;
    bool canStartOrResume() const { return m_has && startBlocker().isEmpty(); }
    bool canPause() const { return m_has && Protocol::isLeg(m_t.state); }
    bool atRest() const { return !m_has || Protocol::isAtRest(m_t.state); }
    // When the thermal rest ends (ms since epoch), 0 if not resting.
    qint64 restEndsAtMs() const;

Q_SIGNALS:
    void telemetryUpdated(const Telemetry &t);
    void stateChanged(RobotState from, RobotState to, qint64 tMs);
    void faultsChanged(int raised, int cleared, int now, qint64 tMs);
    void warningsChanged(int raised, int cleared, int now, qint64 tMs);
    void limitsChanged(int pressed, int released, int now, qint64 tMs);
    void setpointsReported(int speedPct, int blowerPct, int travelMaxMm);
    void strokeLearned(double firmwareMm);
    void geometryChanged();
    void modelReset();

private:
    void markCoverage(double fromMm, double toMm);

    TelemetryHistory *m_history = nullptr;
    Telemetry m_t;
    bool m_has = false;
    qint64 m_stateSince = 0;
    PositionTracker m_pos;
    BatteryEstimator m_batt;
    double m_energyWh = 0;
    double m_filteredV = 0;     // same low-pass as the firmware's battery check
    double m_railMm = 1000;
    double m_configuredStrokeMm = 900;
    double m_scale = 1.0;
    QVector<quint8> m_coverage;
    QVector<int> m_coverageLeg;  // the leg that last cleaned each bin (one count per pass)
    int m_legId = 0;
    double m_lastCoveragePos = NAN;
};
