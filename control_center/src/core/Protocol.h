#pragma once

// Everything the A.R.C. firmware (2.x) sends and accepts, in one place.
//
// The thresholds are not copied: they come straight from the firmware's
// lib/arc_core/src/arc_config.h at compile time, so the Control Center always
// shows the limits the robot actually enforces.

#include <QJsonObject>
#include <QList>
#include <QString>
#include <QStringList>

#include <optional>

#include "arc_config.h"
#include "arc_types.h"

enum class RobotState : quint8 {
    Unknown,
    Idle,
    Advance,   // ADVANCE_CLEANING
    Reversal,  // EDGE_REVERSAL
    Return,    // RETURN_SWEEP
    Paused,
    EStop,     // EMERGENCY_STOP
    Parking,
    Cooldown,
};

// One telemetry frame (10 Hz over Wi-Fi, polled over USB).
struct Telemetry {
    qint64 tMs = 0;          // when it was received (ms since epoch; recorded time during replay)
    double vBat = 0.0;       // V, battery side of the shunt
    double iMa = 0.0;        // mA, whole robot
    double pW = 0.0;         // W
    RobotState state = RobotState::Unknown;
    QString stateKey;        // as sent, e.g. "ADVANCE_CLEANING"
    int speedPct = 0;        // measured drive speed, % of the nominal speed (arc_config.h)
    int rssi = 0;            // dBm, 0 = not reported (SoftAP without a station)
    int fault = 0;           // arc::FaultFlags
    int warn = 0;            // arc::WarnFlags
    int limits = 0;          // bit0 front end-stop, bit1 rear end-stop
    double passMm = 0.0;     // signed encoder distance since this leg started or resumed
    double skewMm = 0.0;     // left minus right bogie since START
    int dutyS = 0;           // roller seconds used of the 15-min budget
    int restS = 0;           // rest seconds still required
    int setSpeed = -1;       // stored setpoints (-1 = not reported)
    int setBlower = -1;
    int travelMax = -1;      // mm, 0 = off, -1 = not reported

    bool frontLimit() const { return limits & 0x01; }
    bool rearLimit() const { return limits & 0x02; }
};

// {"event":"rejected","cmd":"START_CLEAN","reason":"battery low: charge the pack"}
struct Refusal {
    QString command;
    QString reason;
};

// GET /health
struct RobotHealth {
    qint64 tMs = 0;
    QString firmware;
    qint64 uptimeS = 0;
    QString resetReason;
    QString state;
    int fault = 0;
    int warn = 0;
    int clients = 0;
    QString ota;             // ok | trial | rolled_back
    bool simulator = false;
};

namespace Protocol {

namespace Limits {
// The firmware keeps these as float; round off the float noise (0.015f m is 14.9999997 mm).
constexpr double tidy(double v, double step = 0.001)
{
    return double(static_cast<long long>(v / step + (v >= 0 ? 0.5 : -0.5))) * step;
}
constexpr double NominalSpeedMps = tidy(arc::cfg::NOMINAL_SPEED_MPS, 0.0001);
constexpr double OvercurrentMa = tidy(arc::cfg::OVERCURRENT_TRIP_MA, 1);
constexpr double EdgeSpikeMa = tidy(arc::cfg::EDGE_SPIKE_CURRENT_MA, 1);
constexpr double SkewTripMm = tidy(double(arc::cfg::MAX_RACK_SKEW_M) * 1000.0, 0.01);
constexpr double BatteryLowV = tidy(arc::cfg::BATT_LOW_V);
constexpr double BatteryStartMinV = tidy(arc::cfg::BATT_START_MIN_V);
constexpr double BatteryCriticalV = tidy(arc::cfg::BATT_CRITICAL_V);
constexpr int BatteryCells = arc::cfg::BATT_CELLS;                    // 3 (product) or 2 (proto)
constexpr double BatteryFullV = tidy(arc::cfg::BATT_FULL_V);           // 4.2 V/cell
constexpr double BatteryNominalV = tidy(arc::cfg::BATT_NOMINAL_V);     // 3.7 V/cell
constexpr double BatteryEmptyV = tidy(arc::cfg::BATT_EMPTY_V);         // 3.0 V/cell
constexpr double NoBatteryV = tidy(arc::cfg::NO_BATTERY_V);            // below this the board runs from USB
constexpr bool HasBlower = arc::cfg::HAS_BLOWER;
constexpr int DutyBudgetS = int(arc::cfg::DUTY_MAX_RUN_MS / 1000);
constexpr int RestRequiredS = int(arc::cfg::DUTY_MIN_REST_MS / 1000);
constexpr int SpeedMinPct = int(arc::cfg::SPEED_MIN_PCT);
constexpr int SpeedMaxPct = int(arc::cfg::SPEED_MAX_PCT);
constexpr int TravelMaxLimitMm = int(arc::cfg::TRAVEL_MAX_LIMIT_MM);
constexpr int RollerTargetRpm = int(arc::cfg::ROLLER_TARGET_RPM);
constexpr int ReversalSettleMs = int(arc::cfg::REVERSAL_SETTLE_MS);
constexpr int TelemetryHz = 10;
}  // namespace Limits

// The firmware version these sources were built against.
QString builtAgainstFirmware();

QString stateKey(RobotState s);
RobotState stateFromKey(const QString &key);
QString stateTitle(RobotState s);
QString stateDescription(RobotState s);
bool isLeg(RobotState s);        // driving one way: ADVANCE, RETURN, PARKING
bool isMoving(RobotState s);     // a leg, or braking at the far end
bool isCleaning(RobotState s);   // roller and blower may run
bool isAtRest(RobotState s);     // firmware atRest(): IDLE, COOLDOWN, PAUSED, EMERGENCY_STOP
bool isRunInProgress(RobotState s);  // a cleaning run has started and not finished (includes PAUSED)

struct FlagInfo {
    int bit = 0;
    QString key;      // firmware name, e.g. RACK_SKEW
    QString title;    // short operator wording
    QString detail;   // what tripped it
    QString action;   // what to do
};
const QList<FlagInfo> &faultFlags();
const QList<FlagInfo> &warningFlags();
QStringList faultTitles(int mask);
QStringList warningTitles(int mask);
QString describeFaults(int mask);    // "Overcurrent, Rack skew" or "None"
QString describeWarnings(int mask);

std::optional<Telemetry> parseTelemetry(const QJsonObject &o, qint64 tMs);
std::optional<Refusal> parseRefusal(const QJsonObject &o);
std::optional<RobotHealth> parseHealth(const QJsonObject &o, qint64 tMs);

QString resetReasonText(const QString &key);
bool resetWasUnexpected(const QString &key);
QString otaStateText(const QString &ota);

// Commands, exactly as the firmware parser accepts them.
namespace Cmd {
QString start();
QString pause();
QString stop();
QString speed(int pct);
QString blower(int pct);
QString travelMax(int mm);
}  // namespace Cmd

struct CommandCheck {
    bool ok = false;
    QString name;        // upper-case command name
    QString normalized;  // what will be sent
    QString error;       // why it would be rejected
    QString note;        // accepted, but the robot will clamp or ignore part of it
    bool serialOnly = false;
};
// Mirrors firmware parseCommand(): plain text "NAME" / "NAME:value" or JSON {"cmd":..,"value":..}.
CommandCheck checkCommand(const QString &text);
QStringList commandCompletions();

// -1 / 0 / +1 on dotted versions; a "-suffix" is ignored.
int compareVersions(const QString &a, const QString &b);

}  // namespace Protocol
