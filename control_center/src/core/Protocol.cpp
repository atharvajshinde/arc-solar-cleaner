#include "Protocol.h"

#include <QCoreApplication>
#include <QJsonDocument>
#include <QJsonValue>

#include <cmath>

namespace Protocol {

namespace {

QString tr(const char *s)
{
    return QCoreApplication::translate("Protocol", s);
}

struct StateRow {
    RobotState state;
    const char *key;
};

constexpr StateRow kStates[] = {
    {RobotState::Idle, "IDLE"},
    {RobotState::Advance, "ADVANCE_CLEANING"},
    {RobotState::Reversal, "EDGE_REVERSAL"},
    {RobotState::Return, "RETURN_SWEEP"},
    {RobotState::Paused, "PAUSED"},
    {RobotState::EStop, "EMERGENCY_STOP"},
    {RobotState::Parking, "PARKING"},
    {RobotState::Cooldown, "COOLDOWN"},
};

struct CommandSpec {
    const char *name;
    bool hasValue;
    bool serialOnly;
};

constexpr CommandSpec kCommands[] = {
    {"START_CLEAN", false, false},
    {"STOP", false, false},
    {"PAUSE", false, false},
    {"SPEED_SET", true, false},
    {"BLOWER_PWM", true, false},
    {"TRAVEL_MAX", true, false},
    {"STATUS", false, true},
    {"HELP", false, true},
};

const CommandSpec *findCommand(const QString &upper)
{
    for (const CommandSpec &c : kCommands) {
        if (upper == QLatin1String(c.name)) return &c;
    }
    return nullptr;
}

// Strict number: the whole trimmed string must be a finite number (firmware parseNumber).
bool parseNumber(const QString &s, double &out)
{
    bool ok = false;
    const double v = s.trimmed().toDouble(&ok);
    if (!ok || !std::isfinite(v)) return false;
    out = v;
    return true;
}

QString formatValue(double v)
{
    return v == std::floor(v) && std::fabs(v) < 1e9 ? QString::number(qint64(v)) : QString::number(v, 'g', 8);
}

void addRangeNote(CommandCheck &c, double v)
{
    if (c.name == QLatin1String("SPEED_SET") && (v < Limits::SpeedMinPct || v > Limits::SpeedMaxPct)) {
        c.note = tr("The robot clamps the speed to %1–%2 %.").arg(Limits::SpeedMinPct).arg(Limits::SpeedMaxPct);
    } else if (c.name == QLatin1String("BLOWER_PWM") && (v < 0 || v > 100)) {
        c.note = tr("The robot clamps the blower to 0–100 %.");
    } else if (c.name == QLatin1String("TRAVEL_MAX") && v > Limits::TravelMaxLimitMm) {
        c.note = tr("The robot caps the travel limit at %1 mm.").arg(Limits::TravelMaxLimitMm);
    }
}

}  // namespace

QString builtAgainstFirmware()
{
    return QStringLiteral(ARC_FW_VERSION);
}

QString stateKey(RobotState s)
{
    for (const StateRow &r : kStates) {
        if (r.state == s) return QLatin1String(r.key);
    }
    return QStringLiteral("UNKNOWN");
}

RobotState stateFromKey(const QString &key)
{
    for (const StateRow &r : kStates) {
        if (key == QLatin1String(r.key)) return r.state;
    }
    return RobotState::Unknown;
}

QString stateTitle(RobotState s)
{
    switch (s) {
    case RobotState::Idle: return tr("Idle");
    case RobotState::Advance: return tr("Cleaning · outbound pass");
    case RobotState::Reversal: return tr("Reversing at the far end");
    case RobotState::Return: return tr("Cleaning · return pass");
    case RobotState::Paused: return tr("Paused");
    case RobotState::EStop: return tr("Emergency stop");
    case RobotState::Parking: return tr("Parking");
    case RobotState::Cooldown: return tr("Cooling down");
    case RobotState::Unknown: break;
    }
    return tr("Unknown");
}

QString stateDescription(RobotState s)
{
    switch (s) {
    case RobotState::Idle:
        return tr("At rest. Motors coasting, roller and air knife off.");
    case RobotState::Advance:
        return tr("Driving toward the front end-stop. The roller soft-starts to %1 RPM, the air knife is on and "
                  "both bogies are speed- and skew-locked.").arg(Limits::RollerTargetRpm);
    case RobotState::Reversal:
        return tr("The front end-stop or the edge bumper was reached: braking, settling, then heading home.");
    case RobotState::Return:
        return tr("Driving back toward the rear end-stop (home) with the roller and air knife running.");
    case RobotState::Paused:
        return tr("Motors braked and held. Start resumes the interrupted pass.");
    case RobotState::EStop:
        return tr("A fault is latched and the motors are braked. Stop clears it; a condition that is still "
                  "present trips again at once.");
    case RobotState::Parking:
        return tr("Driving home with the roller and air knife off, because the thermal budget is used up or "
                  "the battery is low.");
    case RobotState::Cooldown:
        return tr("Parked. The roller used its %1-minute budget and must rest %2 minutes before the next pass.")
            .arg(Limits::DutyBudgetS / 60).arg(Limits::RestRequiredS / 60);
    case RobotState::Unknown: break;
    }
    return tr("Waiting for the robot to report its state.");
}

bool isLeg(RobotState s)
{
    return s == RobotState::Advance || s == RobotState::Return || s == RobotState::Parking;
}

bool isMoving(RobotState s)
{
    return isLeg(s) || s == RobotState::Reversal;
}

bool isCleaning(RobotState s)
{
    return s == RobotState::Advance || s == RobotState::Reversal || s == RobotState::Return;
}

bool isAtRest(RobotState s)
{
    return s == RobotState::Idle || s == RobotState::Cooldown || s == RobotState::Paused || s == RobotState::EStop;
}

bool isRunInProgress(RobotState s)
{
    return isMoving(s) || s == RobotState::Paused;
}

const QList<FlagInfo> &faultFlags()
{
    static const QList<FlagInfo> flags = {
        {arc::FAULT_OVERCURRENT, QStringLiteral("OVERCURRENT"), tr("Overcurrent"),
         tr("The robot drew more than %1 A for over 50 ms.").arg(Limits::OvercurrentMa / 1000.0, 0, 'f', 1),
         tr("Look for a jammed roller or a bogie pushing against something, then press Stop.")},
        {arc::FAULT_INA219_COMM, QStringLiteral("INA219"), tr("Current sensor lost"),
         tr("The INA219 current sensor failed three reads in a row."),
         tr("Check the sensor's I²C plug. Stop retries the sensor.")},
        {arc::FAULT_LIMIT_CONFLICT, QStringLiteral("LIMIT_CONFLICT"), tr("End-stop conflict"),
         tr("Both end-stops were pressed, or the end-stop behind the carriage was hit."),
         tr("A motor or an end-stop is wired backwards, or a switch is stuck. Check the end-stop plugs.")},
        {arc::FAULT_RACK_SKEW, QStringLiteral("RACK_SKEW"), tr("Rack skew"),
         tr("The left and right bogies drifted more than %1 mm apart.").arg(Limits::SkewTripMm, 0, 'f', 0),
         tr("One side is slipping or dragging. Square the carriage by hand, check wheel grip and the "
            "eccentrics, then press Stop.")},
        {arc::FAULT_UNDERVOLTAGE, QStringLiteral("UNDERVOLTAGE"), tr("Battery critical"),
         tr("The pack stayed below %1 V (3.2 V per cell) for 2 s.").arg(Limits::BatteryCriticalV, 0, 'f', 1),
         tr("Charge the pack with the %1 V %2S charger before the next run.")
             .arg(Limits::BatteryFullV, 0, 'f', 1).arg(Limits::BatteryCells)},
        {arc::FAULT_DRIVE_STALL, QStringLiteral("DRIVE_STALL"), tr("Drive stall"),
         tr("The drive moved at under 25 % of the commanded speed for 1 s, or kept moving after braking."),
         tr("Look for a jam, an unplugged encoder, or a motor wired backwards.")},
        {arc::FAULT_TRAVEL_LIMIT, QStringLiteral("TRAVEL_LIMIT"), tr("Travel limit"),
         tr("One leg was longer than the travel limit (TRAVEL_MAX)."),
         tr("An end-stop was probably missed. Check both switches, then press Stop.")},
        {arc::FAULT_UNEXPECTED_RESET, QStringLiteral("UNEXPECTED_RESET"), tr("Unexpected reset"),
         tr("The ESP32 restarted after a crash, a watchdog or a brown-out."),
         tr("The carriage may be mid-rail. Check it, then press Stop to acknowledge.")},
    };
    return flags;
}

const QList<FlagInfo> &warningFlags()
{
    static const QList<FlagInfo> flags = {
        {arc::WARN_LOW_BATTERY, QStringLiteral("LOW_BATTERY"), tr("Battery low"),
         tr("Below %1 V for 5 s while running, or below %2 V at rest.")
             .arg(Limits::BatteryLowV, 0, 'f', 1).arg(Limits::BatteryStartMinV, 0, 'f', 1),
         tr("The robot parks and refuses to start. Charge the pack.")},
        {arc::WARN_THERMAL_REST, QStringLiteral("THERMAL_REST"), tr("Thermal rest"),
         tr("The roller used its %1-minute budget.").arg(Limits::DutyBudgetS / 60),
         tr("The robot parks and rests %1 minutes before it can clean again.").arg(Limits::RestRequiredS / 60)},
        {arc::WARN_PARK_PENDING, QStringLiteral("PARK_PENDING"), tr("Will park on resume"),
         tr("A park was requested while the robot was paused."),
         tr("Start now drives home instead of cleaning.")},
    };
    return flags;
}

QStringList faultTitles(int mask)
{
    QStringList out;
    for (const FlagInfo &f : faultFlags()) {
        if (mask & f.bit) out << f.title;
    }
    return out;
}

QStringList warningTitles(int mask)
{
    QStringList out;
    for (const FlagInfo &f : warningFlags()) {
        if (mask & f.bit) out << f.title;
    }
    return out;
}

QString describeFaults(int mask)
{
    const QStringList t = faultTitles(mask);
    return t.isEmpty() ? tr("None") : t.join(QStringLiteral(", "));
}

QString describeWarnings(int mask)
{
    const QStringList t = warningTitles(mask);
    return t.isEmpty() ? tr("None") : t.join(QStringLiteral(", "));
}

std::optional<Telemetry> parseTelemetry(const QJsonObject &o, qint64 tMs)
{
    const QJsonValue state = o.value(QLatin1String("state"));
    if (!state.isString() || o.contains(QLatin1String("event"))) return std::nullopt;
    Telemetry t;
    t.tMs = tMs;
    t.vBat = o.value(QLatin1String("v_bat")).toDouble();
    t.iMa = o.value(QLatin1String("i_mA")).toDouble();
    t.pW = o.value(QLatin1String("p_w")).toDouble();
    t.stateKey = state.toString();
    t.state = stateFromKey(t.stateKey);
    t.speedPct = o.value(QLatin1String("speed")).toInt();
    t.rssi = o.value(QLatin1String("rssi")).toInt();
    t.fault = o.value(QLatin1String("fault")).toInt();
    t.warn = o.value(QLatin1String("warn")).toInt();
    t.limits = o.value(QLatin1String("lim")).toInt();
    t.passMm = o.value(QLatin1String("pass_mm")).toDouble();
    t.skewMm = o.value(QLatin1String("skew_mm")).toDouble();
    t.dutyS = o.value(QLatin1String("duty_s")).toInt();
    t.restS = o.value(QLatin1String("rest_s")).toInt();
    t.setSpeed = o.value(QLatin1String("set_speed")).toInt(-1);
    t.setBlower = o.value(QLatin1String("set_blower")).toInt(-1);
    t.travelMax = o.value(QLatin1String("travel_max")).toInt(-1);
    return t;
}

std::optional<Refusal> parseRefusal(const QJsonObject &o)
{
    if (o.value(QLatin1String("event")).toString() != QLatin1String("rejected")) return std::nullopt;
    Refusal r;
    r.command = o.value(QLatin1String("cmd")).toString(QStringLiteral("?"));
    r.reason = o.value(QLatin1String("reason")).toString();
    return r;
}

std::optional<RobotHealth> parseHealth(const QJsonObject &o, qint64 tMs)
{
    if (!o.value(QLatin1String("fw")).isString()) return std::nullopt;
    RobotHealth h;
    h.tMs = tMs;
    h.firmware = o.value(QLatin1String("fw")).toString();
    h.uptimeS = qint64(o.value(QLatin1String("uptime_s")).toDouble());
    h.resetReason = o.value(QLatin1String("reset")).toString();
    h.state = o.value(QLatin1String("state")).toString();
    h.fault = o.value(QLatin1String("fault")).toInt();
    h.warn = o.value(QLatin1String("warn")).toInt();
    h.clients = o.value(QLatin1String("clients")).toInt();
    h.ota = o.value(QLatin1String("ota")).toString(QStringLiteral("ok"));
    h.simulator = o.value(QLatin1String("sim")).toBool();
    return h;
}

QString resetReasonText(const QString &key)
{
    if (key == QLatin1String("POWERON")) return tr("Power-on (normal start)");
    if (key == QLatin1String("EXTERNAL")) return tr("Reset button or EN pin");
    if (key == QLatin1String("SOFTWARE")) return tr("Software restart (for example after a firmware update)");
    if (key == QLatin1String("PANIC")) return tr("Crash (exception or panic)");
    if (key == QLatin1String("INT_WDT") || key == QLatin1String("TASK_WDT") || key == QLatin1String("WDT"))
        return tr("Watchdog: a task stopped responding");
    if (key == QLatin1String("DEEPSLEEP")) return tr("Woke from deep sleep");
    if (key == QLatin1String("BROWNOUT")) return tr("Brown-out: the supply voltage dipped");
    if (key == QLatin1String("SDIO")) return tr("SDIO reset");
    return key.isEmpty() ? tr("Not reported") : tr("Unknown (%1)").arg(key);
}

bool resetWasUnexpected(const QString &key)
{
    return key == QLatin1String("PANIC") || key == QLatin1String("INT_WDT") || key == QLatin1String("TASK_WDT") ||
           key == QLatin1String("WDT") || key == QLatin1String("BROWNOUT");
}

QString otaStateText(const QString &ota)
{
    if (ota == QLatin1String("trial"))
        return tr("New firmware on trial: it is kept once it has run 20 s and a client has connected");
    if (ota == QLatin1String("rolled_back"))
        return tr("The last update failed its trial, so the previous firmware was restored");
    return tr("Running normally");
}

namespace Cmd {
QString start() { return QStringLiteral("START_CLEAN"); }
QString pause() { return QStringLiteral("PAUSE"); }
QString stop() { return QStringLiteral("STOP"); }
QString speed(int pct) { return QStringLiteral("SPEED_SET:%1").arg(pct); }
QString blower(int pct) { return QStringLiteral("BLOWER_PWM:%1").arg(pct); }
QString travelMax(int mm) { return QStringLiteral("TRAVEL_MAX:%1").arg(mm); }
}  // namespace Cmd

CommandCheck checkCommand(const QString &text)
{
    CommandCheck c;
    const QString s = text.trimmed();
    if (s.isEmpty()) {
        c.error = tr("Type a command, for example START_CLEAN or SPEED_SET:60.");
        return c;
    }
    if (s.toUtf8().size() >= 160) {
        c.error = tr("Too long: the robot reads at most 159 characters.");
        return c;
    }

    QString name;
    bool haveValue = false;
    double value = 0;

    if (s.startsWith(QLatin1Char('{'))) {
        QJsonParseError err;
        const QJsonDocument doc = QJsonDocument::fromJson(s.toUtf8(), &err);
        if (err.error != QJsonParseError::NoError || !doc.isObject()) {
            c.error = tr("Not valid JSON: %1").arg(err.errorString());
            return c;
        }
        const QJsonObject o = doc.object();
        if (!o.value(QLatin1String("cmd")).isString()) {
            c.error = tr("JSON commands need a \"cmd\" string.");
            return c;
        }
        name = o.value(QLatin1String("cmd")).toString().toUpper();
        const QJsonValue v = o.value(QLatin1String("value"));
        if (!v.isNull() && !v.isUndefined()) {
            if (v.isDouble()) {
                value = v.toDouble();
            } else if (v.isString()) {
                if (!parseNumber(v.toString(), value)) {
                    c.error = tr("\"value\" is not a number.");
                    return c;
                }
            } else {
                c.error = tr("\"value\" must be a number.");
                return c;
            }
            haveValue = true;
        }
        const CommandSpec *spec = findCommand(name);
        if (!spec || spec->serialOnly) {
            c.error = tr("Unknown command \"%1\".").arg(name);
            return c;
        }
        if (spec->hasValue && !haveValue) {
            c.error = tr("%1 needs a value.").arg(name);
            return c;
        }
        // Value-less commands tolerate a "value" field (older clients send 0).
        c.ok = true;
        c.name = name;
        c.normalized = spec->hasValue ? QStringLiteral("%1:%2").arg(name, formatValue(value)) : name;
        if (spec->hasValue) addRangeNote(c, value);
        return c;
    }

    const int colon = s.indexOf(QLatin1Char(':'));
    if (colon < 0) {
        name = s.toUpper();
    } else {
        name = s.left(colon).trimmed().toUpper();
        if (!parseNumber(s.mid(colon + 1), value)) {
            c.error = tr("The value after ':' must be a number.");
            return c;
        }
        haveValue = true;
    }
    const CommandSpec *spec = findCommand(name);
    if (!spec) {
        c.error = tr("Unknown command \"%1\". Known: START_CLEAN, PAUSE, STOP, SPEED_SET:<%2-%3>, "
                     "BLOWER_PWM:<0-100>, TRAVEL_MAX:<mm>.")
                      .arg(name).arg(Limits::SpeedMinPct).arg(Limits::SpeedMaxPct);
        return c;
    }
    if (spec->hasValue && !haveValue) {
        c.error = tr("%1 needs a value, for example %1:%2.").arg(name, name == QLatin1String("TRAVEL_MAX")
                                                                         ? QStringLiteral("1200")
                                                                         : QStringLiteral("60"));
        return c;
    }
    if (!spec->hasValue && haveValue) {
        c.error = tr("%1 takes no value.").arg(name);
        return c;
    }
    c.ok = true;
    c.name = name;
    c.serialOnly = spec->serialOnly;
    c.normalized = haveValue ? QStringLiteral("%1:%2").arg(name, formatValue(value)) : name;
    if (haveValue) addRangeNote(c, value);
    return c;
}

QStringList commandCompletions()
{
    return {QStringLiteral("START_CLEAN"), QStringLiteral("PAUSE"),          QStringLiteral("STOP"),
            QStringLiteral("SPEED_SET:"),  QStringLiteral("BLOWER_PWM:"),    QStringLiteral("TRAVEL_MAX:"),
            QStringLiteral("STATUS"),      QStringLiteral("HELP")};
}

int compareVersions(const QString &a, const QString &b)
{
    auto parts = [](const QString &v) {
        QList<int> out;
        const QString core = v.section(QLatin1Char('-'), 0, 0).trimmed();
        for (const QString &p : core.split(QLatin1Char('.'))) out << p.toInt();
        while (out.size() < 3) out << 0;
        return out;
    };
    const QList<int> pa = parts(a), pb = parts(b);
    for (int i = 0; i < std::max(pa.size(), pb.size()); ++i) {
        const int x = i < pa.size() ? pa[i] : 0;
        const int y = i < pb.size() ? pb[i] : 0;
        if (x != y) return x < y ? -1 : 1;
    }
    return 0;
}

}  // namespace Protocol
