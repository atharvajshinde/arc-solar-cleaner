#include "SimRobot.h"

#include <algorithm>

#include "arc_core/src/protocol.h"   // firmware header; not src/core/Protocol.h

SimRobot::SimRobot()
{
    m_plant.railLen = 1.0;
    m_plant.placeAt(0.0);  // parked at home against the rear end-stop
    m_battery.setSoc(0.88);
    applyFaults();
    boot(Boot::PowerOn);
}

void SimRobot::boot(Boot reason)
{
    m_boot = reason;
    m_uptimeMs = 0;
    m_otaBusy = false;
    const uint8_t bootFaults = unexpectedBoot() ? arc::FAULT_UNEXPECTED_RESET : arc::FAULT_NONE;
    m_ctrl.begin(bootFaults, m_flash);
    if (reason == Boot::PowerOn) {
        m_rtc = arc::ThermalState{};
    } else {
        m_ctrl.restoreThermal(m_rtc);  // RTC memory survives a software reset, watchdog and brown-out
    }
}

QString SimRobot::resetReasonKey() const
{
    switch (m_boot) {
    case Boot::PowerOn: return QStringLiteral("POWERON");
    case Boot::Software: return QStringLiteral("SOFTWARE");
    case Boot::Brownout: return QStringLiteral("BROWNOUT");
    case Boot::Panic: return QStringLiteral("PANIC");
    }
    return QStringLiteral("UNKNOWN");
}

double SimRobot::busVoltage() const
{
    return m_battery.restVoltage() - m_plant.lastCurrentMa * 0.001 * m_plant.packR;
}

void SimRobot::step()
{
    m_plant.battV = m_battery.restVoltage();
    const arc::SensorInputs in = m_plant.inputs();
    const arc::ActuatorOutputs out = m_ctrl.step(in);
    m_plant.advance(out);
    if (m_faults.batteryDrains) m_battery.drain(m_plant.lastCurrentMa, arc::cfg::LOOP_DT_S);
    m_uptimeMs += arc::cfg::LOOP_PERIOD_MS;

    // The firmware writes settings to flash only at rest, and the thermal budget to RTC memory every tick.
    if (m_ctrl.atRest()) m_flash = m_ctrl.settings();
    m_rtc = m_ctrl.thermal();
}

SimRobot::Reply SimRobot::command(const QByteArray &text)
{
    Reply r;
    arc::ControlCommand cmd{};
    if (!arc::parseCommand(text.constData(), size_t(text.size()), cmd)) {
        r.accepted = false;
        r.command = QStringLiteral("?");
        r.reason = QStringLiteral("unknown command or bad value");
        return r;
    }
    r.command = QString::fromLatin1(arc::commandName(cmd.type));
    // Same order as taskControl() in firmware/src/main.cpp.
    if (m_otaBusy && cmd.type == arc::CommandType::START_CLEAN) {
        r.accepted = false;
        r.reason = QStringLiteral("firmware update in progress");
        return r;
    }
    const char *blocker = cmd.type == arc::CommandType::START_CLEAN ? m_ctrl.startBlocker() : nullptr;
    if (!m_ctrl.command(cmd)) {
        r.accepted = false;
        r.reason = QString::fromLatin1(blocker ? blocker : "not valid in the current state");
    }
    return r;
}

QByteArray SimRobot::telemetryJson(int rssi) const
{
    char buf[arc::TELEMETRY_MAX_LEN];
    const size_t n = arc::formatTelemetry(m_ctrl.telemetry(), rssi, buf, sizeof(buf));
    return QByteArray(buf, qsizetype(n));
}

void SimRobot::setFaults(const SimFaults &f)
{
    m_faults = f;
    m_faults.rightDrag = std::clamp(f.rightDrag, 0.2, 1.0);
    m_faults.extraLoadMa = std::clamp(f.extraLoadMa, 0.0, 3000.0);
    applyFaults();
}

void SimRobot::applyFaults()
{
    m_plant.left.jammed = m_faults.leftJammed;
    m_plant.right.jammed = m_faults.rightJammed;
    m_plant.left.encoderDead = m_faults.leftEncoderDead;
    m_plant.right.encoderDead = m_faults.rightEncoderDead;
    m_plant.left.motorReversed = m_faults.leftMotorReversed;
    m_plant.right.vMaxScale = m_faults.rightDrag;
    m_plant.frontSwitchWorks = !m_faults.frontSwitchBroken;
    m_plant.rearSwitchWorks = !m_faults.rearSwitchBroken;
    m_plant.forceFront = m_faults.frontSwitchStuck;
    m_plant.brakeWeak = m_faults.brakeWeak;
    m_plant.inaFail = m_faults.currentSensorFails;
    m_plant.extraCurrentMa = m_faults.extraLoadMa;
}

void SimRobot::setRailLength(double m)
{
    m_plant.railLen = std::clamp(m, 0.3, 20.0);
    if (m_plant.meanX() > m_plant.railLen) placeCarriage(m_plant.railLen);
}

void SimRobot::placeCarriage(double xM)
{
    // Lifting the carriage and putting it down elsewhere: the encoders see nothing.
    m_plant.placeAt(std::clamp(xM, 0.0, m_plant.railLen));
    m_plant.left.v = m_plant.right.v = 0;
}

void SimRobot::setRollerDutyUsed(quint32 ms)
{
    arc::ThermalState t = m_ctrl.thermal();
    t.dutyMs = std::min<quint32>(ms, arc::cfg::DUTY_MAX_RUN_MS);
    t.restMs = 0;
    m_ctrl.restoreThermal(t);
    m_rtc = m_ctrl.thermal();
}
