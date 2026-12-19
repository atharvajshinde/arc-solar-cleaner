#pragma once

#include <QByteArray>
#include <QMetaType>
#include <QString>

#include "SimBattery.h"
#include "arc_types.h"
#include "gantry_controller.h"
#include "gantry_sim.h"

// What can go wrong with the simulated robot. Each switch maps onto the plant
// model the firmware's own unit tests use (firmware/test/gantry_sim.h).
struct SimFaults {
    bool leftJammed = false;
    bool rightJammed = false;
    bool leftEncoderDead = false;
    bool rightEncoderDead = false;
    bool leftMotorReversed = false;
    bool frontSwitchBroken = false;
    bool rearSwitchBroken = false;
    bool frontSwitchStuck = false;
    bool brakeWeak = false;
    bool currentSensorFails = false;
    double rightDrag = 1.0;      // speed scale of the right bogie (< 1 = drag)
    double extraLoadMa = 0;      // a stiff roller or a dragging brush
    bool batteryDrains = true;
};
Q_DECLARE_METATYPE(SimFaults)

// The robot, minus the ESP32: the firmware's GantryController (the same source
// file that runs on the robot) stepped at 100 Hz against the carriage model,
// with the firmware's command handling, flash settings and RTC thermal memory.
class SimRobot
{
public:
    enum class Boot { PowerOn, Software, Brownout, Panic };

    SimRobot();

    void boot(Boot reason);
    void step();  // one 10 ms control tick

    struct Reply {
        bool accepted = true;
        QString command;
        QString reason;
    };
    Reply command(const QByteArray &text);

    QByteArray telemetryJson(int rssi = 0) const;
    QString resetReasonKey() const;
    bool unexpectedBoot() const { return m_boot == Boot::Brownout || m_boot == Boot::Panic; }

    void setFaults(const SimFaults &f);
    const SimFaults &faults() const { return m_faults; }
    void setRailLength(double m);
    double railLength() const { return m_plant.railLen; }
    void placeCarriage(double xM);
    void setBatterySoc(double soc) { m_battery.setSoc(soc); }
    double batterySoc() const { return m_battery.soc(); }
    void setOtaBusy(bool busy) { m_otaBusy = busy; }
    // Pretends the roller has already run this long (demo and tests of the thermal rule).
    void setRollerDutyUsed(quint32 ms);

    const arc::GantryController &controller() const { return m_ctrl; }
    const sim::GantrySim &plant() const { return m_plant; }
    quint64 uptimeMs() const { return m_uptimeMs; }
    double busVoltage() const;

private:
    void applyFaults();

    arc::GantryController m_ctrl;
    sim::GantrySim m_plant;
    SimBattery m_battery;
    SimFaults m_faults;
    arc::Settings m_flash;          // survives every reset
    arc::ThermalState m_rtc;        // survives everything but power-off
    Boot m_boot = Boot::PowerOn;
    quint64 m_uptimeMs = 0;
    bool m_otaBusy = false;
};
