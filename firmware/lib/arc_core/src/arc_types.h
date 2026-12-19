/**
 * @file arc_types.h
 * @brief Types shared by the controller, the protocol and the hardware layer.
 */
#pragma once

#include <cstdint>

namespace arc {

// Numeric values are part of nothing external (telemetry sends names), but new
// states are appended so old logs keep their meaning.
enum class GantryState : uint8_t {
    IDLE = 0,
    ADVANCE_CLEANING,
    EDGE_REVERSAL,
    RETURN_SWEEP,
    PAUSED,
    EMERGENCY_STOP,
    PARKING,    // driving home to the rear end-stop with roller and blower off
    COOLDOWN    // at rest, START refused until the thermal rest has elapsed
};

// Latched faults. Any fault puts the robot in EMERGENCY_STOP (brakes on).
// STOP clears them; a condition that is still present trips again at once.
enum FaultFlags : uint8_t {
    FAULT_NONE             = 0x00,
    FAULT_OVERCURRENT      = 0x01,  // > 2.8 A for > 50 ms
    FAULT_INA219_COMM      = 0x02,  // current sensor missing / I2C failure
    FAULT_LIMIT_CONFLICT   = 0x04,  // both end-stops, or the wrong end-stop for the direction
    FAULT_RACK_SKEW        = 0x08,  // left/right bogies diverged > 15 mm
    FAULT_UNDERVOLTAGE     = 0x10,  // battery critically low
    FAULT_DRIVE_STALL      = 0x20,  // no motion while driven, or did not stop when braked
    FAULT_TRAVEL_LIMIT     = 0x40,  // leg longer than TRAVEL_MAX
    FAULT_UNEXPECTED_RESET = 0x80   // booted after a crash, watchdog or brown-out
};

// Warnings: not faults, but they explain why the robot is parking or refusing START.
enum WarnFlags : uint8_t {
    WARN_NONE         = 0x00,
    WARN_LOW_BATTERY  = 0x01,  // parking / START refused until the battery is charged
    WARN_THERMAL_REST = 0x02,  // 15-min duty used up: parking / cooling down
    WARN_PARK_PENDING = 0x04   // a park was requested while paused
};

enum class CommandType : uint8_t {
    START_CLEAN = 0,
    STOP,
    PAUSE,
    SPEED_SET,
    BLOWER_PWM,
    TRAVEL_MAX
};

struct ControlCommand {
    CommandType type;
    float       value;
};

// What the hardware layer measured this tick.
struct SensorInputs {
    int32_t encDeltaLeft  = 0;     // counts since the previous tick
    int32_t encDeltaRight = 0;
    bool    limitFront    = false; // true = switch pressed (raw, debounced by the controller)
    bool    limitRear     = false;
    bool    inaOk         = true;  // last INA219 transaction succeeded
    float   busV          = 0.0f;  // battery-side voltage
    float   currentMa     = 0.0f;
    float   powerW        = 0.0f;
};

enum class DriveMode : uint8_t {
    COAST = 0,  // both H-bridges high-Z
    BRAKE,      // both H-bridges shorted low side
    DRIVE       // left/right commands below
};

// What the hardware layer must apply this tick.
struct ActuatorOutputs {
    DriveMode drive     = DriveMode::BRAKE;
    float     left      = 0.0f;   // [-1, +1], + = toward the front end-stop
    float     right     = 0.0f;
    float     rollerRpm = 0.0f;   // >= 0 always (direction is fixed)
    float     blowerPct = 0.0f;   // [0, 100]
};

struct Settings {
    float    speedPct    = 100.0f;
    float    blowerPct   = 100.0f;
    uint32_t travelMaxMm = 0;
};

// Thermal duty bookkeeping. The hardware layer keeps a copy in RTC memory so a
// crash or brown-out reset does not hand a hot roller a fresh 15-min budget.
struct ThermalState {
    uint32_t dutyMs = 0;
    uint32_t restMs = 0;
    bool     lock   = false;
};

struct TelemetrySnapshot {
    float       v_bat     = 0.0f;
    float       i_mA      = 0.0f;
    float       p_w       = 0.0f;
    GantryState state     = GantryState::IDLE;
    uint8_t     speedPct  = 0;      // measured, % of nominal
    uint8_t     faultMask = FAULT_NONE;
    uint8_t     warnMask  = WARN_NONE;
    float       passMm    = 0.0f;   // signed distance since this leg started or resumed
    float       skewMm    = 0.0f;   // left minus right since START
    uint8_t     limits    = 0;      // bit0 front, bit1 rear
    uint32_t    dutyS     = 0;      // roller seconds used out of the 15-min budget
    uint32_t    restS     = 0;      // seconds of rest still required (0 = none)
    Settings    settings;
};

}  // namespace arc
