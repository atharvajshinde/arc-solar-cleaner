/**
 * @file gantry_controller.h
 * @brief The robot's decision logic: state machine, safety supervisors,
 *        thermal duty rule, battery protection and the synchronized drive.
 *
 * It touches no hardware. Every 10 ms the hardware layer calls step() with what
 * it measured and applies the ActuatorOutputs it gets back. That split is what
 * lets test/test_controller run the exact same logic against a simulated robot
 * on a PC.
 *
 * State machine:
 *
 *   IDLE --START--> ADVANCE_CLEANING --front stop / edge spike--> EDGE_REVERSAL
 *     ^                                                                |
 *     +------rear stop / edge spike------ RETURN_SWEEP <---------------+
 *
 *   PAUSE  : ADVANCE / RETURN / PARKING -> PAUSED (START resumes)
 *   park   : thermal budget used up, or battery low -> PARKING (roller off,
 *            drive home) -> COOLDOWN (thermal) or IDLE (battery)
 *   faults : any state -> EMERGENCY_STOP (STOP clears)
 */
#pragma once

#include <cstdint>

#include "arc_config.h"
#include "arc_types.h"
#include "pid.h"

namespace arc {

class GantryController {
public:
    /// @param bootFaults faults to latch at power-up (e.g. FAULT_UNEXPECTED_RESET)
    void begin(uint8_t bootFaults, const Settings &settings);

    /// Applies an operator command. Returns false if it was refused or had no effect.
    bool command(const ControlCommand &cmd);

    /// One 10 ms control tick.
    ActuatorOutputs step(const SensorInputs &in);

    const TelemetrySnapshot &telemetry() const { return telem_; }
    GantryState state() const { return state_; }
    uint8_t faults() const { return faults_; }
    const Settings &settings() const { return settings_; }

    /// True when nothing is moving (safe moment to write flash).
    bool atRest() const;

    /// Why START would be refused right now, or nullptr if it would be accepted.
    const char *startBlocker() const;

    ThermalState thermal() const {
        ThermalState t;
        t.dutyMs = dutyMs_;
        t.restMs = restMs_;
        t.lock   = thermalLock_;
        return t;
    }
    void restoreThermal(const ThermalState &t);

    /// Drive calibration (counts per metre of rail, measured on the bench). Refused
    /// unless the robot is at rest and the value is within 0.5x..2x of the model.
    bool setCountsPerMeter(float cpm);
    float countsPerMeter() const { return 1.0f / metersPerCount_; }

    /// Largest drive PWM fraction allowed now, so the motors never see more than
    /// their rated voltage (DRIVE_MOTOR_MAX_V) on average.
    float driveDutyCap() const;

    // Test hooks.
    uint32_t dutyMs() const { return dutyMs_; }
    float batteryFilteredV() const { return battV_; }

private:
    void enterState(GantryState next);
    void enterLeg(GantryState leg, bool resume);
    void latchFault(uint8_t fault);
    GantryState restState() const { return thermalLock_ ? GantryState::COOLDOWN : GantryState::IDLE; }
    void finishAtHome();
    bool isLeg(GantryState s) const;
    ActuatorOutputs synchronizedDrive(float targetMps, float velLeft, float velRight);
    float rampRoller(float target);
    void publish(const SensorInputs &in, const ActuatorOutputs &out);

    // State
    GantryState state_       = GantryState::IDLE;
    GantryState resumeState_ = GantryState::IDLE;
    uint8_t     faults_      = FAULT_NONE;
    Settings    settings_;

    // Motion
    PIDController pidLeft_, pidRight_, pidSync_;
    float posLeftM_    = 0;   // since START (skew reference)
    float posRightM_   = 0;
    float legDistM_    = 0;   // since the leg began (survives pause)
    float passOffsetM_ = 0;   // mean position where pass_mm reads zero
    float velFiltMps_  = 0;
    float rollerRpm_   = 0;   // soft-start ramp value
    float lastRollerOut_ = 0;
    float metersPerCount_ = cfg::METERS_PER_COUNT;
    bool  parkAfterReversal_ = false;

    // Timers (ms)
    uint32_t stateMs_       = 0;
    uint32_t overcurrentMs_ = 0;
    uint32_t edgeSpikeMs_   = 0;
    uint32_t stallMs_       = 0;
    uint32_t stillMs_       = 0;
    uint32_t finalBrakeMs_  = 0;
    bool     finalBrake_    = false;

    // Limits
    uint32_t frontCount_ = 0, rearCount_ = 0;
    bool     frontHit_ = false, rearHit_ = false;

    // Current sensor and battery
    uint32_t inaFailTicks_ = 0;
    float    lastBusV_ = 0, lastCurrentMa_ = 0, lastPowerW_ = 0;
    bool     battInit_ = false;
    float    battV_ = 0;
    uint32_t battLowMs_ = 0, battCritMs_ = 0;
    bool     lowBattery_ = false;

    // Thermal duty
    uint32_t dutyMs_ = 0;
    uint32_t restMs_ = 0;
    bool     thermalLock_ = false;

    TelemetrySnapshot telem_;
};

const char *stateName(GantryState s);

}  // namespace arc
