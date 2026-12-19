/**
 * @file gantry_controller.cpp
 * @brief See gantry_controller.h.
 */
#include "gantry_controller.h"

#include <cmath>

namespace arc {

using namespace cfg;

namespace {

// Clamp that maps NaN to the low end.
float clampf(float v, float lo, float hi) {
    if (!(v >= lo)) return lo;
    if (v > hi) return hi;
    return v;
}

ActuatorOutputs safeOutputs() {
    ActuatorOutputs o;
    o.drive = DriveMode::BRAKE;
    return o;
}

}  // namespace

const char *stateName(GantryState s) {
    switch (s) {
        case GantryState::IDLE:             return "IDLE";
        case GantryState::ADVANCE_CLEANING: return "ADVANCE_CLEANING";
        case GantryState::EDGE_REVERSAL:    return "EDGE_REVERSAL";
        case GantryState::RETURN_SWEEP:     return "RETURN_SWEEP";
        case GantryState::PAUSED:           return "PAUSED";
        case GantryState::EMERGENCY_STOP:   return "EMERGENCY_STOP";
        case GantryState::PARKING:          return "PARKING";
        case GantryState::COOLDOWN:         return "COOLDOWN";
    }
    return "UNKNOWN";
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------
void GantryController::begin(uint8_t bootFaults, const Settings &s) {
    *this = GantryController();

    settings_.speedPct    = clampf(s.speedPct, SPEED_MIN_PCT, SPEED_MAX_PCT);
    settings_.blowerPct   = HAS_BLOWER ? clampf(s.blowerPct, 0.0f, 100.0f) : 0.0f;
    settings_.travelMaxMm = s.travelMaxMm > TRAVEL_MAX_LIMIT_MM ? TRAVEL_MAX_LIMIT_MM : s.travelMaxMm;

    // Per-bogie velocity loops plus a cross-coupled position loop that drives
    // (left - right) to zero, so the 350 mm crossbeam does not rack.
    // The velocity loops work in fractions of DRIVE_FULL_PWM_MPS (the speed at
    // full PWM), so the same gains suit any wheel, motor and nominal speed. They
    // are the v2.1 gains (tuned in m/s for a 0.273 m/s full-PWM speed) x 0.273.
    pidLeft_.init(1.145f, 2.32f, 0.022f, -1.0f, 1.0f, 0.30f);
    pidRight_.init(1.145f, 2.32f, 0.022f, -1.0f, 1.0f, 0.30f);
    const float corrMax = SYNC_MAX_CORR_FRACTION * NOMINAL_SPEED_MPS;
    pidSync_.init(3.50f, 1.20f, 0.05f, -corrMax, corrMax, 0.25f);
    metersPerCount_ = METERS_PER_COUNT;

    faults_ = bootFaults;
    state_  = faults_ ? GantryState::EMERGENCY_STOP : GantryState::IDLE;
    telem_.state    = state_;
    telem_.settings = settings_;
    telem_.faultMask = faults_;
}

bool GantryController::setCountsPerMeter(float cpm) {
    if (!(cpm >= CPM_MIN && cpm <= CPM_MAX)) return false;
    if (!atRest()) return false;
    metersPerCount_ = 1.0f / cpm;
    return true;
}

float GantryController::driveDutyCap() const {
    // Until the pack has been measured (or on USB power) assume a full pack.
    if (!battInit_ || !(battV_ >= NO_BATTERY_V)) return DRIVE_DUTY_CAP_FULL_PACK;
    const float cap = DRIVE_MOTOR_MAX_V / battV_;
    return cap < 1.0f ? cap : 1.0f;
}

void GantryController::restoreThermal(const ThermalState &t) {
    dutyMs_      = t.dutyMs > DUTY_MAX_RUN_MS ? DUTY_MAX_RUN_MS : t.dutyMs;
    restMs_      = t.restMs > DUTY_MIN_REST_MS ? DUTY_MIN_REST_MS : t.restMs;
    thermalLock_ = THERMAL_DUTY_ENFORCED && (t.lock || dutyMs_ >= DUTY_MAX_RUN_MS);
    if (thermalLock_ && state_ == GantryState::IDLE) state_ = GantryState::COOLDOWN;
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
bool GantryController::isLeg(GantryState s) const {
    return s == GantryState::ADVANCE_CLEANING || s == GantryState::RETURN_SWEEP || s == GantryState::PARKING;
}

bool GantryController::atRest() const {
    switch (state_) {
        case GantryState::IDLE:
        case GantryState::COOLDOWN:
            return !finalBrake_;
        case GantryState::PAUSED:
        case GantryState::EMERGENCY_STOP:
            return true;
        default:
            return false;
    }
}

const char *GantryController::startBlocker() const {
    if (faults_) return "fault active: send STOP to clear it";
    if (state_ == GantryState::PAUSED) return nullptr;  // START resumes
    if (state_ == GantryState::COOLDOWN || thermalLock_) return "thermal rest: roller must cool for 15 min";
    if (state_ != GantryState::IDLE) return "already running";
    if (!battInit_) return "battery voltage not measured yet";
    if (battV_ < NO_BATTERY_V) return "no battery: board is running from USB";
    if (lowBattery_ || battV_ < BATT_START_MIN_V) return "battery low: charge the pack";
    return nullptr;
}

void GantryController::enterState(GantryState next) {
    state_       = next;
    stateMs_     = 0;
    edgeSpikeMs_ = 0;
    stallMs_     = 0;
    stillMs_     = 0;
}

// A leg is one continuous drive in one direction. resume = continuing a leg
// after PAUSE: travel since the leg began is kept, pass_mm restarts at zero
// (the operator station stitches legs together on that basis).
void GantryController::enterLeg(GantryState leg, bool resume) {
    enterState(leg);
    pidLeft_.reset();
    pidRight_.reset();
    pidSync_.reset();
    passOffsetM_ = 0.5f * (posLeftM_ + posRightM_);
    if (!resume) legDistM_ = 0;
}

void GantryController::latchFault(uint8_t fault) {
    faults_ |= fault;
    rollerRpm_         = 0;
    finalBrake_        = false;
    parkAfterReversal_ = false;
    if (state_ != GantryState::EMERGENCY_STOP) enterState(GantryState::EMERGENCY_STOP);
}

void GantryController::finishAtHome() {
    rollerRpm_         = 0;
    parkAfterReversal_ = false;
    finalBrake_        = true;
    finalBrakeMs_      = 0;
    enterState(restState());
}

float GantryController::rampRoller(float target) {
    const float step = ROLLER_SLEW_RPM_PER_S * LOOP_DT_S;
    if (rollerRpm_ < target) {
        rollerRpm_ += step;
        if (rollerRpm_ > target) rollerRpm_ = target;
    } else {
        rollerRpm_ = target;
    }
    return rollerRpm_;
}

ActuatorOutputs GantryController::synchronizedDrive(float targetMps, float velLeft, float velRight) {
    const float skew = posLeftM_ - posRightM_;
    if (std::fabs(skew) > MAX_RACK_SKEW_M) {
        latchFault(FAULT_RACK_SKEW);
        return safeOutputs();
    }

    // Position-based correction: works the same in both directions, because a
    // bogie that is "ahead" has the larger displacement along the direction of travel.
    const float corr    = pidSync_.compute(0.0f, skew, LOOP_DT_S);
    const float tLeft   = targetMps + corr;
    const float tRight  = targetMps - corr;
    const float ffLeft  = (tLeft / NOMINAL_SPEED_MPS) * DRIVE_FEEDFORWARD;
    const float ffRight = (tRight / NOMINAL_SPEED_MPS) * DRIVE_FEEDFORWARD;
    constexpr float REF = DRIVE_FULL_PWM_MPS;
    const float cap = driveDutyCap();

    ActuatorOutputs o;
    o.drive = DriveMode::DRIVE;
    o.left  = clampf(ffLeft + pidLeft_.compute(tLeft / REF, velLeft / REF, LOOP_DT_S), -cap, cap);
    o.right = clampf(ffRight + pidRight_.compute(tRight / REF, velRight / REF, LOOP_DT_S), -cap, cap);
    return o;
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
bool GantryController::command(const ControlCommand &cmd) {
    switch (cmd.type) {
        case CommandType::START_CLEAN:
            if (state_ == GantryState::PAUSED) {
                if (faults_) return false;
                if (thermalLock_ || lowBattery_) {
                    enterLeg(GantryState::PARKING, false);
                } else {
                    enterLeg(resumeState_, true);
                }
                return true;
            }
            if (startBlocker() != nullptr) return false;
            // The carriage is assumed square at the start, so skew is measured from here.
            posLeftM_ = posRightM_ = 0;
            parkAfterReversal_ = false;
            finalBrake_        = false;
            enterLeg(GantryState::ADVANCE_CLEANING, false);
            return true;

        case CommandType::PAUSE:
            if (!isLeg(state_)) return false;
            resumeState_ = state_;
            rollerRpm_   = 0;
            enterState(GantryState::PAUSED);
            return true;

        case CommandType::STOP:
            // Clears every latched fault. Conditions still present re-trip on the next tick.
            faults_            = FAULT_NONE;
            overcurrentMs_     = 0;
            battCritMs_        = 0;
            inaFailTicks_      = 0;
            parkAfterReversal_ = false;
            rollerRpm_         = 0;
            finalBrake_        = true;  // brake briefly, then coast
            finalBrakeMs_      = 0;
            enterState(restState());
            return true;

        case CommandType::SPEED_SET:
            if (!std::isfinite(cmd.value)) return false;
            settings_.speedPct = clampf(cmd.value, SPEED_MIN_PCT, SPEED_MAX_PCT);
            return true;

        case CommandType::BLOWER_PWM:
            if (!HAS_BLOWER) return false;  // proto build: no blower fitted
            if (!std::isfinite(cmd.value)) return false;
            settings_.blowerPct = clampf(cmd.value, 0.0f, 100.0f);
            return true;

        case CommandType::TRAVEL_MAX:
            if (!std::isfinite(cmd.value) || cmd.value < 0) return false;
            settings_.travelMaxMm = cmd.value > static_cast<float>(TRAVEL_MAX_LIMIT_MM)
                                        ? TRAVEL_MAX_LIMIT_MM
                                        : static_cast<uint32_t>(std::lround(cmd.value));
            return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// 10 ms tick
// ---------------------------------------------------------------------------
ActuatorOutputs GantryController::step(const SensorInputs &in) {
    const float    dt   = LOOP_DT_S;
    const uint32_t dtMs = LOOP_PERIOD_MS;
    stateMs_ += dtMs;

    // --- Encoders -----------------------------------------------------------
    const float dL = static_cast<float>(in.encDeltaLeft) * metersPerCount_;
    const float dR = static_cast<float>(in.encDeltaRight) * metersPerCount_;
    posLeftM_  += dL;
    posRightM_ += dR;
    legDistM_  += 0.5f * (dL + dR);
    const float velL = dL / dt;
    const float velR = dR / dt;
    velFiltMps_ += (dt / (VEL_FILTER_TAU_S + dt)) * (0.5f * (velL + velR) - velFiltMps_);
    const float stillM = STOPPED_SPEED_MPS * dt;
    stillMs_ = (std::fabs(dL) <= stillM && std::fabs(dR) <= stillM) ? stillMs_ + dtMs : 0;

    // --- End-stops (debounced, edge-detected) ---------------------------------
    const bool prevFront = frontHit_, prevRear = rearHit_;
    frontCount_ = in.limitFront ? (frontCount_ < LIMIT_DEBOUNCE_TICKS ? frontCount_ + 1 : frontCount_) : 0;
    rearCount_  = in.limitRear ? (rearCount_ < LIMIT_DEBOUNCE_TICKS ? rearCount_ + 1 : rearCount_) : 0;
    frontHit_ = frontCount_ >= LIMIT_DEBOUNCE_TICKS;
    rearHit_  = rearCount_ >= LIMIT_DEBOUNCE_TICKS;
    const bool frontRise = frontHit_ && !prevFront;
    const bool rearRise  = rearHit_ && !prevRear;

    // --- Current sensor ------------------------------------------------------
    const bool fresh = in.inaOk && std::isfinite(in.busV) && std::isfinite(in.currentMa);
    if (fresh) {
        inaFailTicks_  = 0;
        lastBusV_      = in.busV;
        lastCurrentMa_ = in.currentMa;
        lastPowerW_    = std::isfinite(in.powerW) ? in.powerW : 0.0f;
        if (!battInit_) {
            battV_    = in.busV;
            battInit_ = true;
        } else {
            battV_ += (dt / (BATT_FILTER_TAU_S + dt)) * (in.busV - battV_);
        }
    } else if (inaFailTicks_ < INA_FAIL_TICKS) {
        inaFailTicks_++;
    }
    if (inaFailTicks_ >= INA_FAIL_TICKS) latchFault(FAULT_INA219_COMM);
    const float currentMa = std::fabs(lastCurrentMa_);

    // --- Safety supervisor ----------------------------------------------------
    if (fresh) overcurrentMs_ = currentMa > OVERCURRENT_TRIP_MA ? overcurrentMs_ + dtMs : 0;
    if (overcurrentMs_ > OVERCURRENT_HOLD_MS) latchFault(FAULT_OVERCURRENT);

    if (frontHit_ && rearHit_) latchFault(FAULT_LIMIT_CONFLICT);
    // Hitting the end-stop behind you means the drive is going the wrong way.
    const bool leftStart = std::fabs(legDistM_) > WRONG_LIMIT_MIN_TRAVEL_M;
    if (state_ == GantryState::ADVANCE_CLEANING && rearRise && leftStart) latchFault(FAULT_LIMIT_CONFLICT);
    if ((state_ == GantryState::RETURN_SWEEP || state_ == GantryState::PARKING) && frontRise && leftStart) {
        latchFault(FAULT_LIMIT_CONFLICT);
    }

    if (settings_.travelMaxMm > 0 && isLeg(state_) &&
        std::fabs(legDistM_) * 1000.0f > static_cast<float>(settings_.travelMaxMm)) {
        latchFault(FAULT_TRAVEL_LIMIT);
    }

    // --- Battery --------------------------------------------------------------
    if (battInit_ && battV_ >= NO_BATTERY_V) {
        battCritMs_ = battV_ < BATT_CRITICAL_V ? battCritMs_ + dtMs : 0;
        battLowMs_  = battV_ < BATT_LOW_V ? battLowMs_ + dtMs : 0;
        if (battCritMs_ >= BATT_CRITICAL_HOLD_MS) latchFault(FAULT_UNDERVOLTAGE);
        if (battLowMs_ >= BATT_LOW_HOLD_MS) lowBattery_ = true;
        if (lowBattery_ && battV_ >= BATT_START_MIN_V) lowBattery_ = false;
    } else {
        battCritMs_ = battLowMs_ = 0;
    }

    // --- Edge spike and stall detection (driving legs, after inrush) ----------
    const float targetMag = NOMINAL_SPEED_MPS * (settings_.speedPct / 100.0f);
    bool edgeSpike = false;
    if (isLeg(state_) && stateMs_ >= STARTUP_BLANKING_MS) {
        if (fresh) {
            edgeSpikeMs_ = currentMa >= EDGE_SPIKE_CURRENT_MA ? edgeSpikeMs_ + dtMs : 0;
        }
        edgeSpike = edgeSpikeMs_ >= EDGE_SPIKE_HOLD_MS;

        const float dir = state_ == GantryState::ADVANCE_CLEANING ? 1.0f : -1.0f;
        stallMs_ = (velFiltMps_ * dir < STALL_MIN_SPEED_FRACTION * targetMag) ? stallMs_ + dtMs : 0;
        if (stallMs_ >= STALL_HOLD_MS) latchFault(FAULT_DRIVE_STALL);
    } else {
        stallMs_ = 0;
    }

    // --- Thermal duty (counts the roller output actually applied last tick) ----
    if (lastRollerOut_ > 0.0f) {
        dutyMs_ += dtMs;
        restMs_ = 0;
    } else {
        if (restMs_ < DUTY_MIN_REST_MS) restMs_ += dtMs;
        if (restMs_ >= DUTY_MIN_REST_MS) {
            dutyMs_      = 0;
            thermalLock_ = false;
        }
    }
    if (THERMAL_DUTY_ENFORCED && dutyMs_ >= DUTY_MAX_RUN_MS) thermalLock_ = true;

    // --- Park requests: stop cleaning and drive home ----------------------------
    if (thermalLock_ || lowBattery_) {
        if (state_ == GantryState::ADVANCE_CLEANING) {
            enterState(GantryState::EDGE_REVERSAL);
            parkAfterReversal_ = true;
        } else if (state_ == GantryState::EDGE_REVERSAL) {
            parkAfterReversal_ = true;
        } else if (state_ == GantryState::RETURN_SWEEP) {
            // Same direction, so keep the loops running; only pass_mm restarts.
            state_       = GantryState::PARKING;
            passOffsetM_ = 0.5f * (posLeftM_ + posRightM_);
        }
    }
    if (state_ == GantryState::COOLDOWN && !thermalLock_) state_ = GantryState::IDLE;
    if (state_ == GantryState::IDLE && thermalLock_) state_ = GantryState::COOLDOWN;

    // --- State machine ------------------------------------------------------------
    ActuatorOutputs out = safeOutputs();
    switch (state_) {
        case GantryState::IDLE:
        case GantryState::COOLDOWN:
            rollerRpm_ = 0;
            if (finalBrake_) {
                out.drive = DriveMode::BRAKE;
                finalBrakeMs_ += dtMs;
                if (finalBrakeMs_ >= FINAL_BRAKE_MS) finalBrake_ = false;
            } else {
                out.drive = DriveMode::COAST;
            }
            break;

        case GantryState::ADVANCE_CLEANING:
            if (frontHit_ || edgeSpike) {
                enterState(GantryState::EDGE_REVERSAL);
                out.rollerRpm = rollerRpm_;
                out.blowerPct = settings_.blowerPct;
            } else {
                out = synchronizedDrive(+targetMag, velL, velR);
                out.rollerRpm = rampRoller(ROLLER_TARGET_RPM);
                out.blowerPct = settings_.blowerPct;
            }
            break;

        case GantryState::EDGE_REVERSAL:
            out.drive = DriveMode::BRAKE;
            if (parkAfterReversal_) {
                rollerRpm_ = 0;
            } else {
                out.rollerRpm = rampRoller(ROLLER_TARGET_RPM);
                out.blowerPct = settings_.blowerPct;
            }
            if (stateMs_ >= REVERSAL_SETTLE_MS && stillMs_ >= STOPPED_STILL_MS) {
                const bool park = parkAfterReversal_;
                parkAfterReversal_ = false;
                enterLeg(park ? GantryState::PARKING : GantryState::RETURN_SWEEP, false);
            } else if (stateMs_ >= REVERSAL_TIMEOUT_MS) {
                latchFault(FAULT_DRIVE_STALL);  // braked but still moving (sliding)
            }
            break;

        case GantryState::RETURN_SWEEP:
        case GantryState::PARKING: {
            const bool cleaning = state_ == GantryState::RETURN_SWEEP;
            if (rearHit_ || edgeSpike) {
                finishAtHome();
            } else {
                out = synchronizedDrive(-targetMag, velL, velR);
                if (cleaning) {
                    out.rollerRpm = rampRoller(ROLLER_TARGET_RPM);
                    out.blowerPct = settings_.blowerPct;
                } else {
                    rollerRpm_ = 0;
                }
            }
            break;
        }

        case GantryState::PAUSED:
        case GantryState::EMERGENCY_STOP:
            rollerRpm_ = 0;
            break;
    }

    // A fault latched anywhere above wins over whatever the state asked for.
    if (state_ == GantryState::EMERGENCY_STOP || state_ == GantryState::PAUSED) out = safeOutputs();
    if (!(out.rollerRpm > 0.0f)) out.rollerRpm = 0.0f;  // never negative: direction is fixed
    if (!HAS_BLOWER) out.blowerPct = 0.0f;

    lastRollerOut_ = out.rollerRpm;
    publish(in, out);
    return out;
}

void GantryController::publish(const SensorInputs &in, const ActuatorOutputs &out) {
    (void)in;
    (void)out;
    telem_.v_bat     = lastBusV_;
    telem_.i_mA      = lastCurrentMa_;
    telem_.p_w       = lastPowerW_;
    telem_.state     = state_;
    telem_.speedPct  = static_cast<uint8_t>(std::lround(clampf(std::fabs(velFiltMps_) / NOMINAL_SPEED_MPS * 100.0f, 0.0f, 100.0f)));
    telem_.faultMask = faults_;

    uint8_t warn = WARN_NONE;
    if (lowBattery_ || (atRest() && battInit_ && battV_ < BATT_START_MIN_V)) warn |= WARN_LOW_BATTERY;
    if (thermalLock_) warn |= WARN_THERMAL_REST;
    if (state_ == GantryState::PAUSED && (thermalLock_ || lowBattery_)) warn |= WARN_PARK_PENDING;
    telem_.warnMask = warn;

    telem_.passMm   = 1000.0f * (0.5f * (posLeftM_ + posRightM_) - passOffsetM_);
    telem_.skewMm   = 1000.0f * (posLeftM_ - posRightM_);
    telem_.limits   = (frontHit_ ? 0x01 : 0x00) | (rearHit_ ? 0x02 : 0x00);
    telem_.dutyS    = dutyMs_ / 1000;
    telem_.restS    = thermalLock_ ? (DUTY_MIN_REST_MS - restMs_ + 999) / 1000 : 0;
    telem_.settings = settings_;
}

}  // namespace arc
