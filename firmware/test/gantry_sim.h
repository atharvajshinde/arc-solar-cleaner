/**
 * @file gantry_sim.h
 * @brief First-order plant model of the carriage, for driving the real
 *        GantryController in PC tests.
 *
 * Each bogie: first-order speed response to its PWM command (scaled by the
 * pack voltage), a hard stop at each end of the rail, an encoder that counts
 * METERS_PER_COUNT steps. The current model is crude but has the right shape:
 * logic + roller + blower + per-motor load, and a large extra draw when a motor
 * pushes against a stop. Its numbers follow the build variant (product 3S with
 * 12 V motors and a blower, or proto 2S with 6 V N20s and no blower).
 * Faults (dead encoders, jams, drag, broken switches, sensor loss, weak brake,
 * reversed motors) are switches on the struct.
 */
#pragma once

#include <cmath>
#include <cstdint>

#include "arc_config.h"
#include "arc_types.h"

namespace sim {

using namespace arc;

struct Bogie {
    double x = 0, v = 0;
    double vMaxScale = 1.0;   // < 1 = drag on this side
    bool   jammed = false;
    bool   encoderDead = false;
    bool   motorReversed = false;
    bool   pushingStop = false;
    bool   jitter = false;        // shaft resting on an encoder edge: +1, -1, +1 ... counts
    bool   jitterPhase = false;
    int64_t lastCount = 0;

    int32_t takeCounts() {
        const int64_t c = static_cast<int64_t>(std::floor(x / cfg::METERS_PER_COUNT));
        int64_t d = c - lastCount;
        lastCount = c;
        if (jitter) {
            jitterPhase = !jitterPhase;
            d += jitterPhase ? 1 : -1;
        }
        return encoderDead ? 0 : static_cast<int32_t>(d);
    }
};

// Current model, mA (model values, shaped like the bench numbers they stand for).
struct CurrentModel {
    double logic;          // ESP32 + sensors
    double rollerBase;     // roller turning
    double rollerPerTarget;// extra at the roller target speed
    double blowerPerPct;
    double motorBase;      // per drive motor while driven
    double motorPerDuty;   // per motor, x |PWM|
    double motorStallPerDuty;  // extra per motor pushing a stop or jammed, x |PWM|
};
#if defined(ARC_PROTO)
constexpr CurrentModel CURRENTS = {120.0, 250.0, 150.0, 0.0, 60.0, 150.0, 750.0};
constexpr double PACK_R_OHM = 0.08;   // 2 cells + wiring + fuse
#else
constexpr CurrentModel CURRENTS = {150.0, 150.0, 200.0, 4.0, 120.0, 500.0, 1400.0};
constexpr double PACK_R_OHM = 0.12;   // 3 cells + wiring + fuse
#endif

// Pack voltage for a given per-cell voltage (tests speak per cell so they hold for 2S and 3S).
inline double packV(double perCell) { return perCell * cfg::BATT_CELLS; }

struct GantrySim {
    // Rail: rear end-stop at x = 0, front end-stop at x = railLen.
    double railLen = 0.60;
    double stopOvertravel = 0.005;    // hard bumper beyond each switch
    double vMax = cfg::DRIVE_FULL_PWM_MPS;  // speed at full PWM from a nominal pack
    double tau = 0.05;

    Bogie left, right;

    bool frontSwitchWorks = true, rearSwitchWorks = true;
    bool forceFront = false, forceRear = false;
    bool brakeWeak = false;           // carriage slides at 20 mm/s when braked
    bool inaFail = false;

    double battV = packV(3.93);       // open-circuit pack voltage (11.8 V | 7.86 V)
    double packR = PACK_R_OHM;
    double extraCurrentMa = 0;
    double stallCurrentScale = 1.0;   // 0 = weak motors: no extra draw when jammed (no edge spike)

    double lastCurrentMa = 0;
    ActuatorOutputs lastOut;

    void placeAt(double x) {
        left.x = right.x = x;
        left.lastCount = static_cast<int64_t>(std::floor(x / cfg::METERS_PER_COUNT));
        right.lastCount = left.lastCount;
    }

    double meanX() const { return 0.5 * (left.x + right.x); }

    void advance(const ActuatorOutputs &o) {
        lastOut = o;
        const double dt = cfg::LOOP_DT_S;
        stepBogie(left, o, o.left, dt);
        stepBogie(right, o, o.right, dt);

        double i = CURRENTS.logic;
        if (o.rollerRpm > 0) i += CURRENTS.rollerBase + CURRENTS.rollerPerTarget * (o.rollerRpm / cfg::ROLLER_TARGET_RPM);
        i += CURRENTS.blowerPerPct * o.blowerPct;
        if (o.drive == DriveMode::DRIVE) {
            i += motorCurrent(left, o.left);
            i += motorCurrent(right, o.right);
        }
        i += extraCurrentMa;
        lastCurrentMa = i;
    }

    SensorInputs inputs() {
        SensorInputs in;
        in.encDeltaLeft  = left.takeCounts();
        in.encDeltaRight = right.takeCounts();
        const double x = meanX();
        in.limitFront = forceFront || (frontSwitchWorks && x >= railLen);
        in.limitRear  = forceRear || (rearSwitchWorks && x <= 0.0);
        in.inaOk      = !inaFail;
        in.currentMa  = static_cast<float>(lastCurrentMa);
        in.busV       = static_cast<float>(battV - lastCurrentMa * 0.001 * packR);
        in.powerW     = in.busV * in.currentMa * 0.001f;
        if (inaFail) {
            in.busV = 0;
            in.currentMa = 0;
        }
        return in;
    }

private:
    double motorCurrent(const Bogie &b, double u) const {
        double i = CURRENTS.motorBase + CURRENTS.motorPerDuty * std::fabs(u);
        if (b.jammed || b.pushingStop) i += stallCurrentScale * CURRENTS.motorStallPerDuty * std::fabs(u);
        return i;
    }

    void stepBogie(Bogie &b, const ActuatorOutputs &o, double u, double dt) {
        b.pushingStop = false;
        if (b.motorReversed) u = -u;
        switch (o.drive) {
            case DriveMode::DRIVE: {
                const double vss = u * vMax * b.vMaxScale * (battV / cfg::BATT_NOMINAL_V);
                b.v += (vss - b.v) * (dt / tau);
                break;
            }
            case DriveMode::BRAKE:
                b.v *= std::exp(-dt / 0.008);
                if (brakeWeak) b.v = -0.02;
                break;
            case DriveMode::COAST:
                b.v *= std::exp(-dt / 0.2);
                break;
        }
        if (b.jammed) b.v = 0;
        b.x += b.v * dt;
        const double lo = -stopOvertravel, hi = railLen + stopOvertravel;
        if (b.x < lo) {
            b.x = lo;
            b.v = 0;
            b.pushingStop = o.drive == DriveMode::DRIVE && u < -0.05;
        } else if (b.x > hi) {
            b.x = hi;
            b.v = 0;
            b.pushingStop = o.drive == DriveMode::DRIVE && u > 0.05;
        }
    }
};

}  // namespace sim
