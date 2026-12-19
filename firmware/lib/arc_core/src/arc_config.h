/**
 * @file arc_config.h
 * @brief Tunables for the gantry controller. Hardware-independent: no pins here.
 *
 * Every number that changes how the robot behaves lives in this file. Pins and
 * LEDC channels are hardware details and live in src/main.cpp.
 *
 * Two builds share this file:
 *   - product (default): carrier PCB v5, 3S pack, DRV8871 drivers, blower, LoRaWAN radio.
 *   - proto (-DARC_PROTO, PlatformIO env `proto`): the first (prototype) robot. 2S 18650 pack,
 *     6 V N20 encoder motors, DRV8833 modules, ESP32 dev board, INA219 module.
 *     No blower, no radio. A panel DC socket charges the 2S pack (wired in
 *     firmware/PROTO_WIRING.md, no firmware part). Wiring: firmware/PROTO_WIRING.md.
 *
 * Numbers marked "model value" come from datasheets, seller listings or the CAD
 * model, not from a measurement. Check them on the rails (firmware/README.md,
 * "Calibrating the drive").
 */
#pragma once

#include <cstdint>

#define ARC_FW_VERSION "2.2.0"

namespace arc {
namespace cfg {

// ---------------------------------------------------------------------------
// Build variant
// ---------------------------------------------------------------------------
#if defined(ARC_PROTO)
constexpr bool PROTO = true;
#else
constexpr bool PROTO = false;
#endif
constexpr bool HAS_BLOWER = !PROTO;  // proto: the air knife is a later kit
constexpr bool HAS_LORA   = !PROTO;  // proto: no radio module

constexpr float PI_F = 3.14159265f;

// ---------------------------------------------------------------------------
// Timing
// ---------------------------------------------------------------------------
constexpr uint32_t LOOP_PERIOD_MS = 10;      // 100 Hz control loop
constexpr float    LOOP_DT_S      = 0.010f;

// ---------------------------------------------------------------------------
// Battery: Li-ion, 1P. Every threshold is cells x volts per cell, so the 3S
// product and the 2S proto share one rule. The voltage is low-pass filtered so
// motor inrush does not trigger it.
// ---------------------------------------------------------------------------
#if defined(ARC_PROTO)
constexpr int BATT_CELLS = 2;   // 2S 18650 pack: 6.0 V empty, 7.4 V nominal, 8.4 V full
#else
constexpr int BATT_CELLS = 3;   // 3S1P: 9.0 V empty, 11.1 V nominal, 12.6 V full
#endif
constexpr float CELL_FULL_V      = 4.20f;
constexpr float CELL_NOMINAL_V   = 3.70f;
constexpr float CELL_EMPTY_V     = 3.00f;
constexpr float CELL_START_MIN_V = 3.60f;  // refuse to start below this
constexpr float CELL_LOW_V       = 3.50f;  // finish by parking at home
constexpr float CELL_CRITICAL_V  = 3.20f;  // stop where it is

constexpr float    BATT_FULL_V      = BATT_CELLS * CELL_FULL_V;       // 12.6 V | 8.4 V
constexpr float    BATT_NOMINAL_V   = BATT_CELLS * CELL_NOMINAL_V;    // 11.1 V | 7.4 V
constexpr float    BATT_EMPTY_V     = BATT_CELLS * CELL_EMPTY_V;      //  9.0 V | 6.0 V
constexpr float    BATT_START_MIN_V = BATT_CELLS * CELL_START_MIN_V;  // 10.8 V | 7.2 V
constexpr float    BATT_LOW_V       = BATT_CELLS * CELL_LOW_V;        // 10.5 V | 7.0 V
constexpr float    BATT_CRITICAL_V  = BATT_CELLS * CELL_CRITICAL_V;   //  9.6 V | 6.4 V
constexpr float    BATT_FILTER_TAU_S     = 2.0f;
constexpr uint32_t BATT_LOW_HOLD_MS      = 5000;
constexpr uint32_t BATT_CRITICAL_HOLD_MS = 2000;
constexpr float    NO_BATTERY_V = 5.0f;  // below this the board runs from USB: no pack fitted
static_assert(NO_BATTERY_V < BATT_EMPTY_V, "a flat pack must not look like 'no pack'");

// ---------------------------------------------------------------------------
// Drive wheel (hardware/cad/src/datums.py). OpenBuilds Mini V-wheel, OD 15.23 mm
// (VWHEEL_OD), riding the 45 deg groove of a 2020 V-slot rail. Its 45 deg flanks
// lie on the 45 deg groove chamfers, so it touches along a band, not at the rim:
//   crown sits VWHEEL_SEAT_DEPTH = 1.63 mm below the rail face, so the contact
//   radius runs from 15.23/2 - 1.63 = 5.985 mm (groove mouth) to
//   5.985 + BEAM_V_DEPTH (1.455) = 7.44 mm (bottom of the chamfer).
// Model: the wheel rolls at the middle of that band, r = 6.71 mm, D = 13.43 mm.
// Model value: calibrate counts per metre on the rails (README).
// ---------------------------------------------------------------------------
constexpr float VWHEEL_OD_MM       = 15.23f;   // datums.VWHEEL_OD
constexpr float VWHEEL_SEAT_MM     = 1.63f;    // datums.VWHEEL_SEAT_DEPTH
constexpr float VSLOT_CHAMFER_MM   = 1.455f;   // datums.BEAM_V_DEPTH
constexpr float WHEEL_ROLL_R_MM    = VWHEEL_OD_MM / 2.0f - VWHEEL_SEAT_MM + VSLOT_CHAMFER_MM / 2.0f;  // 6.71
constexpr float WHEEL_DIAMETER_M   = 2.0f * WHEEL_ROLL_R_MM / 1000.0f;                               // 0.01343

// ---------------------------------------------------------------------------
// N20 gearmotor with magnetic Hall encoder (model values from the seller
// listings; check the label / listing of the motors you actually bought).
//   product: GA12-N20 12 V 100 rpm: ~15,000 rpm motor, gearbox 1:150
//   proto:   N20 6 V 100 rpm with encoder, D shaft (Robu SKU 476645): gearbox
//            1:150 (maker's datasheet table). It gives no encoder pulse count: calibrate.
// Encoder: 7 pulses per motor revolution on each channel (the usual N20 magnet disc).
// The firmware counts both edges of channel A (main.cpp isrEnc*), so 2 counts per pulse.
// Override at build time if your motors differ: -DARC_N20_GEAR_RATIO=100 -DARC_N20_ENC_PPR=12
// ---------------------------------------------------------------------------
#ifndef ARC_N20_GEAR_RATIO
#if defined(ARC_PROTO)
#define ARC_N20_GEAR_RATIO 150.0f
#else
#define ARC_N20_GEAR_RATIO 150.0f
#endif
#endif
#ifndef ARC_N20_ENC_PPR
#define ARC_N20_ENC_PPR 7.0f
#endif
constexpr float N20_GEAR_RATIO          = ARC_N20_GEAR_RATIO;
constexpr float N20_ENCODER_PPR         = ARC_N20_ENC_PPR;  // per channel, per motor rev
constexpr float ENCODER_COUNTS_PER_PULSE = 2.0f;            // both edges of channel A
constexpr float ENCODER_COUNTS_PER_REV  = N20_ENCODER_PPR * ENCODER_COUNTS_PER_PULSE * N20_GEAR_RATIO;  // 2100 per wheel rev (both)
constexpr float COUNTS_PER_METER_MODEL  = ENCODER_COUNTS_PER_REV / (PI_F * WHEEL_DIAMETER_M);           // ~49,800 (both)

// Calibration hook. Measure it on the rails (README, "Calibrating the drive") and either
//   - build it in:  build_flags = -DARC_COUNTS_PER_METER=49800
//   - or store it:  serial console CAL_CPM:49800 (kept in flash, wins over the build value)
#ifdef ARC_COUNTS_PER_METER
constexpr float COUNTS_PER_METER = ARC_COUNTS_PER_METER;
#else
constexpr float COUNTS_PER_METER = COUNTS_PER_METER_MODEL;
#endif
constexpr float METERS_PER_COUNT = 1.0f / COUNTS_PER_METER;  // ~0.020 mm
// A stored calibration further than this from the model is refused (typo guard).
constexpr float CPM_MIN = 0.5f * COUNTS_PER_METER_MODEL;
constexpr float CPM_MAX = 2.0f * COUNTS_PER_METER_MODEL;
static_assert(COUNTS_PER_METER >= CPM_MIN && COUNTS_PER_METER <= CPM_MAX, "ARC_COUNTS_PER_METER is far from the model");

// ---------------------------------------------------------------------------
// Drive speed. The motor's rated speed on this wheel, no load, at its rated voltage:
//   product: 100 rpm / 60 * pi * 13.43 mm = 0.070 m/s (12 V)
//   proto:   100 rpm / 60 * pi * 13.43 mm = 0.070 m/s (6 V)
// Under load it runs slower: DRIVE_LOAD_FACTOR (model value, typical for a
// small gearmotor pulling a light carriage). The nominal speed leaves margin for
// the PID and for a low battery:
//   product, 11.1 V pack: full PWM gives ~0.055 m/s loaded, 0.040 is 72 %
//            10.5 V (park threshold): ~0.052 m/s, 0.040 is 76 %
//   proto,   motor capped to 6 V average: ~0.060 m/s loaded, 0.040 is 67 %
// The old 0.15 m/s was out of reach for a 100 rpm N20 on this wheel.
// ---------------------------------------------------------------------------
#if defined(ARC_PROTO)
constexpr float DRIVE_MOTOR_RATED_V = 6.0f;
#else
constexpr float DRIVE_MOTOR_RATED_V = 12.0f;
#endif
#ifndef ARC_N20_RATED_RPM
#if defined(ARC_PROTO)
#define ARC_N20_RATED_RPM 100.0f
#else
#define ARC_N20_RATED_RPM 100.0f
#endif
#endif
constexpr float DRIVE_RATED_RPM      = ARC_N20_RATED_RPM;  // no load, at DRIVE_MOTOR_RATED_V (model value)
constexpr float DRIVE_LOAD_FACTOR    = 0.85f;              // loaded / no-load speed (model value)
constexpr float DRIVE_RATED_MPS      = DRIVE_RATED_RPM / 60.0f * PI_F * WHEEL_DIAMETER_M;  // 0.070 m/s (both)
// Speed at 100 % PWM from a nominal pack, loaded (before the motor-voltage cap).
constexpr float DRIVE_FULL_PWM_MPS   = DRIVE_RATED_MPS * DRIVE_LOAD_FACTOR * (BATT_NOMINAL_V / DRIVE_MOTOR_RATED_V);

constexpr float NOMINAL_SPEED_MPS = 0.040f;                                // 100 % traverse speed
constexpr float DRIVE_FEEDFORWARD = NOMINAL_SPEED_MPS / DRIVE_FULL_PWM_MPS; // PWM fraction that gives ~nominal (0.72 | 0.54)
static_assert(DRIVE_FEEDFORWARD < 0.85f, "nominal speed leaves too little PWM headroom");

// Motor voltage cap: the average voltage a drive motor sees (duty x pack voltage)
// never exceeds its rated voltage. The controller uses the measured pack voltage;
// until it has one, it assumes a full pack (the worst case).
// product: 12 V motor, 12.6 V full pack -> at most 95 % duty. proto: 6 V motor, 8.4 V -> 71 %.
constexpr float DRIVE_MOTOR_MAX_V = DRIVE_MOTOR_RATED_V;
constexpr float DRIVE_DUTY_CAP_FULL_PACK =
    DRIVE_MOTOR_MAX_V >= BATT_FULL_V ? 1.0f : DRIVE_MOTOR_MAX_V / BATT_FULL_V;
static_assert(DRIVE_FEEDFORWARD * BATT_NOMINAL_V / BATT_FULL_V < DRIVE_DUTY_CAP_FULL_PACK,
              "the capped drive cannot reach the nominal speed");

constexpr float MAX_RACK_SKEW_M   = 0.015f;       // 15 mm left/right divergence trips E-stop
// Cross-coupling may move each side's target by at most this fraction of nominal speed.
constexpr float SYNC_MAX_CORR_FRACTION = 0.27f;

// Roller. It only ever turns one way: reversing it makes the chevron sleeve
// pump grit outward (docs/design-notes.md). The API has no negative RPM.
// The roller runs open loop: duty = rpm / ROLLER_MAX_RPM.
constexpr float ROLLER_RATED_V         = 12.0f;   // 25GA-370, 12 V class
#if defined(ARC_PROTO)
// Our 25GA-370 12 V 220 rpm on a 7.4 V pack: about 220 x 7.4 / 12 = 136 rpm (model
// value). It is under-volted, so it simply runs at full duty (target = max).
constexpr float ROLLER_MAX_RPM         = 220.0f * BATT_NOMINAL_V / ROLLER_RATED_V;
constexpr float ROLLER_TARGET_RPM      = ROLLER_MAX_RPM;
#else
constexpr float ROLLER_MAX_RPM         = 600.0f;  // no-load RPM at 12 V
constexpr float ROLLER_TARGET_RPM      = 300.0f;
#endif
constexpr float ROLLER_DUTY_CAP =
    ROLLER_RATED_V >= BATT_FULL_V ? 1.0f : ROLLER_RATED_V / BATT_FULL_V;
constexpr float ROLLER_SLEW_RPM_PER_S  = 600.0f;  // soft start: 0 -> 300 RPM in 0.5 s (proto: 136 RPM in 0.23 s)
static_assert(ROLLER_TARGET_RPM <= ROLLER_MAX_RPM, "roller target above what the motor reaches");

// ---------------------------------------------------------------------------
// Protection
// ---------------------------------------------------------------------------
constexpr float    OVERCURRENT_TRIP_MA   = 2800.0f;  // hard fault (INA219 range 3.2 A)
constexpr uint32_t OVERCURRENT_HOLD_MS   = 50;
#if defined(ARC_PROTO)
// No blower, smaller 6 V motors: normal cleaning draws ~0.8 A, both N20s pushing a
// stop add ~0.7 A (model values: check on the bench and adjust). The pack fuse is 3 A.
constexpr float    EDGE_SPIKE_CURRENT_MA = 1300.0f;
#else
constexpr float    EDGE_SPIKE_CURRENT_MA = 2200.0f;  // bumper hit at the panel edge
#endif
constexpr uint32_t EDGE_SPIKE_HOLD_MS    = 30;
constexpr uint32_t STARTUP_BLANKING_MS   = 500;      // ignore inrush when a leg starts
constexpr uint32_t LIMIT_DEBOUNCE_TICKS  = 2;        // 20 ms glitch filter
constexpr float    WRONG_LIMIT_MIN_TRAVEL_M = 0.020f; // leave the start switch before trusting edges (0.5 s at nominal)
constexpr uint32_t INA_FAIL_TICKS        = 3;        // consecutive failed I2C reads before fault

// Edge reversal: brake, wait for the carriage to stop, settle, then go back.
constexpr uint32_t REVERSAL_SETTLE_MS    = 180;
constexpr uint32_t REVERSAL_TIMEOUT_MS   = 1500;     // still moving after this = drive fault
constexpr uint32_t STOPPED_STILL_MS      = 50;       // slower than STOPPED_SPEED_MPS this long = stopped
// "Stopped" is a speed, not "zero counts": at ~50 counts/mm a shaft resting on
// an encoder edge can toggle one count back and forth. 3 mm/s is ~1.5 counts per tick.
constexpr float    STOPPED_SPEED_MPS     = 0.003f;
constexpr uint32_t FINAL_BRAKE_MS        = 150;      // brake at home before coasting

// Stall / runaway guard. If the motors are driven but the encoders do not
// report motion in the commanded direction, something is jammed, an encoder is
// unplugged, or a motor is wired backwards. Without this guard, dead encoders
// make the velocity PID wind the motors up to full power.
constexpr float    STALL_MIN_SPEED_FRACTION = 0.25f;  // of the commanded speed (1 mm/s at 10 %)
constexpr uint32_t STALL_HOLD_MS            = 1000;
constexpr float    VEL_FILTER_TAU_S         = 0.10f;  // smooths the 0.02 mm encoder quantum

// ---------------------------------------------------------------------------
// Thermal duty rule (docs/design-notes.md): the enclosed 25GA roller
// reaches 83 C after a 15-min pass. At most 15 min of roller time, then at
// least 15 min of continuous rest. Applied always: there is no sun sensor.
// At 0.040 m/s that is up to 36 m of roller travel per budget.
// ---------------------------------------------------------------------------
constexpr bool     THERMAL_DUTY_ENFORCED = true;
constexpr uint32_t DUTY_MAX_RUN_MS       = 15UL * 60UL * 1000UL;
constexpr uint32_t DUTY_MIN_REST_MS      = 15UL * 60UL * 1000UL;

// ---------------------------------------------------------------------------
// Travel limit: a leg longer than this is a fault (missed end-stop). Set it
// per installation with TRAVEL_MAX:<mm>. 0 disables the check. Distance-based,
// so it does not depend on the speed.
// ---------------------------------------------------------------------------
constexpr uint32_t TRAVEL_MAX_DEFAULT_MM = 0;
constexpr uint32_t TRAVEL_MAX_LIMIT_MM   = 200000;  // 200 m

// Operator setpoint ranges
constexpr float SPEED_MIN_PCT = 10.0f;   // 4 mm/s
constexpr float SPEED_MAX_PCT = 100.0f;

// ---------------------------------------------------------------------------
// LoRaWAN status uplink (product only; RAK3172, IN865). lib/arc_core/src/lora_rak3172.h
// ---------------------------------------------------------------------------
constexpr uint32_t LORA_UPLINK_PERIOD_MS = 5UL * 60UL * 1000UL;  // one 11-byte status frame every 5 min
constexpr uint8_t  LORA_UPLINK_PORT      = 2;
// ETA approval note: transmit power capped near 14 dBm. In the IN865 table
// (LoRaWAN RP002) TXP index n means MaxEIRP (30 dBm) - 2n dB, so index 8 = 14 dBm EIRP.
constexpr int      LORA_MAX_EIRP_DBM     = 14;
constexpr int      LORA_BAND_MAX_EIRP_DBM = 30;
constexpr int      LORA_TXP_MIN_INDEX    = (LORA_BAND_MAX_EIRP_DBM - LORA_MAX_EIRP_DBM + 1) / 2;  // 8
static_assert(LORA_BAND_MAX_EIRP_DBM - 2 * LORA_TXP_MIN_INDEX <= LORA_MAX_EIRP_DBM, "TX power cap");

}  // namespace cfg
}  // namespace arc
