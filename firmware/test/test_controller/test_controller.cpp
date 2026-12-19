/**
 * Runs the real GantryController against the gantry simulator.
 *   pio test -e native
 */
#include <unity.h>

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "../gantry_sim.h"
#include "gantry_controller.h"

using namespace arc;
using sim::GantrySim;

namespace {

constexpr uint32_t SEC = 1000;
constexpr uint32_t MIN = 60 * SEC;

using sim::packV;

// Times and lengths follow the configured nominal speed, so the tests hold for
// any wheel / motor model (and for the proto build).
double railFor(double legSeconds) { return cfg::NOMINAL_SPEED_MPS * legSeconds; }
uint64_t legMs(double railM, double pct = 100.0) {
    return static_cast<uint64_t>(1000.0 * railM / (cfg::NOMINAL_SPEED_MPS * pct / 100.0));
}
// A whole round trip with generous margin.
uint64_t cycleMs(double railM, double pct = 100.0) { return 3 * legMs(railM, pct) + 5 * SEC; }
constexpr double RAIL = 0.60;  // default sim rail (the 600 mm test bed)

struct Rig {
    GantryController c;
    GantrySim s;
    uint64_t t = 0;
    std::vector<GantryState> visited;
    std::string violation;
    double rollerSeconds = 0;

    explicit Rig(uint8_t bootFaults = 0, Settings st = Settings()) {
        c.begin(bootFaults, st);
        s.placeAt(0.0);
        visited.push_back(c.state());
        run(100);  // let the battery filter settle
    }

    void tick() {
        const SensorInputs in = s.inputs();
        const ActuatorOutputs o = c.step(in);
        check(o);
        s.advance(o);
        t += cfg::LOOP_PERIOD_MS;
        if (o.rollerRpm > 0) rollerSeconds += cfg::LOOP_DT_S;
        if (visited.back() != c.state()) visited.push_back(c.state());
    }

    void check(const ActuatorOutputs &o) {
        if (!violation.empty()) return;
        const GantryState st = c.state();
        if (o.rollerRpm < 0) violation = "roller commanded backwards";
        const bool quiet = st == GantryState::IDLE || st == GantryState::COOLDOWN || st == GantryState::PAUSED ||
                           st == GantryState::EMERGENCY_STOP || st == GantryState::PARKING;
        if (quiet && (o.rollerRpm != 0 || o.blowerPct != 0)) {
            violation = std::string("roller/blower on in ") + stateName(st);
        }
        if ((st == GantryState::EMERGENCY_STOP || st == GantryState::PAUSED) && o.drive != DriveMode::BRAKE) {
            violation = std::string("motors not braked in ") + stateName(st);
        }
        if (std::fabs(o.left) > 1.0f || std::fabs(o.right) > 1.0f) violation = "drive command out of range";
        // The motors never see more than their rated voltage on average (3 % for pack sag in the sim).
        if (o.drive == DriveMode::DRIVE &&
            std::fmax(std::fabs(o.left), std::fabs(o.right)) * s.battV > cfg::DRIVE_MOTOR_MAX_V * 1.03) {
            violation = "drive PWM above the motor's rated voltage";
        }
        if (!cfg::HAS_BLOWER && o.blowerPct != 0) violation = "blower driven in a build without one";
    }

    void run(uint32_t ms) {
        for (uint32_t i = 0; i < ms / cfg::LOOP_PERIOD_MS; i++) tick();
    }

    // Ticks until pred() is true. Returns false on timeout.
    bool runUntil(const std::function<bool()> &pred, uint64_t maxMs) {
        const uint64_t end = t + maxMs;
        while (t < end) {
            tick();
            if (pred()) return true;
        }
        return false;
    }

    bool waitState(GantryState st, uint64_t maxMs) {
        return runUntil([&] { return c.state() == st; }, maxMs);
    }

    bool cmd(CommandType type, float value = 0) {
        ControlCommand k;
        k.type = type;
        k.value = value;
        return c.command(k);
    }

    bool visitedInOrder(const std::vector<GantryState> &seq) const {
        size_t i = 0;
        for (GantryState st : visited) {
            if (i < seq.size() && st == seq[i]) i++;
        }
        return i == seq.size();
    }

    std::string trace() const {
        std::string out;
        for (GantryState st : visited) {
            if (!out.empty()) out += " > ";
            out += stateName(st);
        }
        return out;
    }
};

#define ASSERT_CLEAN(rig) TEST_ASSERT_TRUE_MESSAGE((rig).violation.empty(), (rig).violation.c_str())
#define ASSERT_STATE(rig, st) TEST_ASSERT_EQUAL_STRING_MESSAGE(stateName(st), stateName((rig).c.state()), (rig).trace().c_str())

}  // namespace

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------------------
// Normal operation
// ---------------------------------------------------------------------------
void test_full_cycle_returns_home() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE_MESSAGE(r.runUntil([&] { return r.c.state() == GantryState::IDLE; }, cycleMs(RAIL)), r.trace().c_str());
    TEST_ASSERT_TRUE_MESSAGE(r.visitedInOrder({GantryState::IDLE, GantryState::ADVANCE_CLEANING,
                                               GantryState::EDGE_REVERSAL, GantryState::RETURN_SWEEP,
                                               GantryState::IDLE}),
                             r.trace().c_str());
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    TEST_ASSERT_TRUE(r.s.meanX() < 0.01);
    ASSERT_CLEAN(r);
}

void test_skew_stays_small_with_drag_on_one_side() {
    Rig r;
    r.s.left.vMaxScale = 0.8;  // left bogie 20 % weaker
    float worst = 0;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.runUntil([&] {
        worst = std::fmax(worst, std::fabs(r.c.telemetry().skewMm));
        return r.c.state() == GantryState::IDLE;
    }, cycleMs(RAIL));
    ASSERT_STATE(r, GantryState::IDLE);
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    TEST_ASSERT_TRUE_MESSAGE(worst < 5.0f, "cross-coupling should hold skew under 5 mm");
}

void test_slowest_speed_completes_without_false_stall() {
    Settings st;
    st.speedPct = 10;  // 4 mm/s: about 2 encoder counts per tick
    Rig r(0, st);
    r.s.railLen = 0.10;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE_MESSAGE(r.waitState(GantryState::IDLE, cycleMs(0.10, 10)), r.trace().c_str());
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    ASSERT_CLEAN(r);
}

void test_pause_and_resume_continue_the_leg() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.run(2 * SEC);
    const double xPause = r.s.meanX();
    TEST_ASSERT_TRUE(r.cmd(CommandType::PAUSE));
    r.run(3 * SEC);
    ASSERT_STATE(r, GantryState::PAUSED);
    TEST_ASSERT_DOUBLE_WITHIN(0.005, xPause, r.s.meanX());  // held in place
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.tick();
    ASSERT_STATE(r, GantryState::ADVANCE_CLEANING);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, r.c.telemetry().passMm);  // pass_mm restarts on resume
    TEST_ASSERT_TRUE(r.waitState(GantryState::IDLE, cycleMs(RAIL)));
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    ASSERT_CLEAN(r);
}

void test_pass_mm_tracks_distance() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.run(2 * SEC);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, static_cast<float>(r.s.meanX() * 1000.0), r.c.telemetry().passMm);
    TEST_ASSERT_TRUE(r.c.telemetry().speedPct > 80);
}

void test_stop_mid_pass_brakes_then_coasts() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.run(2 * SEC);
    TEST_ASSERT_TRUE(r.cmd(CommandType::STOP));
    r.tick();
    ASSERT_STATE(r, GantryState::IDLE);
    TEST_ASSERT_EQUAL(static_cast<int>(DriveMode::BRAKE), static_cast<int>(r.s.lastOut.drive));
    r.run(300);
    TEST_ASSERT_EQUAL(static_cast<int>(DriveMode::COAST), static_cast<int>(r.s.lastOut.drive));
    ASSERT_CLEAN(r);
}

void test_edge_current_spike_reverses_without_front_switch() {
    Rig r;
    r.s.frontSwitchWorks = false;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE_MESSAGE(r.waitState(GantryState::IDLE, cycleMs(RAIL)), r.trace().c_str());
    TEST_ASSERT_TRUE(r.visitedInOrder({GantryState::EDGE_REVERSAL, GantryState::RETURN_SWEEP, GantryState::IDLE}));
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
}

// ---------------------------------------------------------------------------
// Faults
// ---------------------------------------------------------------------------
void test_overcurrent_needs_more_than_50ms() {
    Rig r;
    r.s.extraCurrentMa = 3000;
    r.run(40);
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    r.s.extraCurrentMa = 0;
    r.run(100);
    r.s.extraCurrentMa = 3000;
    r.run(80);
    TEST_ASSERT_EQUAL_UINT8(FAULT_OVERCURRENT, r.c.faults());
    ASSERT_STATE(r, GantryState::EMERGENCY_STOP);
    r.s.extraCurrentMa = 0;
    TEST_ASSERT_FALSE(r.cmd(CommandType::START_CLEAN));  // faults block START
    TEST_ASSERT_TRUE(r.cmd(CommandType::STOP));
    r.run(100);
    ASSERT_STATE(r, GantryState::IDLE);
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    ASSERT_CLEAN(r);
}

void test_ina219_loss_latches_and_stop_cannot_clear_it_while_lost() {
    Rig r;
    r.s.inaFail = true;
    r.run(20);  // 2 bad reads: tolerated
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    r.run(20);
    TEST_ASSERT_EQUAL_UINT8(FAULT_INA219_COMM, r.c.faults());
    TEST_ASSERT_TRUE(r.cmd(CommandType::STOP));
    r.run(100);
    TEST_ASSERT_EQUAL_UINT8(FAULT_INA219_COMM, r.c.faults());  // still lost: trips again
    r.s.inaFail = false;
    TEST_ASSERT_TRUE(r.cmd(CommandType::STOP));
    r.run(100);
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    ASSERT_STATE(r, GantryState::IDLE);
}

void test_both_end_stops_is_a_conflict() {
    Rig r;
    r.s.forceFront = true;  // rear is pressed at home
    r.run(50);
    TEST_ASSERT_EQUAL_UINT8(FAULT_LIMIT_CONFLICT, r.c.faults());
}

void test_front_stop_during_return_is_a_conflict() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::RETURN_SWEEP, cycleMs(RAIL)));
    r.run(1 * SEC);
    r.s.forceFront = true;  // e.g. a switch cable swapped
    r.run(50);
    TEST_ASSERT_EQUAL_UINT8(FAULT_LIMIT_CONFLICT, r.c.faults());
    ASSERT_CLEAN(r);
}

void test_rack_skew_trips() {
    Rig r;
    r.s.left.vMaxScale = 0.25;  // left bogie dragging badly
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::EMERGENCY_STOP, 10 * SEC));
    TEST_ASSERT_EQUAL_UINT8(FAULT_RACK_SKEW, r.c.faults());
    TEST_ASSERT_TRUE(std::fabs(r.c.telemetry().skewMm) <= 20.0f);
    ASSERT_CLEAN(r);
}

void test_dead_encoders_do_not_run_away() {
    Rig r;
    r.s.left.encoderDead = r.s.right.encoderDead = true;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::EMERGENCY_STOP, 5 * SEC));
    TEST_ASSERT_EQUAL_UINT8(FAULT_DRIVE_STALL, r.c.faults());
    TEST_ASSERT_TRUE_MESSAGE(r.t < 100 * 10 + 2 * SEC, "stall must be caught within ~1.5 s");
    ASSERT_CLEAN(r);
}

void test_jammed_carriage_faults() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.run(1 * SEC);
    r.s.left.jammed = r.s.right.jammed = true;
    r.s.stallCurrentScale = 0;  // weak motors: no edge spike, so only the stall guard can catch it
    TEST_ASSERT_TRUE(r.waitState(GantryState::EMERGENCY_STOP, 5 * SEC));
    TEST_ASSERT_EQUAL_UINT8(FAULT_DRIVE_STALL, r.c.faults());
}

void test_motors_wired_backwards_are_caught() {
    Rig r;
    r.s.placeAt(0.30);
    r.s.left.motorReversed = r.s.right.motorReversed = true;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::EMERGENCY_STOP, 5 * SEC));
    TEST_ASSERT_TRUE(r.c.faults() & (FAULT_DRIVE_STALL | FAULT_LIMIT_CONFLICT | FAULT_OVERCURRENT));
    TEST_ASSERT_TRUE(r.s.meanX() > -0.006);
}

void test_brake_that_cannot_stop_is_a_fault() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.runUntil([&] { return r.s.meanX() > 0.3; }, cycleMs(RAIL)));
    r.s.brakeWeak = true;  // carriage slides on a slope
    r.s.forceFront = true;
    TEST_ASSERT_TRUE(r.waitState(GantryState::EDGE_REVERSAL, 1 * SEC));
    r.s.forceFront = false;
    TEST_ASSERT_TRUE(r.waitState(GantryState::EMERGENCY_STOP, 3 * SEC));
    TEST_ASSERT_EQUAL_UINT8(FAULT_DRIVE_STALL, r.c.faults());
}

void test_travel_limit() {
    Settings st;
    st.travelMaxMm = 300;
    Rig r(0, st);
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::EMERGENCY_STOP, cycleMs(RAIL)));
    TEST_ASSERT_EQUAL_UINT8(FAULT_TRAVEL_LIMIT, r.c.faults());
    TEST_ASSERT_DOUBLE_WITHIN(0.01, 0.30, r.s.meanX());
    // 0 disables it.
    TEST_ASSERT_TRUE(r.cmd(CommandType::TRAVEL_MAX, 0));
    TEST_ASSERT_TRUE(r.cmd(CommandType::STOP));
    r.run(500);
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::IDLE, cycleMs(RAIL)));
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
}

void test_unexpected_reset_must_be_acknowledged() {
    Rig r(FAULT_UNEXPECTED_RESET);
    ASSERT_STATE(r, GantryState::EMERGENCY_STOP);
    TEST_ASSERT_FALSE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.cmd(CommandType::STOP));
    r.run(200);
    ASSERT_STATE(r, GantryState::IDLE);
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
}

// ---------------------------------------------------------------------------
// Battery
// ---------------------------------------------------------------------------
void test_low_battery_parks_and_blocks_start() {
    Rig r;
    r.s.railLen = railFor(20);  // 20 s legs, so the 5 s low-voltage hold expires mid-advance
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.run(1 * SEC);
    r.s.battV = packV(3.40);
    TEST_ASSERT_TRUE_MESSAGE(r.waitState(GantryState::IDLE, 30 * SEC), r.trace().c_str());
    TEST_ASSERT_TRUE_MESSAGE(r.visitedInOrder({GantryState::ADVANCE_CLEANING, GantryState::EDGE_REVERSAL,
                                               GantryState::PARKING, GantryState::IDLE}),
                             r.trace().c_str());
    TEST_ASSERT_TRUE(r.s.meanX() < 0.01);
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    TEST_ASSERT_TRUE(r.c.telemetry().warnMask & WARN_LOW_BATTERY);
    TEST_ASSERT_FALSE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_NOT_NULL(r.c.startBlocker());
    r.s.battV = packV(3.87);  // charged
    r.run(5 * SEC);
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    ASSERT_CLEAN(r);
}

void test_low_battery_on_return_switches_to_parking() {
    Rig r;
    r.s.railLen = railFor(20);
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::RETURN_SWEEP, 30 * SEC));
    r.s.battV = packV(3.40);
    TEST_ASSERT_TRUE(r.waitState(GantryState::PARKING, 15 * SEC));
    TEST_ASSERT_TRUE(r.waitState(GantryState::IDLE, 30 * SEC));
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    ASSERT_CLEAN(r);
}

void test_inrush_sag_does_not_trigger_low_battery() {
    Rig r;
    r.s.battV = packV(3.667);
    r.run(5 * SEC);
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.s.battV = packV(3.333);  // a deep 1.5 s dip (cold pack, stalled roller...)
    r.run(1500);
    r.s.battV = packV(3.667);
    TEST_ASSERT_TRUE(r.waitState(GantryState::IDLE, cycleMs(RAIL)));
    TEST_ASSERT_TRUE_MESSAGE(r.visitedInOrder({GantryState::RETURN_SWEEP, GantryState::IDLE}), r.trace().c_str());
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
}

void test_critical_battery_is_a_fault() {
    Rig r;
    r.s.battV = packV(3.10);
    r.run(10 * SEC);
    TEST_ASSERT_EQUAL_UINT8(FAULT_UNDERVOLTAGE, r.c.faults());
}

void test_usb_power_only_refuses_start_without_fault() {
    Rig r;
    r.s.battV = 0.4;
    r.run(10 * SEC);
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    TEST_ASSERT_FALSE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.c.telemetry().warnMask & WARN_LOW_BATTERY);
}

// ---------------------------------------------------------------------------
// Thermal duty: <= 15 min of roller time, then >= 15 min continuous rest
// ---------------------------------------------------------------------------
void test_thermal_budget_parks_then_cools_down() {
    Rig r;
    r.s.railLen = railFor(200);  // 200 s per leg
    int passes = 0;
    while (r.c.state() != GantryState::COOLDOWN && passes < 10) {
        TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
        passes++;
        r.runUntil([&] { return r.c.state() == GantryState::IDLE || r.c.state() == GantryState::COOLDOWN; }, 30 * MIN);
        TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    }
    ASSERT_STATE(r, GantryState::COOLDOWN);
    TEST_ASSERT_EQUAL(3, passes);  // 2 full round trips = 800 s, the third hits 900 s
    TEST_ASSERT_TRUE(r.visitedInOrder({GantryState::EDGE_REVERSAL, GantryState::PARKING, GantryState::COOLDOWN}));
    TEST_ASSERT_DOUBLE_WITHIN(0.5, 900.0, r.rollerSeconds);  // never more than the budget
    TEST_ASSERT_TRUE(r.s.meanX() < 0.01);                     // parked at home
    TEST_ASSERT_TRUE(r.c.telemetry().warnMask & WARN_THERMAL_REST);
    TEST_ASSERT_TRUE(r.c.telemetry().restS > 0);

    TEST_ASSERT_FALSE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.cmd(CommandType::STOP));  // STOP cannot skip the rest
    r.tick();
    ASSERT_STATE(r, GantryState::COOLDOWN);

    TEST_ASSERT_TRUE(r.waitState(GantryState::IDLE, 16 * MIN));
    TEST_ASSERT_EQUAL_UINT32(0, r.c.telemetry().dutyS);
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    ASSERT_CLEAN(r);
}

void test_short_rests_do_not_refill_the_budget() {
    Rig r;
    r.s.railLen = railFor(200);
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::IDLE, 10 * MIN));  // 400 s used
    r.run(10 * MIN);                                              // rest, but < 15 min
    TEST_ASSERT_TRUE(r.c.dutyMs() >= 399 * SEC);
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::IDLE, 10 * MIN));  // 800 s
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::COOLDOWN, 10 * MIN));
    TEST_ASSERT_TRUE(r.rollerSeconds <= 900.5);
}

void test_thermal_rest_during_pause_counts() {
    Rig r;
    r.s.railLen = railFor(1500);  // longer than 10 min of driving
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.run(10 * MIN);
    TEST_ASSERT_TRUE(r.cmd(CommandType::PAUSE));
    r.run(15 * MIN + 10 * SEC);  // a full rest while paused refills the budget
    TEST_ASSERT_EQUAL_UINT32(0, r.c.dutyMs());
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.tick();
    ASSERT_STATE(r, GantryState::ADVANCE_CLEANING);
}

void test_thermal_state_survives_reset() {
    Rig r;
    ThermalState t;
    t.dutyMs = 15 * MIN;
    t.restMs = 2 * MIN;
    t.lock = true;
    r.c.restoreThermal(t);
    r.tick();
    ASSERT_STATE(r, GantryState::COOLDOWN);
    TEST_ASSERT_FALSE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::IDLE, 14 * MIN));
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
void test_setpoints_are_clamped_and_nan_rejected() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::SPEED_SET, 500));
    TEST_ASSERT_EQUAL_FLOAT(100.0f, r.c.settings().speedPct);
    TEST_ASSERT_TRUE(r.cmd(CommandType::SPEED_SET, 1));
    TEST_ASSERT_EQUAL_FLOAT(10.0f, r.c.settings().speedPct);
    TEST_ASSERT_FALSE(r.cmd(CommandType::SPEED_SET, NAN));
    TEST_ASSERT_EQUAL_FLOAT(10.0f, r.c.settings().speedPct);
    if (cfg::HAS_BLOWER) {
        TEST_ASSERT_TRUE(r.cmd(CommandType::BLOWER_PWM, -5));
    } else {
        TEST_ASSERT_FALSE(r.cmd(CommandType::BLOWER_PWM, 50));  // proto: no blower fitted
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.c.settings().blowerPct);
    TEST_ASSERT_FALSE(r.cmd(CommandType::TRAVEL_MAX, -1));
    TEST_ASSERT_TRUE(r.cmd(CommandType::TRAVEL_MAX, 1e9f));
    TEST_ASSERT_EQUAL_UINT32(cfg::TRAVEL_MAX_LIMIT_MM, r.c.settings().travelMaxMm);
}

void test_blower_setpoint_applies_live() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.run(1 * SEC);
    if (!cfg::HAS_BLOWER) {
        // Proto build: the blower output stays at 0 whatever is stored or sent.
        TEST_ASSERT_EQUAL_FLOAT(0.0f, r.s.lastOut.blowerPct);
        TEST_ASSERT_FALSE(r.cmd(CommandType::BLOWER_PWM, 40));
        r.tick();
        TEST_ASSERT_EQUAL_FLOAT(0.0f, r.s.lastOut.blowerPct);
        ASSERT_CLEAN(r);
        return;
    }
    TEST_ASSERT_EQUAL_FLOAT(100.0f, r.s.lastOut.blowerPct);
    TEST_ASSERT_TRUE(r.cmd(CommandType::BLOWER_PWM, 40));
    r.tick();
    TEST_ASSERT_EQUAL_FLOAT(40.0f, r.s.lastOut.blowerPct);
}

void test_pause_only_while_moving() {
    Rig r;
    TEST_ASSERT_FALSE(r.cmd(CommandType::PAUSE));
    ASSERT_STATE(r, GantryState::IDLE);
}

void test_roller_soft_starts() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.tick();
    TEST_ASSERT_TRUE(r.s.lastOut.rollerRpm <= 6.01f);
    r.run(250);
    TEST_ASSERT_TRUE(r.s.lastOut.rollerRpm > 100.0f && r.s.lastOut.rollerRpm < 200.0f);
    r.run(500);
    TEST_ASSERT_EQUAL_FLOAT(cfg::ROLLER_TARGET_RPM, r.s.lastOut.rollerRpm);
}


// ---------------------------------------------------------------------------
// Drive model, calibration, motor-voltage cap (v2.2)
// ---------------------------------------------------------------------------
void test_drive_model_numbers() {
    // Wheel: Mini V-wheel flank contact band 5.985..7.44 mm radius (datums.py), middle = 13.43 mm.
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 13.43f, cfg::WHEEL_DIAMETER_M * 1000.0f);
    if (cfg::PROTO) {  // N20 6 V 100 rpm, 1:150
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 2100.0f, cfg::ENCODER_COUNTS_PER_REV);  // 7 PPR x 2 edges x 150
        TEST_ASSERT_FLOAT_WITHIN(200.0f, 49800.0f, cfg::COUNTS_PER_METER_MODEL);
        TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.070f, cfg::DRIVE_RATED_MPS);        // 100 rpm on 13.43 mm
        TEST_ASSERT_FLOAT_WITHIN(0.02f, 6.0f / 8.4f, cfg::DRIVE_DUTY_CAP_FULL_PACK);
        TEST_ASSERT_EQUAL_FLOAT(cfg::ROLLER_MAX_RPM, cfg::ROLLER_TARGET_RPM);  // under-volted 25GA: full duty
        TEST_ASSERT_FLOAT_WITHIN(1.0f, 135.7f, cfg::ROLLER_MAX_RPM);
    } else {            // GA12-N20 12 V 100 rpm, 1:150
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 2100.0f, cfg::ENCODER_COUNTS_PER_REV);  // 7 PPR x 2 edges x 150
        TEST_ASSERT_FLOAT_WITHIN(200.0f, 49800.0f, cfg::COUNTS_PER_METER_MODEL);
        TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.070f, cfg::DRIVE_RATED_MPS);        // 100 rpm on 13.43 mm
    }
    // Battery thresholds are cells x volts per cell.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, cfg::BATT_CELLS * 3.5f, cfg::BATT_LOW_V);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, cfg::BATT_CELLS * 3.6f, cfg::BATT_START_MIN_V);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, cfg::BATT_CELLS * 3.2f, cfg::BATT_CRITICAL_V);
    if (cfg::PROTO) {
        TEST_ASSERT_EQUAL(2, cfg::BATT_CELLS);
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 7.0f, cfg::BATT_LOW_V);
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 6.4f, cfg::BATT_CRITICAL_V);
        TEST_ASSERT_FALSE(cfg::HAS_BLOWER);
        TEST_ASSERT_FALSE(cfg::HAS_LORA);
    } else {
        TEST_ASSERT_EQUAL(3, cfg::BATT_CELLS);
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.5f, cfg::BATT_LOW_V);  // unchanged from v2.1
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 9.6f, cfg::BATT_CRITICAL_V);
    }
}

void test_nominal_speed_reachable_on_a_low_battery() {
    // At the park threshold, full (capped) PWM must still beat nominal by 15 %.
    const float v = cfg::BATT_LOW_V;
    const float cap = std::fmin(1.0f, cfg::DRIVE_MOTOR_MAX_V / v);
    const float vMax = cfg::DRIVE_FULL_PWM_MPS * (v / cfg::BATT_NOMINAL_V) * cap;
    TEST_ASSERT_TRUE_MESSAGE(vMax > 1.15f * cfg::NOMINAL_SPEED_MPS, "nominal speed not reachable on a low battery");
    // And the controller holds it in the sim, on a low pack.
    Rig r;
    r.s.battV = packV(3.65);  // just above the start minimum (3.6 V/cell)
    r.s.railLen = railFor(30);
    r.run(5 * SEC);
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.s.battV = packV(3.60);  // under load (~0.2 V sag) this reads just above the park threshold
    r.run(10 * SEC);
    TEST_ASSERT_EQUAL_UINT8(0, r.c.telemetry().warnMask);
    char msg[96];
    snprintf(msg, sizeof(msg), "speed %u %% of nominal on a low pack", static_cast<unsigned>(r.c.telemetry().speedPct));
    TEST_ASSERT_TRUE_MESSAGE(r.c.telemetry().speedPct >= 95, msg);
    ASSERT_CLEAN(r);
}

void test_drive_duty_capped_to_motor_voltage_on_full_pack() {
    Rig r;
    r.s.battV = packV(4.20);  // freshly charged
    r.run(5 * SEC);
    const float cap = r.c.driveDutyCap();
    TEST_ASSERT_TRUE(cap * cfg::BATT_FULL_V <= cfg::DRIVE_MOTOR_MAX_V * 1.02f);
    TEST_ASSERT_TRUE(cap > cfg::DRIVE_FEEDFORWARD);
    // Jam both sides: the PID winds up, and must stop at the cap (the Rig checks every tick).
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.run(1 * SEC);
    r.s.left.jammed = r.s.right.jammed = true;
    r.s.stallCurrentScale = 0;  // no edge spike: let the stall guard end it
    float peak = 0, over = -1;
    r.runUntil([&] {
        const float out = std::fabs(r.s.lastOut.left);
        peak = std::fmax(peak, out);
        over = std::fmax(over, out - r.c.driveDutyCap());  // the cap follows the (sagging) pack voltage
        return r.c.state() == GantryState::EMERGENCY_STOP;
    }, 5 * SEC);
    char msg[96];
    snprintf(msg, sizeof(msg), "peak %.3f cap %.3f over %.4f faults 0x%02X", static_cast<double>(peak),
             static_cast<double>(cap), static_cast<double>(over), static_cast<unsigned>(r.c.faults()));
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(FAULT_DRIVE_STALL, r.c.faults(), msg);
    TEST_ASSERT_TRUE_MESSAGE(over <= 1e-4f, msg);
    TEST_ASSERT_TRUE_MESSAGE(peak >= cap - 0.05f, msg);  // it did wind up to the cap
    ASSERT_CLEAN(r);
}

void test_counts_per_meter_calibration() {
    Rig r;
    TEST_ASSERT_FLOAT_WITHIN(1.0f, cfg::COUNTS_PER_METER, r.c.countsPerMeter());
    TEST_ASSERT_FALSE(r.c.setCountsPerMeter(cfg::COUNTS_PER_METER_MODEL * 0.3f));  // typo guard
    TEST_ASSERT_FALSE(r.c.setCountsPerMeter(NAN));
    // The real wheel turns out to give 10 % more counts per metre than the model.
    const float cpm = cfg::COUNTS_PER_METER * 1.1f;
    TEST_ASSERT_TRUE(r.c.setCountsPerMeter(cpm));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, cpm, r.c.countsPerMeter());
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    r.run(3 * SEC);
    TEST_ASSERT_FALSE(r.c.setCountsPerMeter(cfg::COUNTS_PER_METER));  // refused while moving
    // The sim's encoder gives model counts, so the controller now reads 1/1.1 of the true distance.
    TEST_ASSERT_FLOAT_WITHIN(2.0f, static_cast<float>(r.s.meanX() * 1000.0 / 1.1), r.c.telemetry().passMm);
}

void test_encoder_jitter_at_rest_still_counts_as_stopped() {
    Rig r;
    TEST_ASSERT_TRUE(r.cmd(CommandType::START_CLEAN));
    TEST_ASSERT_TRUE(r.waitState(GantryState::EDGE_REVERSAL, cycleMs(RAIL)));
    r.s.left.jitter = r.s.right.jitter = true;  // shafts resting on an encoder edge
    TEST_ASSERT_TRUE_MESSAGE(r.waitState(GantryState::RETURN_SWEEP, 2 * SEC), r.trace().c_str());
    r.s.left.jitter = r.s.right.jitter = false;
    TEST_ASSERT_TRUE(r.waitState(GantryState::IDLE, cycleMs(RAIL)));
    TEST_ASSERT_EQUAL_UINT8(FAULT_NONE, r.c.faults());
    ASSERT_CLEAN(r);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_full_cycle_returns_home);
    RUN_TEST(test_skew_stays_small_with_drag_on_one_side);
    RUN_TEST(test_slowest_speed_completes_without_false_stall);
    RUN_TEST(test_pause_and_resume_continue_the_leg);
    RUN_TEST(test_pass_mm_tracks_distance);
    RUN_TEST(test_stop_mid_pass_brakes_then_coasts);
    RUN_TEST(test_edge_current_spike_reverses_without_front_switch);
    RUN_TEST(test_overcurrent_needs_more_than_50ms);
    RUN_TEST(test_ina219_loss_latches_and_stop_cannot_clear_it_while_lost);
    RUN_TEST(test_both_end_stops_is_a_conflict);
    RUN_TEST(test_front_stop_during_return_is_a_conflict);
    RUN_TEST(test_rack_skew_trips);
    RUN_TEST(test_dead_encoders_do_not_run_away);
    RUN_TEST(test_jammed_carriage_faults);
    RUN_TEST(test_motors_wired_backwards_are_caught);
    RUN_TEST(test_brake_that_cannot_stop_is_a_fault);
    RUN_TEST(test_travel_limit);
    RUN_TEST(test_unexpected_reset_must_be_acknowledged);
    RUN_TEST(test_low_battery_parks_and_blocks_start);
    RUN_TEST(test_low_battery_on_return_switches_to_parking);
    RUN_TEST(test_inrush_sag_does_not_trigger_low_battery);
    RUN_TEST(test_critical_battery_is_a_fault);
    RUN_TEST(test_usb_power_only_refuses_start_without_fault);
    RUN_TEST(test_thermal_budget_parks_then_cools_down);
    RUN_TEST(test_short_rests_do_not_refill_the_budget);
    RUN_TEST(test_thermal_rest_during_pause_counts);
    RUN_TEST(test_thermal_state_survives_reset);
    RUN_TEST(test_setpoints_are_clamped_and_nan_rejected);
    RUN_TEST(test_blower_setpoint_applies_live);
    RUN_TEST(test_pause_only_while_moving);
    RUN_TEST(test_roller_soft_starts);
    RUN_TEST(test_drive_model_numbers);
    RUN_TEST(test_nominal_speed_reachable_on_a_low_battery);
    RUN_TEST(test_drive_duty_capped_to_motor_voltage_on_full_pack);
    RUN_TEST(test_counts_per_meter_calibration);
    RUN_TEST(test_encoder_jitter_at_rest_still_counts_as_stopped);
    return UNITY_END();
}
