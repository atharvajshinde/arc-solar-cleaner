/**
 * Firmware-update-over-Wi-Fi rules (lib/arc_core/src/ota_policy.h).
 *   pio test -e native
 */
#include <unity.h>

#include "arc_config.h"
#include "ota_policy.h"

using namespace arc;
using namespace arc::ota;

void setUp() {}
void tearDown() {}

void test_upload_only_at_rest() {
    TEST_ASSERT_NULL(uploadBlocker(GantryState::IDLE, true, false));
    TEST_ASSERT_NULL(uploadBlocker(GantryState::COOLDOWN, true, false));
    TEST_ASSERT_NULL(uploadBlocker(GantryState::EMERGENCY_STOP, true, false));   // a fix for a fault must be installable
    TEST_ASSERT_NOT_NULL(uploadBlocker(GantryState::ADVANCE_CLEANING, false, false));
    TEST_ASSERT_NOT_NULL(uploadBlocker(GantryState::RETURN_SWEEP, false, false));
    TEST_ASSERT_NOT_NULL(uploadBlocker(GantryState::EDGE_REVERSAL, false, false));
    TEST_ASSERT_NOT_NULL(uploadBlocker(GantryState::PARKING, false, false));
    // IDLE while the final brake is still on reports atRest = false
    TEST_ASSERT_NOT_NULL(uploadBlocker(GantryState::IDLE, false, false));
}

void test_paused_mid_pass_is_refused() {
    // PAUSED is "at rest", but the robot is mid-panel and the restart would drop the pass.
    TEST_ASSERT_NOT_NULL(uploadBlocker(GantryState::PAUSED, true, false));
}

void test_one_upload_at_a_time() {
    TEST_ASSERT_NOT_NULL(uploadBlocker(GantryState::IDLE, true, true));
}

void test_control_loop_health() {
    const uint32_t p = cfg::LOOP_PERIOD_MS;
    TEST_ASSERT_TRUE(controlLoopHealthy(20000, 2000, p));        // every cycle ran
    TEST_ASSERT_TRUE(controlLoopHealthy(20000, 1800, p));        // 90 %: still fine
    TEST_ASSERT_FALSE(controlLoopHealthy(20000, 1700, p));       // the loop is stalling
    TEST_ASSERT_FALSE(controlLoopHealthy(20000, 0, p));          // the control task never started
    TEST_ASSERT_FALSE(controlLoopHealthy(20000, 2000, 0));
    TEST_ASSERT_TRUE(controlLoopHealthy(0xFFFFFFF0u, 0xFFFFFFF0u / p, p));   // no overflow near the 49-day wrap
}

void test_trial_keeps_a_healthy_firmware_someone_reached() {
    TEST_ASSERT_EQUAL(static_cast<int>(Trial::WAIT), static_cast<int>(trialStep(5000, true, true, true)));
    TEST_ASSERT_EQUAL(static_cast<int>(Trial::KEEP), static_cast<int>(trialStep(TRIAL_MIN_MS, true, true, true)));
    TEST_ASSERT_EQUAL(static_cast<int>(Trial::KEEP), static_cast<int>(trialStep(TRIAL_MIN_MS, true, true, false)));
}

void test_trial_waits_without_an_operator_then_rolls_back() {
    TEST_ASSERT_EQUAL(static_cast<int>(Trial::WAIT), static_cast<int>(trialStep(TRIAL_MIN_MS, true, false, true)));
    TEST_ASSERT_EQUAL(static_cast<int>(Trial::WAIT), static_cast<int>(trialStep(TRIAL_MAX_MS - 1, true, false, true)));
    TEST_ASSERT_EQUAL(static_cast<int>(Trial::ROLL_BACK), static_cast<int>(trialStep(TRIAL_MAX_MS, true, false, true)));
}

void test_trial_never_keeps_a_stalling_control_loop() {
    TEST_ASSERT_EQUAL(static_cast<int>(Trial::WAIT), static_cast<int>(trialStep(TRIAL_MIN_MS, false, true, true)));
    TEST_ASSERT_EQUAL(static_cast<int>(Trial::ROLL_BACK), static_cast<int>(trialStep(TRIAL_MAX_MS, false, true, true)));
}

void test_roll_back_waits_until_the_robot_stops() {
    TEST_ASSERT_EQUAL(static_cast<int>(Trial::WAIT), static_cast<int>(trialStep(TRIAL_MAX_MS + 5000, false, false, false)));
    TEST_ASSERT_EQUAL(static_cast<int>(Trial::ROLL_BACK), static_cast<int>(trialStep(TRIAL_MAX_MS + 5000, false, false, true)));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_upload_only_at_rest);
    RUN_TEST(test_paused_mid_pass_is_refused);
    RUN_TEST(test_one_upload_at_a_time);
    RUN_TEST(test_control_loop_health);
    RUN_TEST(test_trial_keeps_a_healthy_firmware_someone_reached);
    RUN_TEST(test_trial_waits_without_an_operator_then_rolls_back);
    RUN_TEST(test_trial_never_keeps_a_stalling_control_loop);
    RUN_TEST(test_roll_back_waits_until_the_robot_stops);
    return UNITY_END();
}
