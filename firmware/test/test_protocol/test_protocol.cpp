/**
 * Command parsing and telemetry serialization.
 *   pio test -e native
 */
#include <unity.h>

#include <ArduinoJson.h>
#include <cstring>

#include "protocol.h"

using namespace arc;

namespace {

bool parse(const char *s, ControlCommand &c) { return parseCommand(s, std::strlen(s), c); }

void expect(const char *s, CommandType type, float value = 0) {
    ControlCommand c;
    TEST_ASSERT_TRUE_MESSAGE(parse(s, c), s);
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(type), static_cast<int>(c.type), s);
    TEST_ASSERT_EQUAL_FLOAT_MESSAGE(value, c.value, s);
}

void reject(const char *s) {
    ControlCommand c;
    TEST_ASSERT_FALSE_MESSAGE(parse(s, c), s);
}

}  // namespace

void setUp() {}
void tearDown() {}

void test_plain_text_commands() {
    expect("START_CLEAN", CommandType::START_CLEAN);
    expect("STOP", CommandType::STOP);
    expect("PAUSE", CommandType::PAUSE);
    expect("SPEED_SET:60", CommandType::SPEED_SET, 60);
    expect("BLOWER_PWM:80.5", CommandType::BLOWER_PWM, 80.5f);
    expect("TRAVEL_MAX:4500", CommandType::TRAVEL_MAX, 4500);
}

void test_console_friendly_forms() {
    expect("  stop\r\n", CommandType::STOP);
    expect("speed_set:25", CommandType::SPEED_SET, 25);
    expect("SPEED_SET : 25", CommandType::SPEED_SET, 25);
    expect("SPEED_SET: 25 ", CommandType::SPEED_SET, 25);
}

void test_bad_text_is_rejected() {
    reject("");
    reject("   ");
    reject("GO");
    reject("SPEED_SET");        // value missing
    reject("SPEED_SET:");       // value missing
    reject("SPEED_SET:fast");   // not a number
    reject("SPEED_SET:60abc");  // trailing junk
    reject("SPEED_SET:nan");
    reject("SPEED_SET:inf");
    reject("STOP:1");           // STOP takes no value
}

void test_json_commands() {
    expect("{\"cmd\":\"SPEED_SET\",\"value\":85}", CommandType::SPEED_SET, 85);
    expect("{\"cmd\":\"BLOWER_PWM\",\"value\":\"40\"}", CommandType::BLOWER_PWM, 40);
    expect("{\"cmd\":\"START_CLEAN\"}", CommandType::START_CLEAN);
    expect("{\"cmd\":\"STOP\",\"value\":0}", CommandType::STOP);  // older clients send a value
    reject("{\"cmd\":\"SPEED_SET\"}");
    reject("{\"cmd\":\"SPEED_SET\",\"value\":\"x\"}");
    reject("{\"cmd\":42}");
    reject("{\"value\":3}");
    reject("{not json");
}

void test_overlong_input_is_rejected() {
    char big[400];
    std::memset(big, 'A', sizeof(big) - 1);
    big[sizeof(big) - 1] = '\0';
    reject(big);
}

void test_telemetry_is_valid_json_with_all_fields() {
    TelemetrySnapshot t;
    t.v_bat = 11.62f;
    t.i_mA = 840.4f;
    t.p_w = 9.76f;
    t.state = GantryState::COOLDOWN;
    t.speedPct = 98;
    t.faultMask = FAULT_RACK_SKEW | FAULT_UNEXPECTED_RESET;
    t.warnMask = WARN_THERMAL_REST;
    t.passMm = -212.4f;
    t.skewMm = 0.4f;
    t.limits = 0x02;
    t.dutyS = 900;
    t.restS = 811;
    t.settings.speedPct = 60;
    t.settings.blowerPct = 100;
    t.settings.travelMaxMm = 4500;

    char buf[TELEMETRY_MAX_LEN];
    const size_t n = formatTelemetry(t, -61, buf, sizeof(buf));
    TEST_ASSERT_TRUE(n > 0);

    JsonDocument doc;
    TEST_ASSERT_FALSE_MESSAGE(deserializeJson(doc, buf), buf);
    // Fields the Qt operator station already reads.
    TEST_ASSERT_EQUAL_FLOAT(11.62f, doc["v_bat"].as<float>());
    TEST_ASSERT_EQUAL_INT(840, doc["i_mA"].as<int>());
    TEST_ASSERT_EQUAL_FLOAT(9.76f, doc["p_w"].as<float>());
    TEST_ASSERT_EQUAL_STRING("COOLDOWN", doc["state"].as<const char *>());
    TEST_ASSERT_EQUAL_INT(98, doc["speed"].as<int>());
    TEST_ASSERT_EQUAL_INT(-61, doc["rssi"].as<int>());
    TEST_ASSERT_EQUAL_INT(0x88, doc["fault"].as<int>());
    TEST_ASSERT_EQUAL_FLOAT(-212.4f, doc["pass_mm"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(0.4f, doc["skew_mm"].as<float>());
    TEST_ASSERT_EQUAL_INT(2, doc["lim"].as<int>());
    // New in firmware 2.0.
    TEST_ASSERT_EQUAL_INT(WARN_THERMAL_REST, doc["warn"].as<int>());
    TEST_ASSERT_EQUAL_INT(900, doc["duty_s"].as<int>());
    TEST_ASSERT_EQUAL_INT(811, doc["rest_s"].as<int>());
    TEST_ASSERT_EQUAL_INT(60, doc["set_speed"].as<int>());
    TEST_ASSERT_EQUAL_INT(100, doc["set_blower"].as<int>());
    TEST_ASSERT_EQUAL_INT(4500, doc["travel_max"].as<int>());
}

void test_telemetry_worst_case_fits() {
    TelemetrySnapshot t;
    t.v_bat = -99999.99f;
    t.i_mA = -99999.0f;
    t.p_w = -99999.99f;
    t.state = GantryState::ADVANCE_CLEANING;
    t.speedPct = 255;
    t.faultMask = 0xFF;
    t.warnMask = 0xFF;
    t.passMm = -9999999.9f;
    t.skewMm = -9999999.9f;
    t.limits = 0xFF;
    t.dutyS = 4294967295u;
    t.restS = 4294967295u;
    t.settings.travelMaxMm = 4294967295u;
    char buf[TELEMETRY_MAX_LEN];
    TEST_ASSERT_TRUE(formatTelemetry(t, -127, buf, sizeof(buf)) > 0);
    char tiny[16];
    TEST_ASSERT_EQUAL_UINT(0, formatTelemetry(t, 0, tiny, sizeof(tiny)));  // reports, never truncates silently
}

void test_command_names_round_trip() {
    const CommandType all[] = {CommandType::START_CLEAN, CommandType::STOP,       CommandType::PAUSE,
                               CommandType::SPEED_SET,   CommandType::BLOWER_PWM, CommandType::TRAVEL_MAX};
    for (CommandType t : all) {
        char s[40];
        const bool hasValue = t == CommandType::SPEED_SET || t == CommandType::BLOWER_PWM || t == CommandType::TRAVEL_MAX;
        std::snprintf(s, sizeof(s), hasValue ? "%s:50" : "%s", commandName(t));
        ControlCommand c;
        TEST_ASSERT_TRUE_MESSAGE(parse(s, c), s);
        TEST_ASSERT_EQUAL(static_cast<int>(t), static_cast<int>(c.type));
    }
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_plain_text_commands);
    RUN_TEST(test_console_friendly_forms);
    RUN_TEST(test_bad_text_is_rejected);
    RUN_TEST(test_json_commands);
    RUN_TEST(test_overlong_input_is_rejected);
    RUN_TEST(test_telemetry_is_valid_json_with_all_fields);
    RUN_TEST(test_telemetry_worst_case_fits);
    RUN_TEST(test_command_names_round_trip);
    return UNITY_END();
}
