/**
 * RAK3172 LoRaWAN driver (lib/arc_core/src/lora_rak3172.*) against scripted module replies.
 *   pio test -e native -f test_lora
 */
#include <unity.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "lora_rak3172.h"

using namespace arc;
using namespace arc::lora;

namespace {

Keys testKeys() {
    Keys k;
    std::snprintf(k.devEui, sizeof(k.devEui), "%s", "70B3D57ED0001234");
    std::snprintf(k.appEui, sizeof(k.appEui), "%s", "0000000000000001");
    std::snprintf(k.appKey, sizeof(k.appKey), "%s", "00112233445566778899AABBCCDDEEFF");
    return k;
}

// The module side of the conversation: steps time, records every line written.
struct Bench {
    Rak3172 r;
    uint32_t t = 1000;
    std::vector<std::string> sent;
    int resets = 0;

    explicit Bench(const Keys &k = testKeys()) { r.begin(k, t); }

    // Advance time in 100 ms steps (the network task's period) until a line is written.
    std::string next(uint32_t maxMs = 2 * 60 * 1000) {
        const uint32_t end = t + maxMs;
        while (static_cast<int32_t>(end - t) >= 0) {
            if (r.takeResetRequest()) resets++;
            if (const char *c = r.poll(t)) {
                sent.emplace_back(c);
                return c;
            }
            t += 100;
        }
        return "";
    }
    void reply(const char *line) { r.onLine(line, t); }
    void wait(uint32_t ms) {
        for (uint32_t i = 0; i < ms / 100; i++) {
            if (r.takeResetRequest()) resets++;
            if (const char *c = r.poll(t)) sent.emplace_back(c);
            t += 100;
        }
    }

    // Reset -> AT -> configuration -> join accepted.
    void bringUp() {
        TEST_ASSERT_EQUAL_STRING("AT", next().c_str());
        reply("OK");
        for (;;) {
            const std::string c = next();
            if (c.rfind("AT+JOIN", 0) == 0) break;
            TEST_ASSERT_TRUE_MESSAGE(!c.empty(), "configuration stalled");
            reply("OK");
        }
        reply("OK");
        reply("+EVT:JOINED");
        TEST_ASSERT_TRUE(r.joined());
    }

    bool sentAny(const char *prefix) const {
        for (const auto &s : sent) {
            if (s.rfind(prefix, 0) == 0) return true;
        }
        return false;
    }
};

// No command ever asks for more power than the cap (a lower TXP index is more power).
void assertPowerCapHeld(const Bench &b) {
    for (const auto &s : b.sent) {
        if (s.rfind("AT+TXP=", 0) == 0 && s != "AT+TXP=?") {
            TEST_ASSERT_TRUE_MESSAGE(std::atoi(s.c_str() + 7) >= cfg::LORA_TXP_MIN_INDEX, s.c_str());
        }
    }
}

}  // namespace

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------------------
// Pure helpers
// ---------------------------------------------------------------------------
void test_keys_must_be_real_hex() {
    TEST_ASSERT_TRUE(keysValid(testKeys()));
    Keys zero;  // the placeholder in lora_keys.example.h
    std::snprintf(zero.devEui, sizeof(zero.devEui), "%s", "0000000000000000");
    std::snprintf(zero.appEui, sizeof(zero.appEui), "%s", "0000000000000000");
    std::snprintf(zero.appKey, sizeof(zero.appKey), "%s", "00000000000000000000000000000000");
    TEST_ASSERT_FALSE(keysValid(zero));
    Keys k = testKeys();
    k.devEui[15] = 'G';
    TEST_ASSERT_FALSE(keysValid(k));
    k = testKeys();
    k.appKey[30] = '\0';
    TEST_ASSERT_FALSE(keysValid(k));
    TEST_ASSERT_FALSE(keysValid(Keys()));
}

void test_classify_module_lines() {
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::OK), static_cast<int>(classify("OK")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::ERROR), static_cast<int>(classify("AT_PARAM_ERROR")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::ERROR), static_cast<int>(classify("AT_COMMAND_NOT_FOUND")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::BUSY), static_cast<int>(classify("AT_BUSY_ERROR")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::NOT_JOINED), static_cast<int>(classify("AT_NO_NETWORK_JOINED")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::JOINED), static_cast<int>(classify("+EVT:JOINED")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::JOIN_FAILED), static_cast<int>(classify("+EVT:JOIN_FAILED_RX_TIMEOUT")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::TX_DONE), static_cast<int>(classify("+EVT:TX_DONE")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::TX_DONE), static_cast<int>(classify("+EVT:SEND_CONFIRMED_OK")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::TX_FAILED), static_cast<int>(classify("+EVT:SEND_CONFIRMED_FAILED")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::RX), static_cast<int>(classify("+EVT:RX_1:-70:8:UNICAST:1:12")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::VALUE), static_cast<int>(classify("AT+TXP=8")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::VALUE), static_cast<int>(classify("8")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::NONE), static_cast<int>(classify("AT+TXP=?")));  // echo
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::NONE), static_cast<int>(classify("RAKwireless RAK3172")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::NONE), static_cast<int>(classify("")));
    TEST_ASSERT_EQUAL(static_cast<int>(Reply::NONE), static_cast<int>(classify(nullptr)));
}

void test_parse_query_values() {
    long v = -1;
    TEST_ASSERT_TRUE(parseValue("AT+TXP=8", "TXP", v));
    TEST_ASSERT_EQUAL(8, v);
    TEST_ASSERT_TRUE(parseValue("3", "TXP", v));
    TEST_ASSERT_EQUAL(3, v);
    TEST_ASSERT_FALSE(parseValue("AT+DR=2", "TXP", v));
    TEST_ASSERT_FALSE(parseValue("AT+TXP=?", "TXP", v));
    TEST_ASSERT_FALSE(parseValue("AT+TXP=8x", "TXP", v));
    TEST_ASSERT_FALSE(parseValue("", "TXP", v));
}

void test_build_send_command() {
    char buf[64];
    const uint8_t data[] = {0x01, 0xAB, 0x00, 0xFF};
    TEST_ASSERT_EQUAL(18, buildSend(buf, sizeof(buf), 2, data, sizeof(data)));
    TEST_ASSERT_EQUAL_STRING("AT+SEND=2:01AB00FF", buf);
    TEST_ASSERT_EQUAL(0, buildSend(buf, 12, 2, data, sizeof(data)));    // does not fit
    TEST_ASSERT_EQUAL(0, buildSend(buf, sizeof(buf), 0, data, 4));      // port 0 is MAC-only
    TEST_ASSERT_EQUAL(0, buildSend(buf, sizeof(buf), 2, data, 0));
}

void test_status_frame_layout() {
    TelemetrySnapshot t;
    t.state     = GantryState::RETURN_SWEEP;
    t.faultMask = FAULT_DRIVE_STALL;
    t.warnMask  = WARN_LOW_BATTERY;
    t.v_bat     = 11.62f;
    t.i_mA      = 840.4f;
    t.dutyS     = 312;
    t.speedPct  = 98;
    uint8_t b[STATUS_LEN];
    TEST_ASSERT_EQUAL(STATUS_LEN, encodeStatus(t, b, sizeof(b)));
    const uint8_t want[STATUS_LEN] = {1, 3, 0x20, 0x01, 0x04, 0x8A, 0x03, 0x48, 0x01, 0x38, 98};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(want, b, STATUS_LEN);
    t.i_mA = -50.0f;  // reverse current reads as 0, not as a wrapped number
    encodeStatus(t, b, sizeof(b));
    TEST_ASSERT_EQUAL_UINT8(0, b[6]);
    TEST_ASSERT_EQUAL_UINT8(0, b[7]);
    TEST_ASSERT_EQUAL(0, encodeStatus(t, b, 5));
}

// ---------------------------------------------------------------------------
// State machine
// ---------------------------------------------------------------------------
void test_no_keys_means_silent() {
    Bench b{Keys()};
    TEST_ASSERT_EQUAL(static_cast<int>(State::OFF), static_cast<int>(b.r.state()));
    b.wait(60 * 1000);
    TEST_ASSERT_TRUE(b.sent.empty());
    TEST_ASSERT_EQUAL(0, b.resets);
    const uint8_t d[] = {1};
    TEST_ASSERT_FALSE(b.r.queueUplink(d, 1));
}

void test_configures_in865_otaa_with_capped_power_then_joins() {
    Bench b;
    TEST_ASSERT_EQUAL(1, b.resets + (b.r.takeResetRequest() ? 1 : 0));  // NRST pulsed at start
    b.bringUp();
    const std::vector<std::string> want = {
        "AT", "AT+NWM=1", "AT+BAND=3", "AT+NJM=1", "AT+CLASS=A", "AT+ADR=0", "AT+DR=2", "AT+TXP=8", "AT+CFM=0",
        "AT+DEVEUI=70B3D57ED0001234", "AT+APPEUI=0000000000000001", "AT+APPKEY=00112233445566778899AABBCCDDEEFF",
        "AT+JOIN=1:0:8:1"};
    TEST_ASSERT_EQUAL(want.size(), b.sent.size());
    for (size_t i = 0; i < want.size(); i++) TEST_ASSERT_EQUAL_STRING(want[i].c_str(), b.sent[i].c_str());
    TEST_ASSERT_EQUAL(static_cast<int>(State::JOINED), static_cast<int>(b.r.state()));
    TEST_ASSERT_EQUAL_UINT32(1, b.r.joinAttempts());
}

void test_sends_a_queued_status_frame() {
    Bench b;
    b.bringUp();
    TEST_ASSERT_EQUAL_STRING("", b.next(10 * 1000).c_str());  // nothing to send yet
    const uint8_t d[] = {0x01, 0x02, 0xA0};
    TEST_ASSERT_TRUE(b.r.queueUplink(d, sizeof(d)));
    TEST_ASSERT_EQUAL_STRING("AT+TXP=?", b.next().c_str());
    b.reply("AT+TXP=8");
    b.reply("OK");
    char want[32];
    std::snprintf(want, sizeof(want), "AT+SEND=%u:0102A0", static_cast<unsigned>(cfg::LORA_UPLINK_PORT));
    TEST_ASSERT_EQUAL_STRING(want, b.next().c_str());
    b.reply("OK");
    b.reply("+EVT:TX_DONE");
    TEST_ASSERT_EQUAL_UINT32(1, b.r.uplinksSent());
    TEST_ASSERT_FALSE(b.r.uplinkPending());
    TEST_ASSERT_EQUAL(static_cast<int>(State::JOINED), static_cast<int>(b.r.state()));
}

void test_tx_power_raised_by_anyone_is_lowered_before_sending() {
    Bench b;
    b.bringUp();
    const uint8_t d[] = {0x01};
    b.r.queueUplink(d, 1);
    TEST_ASSERT_EQUAL_STRING("AT+TXP=?", b.next().c_str());
    b.reply("AT+TXP=0");  // 30 dBm: e.g. a LinkADRReq, or someone typed it
    b.reply("OK");
    TEST_ASSERT_EQUAL_STRING("AT+TXP=8", b.next().c_str());
    b.reply("OK");
    TEST_ASSERT_EQUAL_STRING("AT+SEND=2:01", b.next().c_str());
    b.reply("OK");
    b.reply("+EVT:TX_DONE");
    TEST_ASSERT_EQUAL_UINT32(1, b.r.uplinksSent());
    assertPowerCapHeld(b);
}

void test_failed_joins_back_off_exponentially_up_to_30_min() {
    Bench b;
    TEST_ASSERT_EQUAL_STRING("AT", b.next().c_str());
    b.reply("OK");
    while (b.next().rfind("AT+JOIN", 0) != 0) b.reply("OK");
    b.reply("OK");
    b.reply("+EVT:JOIN_FAILED_RX_TIMEOUT");
    uint32_t expect = JOIN_BACKOFF_MIN_MS;
    for (int i = 0; i < 10; i++) {
        const uint32_t t0 = b.t;
        TEST_ASSERT_EQUAL_STRING("AT+JOIN=1:0:8:1", b.next(JOIN_BACKOFF_MAX_MS + 1000).c_str());
        const uint32_t gap = b.t - t0;
        TEST_ASSERT_UINT32_WITHIN(200, expect, gap);
        b.reply("OK");
        b.reply("+EVT:JOIN_FAILED_RX_TIMEOUT");
        expect = expect * 2 > JOIN_BACKOFF_MAX_MS ? JOIN_BACKOFF_MAX_MS : expect * 2;
    }
    TEST_ASSERT_FALSE(b.r.joined());
    TEST_ASSERT_EQUAL_UINT32(11, b.r.joinAttempts());
}

void test_join_without_answer_times_out() {
    Bench b;
    TEST_ASSERT_EQUAL_STRING("AT", b.next().c_str());
    b.reply("OK");
    while (b.next().rfind("AT+JOIN", 0) != 0) b.reply("OK");
    b.reply("OK");  // ... and then nothing
    b.wait(JOIN_ACCEPT_TIMEOUT_MS + 200);
    TEST_ASSERT_EQUAL(static_cast<int>(State::JOIN_BACKOFF), static_cast<int>(b.r.state()));
    TEST_ASSERT_EQUAL_STRING("AT+JOIN=1:0:8:1", b.next(JOIN_BACKOFF_MIN_MS + 1000).c_str());
}

void test_silent_module_is_reset_then_left_to_rest() {
    Bench b;
    // Never answer. Each reset: 3 x "AT" with 1.5 s timeouts, then another reset.
    b.wait(60 * 1000);
    TEST_ASSERT_EQUAL(static_cast<int>(State::RESTING), static_cast<int>(b.r.state()));
    TEST_ASSERT_EQUAL(RESETS_BEFORE_REST, b.resets);
    size_t ats = 0;
    for (const auto &s : b.sent) ats += s == "AT";
    TEST_ASSERT_EQUAL(RESETS_BEFORE_REST * PROBE_TRIES, ats);
    // It rests (no resets, no commands) for RESET_REST_MS, then tries again.
    const size_t sentBefore = b.sent.size();
    b.wait(RESET_REST_MS - 60 * 1000);
    TEST_ASSERT_EQUAL(RESETS_BEFORE_REST, b.resets);
    TEST_ASSERT_EQUAL(sentBefore, b.sent.size());
    b.wait(60 * 1000);
    TEST_ASSERT_TRUE(b.resets > RESETS_BEFORE_REST);
}

void test_config_error_retries_then_resets() {
    Bench b;
    TEST_ASSERT_EQUAL_STRING("AT", b.next().c_str());
    b.reply("OK");
    TEST_ASSERT_EQUAL_STRING("AT+NWM=1", b.next().c_str());
    b.reply("OK");
    for (int i = 0; i < CMD_RETRIES + 1; i++) {
        TEST_ASSERT_EQUAL_STRING("AT+BAND=3", b.next().c_str());
        b.reply("AT_PARAM_ERROR");
    }
    TEST_ASSERT_EQUAL(static_cast<int>(State::RESETTING), static_cast<int>(b.r.state()));
    TEST_ASSERT_EQUAL_STRING("AT", b.next().c_str());
    TEST_ASSERT_EQUAL(2, b.resets);
}

void test_send_timeouts_reset_the_module() {
    Bench b;
    b.bringUp();
    const uint8_t d[] = {0x01};
    for (int i = 0; i < SEND_FAILS_BEFORE_RESET; i++) {
        b.r.queueUplink(d, 1);
        TEST_ASSERT_EQUAL_STRING("AT+TXP=?", b.next().c_str());
        b.reply("8");
        b.reply("OK");
        TEST_ASSERT_EQUAL_STRING("AT+SEND=2:01", b.next().c_str());
        b.reply("OK");
        b.wait(TX_DONE_TIMEOUT_MS + 200);  // no TX_DONE
    }
    TEST_ASSERT_EQUAL_UINT32(SEND_FAILS_BEFORE_RESET, b.r.uplinksFailed());
    TEST_ASSERT_EQUAL(static_cast<int>(State::RESETTING), static_cast<int>(b.r.state()));
    TEST_ASSERT_FALSE(b.r.joined());
    TEST_ASSERT_EQUAL(2, b.resets);
}

void test_lost_network_rejoins_and_keeps_the_frame() {
    Bench b;
    b.bringUp();
    const uint8_t d[] = {0x42};
    b.r.queueUplink(d, 1);
    TEST_ASSERT_EQUAL_STRING("AT+TXP=?", b.next().c_str());
    b.reply("8");
    b.reply("OK");
    TEST_ASSERT_EQUAL_STRING("AT+SEND=2:42", b.next().c_str());
    b.reply("AT_NO_NETWORK_JOINED");
    TEST_ASSERT_FALSE(b.r.joined());
    TEST_ASSERT_TRUE(b.r.uplinkPending());
    TEST_ASSERT_EQUAL_STRING("AT+JOIN=1:0:8:1", b.next(1000).c_str());
    b.reply("OK");
    b.reply("+EVT:JOINED");
    TEST_ASSERT_EQUAL_STRING("AT+TXP=?", b.next().c_str());
    b.reply("8");
    b.reply("OK");
    TEST_ASSERT_EQUAL_STRING("AT+SEND=2:42", b.next().c_str());
}

void test_busy_module_is_retried_later() {
    Bench b;
    b.bringUp();
    const uint8_t d[] = {0x07};
    b.r.queueUplink(d, 1);
    TEST_ASSERT_EQUAL_STRING("AT+TXP=?", b.next().c_str());
    b.reply("8");
    b.reply("OK");
    TEST_ASSERT_EQUAL_STRING("AT+SEND=2:07", b.next().c_str());
    b.reply("AT_BUSY_ERROR");
    const uint32_t t0 = b.t;
    TEST_ASSERT_EQUAL_STRING("AT+TXP=?", b.next().c_str());
    TEST_ASSERT_TRUE(b.t - t0 >= BUSY_RETRY_MS - 100);
    TEST_ASSERT_TRUE(b.r.uplinkPending());
}

void test_newer_status_replaces_an_unsent_one() {
    Bench b;
    b.bringUp();
    b.wait(500);
    const uint8_t a[] = {0xAA}, c[] = {0xCC};
    // Not joined yet in a fresh bench? It is: queue two frames before the next poll.
    TEST_ASSERT_TRUE(b.r.queueUplink(a, 1));
    TEST_ASSERT_TRUE(b.r.queueUplink(c, 1));
    TEST_ASSERT_EQUAL_STRING("AT+TXP=?", b.next().c_str());
    b.reply("8");
    b.reply("OK");
    TEST_ASSERT_EQUAL_STRING("AT+SEND=2:CC", b.next().c_str());
    const uint8_t late[] = {0xDD};
    TEST_ASSERT_FALSE(b.r.queueUplink(late, 1));  // mid-send: refused, the next period sends a fresh one
}

void test_random_module_replies_never_break_the_power_cap() {
    static const char *const LINES[] = {"OK", "AT_ERROR", "AT_BUSY_ERROR", "AT_NO_NETWORK_JOINED", "+EVT:JOINED",
                                        "+EVT:JOIN_FAILED_RX_TIMEOUT", "+EVT:TX_DONE", "AT+TXP=0", "AT+TXP=3",
                                        "12", "", "+EVT:RX_1:-90:5:UNICAST:2:00"};
    Bench b;
    uint32_t seed = 12345;
    const uint8_t d[] = {0x01, 0x02};
    for (int i = 0; i < 20000; i++) {
        seed = seed * 1103515245u + 12345u;
        if ((seed >> 16) % 7 == 0) b.reply(LINES[(seed >> 8) % (sizeof(LINES) / sizeof(LINES[0]))]);
        if ((seed >> 20) % 50 == 0) b.r.queueUplink(d, sizeof(d));
        b.wait(100);
    }
    assertPowerCapHeld(b);
    TEST_ASSERT_TRUE(b.sentAny("AT"));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_keys_must_be_real_hex);
    RUN_TEST(test_classify_module_lines);
    RUN_TEST(test_parse_query_values);
    RUN_TEST(test_build_send_command);
    RUN_TEST(test_status_frame_layout);
    RUN_TEST(test_no_keys_means_silent);
    RUN_TEST(test_configures_in865_otaa_with_capped_power_then_joins);
    RUN_TEST(test_sends_a_queued_status_frame);
    RUN_TEST(test_tx_power_raised_by_anyone_is_lowered_before_sending);
    RUN_TEST(test_failed_joins_back_off_exponentially_up_to_30_min);
    RUN_TEST(test_join_without_answer_times_out);
    RUN_TEST(test_silent_module_is_reset_then_left_to_rest);
    RUN_TEST(test_config_error_retries_then_resets);
    RUN_TEST(test_send_timeouts_reset_the_module);
    RUN_TEST(test_lost_network_rejoins_and_keeps_the_frame);
    RUN_TEST(test_busy_module_is_retried_later);
    RUN_TEST(test_newer_status_replaces_an_unsent_one);
    RUN_TEST(test_random_module_replies_never_break_the_power_cap);
    return UNITY_END();
}
