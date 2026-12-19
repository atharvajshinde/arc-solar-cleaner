/**
 * @file lora_rak3172.h
 * @brief LoRaWAN status uplink through a RAK3172 module (RUI3 AT commands). Pure logic.
 *
 * The carrier PCB v5 has a RAK3172 on the ESP32's UART2 (main.cpp, Pins::LORA_*).
 * This class decides what to write to the module and reads its replies; it owns
 * no hardware, so test/test_lora drives it with scripted module replies on a PC.
 *
 * What it does:
 *   1. Resets the module (NRST), checks it answers "AT".
 *   2. Configures it: LoRaWAN mode, IN865 band, OTAA, class A, ADR off, fixed data
 *      rate, TX power index >= 8 (14 dBm EIRP, the ETA approval cap), unconfirmed
 *      uplinks, then the three OTAA keys.
 *   3. Joins, with an exponential back-off between failed joins.
 *   4. Sends the newest queued status frame. Before every send it reads the TX
 *      power back and lowers it again if anything raised it.
 *   Timeouts everywhere; repeated failures reset the module and start again.
 *
 * Keys never live in the repository: main.cpp reads them from flash (NVS) or from
 * the gitignored src/lora_keys.h (copy src/lora_keys.example.h). All-zero keys
 * (the placeholder) leave the radio OFF.
 *
 * Usage, every ~100 ms:
 *   if (radio.takeResetRequest()) pulse NRST low for 10 ms;
 *   while (a line arrived) radio.onLine(line, now);
 *   if (const char *cmd = radio.poll(now)) write cmd + "\r\n";
 */
#pragma once

#include <cstddef>
#include <cstdint>

#include "arc_config.h"
#include "arc_types.h"

namespace arc {
namespace lora {

// ---------------------------------------------------------------------------
// Timing and retry policy
// ---------------------------------------------------------------------------
constexpr uint32_t RESET_SETTLE_MS      = 1500;   // module boot after NRST
constexpr uint32_t CMD_TIMEOUT_MS       = 1500;   // OK / ERROR for a plain command
constexpr uint8_t  CMD_RETRIES          = 2;      // per command, then reset the module
constexpr uint8_t  PROBE_TRIES          = 3;
constexpr uint32_t JOIN_ACCEPT_TIMEOUT_MS = 30000; // OK, then +EVT:JOINED (join-accept windows at 5/6 s)
constexpr uint32_t JOIN_BACKOFF_MIN_MS  = 15000;
constexpr uint32_t JOIN_BACKOFF_MAX_MS  = 30UL * 60UL * 1000UL;
constexpr uint32_t TX_DONE_TIMEOUT_MS   = 15000;
constexpr uint32_t BUSY_RETRY_MS        = 3000;
constexpr uint8_t  SEND_FAILS_BEFORE_RESET = 3;
constexpr uint8_t  RESETS_BEFORE_REST   = 3;      // then wait RESET_REST_MS before trying again
constexpr uint32_t RESET_REST_MS        = 5UL * 60UL * 1000UL;

constexpr int     BAND_IN865 = 3;                  // RUI3 AT+BAND index for IN865
constexpr int     DATA_RATE  = 2;                  // IN865 DR2 = SF10 / 125 kHz: range over speed, 11 bytes fit
constexpr size_t  MAX_PAYLOAD = 32;
constexpr size_t  CMD_LINE_MAX    = 160;

// ---------------------------------------------------------------------------
// Keys
// ---------------------------------------------------------------------------
struct Keys {
    char devEui[17] = {};   // 16 hex digits
    char appEui[17] = {};   // 16 hex digits (JoinEUI)
    char appKey[33] = {};   // 32 hex digits
};

/// True if every key is the right length, all hex, and not all zeros (the placeholder).
bool keysValid(const Keys &k);

// ---------------------------------------------------------------------------
// Module replies
// ---------------------------------------------------------------------------
enum class Reply : uint8_t {
    NONE,          // empty, echo, banner, or anything not understood
    OK,
    ERROR,         // AT_ERROR, AT_PARAM_ERROR, AT_COMMAND_NOT_FOUND ...
    BUSY,          // AT_BUSY_ERROR
    NOT_JOINED,    // AT_NO_NETWORK_JOINED
    JOINED,        // +EVT:JOINED
    JOIN_FAILED,   // +EVT:JOIN_FAILED_...
    TX_DONE,       // +EVT:TX_DONE or +EVT:SEND_CONFIRMED_OK
    TX_FAILED,     // +EVT:SEND_CONFIRMED_FAILED
    RX,            // +EVT:RX_... (downlink; ignored for now)
    VALUE          // a query answer: "AT+TXP=8" or "8"
};

Reply classify(const char *line);

/// Reads the number in a query answer for `name` ("TXP"): "AT+TXP=8" or a bare "8".
bool parseValue(const char *line, const char *name, long &out);

/// "AT+SEND=<port>:<hex>". Returns the length, 0 if it did not fit.
size_t buildSend(char *buf, size_t size, uint8_t port, const uint8_t *data, size_t len);

/// The 11-byte status frame (big-endian):
///   0 version (1)  1 state  2 fault mask  3 warn mask  4-5 battery, 10 mV
///   6-7 current, mA (clamped 0..65535)  8-9 roller seconds used  10 speed, %
size_t encodeStatus(const TelemetrySnapshot &t, uint8_t *buf, size_t size);
constexpr size_t STATUS_LEN = 11;

// ---------------------------------------------------------------------------
// Driver state machine
// ---------------------------------------------------------------------------
enum class State : uint8_t {
    OFF = 0,        // no valid keys: never talks to the module
    RESETTING,      // NRST pulsed, waiting for the module to boot
    PROBING,        // "AT" -> OK
    CONFIGURING,    // band, keys, power ...
    JOIN_BACKOFF,   // waiting before the next join attempt
    JOINING,        // AT+JOIN sent, waiting for +EVT:JOINED
    JOINED,         // idle, ready to send
    SENDING,        // TX power check + AT+SEND, waiting for +EVT:TX_DONE
    RESTING         // too many resets in a row: wait, then start again
};

const char *stateName(State s);

class Rak3172 {
public:
    void begin(const Keys &keys, uint32_t nowMs);

    /// Returns the next line to write to the module (no CR/LF), or nullptr.
    const char *poll(uint32_t nowMs);

    /// Feed one line received from the module (CR/LF stripped).
    void onLine(const char *line, uint32_t nowMs);

    /// True once per requested reset: the hardware layer pulses NRST low.
    bool takeResetRequest();

    /// Queues a frame for the next send; a newer frame replaces an unsent one.
    bool queueUplink(const uint8_t *data, size_t len);

    State state() const { return state_; }
    bool  joined() const { return joined_; }
    bool  uplinkPending() const { return pendingLen_ > 0; }
    uint32_t joinAttempts() const { return joinAttempts_; }
    uint32_t uplinksSent() const { return uplinksSent_; }
    uint32_t uplinksFailed() const { return uplinksFailed_; }
    uint32_t moduleResets() const { return totalResets_; }
    const char *lastError() const { return lastError_; }

private:
    enum class Wait : uint8_t { NONE, OK, VALUE, JOIN_EVENT, TX_EVENT };
    enum class SendStep : uint8_t { CHECK_POWER, SET_POWER, SEND };

    const char *issue(const char *cmd, Wait wait, uint32_t nowMs, uint32_t timeoutMs);
    void startReset(uint32_t nowMs, const char *why);
    void startJoinBackoff(uint32_t nowMs);
    void enterJoined(uint32_t nowMs);
    void commandFailed(uint32_t nowMs, const char *why);
    void sendFailed(uint32_t nowMs, const char *why);
    bool buildConfigCommand(uint8_t step);

    Keys     keys_;
    State    state_ = State::OFF;
    bool     joined_ = false;
    bool     resetRequested_ = false;

    Wait     wait_ = Wait::NONE;
    bool     gotOk_ = false;        // JOIN/SEND: the OK before the event
    uint32_t deadline_ = 0;
    uint32_t nextActionMs_ = 0;
    uint8_t  tries_ = 0;
    uint8_t  configStep_ = 0;
    SendStep sendStep_ = SendStep::CHECK_POWER;
    long     value_ = -1;
    bool     haveValue_ = false;

    uint8_t  resetsInRow_ = 0;
    uint8_t  joinFailsInRow_ = 0;
    uint8_t  sendFailsInRow_ = 0;
    uint8_t  busyRetries_ = 0;

    uint8_t  pending_[MAX_PAYLOAD] = {};
    size_t   pendingLen_ = 0;

    uint32_t joinAttempts_ = 0, uplinksSent_ = 0, uplinksFailed_ = 0, totalResets_ = 0;
    const char *lastError_ = "";

    char     cmd_[CMD_LINE_MAX] = {};
};

}  // namespace lora
}  // namespace arc
