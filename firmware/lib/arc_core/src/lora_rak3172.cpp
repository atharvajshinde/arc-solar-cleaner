/**
 * @file lora_rak3172.cpp
 * @brief See lora_rak3172.h.
 */
#include "lora_rak3172.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace arc {
namespace lora {

namespace {

bool reached(uint32_t now, uint32_t at) { return static_cast<int32_t>(now - at) >= 0; }

bool startsWith(const char *s, const char *prefix) { return std::strncmp(s, prefix, std::strlen(prefix)) == 0; }

bool isHex(const char *s, size_t len) {
    if (std::strlen(s) != len) return false;
    bool nonZero = false;
    for (size_t i = 0; i < len; i++) {
        if (!std::isxdigit(static_cast<unsigned char>(s[i]))) return false;
        if (s[i] != '0') nonZero = true;
    }
    return nonZero;
}

uint16_t clampU16(float v) {
    if (!(v > 0.0f)) return 0;
    if (v >= 65535.0f) return 65535;
    return static_cast<uint16_t>(std::lround(v));
}

// Commands that set the module up, in order (keys are appended after these).
const char *const CONFIG_FIXED[] = {
    "AT+NWM=1",     // LoRaWAN mode (the module may reboot once if it was in P2P mode)
    "AT+BAND=3",    // IN865
    "AT+NJM=1",     // OTAA
    "AT+CLASS=A",
    "AT+ADR=0",     // ADR off: the network may not raise the TX power past the cap
    "AT+DR=2",      // SF10 / 125 kHz
    "AT+TXP=8",     // 30 - 2 x 8 = 14 dBm EIRP (ETA approval cap)
    "AT+CFM=0",     // unconfirmed uplinks
};
constexpr uint8_t CONFIG_FIXED_N = sizeof(CONFIG_FIXED) / sizeof(CONFIG_FIXED[0]);
constexpr uint8_t CONFIG_N = CONFIG_FIXED_N + 3;

static_assert(BAND_IN865 == 3 && DATA_RATE == 2 && cfg::LORA_TXP_MIN_INDEX == 8,
              "CONFIG_FIXED spells these values out: update it too");

}  // namespace

bool keysValid(const Keys &k) {
    return isHex(k.devEui, 16) && isHex(k.appEui, 16) && isHex(k.appKey, 32);
}

Reply classify(const char *line) {
    if (!line) return Reply::NONE;
    while (*line == ' ' || *line == '\t') line++;
    if (!*line) return Reply::NONE;
    if (std::strcmp(line, "OK") == 0) return Reply::OK;
    if (startsWith(line, "AT_BUSY_ERROR")) return Reply::BUSY;
    if (startsWith(line, "AT_NO_NETWORK_JOINED")) return Reply::NOT_JOINED;
    if (startsWith(line, "AT_") || std::strcmp(line, "ERROR") == 0) return Reply::ERROR;
    if (startsWith(line, "+EVT:JOINED")) return Reply::JOINED;
    if (startsWith(line, "+EVT:JOIN_FAILED") || startsWith(line, "+EVT:JOIN FAILED")) return Reply::JOIN_FAILED;
    if (startsWith(line, "+EVT:TX_DONE") || startsWith(line, "+EVT:SEND_CONFIRMED_OK")) return Reply::TX_DONE;
    if (startsWith(line, "+EVT:SEND_CONFIRMED_FAILED")) return Reply::TX_FAILED;
    if (startsWith(line, "+EVT:RX")) return Reply::RX;
    if (startsWith(line, "AT+")) {
        const char *eq = std::strchr(line, '=');
        if (eq && eq[1] && eq[1] != '?') return Reply::VALUE;
        return Reply::NONE;  // an echo of our own query
    }
    if (std::isdigit(static_cast<unsigned char>(*line)) || *line == '-') return Reply::VALUE;
    return Reply::NONE;
}

bool parseValue(const char *line, const char *name, long &out) {
    if (!line || !name) return false;
    while (*line == ' ' || *line == '\t') line++;
    const char *num = line;
    if (startsWith(line, "AT+")) {
        const size_t n = std::strlen(name);
        if (std::strncmp(line + 3, name, n) != 0 || line[3 + n] != '=') return false;
        num = line + 4 + n;
    }
    char *end = nullptr;
    const long v = std::strtol(num, &end, 10);
    if (end == num) return false;
    while (*end == ' ' || *end == '\t') end++;
    if (*end) return false;
    out = v;
    return true;
}

size_t buildSend(char *buf, size_t size, uint8_t port, const uint8_t *data, size_t len) {
    if (!buf || size == 0 || (!data && len) || len == 0 || len > MAX_PAYLOAD || port == 0 || port > 223) return 0;
    int n = std::snprintf(buf, size, "AT+SEND=%u:", static_cast<unsigned>(port));
    if (n < 0 || static_cast<size_t>(n) + 2 * len + 1 > size) return 0;
    static const char HEX[] = "0123456789ABCDEF";
    size_t pos = static_cast<size_t>(n);
    for (size_t i = 0; i < len; i++) {
        buf[pos++] = HEX[data[i] >> 4];
        buf[pos++] = HEX[data[i] & 0x0F];
    }
    buf[pos] = '\0';
    return pos;
}

size_t encodeStatus(const TelemetrySnapshot &t, uint8_t *buf, size_t size) {
    if (!buf || size < STATUS_LEN) return 0;
    const uint16_t cv = clampU16(t.v_bat * 100.0f);
    const uint16_t ma = clampU16(t.i_mA);
    const uint16_t duty = t.dutyS > 65535 ? 65535 : static_cast<uint16_t>(t.dutyS);
    buf[0]  = 1;
    buf[1]  = static_cast<uint8_t>(t.state);
    buf[2]  = t.faultMask;
    buf[3]  = t.warnMask;
    buf[4]  = static_cast<uint8_t>(cv >> 8);
    buf[5]  = static_cast<uint8_t>(cv & 0xFF);
    buf[6]  = static_cast<uint8_t>(ma >> 8);
    buf[7]  = static_cast<uint8_t>(ma & 0xFF);
    buf[8]  = static_cast<uint8_t>(duty >> 8);
    buf[9]  = static_cast<uint8_t>(duty & 0xFF);
    buf[10] = t.speedPct;
    return STATUS_LEN;
}

const char *stateName(State s) {
    switch (s) {
        case State::OFF:     return "OFF";
        case State::RESETTING:    return "RESETTING";
        case State::PROBING:      return "PROBING";
        case State::CONFIGURING:  return "CONFIGURING";
        case State::JOIN_BACKOFF: return "JOIN_BACKOFF";
        case State::JOINING:      return "JOINING";
        case State::JOINED:       return "JOINED";
        case State::SENDING:      return "SENDING";
        case State::RESTING:      return "RESTING";
    }
    return "UNKNOWN";
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------
void Rak3172::begin(const Keys &keys, uint32_t nowMs) {
    *this = Rak3172();
    if (!keysValid(keys)) {
        state_ = State::OFF;
        lastError_ = "no LoRaWAN keys";
        return;
    }
    keys_ = keys;
    startReset(nowMs, "");
}

bool Rak3172::takeResetRequest() {
    const bool r = resetRequested_;
    resetRequested_ = false;
    return r;
}

bool Rak3172::queueUplink(const uint8_t *data, size_t len) {
    if (state_ == State::OFF || !data || len == 0 || len > MAX_PAYLOAD) return false;
    // A frame being sent right now stays as it is; the new one waits for the next turn.
    if (state_ == State::SENDING) return false;
    std::memcpy(pending_, data, len);
    pendingLen_ = len;
    return true;
}

const char *Rak3172::issue(const char *cmd, Wait wait, uint32_t nowMs, uint32_t timeoutMs) {
    if (cmd != cmd_) std::snprintf(cmd_, sizeof(cmd_), "%s", cmd);
    wait_      = wait;
    deadline_  = nowMs + timeoutMs;
    gotOk_     = false;
    haveValue_ = false;
    return cmd_;
}

void Rak3172::startReset(uint32_t nowMs, const char *why) {
    if (why && *why) lastError_ = why;
    joined_ = false;
    wait_   = Wait::NONE;
    if (resetsInRow_ >= RESETS_BEFORE_REST) {
        resetsInRow_  = 0;
        state_        = State::RESTING;
        nextActionMs_ = nowMs + RESET_REST_MS;
        return;
    }
    resetsInRow_++;
    totalResets_++;
    resetRequested_ = true;
    state_          = State::RESETTING;
    tries_          = 0;
    nextActionMs_   = nowMs + RESET_SETTLE_MS;
}

void Rak3172::startJoinBackoff(uint32_t nowMs) {
    joined_ = false;
    wait_   = Wait::NONE;
    state_  = State::JOIN_BACKOFF;
    if (joinFailsInRow_ < 31) joinFailsInRow_++;
    uint32_t backoff = JOIN_BACKOFF_MIN_MS;
    for (uint8_t i = 1; i < joinFailsInRow_ && backoff < JOIN_BACKOFF_MAX_MS; i++) backoff *= 2;
    if (backoff > JOIN_BACKOFF_MAX_MS) backoff = JOIN_BACKOFF_MAX_MS;
    nextActionMs_ = nowMs + backoff;
}

void Rak3172::enterJoined(uint32_t nowMs) {
    joined_         = true;
    wait_           = Wait::NONE;
    state_          = State::JOINED;
    joinFailsInRow_ = 0;
    resetsInRow_    = 0;
    nextActionMs_   = nowMs;
}

void Rak3172::commandFailed(uint32_t nowMs, const char *why) {
    lastError_ = why;
    wait_      = Wait::NONE;
    if (state_ == State::SENDING) {
        sendFailed(nowMs, why);
        return;
    }
    const uint8_t limit = state_ == State::PROBING ? PROBE_TRIES : static_cast<uint8_t>(CMD_RETRIES + 1);
    if (++tries_ >= limit) {
        startReset(nowMs, why);
        return;
    }
    nextActionMs_ = nowMs + 200;  // same step again
}

void Rak3172::sendFailed(uint32_t nowMs, const char *why) {
    lastError_ = why;
    wait_      = Wait::NONE;
    uplinksFailed_++;
    state_        = State::JOINED;
    nextActionMs_ = nowMs + BUSY_RETRY_MS;
    if (++sendFailsInRow_ >= SEND_FAILS_BEFORE_RESET) {
        sendFailsInRow_ = 0;
        pendingLen_     = 0;  // a fresh status frame will follow
        startReset(nowMs, why);
    }
}

bool Rak3172::buildConfigCommand(uint8_t step) {
    if (step < CONFIG_FIXED_N) {
        std::snprintf(cmd_, sizeof(cmd_), "%s", CONFIG_FIXED[step]);
        return true;
    }
    switch (step - CONFIG_FIXED_N) {
        case 0: std::snprintf(cmd_, sizeof(cmd_), "AT+DEVEUI=%s", keys_.devEui); return true;
        case 1: std::snprintf(cmd_, sizeof(cmd_), "AT+APPEUI=%s", keys_.appEui); return true;
        case 2: std::snprintf(cmd_, sizeof(cmd_), "AT+APPKEY=%s", keys_.appKey); return true;
        default: return false;
    }
}

const char *Rak3172::poll(uint32_t nowMs) {
    if (state_ == State::OFF) return nullptr;

    if (wait_ != Wait::NONE) {
        if (!reached(nowMs, deadline_)) return nullptr;
        switch (wait_) {
            case Wait::JOIN_EVENT:
                lastError_ = "join timed out";
                startJoinBackoff(nowMs);
                break;
            case Wait::TX_EVENT:
                sendFailed(nowMs, "send timed out");
                break;
            default:
                commandFailed(nowMs, "module did not answer");
                break;
        }
        return nullptr;
    }
    if (!reached(nowMs, nextActionMs_)) return nullptr;

    switch (state_) {
        case State::RESTING:
            startReset(nowMs, "");
            return nullptr;

        case State::RESETTING:
            state_ = State::PROBING;
            tries_ = 0;
            return issue("AT", Wait::OK, nowMs, CMD_TIMEOUT_MS);

        case State::PROBING:
            return issue("AT", Wait::OK, nowMs, CMD_TIMEOUT_MS);

        case State::CONFIGURING:
            if (!buildConfigCommand(configStep_)) {
                state_ = State::JOIN_BACKOFF;
                return nullptr;
            }
            return issue(cmd_, Wait::OK, nowMs, CMD_TIMEOUT_MS);

        case State::JOIN_BACKOFF:
            state_ = State::JOINING;
            joinAttempts_++;
            // join now, no auto-join at boot, 8 s between attempts, 1 attempt (this class does the retries)
            return issue("AT+JOIN=1:0:8:1", Wait::JOIN_EVENT, nowMs, JOIN_ACCEPT_TIMEOUT_MS);

        case State::JOINED:
            if (pendingLen_ == 0) return nullptr;
            state_    = State::SENDING;
            sendStep_ = SendStep::CHECK_POWER;
            return issue("AT+TXP=?", Wait::VALUE, nowMs, CMD_TIMEOUT_MS);

        case State::SENDING:
            if (sendStep_ == SendStep::SET_POWER) {
                std::snprintf(cmd_, sizeof(cmd_), "AT+TXP=%d", cfg::LORA_TXP_MIN_INDEX);
                return issue(cmd_, Wait::OK, nowMs, CMD_TIMEOUT_MS);
            }
            if (buildSend(cmd_, sizeof(cmd_), cfg::LORA_UPLINK_PORT, pending_, pendingLen_) == 0) {
                pendingLen_ = 0;
                state_      = State::JOINED;
                return nullptr;
            }
            return issue(cmd_, Wait::TX_EVENT, nowMs, TX_DONE_TIMEOUT_MS);

        case State::JOINING:
        case State::OFF:
        default:
            return nullptr;
    }
}

void Rak3172::onLine(const char *line, uint32_t nowMs) {
    if (state_ == State::OFF) return;
    const Reply r = classify(line);
    if (r == Reply::NONE || r == Reply::RX) return;

    // An unsolicited join (e.g. the module's own retry) is still a join.
    if (r == Reply::JOINED) {
        if (state_ == State::JOINING || state_ == State::JOIN_BACKOFF) enterJoined(nowMs);
        else joined_ = true;
        return;
    }

    switch (wait_) {
        case Wait::NONE:
            return;

        case Wait::OK:
            if (r == Reply::OK) {
                wait_  = Wait::NONE;
                tries_ = 0;
                nextActionMs_ = nowMs;
                if (state_ == State::PROBING) {
                    state_      = State::CONFIGURING;
                    configStep_ = 0;
                } else if (state_ == State::CONFIGURING) {
                    if (++configStep_ >= CONFIG_N) state_ = State::JOIN_BACKOFF;  // join at once
                } else if (state_ == State::SENDING) {
                    sendStep_ = SendStep::SEND;
                }
            } else if (r == Reply::ERROR || r == Reply::BUSY || r == Reply::NOT_JOINED) {
                commandFailed(nowMs, "module answered with an error");
            }
            return;

        case Wait::VALUE: {
            long v = 0;
            if (r == Reply::VALUE && parseValue(line, "TXP", v)) {
                value_     = v;
                haveValue_ = true;
            } else if (r == Reply::OK) {
                wait_ = Wait::NONE;
                nextActionMs_ = nowMs;
                // A lower index is MORE power: anything under the cap index is lowered again.
                sendStep_ = (haveValue_ && value_ >= cfg::LORA_TXP_MIN_INDEX) ? SendStep::SEND : SendStep::SET_POWER;
            } else if (r == Reply::ERROR || r == Reply::BUSY || r == Reply::NOT_JOINED) {
                commandFailed(nowMs, "module answered with an error");
            }
            return;
        }

        case Wait::JOIN_EVENT:
            if (r == Reply::OK) {
                gotOk_ = true;
            } else if (r == Reply::JOIN_FAILED || r == Reply::ERROR || r == Reply::BUSY) {
                lastError_ = r == Reply::JOIN_FAILED ? "join failed (no gateway answer?)" : "join refused by the module";
                startJoinBackoff(nowMs);
            }
            return;

        case Wait::TX_EVENT:
            if (r == Reply::OK) {
                gotOk_ = true;
            } else if (r == Reply::TX_DONE) {
                wait_ = Wait::NONE;
                uplinksSent_++;
                pendingLen_     = 0;
                sendFailsInRow_ = 0;
                busyRetries_    = 0;
                enterJoined(nowMs);
            } else if (r == Reply::NOT_JOINED) {
                lastError_ = "network lost: joining again";
                joinFailsInRow_ = 0;
                startJoinBackoff(nowMs);
                nextActionMs_ = nowMs;  // rejoin at once; the frame stays queued
            } else if (r == Reply::BUSY) {
                wait_  = Wait::NONE;
                state_ = State::JOINED;
                nextActionMs_ = nowMs + BUSY_RETRY_MS;
                if (++busyRetries_ > 3) {
                    busyRetries_ = 0;
                    pendingLen_  = 0;
                    sendFailed(nowMs, "module stayed busy");
                }
            } else if (r == Reply::TX_FAILED || r == Reply::ERROR) {
                sendFailed(nowMs, "send failed");
            }
            return;
    }
}

}  // namespace lora
}  // namespace arc
