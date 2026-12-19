/**
 * @file protocol.cpp
 * @brief See protocol.h.
 */
#include "protocol.h"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <ArduinoJson.h>

#include "gantry_controller.h"

namespace arc {

namespace {

struct CommandSpec {
    const char *name;
    CommandType type;
    bool        hasValue;
};

constexpr CommandSpec COMMANDS[] = {
    {"START_CLEAN", CommandType::START_CLEAN, false},
    {"STOP",        CommandType::STOP,        false},
    {"PAUSE",       CommandType::PAUSE,       false},
    {"SPEED_SET",   CommandType::SPEED_SET,   true},
    {"BLOWER_PWM",  CommandType::BLOWER_PWM,  true},
    {"TRAVEL_MAX",  CommandType::TRAVEL_MAX,  true},
};

const CommandSpec *findCommand(const char *name) {
    for (const auto &c : COMMANDS) {
        if (std::strcmp(c.name, name) == 0) return &c;
    }
    return nullptr;
}

// Strict number parse: the whole (trimmed) string must be a finite number.
bool parseNumber(const char *s, float &out) {
    while (*s && std::isspace(static_cast<unsigned char>(*s))) s++;
    if (!*s) return false;
    char *end = nullptr;
    const float v = std::strtof(s, &end);
    if (end == s) return false;
    while (*end && std::isspace(static_cast<unsigned char>(*end))) end++;
    if (*end) return false;
    if (!std::isfinite(v)) return false;
    out = v;
    return true;
}

bool build(const char *name, bool haveValue, float value, ControlCommand &out) {
    char upper[24];
    size_t n = std::strlen(name);
    if (n == 0 || n >= sizeof(upper)) return false;
    for (size_t i = 0; i < n; i++) upper[i] = static_cast<char>(std::toupper(static_cast<unsigned char>(name[i])));
    upper[n] = '\0';

    const CommandSpec *spec = findCommand(upper);
    if (!spec) return false;
    if (spec->hasValue != haveValue) return false;
    out.type  = spec->type;
    out.value = spec->hasValue ? value : 0.0f;
    return true;
}

}  // namespace

const char *commandName(CommandType t) {
    for (const auto &c : COMMANDS) {
        if (c.type == t) return c.name;
    }
    return "UNKNOWN";
}

bool parseCommand(const char *text, size_t len, ControlCommand &out) {
    if (!text) return false;
    char buf[160];
    // Trim surrounding whitespace.
    while (len > 0 && std::isspace(static_cast<unsigned char>(*text))) { text++; len--; }
    while (len > 0 && std::isspace(static_cast<unsigned char>(text[len - 1]))) len--;
    if (len == 0 || len >= sizeof(buf)) return false;
    std::memcpy(buf, text, len);
    buf[len] = '\0';

    if (buf[0] == '{') {
        JsonDocument doc;
        if (deserializeJson(doc, buf, len)) return false;
        JsonVariantConst cmd = doc["cmd"];
        if (!cmd.is<const char *>()) return false;
        JsonVariantConst value = doc["value"];
        if (value.isNull()) return build(cmd.as<const char *>(), false, 0.0f, out);
        float v = 0.0f;
        if (value.is<float>() || value.is<int>()) {
            v = value.as<float>();
        } else if (value.is<const char *>()) {
            if (!parseNumber(value.as<const char *>(), v)) return false;
        } else {
            return false;
        }
        if (!std::isfinite(v)) return false;
        // Value-less commands tolerate a "value" field (older clients send 0).
        ControlCommand tmp;
        if (build(cmd.as<const char *>(), true, v, tmp)) { out = tmp; return true; }
        if (build(cmd.as<const char *>(), false, 0.0f, tmp)) { out = tmp; return true; }
        return false;
    }

    char *colon = std::strchr(buf, ':');
    if (!colon) return build(buf, false, 0.0f, out);
    *colon = '\0';
    // Allow "SPEED_SET : 60" from a hand-typed console.
    for (char *p = colon - 1; p >= buf && std::isspace(static_cast<unsigned char>(*p)); p--) *p = '\0';
    float v = 0.0f;
    if (!parseNumber(colon + 1, v)) return false;
    return build(buf, true, v, out);
}

size_t formatTelemetry(const TelemetrySnapshot &t, int rssi, char *buf, size_t size) {
    const int n = std::snprintf(
        buf, size,
        "{\"v_bat\":%.2f,\"i_mA\":%ld,\"p_w\":%.2f,"
        "\"state\":\"%s\",\"speed\":%u,\"rssi\":%d,\"fault\":%u,"
        "\"pass_mm\":%.1f,\"skew_mm\":%.1f,\"lim\":%u,"
        "\"warn\":%u,\"duty_s\":%lu,\"rest_s\":%lu,"
        "\"set_speed\":%u,\"set_blower\":%u,\"travel_max\":%lu}",
        static_cast<double>(t.v_bat), static_cast<long>(std::lround(t.i_mA)), static_cast<double>(t.p_w),
        stateName(t.state), static_cast<unsigned>(t.speedPct), rssi, static_cast<unsigned>(t.faultMask),
        static_cast<double>(t.passMm), static_cast<double>(t.skewMm), static_cast<unsigned>(t.limits),
        static_cast<unsigned>(t.warnMask), static_cast<unsigned long>(t.dutyS), static_cast<unsigned long>(t.restS),
        static_cast<unsigned>(std::lround(t.settings.speedPct)), static_cast<unsigned>(std::lround(t.settings.blowerPct)),
        static_cast<unsigned long>(t.settings.travelMaxMm));
    if (n < 0 || static_cast<size_t>(n) >= size) return 0;
    return static_cast<size_t>(n);
}

}  // namespace arc
