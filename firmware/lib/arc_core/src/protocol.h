/**
 * @file protocol.h
 * @brief Operator command parsing and telemetry serialization.
 *
 * The same parser serves the WebSocket and the USB serial console.
 *
 * Commands, as plain text or JSON {"cmd":"SPEED_SET","value":85}:
 *   START_CLEAN            start a pass, or resume from PAUSED
 *   PAUSE                  brake and hold; START resumes
 *   STOP                   brake, end the pass, clear faults
 *   SPEED_SET:<10-100>     traverse speed, % of cfg::NOMINAL_SPEED_MPS (0.040 m/s)
 *   BLOWER_PWM:<0-100>     air-knife blower, % (refused in the proto build: no blower)
 *   TRAVEL_MAX:<mm>        longest allowed leg before a fault, 0 = off
 * Command names are case-insensitive; surrounding whitespace is ignored.
 */
#pragma once

#include <cstddef>

#include "arc_types.h"

namespace arc {

/// Parses one command. Returns false (and leaves `out` untouched) if the text
/// is not a valid command or its value is missing or not a number.
bool parseCommand(const char *text, size_t len, ControlCommand &out);

const char *commandName(CommandType t);

/// Writes the telemetry JSON object into buf. Returns the length written, or
/// 0 if it did not fit.
size_t formatTelemetry(const TelemetrySnapshot &t, int rssi, char *buf, size_t size);

constexpr size_t TELEMETRY_MAX_LEN = 384;

}  // namespace arc
