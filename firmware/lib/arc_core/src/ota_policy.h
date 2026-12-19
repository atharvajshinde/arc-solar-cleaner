/**
 * @file ota_policy.h
 * @brief When a firmware update over Wi-Fi may run, and when a new firmware is kept.
 *
 * The carrier's USB socket faces the tray wall, so in the field the robot is only
 * ever updated over Wi-Fi (http://192.168.4.1/update). Two rules keep that safe:
 *
 *  1. An upload is only written to flash while the robot is at rest. Flash writes
 *     stall the CPU for milliseconds at a time (encoder edges would be lost), and
 *     the robot restarts at the end of the upload.
 *  2. A new firmware boots "on trial". The bootloader keeps the old one, and
 *     main.cpp only marks the new one as good once the control loop has run for a
 *     while AND someone has reached the robot over the network (so the next
 *     update will work too). A firmware that crashes, hangs or never gets on the
 *     network goes back to the previous firmware on its own.
 *
 * Pure logic, no hardware: unit-tested on the PC (test/test_ota).
 */
#pragma once

#include <cstdint>

#include "arc_types.h"

namespace arc {
namespace ota {

constexpr uint32_t TRIAL_MIN_MS = 20000;    // the new firmware must run this long before it is kept
constexpr uint32_t TRIAL_MAX_MS = 600000;   // not confirmed after 10 min: go back to the old firmware
constexpr uint32_t CTRL_ALIVE_FRACTION_PCT = 90;   // control-loop cycles seen vs expected

// Why an upload can't be written right now, or nullptr if it can.
inline const char *uploadBlocker(GantryState s, bool atRest, bool anotherUpload) {
    if (anotherUpload) return "another update is already running";
    if (s == GantryState::PAUSED) return "robot is paused mid-pass: send STOP first";
    if (!atRest) return "robot is moving: send STOP and wait until it has stopped";
    return nullptr;
}

// True if the 100 Hz control loop ran (nearly) every cycle since boot.
inline bool controlLoopHealthy(uint32_t uptimeMs, uint32_t loopTicks, uint32_t loopPeriodMs) {
    if (loopPeriodMs == 0) return false;
    const uint64_t expected = uptimeMs / loopPeriodMs;
    return static_cast<uint64_t>(loopTicks) * 100u >= expected * CTRL_ALIVE_FRACTION_PCT;
}

enum class Trial : uint8_t { WAIT, KEEP, ROLL_BACK };

// Called about every 100 ms while a new firmware is on trial.
//   loopHealthy  : controlLoopHealthy() and the loop is still ticking
//   operatorSeen : a WebSocket client connected, /health or /update was requested, or a serial command arrived
//   atRest       : the robot is stopped (a roll-back restarts the ESP32)
inline Trial trialStep(uint32_t uptimeMs, bool loopHealthy, bool operatorSeen, bool atRest) {
    if (uptimeMs >= TRIAL_MIN_MS && loopHealthy && operatorSeen) return Trial::KEEP;
    if (uptimeMs >= TRIAL_MAX_MS && atRest) return Trial::ROLL_BACK;
    return Trial::WAIT;
}

}  // namespace ota
}  // namespace arc
