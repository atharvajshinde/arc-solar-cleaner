/**
 * @file main.cpp
 * @brief Project A.R.C. - hardware layer, FreeRTOS tasks and operator link.
 * @target ESP32-WROOM-32D (dual-core FreeRTOS, PlatformIO Arduino framework)
 *
 * All decisions (state machine, safety, thermal duty, battery) are made by
 * arc::GantryController in lib/arc_core, which has no hardware dependencies
 * and is unit-tested on the PC (test/). This file only:
 *   - owns the pins, PWM, encoder interrupts and the INA219
 *   - runs the controller every 10 ms on core 1
 *   - runs Wi-Fi, the WebSocket, the HTTP health check, the firmware update
 *     page and the USB serial console on core 0
 *   - keeps settings in flash and the thermal budget in RTC memory
 *
 * Firmware updates go over Wi-Fi (http://192.168.4.1/update): the DevKit's USB
 * socket faces the tray wall once the board is in the robot. The rules (only at
 * rest; a new firmware is on trial and rolls back on its own if it fails) are in
 * lib/arc_core/src/ota_policy.h.
 *
 * Pin map: matches carrier PCB v5 (table in hardware/pcb/README.md). If you move a
 * pin here, change the board too.
 *
 * Proto build (-DARC_PROTO, `pio run -e proto`): the same GPIOs on an ESP32 dev
 * board wired to DRV8833 modules and an INA219 module (PROTO_WIRING.md). The
 * blower output and the LoRaWAN radio are compiled out; battery limits are 2S.
 */

#include <Arduino.h>
#include <Preferences.h>
#include <Update.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_wifi.h>
#include <soc/gpio_reg.h>
#include <soc/soc.h>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <Adafruit_INA219.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>

#include "arc_config.h"
#include "arc_types.h"
#include "gantry_controller.h"
#include "ota_policy.h"
#include "protocol.h"
#if !defined(ARC_PROTO)
#include "lora_rak3172.h"
#endif

using namespace arc;

// ============================================================================
// 1. PINS AND LINK SETTINGS
// ============================================================================
namespace Pins {
    // Drive H-bridges, 20 kHz PWM. Product: two TI DRV8871. Proto: one DRV8833 module
    // (AIN1/AIN2 = left, BIN1/BIN2 = right). Both chips use the same IN1/IN2 truth table.
    constexpr uint8_t LEFT_IN1  = 16;
    constexpr uint8_t LEFT_IN2  = 17;
    constexpr uint8_t RIGHT_IN1 = 18;
    constexpr uint8_t RIGHT_IN2 = 19;

    // Auxiliary actuators (20 kHz PWM). Blower: low-side N-FET (Q2); not used in the proto build.
    // Roller: DRV8871 IN1; the board ties its IN2 to GND, so it can only run forward.
    // Proto: a second DRV8833 with both channels paralleled (AIN1+BIN1 = this pin, AIN2+BIN2 = GND).
    constexpr uint8_t BLOWER = 21;
    constexpr uint8_t ROLLER = 25;

    // INA219 (GPIO 22/23 so the blower can keep GPIO 21)
    constexpr uint8_t I2C_SDA = 22;
    constexpr uint8_t I2C_SCL = 23;
    constexpr uint8_t INA219_ADDR = 0x40;
    constexpr uint32_t I2C_CLOCK_HZ = 400000;

    // End-stop micro-switches to GND, active LOW (internal pull-ups + 10k / RC filter on the board)
    constexpr uint8_t LIMIT_FRONT = 32;
    constexpr uint8_t LIMIT_REAR  = 33;

    // Quadrature encoders on input-only GPIOs (external 10k pull-ups required)
    constexpr uint8_t ENC_LEFT_A  = 34;
    constexpr uint8_t ENC_LEFT_B  = 35;
    constexpr uint8_t ENC_RIGHT_A = 36;
    constexpr uint8_t ENC_RIGHT_B = 39;
    static_assert(ENC_LEFT_A >= 32 && ENC_LEFT_B >= 32 && ENC_RIGHT_A >= 32 && ENC_RIGHT_B >= 32,
                  "the encoder ISRs read GPIO_IN1_REG, which only covers GPIO 32-39");

    // LoRaWAN radio (carrier PCB v5: RAK3172, IN865, AT commands on its UART2), each line through 1k.
    // Driver: lib/arc_core/src/lora_rak3172.h (status uplink every 5 min once joined). Not in the proto build.
    constexpr uint8_t LORA_TX = 26;        // ESP32 TX -> module RX (PA3)
    constexpr uint8_t LORA_RX = 27;        // ESP32 RX <- module TX (PA2)
    constexpr uint8_t LORA_RESET = 4;      // module NRST (10k pull-up on the board): drive LOW to reset, else input
    constexpr uint32_t LORA_BAUD = 115200; // RAK3172 RUI3 firmware default
}

namespace Pwm {
    constexpr uint32_t FREQ_HZ  = 20000;  // 80 MHz / 20 kHz = 4000 ticks: 10 bits is exact
    constexpr uint8_t  RES_BITS = 10;
    constexpr uint32_t MAX_DUTY = (1UL << RES_BITS) - 1UL;

    constexpr uint8_t CH_LEFT_IN1  = 0;
    constexpr uint8_t CH_LEFT_IN2  = 1;
    constexpr uint8_t CH_RIGHT_IN1 = 2;
    constexpr uint8_t CH_RIGHT_IN2 = 3;
    constexpr uint8_t CH_BLOWER    = 4;
    constexpr uint8_t CH_ROLLER    = 5;
}

// Station uplink credentials can be injected at build time:
//   build_flags = -DARC_STA_SSID=\"lab\" -DARC_STA_PASS=\"secret\"
#ifndef ARC_STA_SSID
#define ARC_STA_SSID ""
#endif
#ifndef ARC_STA_PASS
#define ARC_STA_PASS ""
#endif
// Firmware-update page login (user "arc"). Defaults to the robot's Wi-Fi password:
//   build_flags = -DARC_OTA_PASS=\"something-else\"
#ifndef ARC_OTA_PASS
#define ARC_OTA_PASS "ARC_Control_2026"
#endif

// LoRaWAN OTAA keys (product). Never commit real keys. Either store them in flash from the serial
// console (LORA_KEYS:<DevEUI>:<JoinEUI>:<AppKey>), or copy src/lora_keys.example.h to src/lora_keys.h
// (gitignored) and fill it in. All zeros = radio off.
#if !defined(ARC_PROTO) && defined(__has_include)
#if __has_include("lora_keys.h")
#include "lora_keys.h"
#endif
#endif
#ifndef ARC_LORA_DEVEUI
#define ARC_LORA_DEVEUI "0000000000000000"
#endif
#ifndef ARC_LORA_APPEUI
#define ARC_LORA_APPEUI "0000000000000000"
#endif
#ifndef ARC_LORA_APPKEY
#define ARC_LORA_APPKEY "00000000000000000000000000000000"
#endif

namespace Link {
    constexpr char AP_SSID[] = "ARC_GANTRY_SCADA";
    constexpr char AP_PASS[] = "ARC_Control_2026";
    constexpr char STA_SSID[] = ARC_STA_SSID;
    constexpr char STA_PASS[] = ARC_STA_PASS;
    constexpr char OTA_USER[] = "arc";
    constexpr char OTA_PASS[] = ARC_OTA_PASS;
    constexpr uint32_t OTA_RESTART_DELAY_MS = 1500;   // lets the "OK" reply leave before the restart
    constexpr uint16_t HTTP_PORT = 80;
    constexpr uint32_t TELEMETRY_PERIOD_MS = 100;  // 10 Hz
    constexpr uint32_t WDT_TIMEOUT_S = 3;
}

// ============================================================================
// 2. SHARED STATE
// ============================================================================
// Something the control task wants the network task to tell the operator.
struct LinkEvent {
    CommandType cmd;
    const char *reason;  // always a string literal
};

struct SharedSnapshot {
    TelemetrySnapshot telem;
    bool              atRest;
};

static TaskHandle_t  g_rtTask    = nullptr;
static TaskHandle_t  g_netTask   = nullptr;
static QueueHandle_t g_cmdQueue  = nullptr;
static QueueHandle_t g_evtQueue  = nullptr;

static portMUX_TYPE g_encMux  = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE g_snapMux = portMUX_INITIALIZER_UNLOCKED;

static volatile int32_t g_encLeft  = 0;
static volatile int32_t g_encRight = 0;
// Running totals for calibration (COUNTS on the serial console). Written by the control task only.
static volatile int32_t g_encTotalLeft  = 0;
static volatile int32_t g_encTotalRight = 0;
static volatile bool    g_encTotalReset = false;

// Counts-per-metre calibration: the network task asks, the control task applies (it owns the controller).
static volatile float g_cpmRequest = 0.0f;   // > 0: apply this value
static volatile int   g_cpmResult  = 0;      // 1 applied, -1 refused, 0 nothing pending

static SharedSnapshot   g_snapshot = {};
static GantryController g_ctrl;
static Adafruit_INA219  g_ina219(Pins::INA219_ADDR);
static AsyncWebServer   g_server(Link::HTTP_PORT);
static AsyncWebSocket   g_ws("/ws");
static Preferences      g_prefs;
static esp_reset_reason_t g_resetReason = ESP_RST_UNKNOWN;
static Settings         g_savedSettings;  // what flash holds (network task only, after boot)

// Firmware update over Wi-Fi
enum class OtaBoot : uint8_t { NORMAL, TRIAL, ROLLED_BACK };
static OtaBoot                g_otaBoot      = OtaBoot::NORMAL;
static volatile bool          g_otaBusy      = false;    // an upload is being written: START_CLEAN refused
static volatile bool          g_operatorSeen = false;    // someone reached the robot (confirms a trial firmware)
static volatile uint32_t      g_ctrlTicks    = 0;        // control-loop cycles since the task started
static uint32_t               g_ctrlStartMs  = 0;
static volatile uint32_t      g_restartAtMs  = 0;        // restart into the new firmware at this time (0 = never)
static AsyncWebServerRequest *g_otaReq       = nullptr;  // the upload being written (async_tcp task only)

// Thermal budget survives software resets, watchdog resets and brown-outs (not power-off).
RTC_NOINIT_ATTR static uint32_t s_rtcMagic;
RTC_NOINIT_ATTR static uint32_t s_rtcDutyMs;
RTC_NOINIT_ATTR static uint32_t s_rtcRestMs;
RTC_NOINIT_ATTR static uint32_t s_rtcLock;
RTC_NOINIT_ATTR static uint32_t s_rtcCheck;
static constexpr uint32_t RTC_MAGIC = 0xA4C7D00Du;

static uint32_t rtcCheck(uint32_t d, uint32_t r, uint32_t l) { return RTC_MAGIC ^ d ^ (r << 1) ^ (l * 0x9E3779B9u); }

static void rtcSaveThermal(const ThermalState &t) {
    s_rtcDutyMs = t.dutyMs;
    s_rtcRestMs = t.restMs;
    s_rtcLock   = t.lock ? 1 : 0;
    s_rtcCheck  = rtcCheck(s_rtcDutyMs, s_rtcRestMs, s_rtcLock);
    s_rtcMagic  = RTC_MAGIC;
}

static bool rtcLoadThermal(ThermalState &t) {
    if (s_rtcMagic != RTC_MAGIC || s_rtcCheck != rtcCheck(s_rtcDutyMs, s_rtcRestMs, s_rtcLock)) return false;
    t.dutyMs = s_rtcDutyMs;
    t.restMs = s_rtcRestMs;
    t.lock   = s_rtcLock != 0;
    return true;
}

// ============================================================================
// 3. PWM AND ACTUATORS (Arduino-ESP32 2.x and 3.x)
// ============================================================================
static inline void pwmInit(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttachChannel(pin, Pwm::FREQ_HZ, Pwm::RES_BITS, ch);
    ledcWriteChannel(ch, 0);
#else
    ledcSetup(ch, Pwm::FREQ_HZ, Pwm::RES_BITS);
    ledcAttachPin(pin, ch);
    ledcWrite(ch, 0);
#endif
}

static inline void pwmWrite(uint8_t ch, uint32_t duty) {
    if (duty > Pwm::MAX_DUTY) duty = Pwm::MAX_DUTY;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWriteChannel(ch, duty);
#else
    ledcWrite(ch, duty);
#endif
}

// Slow-decay PWM for a DRV8871 or a DRV8833 channel (same truth table). cmd in [-1, +1].
// The controller already limits |cmd| to the motor-voltage cap (GantryController::driveDutyCap).
static void hbridgeDrive(uint8_t chIn1, uint8_t chIn2, float cmd) {
    if (cmd != cmd) cmd = 0.0f;  // NaN
    cmd = constrain(cmd, -1.0f, 1.0f);
    const uint32_t mag = static_cast<uint32_t>(fabsf(cmd) * Pwm::MAX_DUTY);
    if (mag == 0) {
        pwmWrite(chIn1, Pwm::MAX_DUTY);  // hold (brake)
        pwmWrite(chIn2, Pwm::MAX_DUTY);
    } else if (cmd > 0.0f) {
        pwmWrite(chIn1, Pwm::MAX_DUTY);
        pwmWrite(chIn2, Pwm::MAX_DUTY - mag);
    } else {
        pwmWrite(chIn1, Pwm::MAX_DUTY - mag);
        pwmWrite(chIn2, Pwm::MAX_DUTY);
    }
}

// IN1 = IN2 = HIGH: both low-side FETs on, the motors stop in < 15 ms.
static void driveBrake() {
    pwmWrite(Pwm::CH_LEFT_IN1, Pwm::MAX_DUTY);
    pwmWrite(Pwm::CH_LEFT_IN2, Pwm::MAX_DUTY);
    pwmWrite(Pwm::CH_RIGHT_IN1, Pwm::MAX_DUTY);
    pwmWrite(Pwm::CH_RIGHT_IN2, Pwm::MAX_DUTY);
}

// IN1 = IN2 = LOW: outputs high-Z, the carriage can be pushed by hand.
static void driveCoast() {
    pwmWrite(Pwm::CH_LEFT_IN1, 0);
    pwmWrite(Pwm::CH_LEFT_IN2, 0);
    pwmWrite(Pwm::CH_RIGHT_IN1, 0);
    pwmWrite(Pwm::CH_RIGHT_IN2, 0);
}

static void setBlowerPct(float pct) {
    if (!cfg::HAS_BLOWER) return;  // proto: GPIO 21 is never set up as an output
    pct = constrain(pct, 0.0f, 100.0f);
    pwmWrite(Pwm::CH_BLOWER, static_cast<uint32_t>(pct / 100.0f * Pwm::MAX_DUTY));
}

// Open loop: duty = rpm / ROLLER_MAX_RPM, never above ROLLER_DUTY_CAP (motor rated voltage on a full pack).
static void setRollerRpm(float rpm) {
    rpm = constrain(rpm, 0.0f, cfg::ROLLER_MAX_RPM);
    const float duty = constrain(rpm / cfg::ROLLER_MAX_RPM, 0.0f, cfg::ROLLER_DUTY_CAP);
    pwmWrite(Pwm::CH_ROLLER, static_cast<uint32_t>(duty * Pwm::MAX_DUTY));
}

static void applyOutputs(const ActuatorOutputs &o) {
    switch (o.drive) {
        case DriveMode::DRIVE:
            hbridgeDrive(Pwm::CH_LEFT_IN1, Pwm::CH_LEFT_IN2, o.left);
            hbridgeDrive(Pwm::CH_RIGHT_IN1, Pwm::CH_RIGHT_IN2, o.right);
            break;
        case DriveMode::COAST:
            driveCoast();
            break;
        case DriveMode::BRAKE:
        default:
            driveBrake();
            break;
    }
    setRollerRpm(o.rollerRpm);
    setBlowerPct(o.blowerPct);
}

// ============================================================================
// 4. ENCODER ISRs (IRAM, direct register reads)
// ============================================================================
static void IRAM_ATTR isrEncLeftA() {
    const uint32_t in = REG_READ(GPIO_IN1_REG);
    const int a = (in >> (Pins::ENC_LEFT_A - 32)) & 1;
    const int b = (in >> (Pins::ENC_LEFT_B - 32)) & 1;
    portENTER_CRITICAL_ISR(&g_encMux);
    g_encLeft += (a == b) ? 1 : -1;
    portEXIT_CRITICAL_ISR(&g_encMux);
}

static void IRAM_ATTR isrEncRightA() {
    const uint32_t in = REG_READ(GPIO_IN1_REG);
    const int a = (in >> (Pins::ENC_RIGHT_A - 32)) & 1;
    const int b = (in >> (Pins::ENC_RIGHT_B - 32)) & 1;
    portENTER_CRITICAL_ISR(&g_encMux);
    g_encRight += (a == b) ? 1 : -1;
    portEXIT_CRITICAL_ISR(&g_encMux);
}

static void takeEncoderDeltas(int32_t &left, int32_t &right) {
    portENTER_CRITICAL(&g_encMux);
    left = g_encLeft;
    right = g_encRight;
    g_encLeft = 0;
    g_encRight = 0;
    portEXIT_CRITICAL(&g_encMux);
    if (g_encTotalReset) {
        g_encTotalLeft = g_encTotalRight = 0;
        g_encTotalReset = false;
    }
    g_encTotalLeft = g_encTotalLeft + left;
    g_encTotalRight = g_encTotalRight + right;
}

// ============================================================================
// 5. HELPERS
// ============================================================================
static const char *resetReasonName(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:   return "POWERON";
        case ESP_RST_EXT:       return "EXTERNAL";
        case ESP_RST_SW:        return "SOFTWARE";
        case ESP_RST_PANIC:     return "PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "WDT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "UNKNOWN";
    }
}

static bool isUnexpectedReset(esp_reset_reason_t r) {
    return r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT ||
           r == ESP_RST_WDT || r == ESP_RST_BROWNOUT;
}

static int activeRssi() {
    if (WiFi.status() == WL_CONNECTED) return WiFi.RSSI();
    wifi_sta_list_t list;
    memset(&list, 0, sizeof(list));
    if (esp_wifi_ap_get_sta_list(&list) == ESP_OK && list.num > 0) return list.sta[0].rssi;
    return 0;
}

static SharedSnapshot readSnapshot() {
    SharedSnapshot s;
    portENTER_CRITICAL(&g_snapMux);
    s = g_snapshot;
    portEXIT_CRITICAL(&g_snapMux);
    return s;
}

static void enqueueCommand(const ControlCommand &cmd) {
    if (g_cmdQueue) xQueueSend(g_cmdQueue, &cmd, 0);
}

static void postEvent(CommandType cmd, const char *reason) {
    if (!g_evtQueue) return;
    const LinkEvent e = {cmd, reason};
    xQueueSend(g_evtQueue, &e, 0);
}

// ============================================================================
// 6. CORE 1: 100 Hz CONTROL TASK (priority 5)
// ============================================================================
static bool initIna219() {
    if (!g_ina219.begin(&Wire)) return false;
    // +/-320 mV PGA across the 0.1 ohm shunt: up to 3.2 A, 0.1 mA resolution.
    g_ina219.setCalibration_32V_2A();
    return g_ina219.success();
}

static SensorInputs readSensors(bool inaReady) {
    SensorInputs in;
    takeEncoderDeltas(in.encDeltaLeft, in.encDeltaRight);
    in.limitFront = digitalRead(Pins::LIMIT_FRONT) == LOW;
    in.limitRear  = digitalRead(Pins::LIMIT_REAR) == LOW;

    if (!inaReady) {
        in.inaOk = false;
        return in;
    }
    bool ok = true;
    const float bus = g_ina219.getBusVoltage_V();
    ok &= g_ina219.success();
    const float shuntMv = g_ina219.getShuntVoltage_mV();
    ok &= g_ina219.success();
    const float currentMa = g_ina219.getCurrent_mA();
    ok &= g_ina219.success();

    in.inaOk     = ok;
    in.busV      = bus + shuntMv * 0.001f;  // battery side of the shunt
    in.currentMa = currentMa;
    in.powerW    = in.busV * currentMa * 0.001f;
    return in;
}

static void taskControl(void *) {
    esp_task_wdt_add(nullptr);

    // Core 1 is the only I2C bus owner.
    Wire.begin(Pins::I2C_SDA, Pins::I2C_SCL, Pins::I2C_CLOCK_HZ);
    bool inaReady = initIna219();
    if (!inaReady) Serial.println("[ARC] INA219 not found on I2C");

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(cfg::LOOP_PERIOD_MS);

    for (;;) {
        ControlCommand cmd;
        while (xQueueReceive(g_cmdQueue, &cmd, 0) == pdTRUE) {
            if (cmd.type == CommandType::STOP && (!inaReady || (g_ctrl.faults() & FAULT_INA219_COMM))) {
                inaReady = initIna219();  // STOP also retries a lost current sensor
            }
            if (g_otaBusy && cmd.type == CommandType::START_CLEAN) {
                postEvent(cmd.type, "firmware update in progress");
                continue;
            }
            if (!cfg::HAS_BLOWER && cmd.type == CommandType::BLOWER_PWM) {
                postEvent(cmd.type, "this robot has no blower (proto build)");
                continue;
            }
            const char *blocker = cmd.type == CommandType::START_CLEAN ? g_ctrl.startBlocker() : nullptr;
            if (!g_ctrl.command(cmd)) {
                postEvent(cmd.type, blocker ? blocker : "not valid in the current state");
            }
        }

        if (g_cpmRequest > 0.0f) {
            g_cpmResult = g_ctrl.setCountsPerMeter(g_cpmRequest) ? 1 : -1;
            g_cpmRequest = 0.0f;
        }

        const SensorInputs in = readSensors(inaReady);
        const ActuatorOutputs out = g_ctrl.step(in);
        applyOutputs(out);

        SharedSnapshot snap;
        snap.telem  = g_ctrl.telemetry();
        snap.atRest = g_ctrl.atRest();
        portENTER_CRITICAL(&g_snapMux);
        g_snapshot = snap;
        portEXIT_CRITICAL(&g_snapMux);

        rtcSaveThermal(g_ctrl.thermal());
        g_ctrlTicks = g_ctrlTicks + 1;

        esp_task_wdt_reset();
        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================================
// 7a. FIRMWARE UPDATE OVER WI-FI (rules: lib/arc_core/src/ota_policy.h)
// ============================================================================
// The bootloader keeps the previous firmware in the other app partition. Returning
// true here stops the Arduino core from accepting a new firmware at boot by itself:
// otaTrialStep() keeps it only once it has proved it works.
extern "C" bool verifyRollbackLater() { return true; }

static const char OTA_ERR_AUTH[] = "wrong password";

struct OtaUpload {        // per request; the web server free()s it with the request
    const char *error;    // string literal, or nullptr
    bool        done;
};

static OtaUpload *otaState(AsyncWebServerRequest *req) {
    if (!req->_tempObject) {
        auto *u = static_cast<OtaUpload *>(malloc(sizeof(OtaUpload)));
        if (u) *u = OtaUpload{nullptr, false};
        req->_tempObject = u;
    }
    return static_cast<OtaUpload *>(req->_tempObject);
}

static void otaFail(AsyncWebServerRequest *req, const char *why) {
    OtaUpload *u = otaState(req);
    if (u && !u->error) u->error = why;
    if (g_otaReq == req) {
        Update.abort();
        g_otaReq = nullptr;
        g_otaBusy = false;
    }
    Serial.printf("[OTA] update refused: %s\n", why);
}

// Called by the web server for each chunk of the uploaded .bin (async_tcp task).
static void onUpdateUpload(AsyncWebServerRequest *req, const String &, size_t index, uint8_t *data, size_t len,
                           bool final) {
    if (index == 0) {
        g_operatorSeen = true;
        if (!req->authenticate(Link::OTA_USER, Link::OTA_PASS)) {
            otaFail(req, OTA_ERR_AUTH);
            return;
        }
        const SharedSnapshot s = readSnapshot();
        const char *why = ota::uploadBlocker(s.telem.state, s.atRest, g_otaReq != nullptr || g_restartAtMs != 0);
        if (why) {
            otaFail(req, why);
            return;
        }
        g_otaReq = req;
        g_otaBusy = true;  // the control task now refuses START_CLEAN
        req->onDisconnect([req]() {  // browser closed mid-upload: free the robot again
            if (g_otaReq == req) {
                Update.abort();
                g_otaReq = nullptr;
                g_otaBusy = false;
                Serial.println("[OTA] upload cancelled: the connection closed");
            }
        });
        if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
            otaFail(req, "can't start the update (no OTA partition?)");
            return;
        }
        Serial.println("[OTA] receiving new firmware");
    }
    if (g_otaReq != req) return;  // refused at the first chunk

    // A START_CLEAN queued just before the upload began could still move the robot: never
    // keep writing flash (CPU stalls) or restart under a moving robot.
    if (!readSnapshot().atRest) {
        otaFail(req, "robot started moving: update cancelled");
        return;
    }
    if (len && Update.write(data, len) != len) {
        otaFail(req, Update.hasError() ? Update.errorString() : "flash write failed");
        return;
    }
    if (final) {
        if (!Update.end(true)) {  // checks the image and that every byte arrived
            otaFail(req, Update.hasError() ? Update.errorString() : "the firmware file is incomplete");
            return;
        }
        g_otaReq = nullptr;  // g_otaBusy stays set until the restart
        if (OtaUpload *u = otaState(req)) u->done = true;
        // Restart even if the browser drops before it reads the reply (else START would stay refused).
        const uint32_t at = millis() + Link::OTA_RESTART_DELAY_MS;
        g_restartAtMs = at ? at : 1;
        Serial.printf("[OTA] new firmware written (%u bytes)\n", static_cast<unsigned>(index + len));
    }
}

// Called once the whole upload has arrived.
static void onUpdateDone(AsyncWebServerRequest *req) {
    const OtaUpload *u = static_cast<const OtaUpload *>(req->_tempObject);
    if (!req->authenticate(Link::OTA_USER, Link::OTA_PASS) || (u && u->error == OTA_ERR_AUTH)) {
        req->requestAuthentication(AsyncAuthType::AUTH_BASIC, "A.R.C. firmware update");
        return;
    }
    if (u && u->error) {
        req->send(409, "text/plain", u->error);
        return;
    }
    if (!u || !u->done) {
        req->send(400, "text/plain", "no firmware file in the upload");
        return;
    }
    req->send(200, "text/plain", "OK: restarting into the new firmware");
}

// Keeps a new firmware once it has proved itself, or goes back to the old one.
static void otaTrialStep(bool atRest) {
    if (g_otaBoot != OtaBoot::TRIAL) return;
    static uint32_t lastTicks = 0;
    const uint32_t ticks = g_ctrlTicks;
    const bool ticking = ticks != lastTicks;
    lastTicks = ticks;
    const bool healthy = ticking && ota::controlLoopHealthy(millis() - g_ctrlStartMs, ticks, cfg::LOOP_PERIOD_MS);
    switch (ota::trialStep(millis(), healthy, g_operatorSeen, atRest)) {
        case ota::Trial::KEEP:
            if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
                g_otaBoot = OtaBoot::NORMAL;
                Serial.printf("[OTA] firmware %s kept: it runs and the robot can be reached\n", ARC_FW_VERSION);
            }
            break;
        case ota::Trial::ROLL_BACK:
            Serial.println("[OTA] new firmware not confirmed within 10 min: going back to the previous one");
            Serial.flush();
            esp_ota_mark_app_invalid_rollback_and_reboot();
            break;
        case ota::Trial::WAIT:
        default:
            break;
    }
}

static const char *otaStatusName() {
    switch (g_otaBoot) {
        case OtaBoot::TRIAL:       return "trial";
        case OtaBoot::ROLLED_BACK: return "rolled_back";
        case OtaBoot::NORMAL:
        default:                   return "ok";
    }
}

static const char UPDATE_PAGE[] = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>A.R.C. firmware update</title>
<style>
body{margin:0;background:#000;color:#e8e8e8;font:16px/1.5 system-ui,sans-serif;display:flex;justify-content:center}
main{max-width:30rem;padding:2.5rem 1.25rem}h1{font-weight:600;font-size:1.4rem;margin:0 0 .25rem}
p{color:#9a9a9a;margin:.25rem 0 1.25rem}input,button{font:inherit;color:inherit}
button{background:#fff;color:#000;border:0;border-radius:.5rem;padding:.6rem 1.2rem;margin-top:1rem;cursor:pointer}
button:disabled{opacity:.35;cursor:default}progress{width:100%;height:.4rem;margin-top:1.25rem}
#msg{margin-top:1rem;white-space:pre-line}.bad{color:#ff6b5a}.good{color:#7ee08a}
</style></head><body><main>
<h1>Firmware update</h1>
<p id="now">Reading the robot&hellip;</p>
<p>Choose the <b>firmware.bin</b> file (PlatformIO puts it in <code>.pio/build/esp32dev/</code>, or
<code>.pio/build/proto/</code> for the proto robot). The robot must be
stopped. Keep this page open until it says the new firmware has been kept.</p>
<input id="f" type="file" accept=".bin"><br><button id="go" disabled>Update</button>
<progress id="bar" max="100" value="0" hidden></progress><div id="msg"></div>
<script>
const $=id=>document.getElementById(id),msg=(t,c)=>{$('msg').textContent=t;$('msg').className=c||''};
const health=()=>fetch('/health',{cache:'no-store'}).then(r=>r.json());
let before=null;
health().then(h=>{before=h;$('now').textContent='Running '+h.fw+' · state '+h.state+
 (h.ota=='rolled_back'?' · the last update failed and was undone':'')}).catch(()=>$('now').textContent='Robot not reachable');
$('f').onchange=()=>$('go').disabled=!$('f').files.length;
$('go').onclick=()=>{const x=new XMLHttpRequest(),d=new FormData();d.append('firmware',$('f').files[0]);
 $('go').disabled=true;$('bar').hidden=false;msg('Uploading…');
 x.upload.onprogress=e=>{if(e.lengthComputable)$('bar').value=100*e.loaded/e.total};
 x.onload=()=>{if(x.status==200){msg('Written. Restarting…');setTimeout(wait,4000)}else{msg(x.responseText||('Error '+x.status),'bad');$('go').disabled=false}};
 x.onerror=()=>{msg('Connection lost during the upload. Nothing was changed: try again.','bad');$('go').disabled=false};
 x.open('POST','/update');x.send(d)};
function wait(){health().then(h=>{
 if(h.ota=='trial'){msg('Firmware '+h.fw+' is running on trial ('+h.uptime_s+' s). Keep this page open…');setTimeout(wait,2000)}
 else if(h.ota=='rolled_back'){msg('The new firmware failed and the robot went back to '+h.fw+'.','bad')}
 else{msg('Done: firmware '+h.fw+' is running and has been kept.','good');$('now').textContent='Running '+h.fw}
}).catch(()=>setTimeout(wait,2000))}
</script></main></body></html>
)HTML";

// ============================================================================
// 7. CORE 0: NETWORK, SERIAL CONSOLE AND HOUSEKEEPING (priority 1)
// ============================================================================
static void handleWsText(const uint8_t *data, size_t len) {
    ControlCommand cmd;
    if (parseCommand(reinterpret_cast<const char *>(data), len, cmd)) {
        enqueueCommand(cmd);
    } else {
        char msg[96];
        snprintf(msg, sizeof(msg), "{\"event\":\"rejected\",\"cmd\":\"?\",\"reason\":\"unknown command or bad value\"}");
        g_ws.textAll(msg);
    }
}

static void onWsEvent(AsyncWebSocket *, AsyncWebSocketClient *client, AwsEventType type, void *arg,
                      uint8_t *data, size_t len) {
    switch (type) {
        case WS_EVT_CONNECT:
            g_operatorSeen = true;
            Serial.printf("[LINK] client #%u connected from %s\n", client->id(), client->remoteIP().toString().c_str());
            break;
        case WS_EVT_DISCONNECT:
            Serial.printf("[LINK] client #%u disconnected\n", client->id());
            break;
        case WS_EVT_DATA: {
            const AwsFrameInfo *info = reinterpret_cast<AwsFrameInfo *>(arg);
            if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
                handleWsText(data, len);
            }
            break;
        }
        default:
            break;
    }
}

static void printHelp() {
    Serial.printf("[ARC] Commands (end with Enter), %s build:\n", cfg::PROTO ? "proto" : "product");
    Serial.println(
        "  START_CLEAN          start a pass, or resume after PAUSE\n"
        "  PAUSE                brake and hold\n"
        "  STOP                 brake, end the pass, clear faults");
    Serial.printf("  SPEED_SET:<10-100>   traverse speed, %% of %.3f m/s\n", static_cast<double>(cfg::NOMINAL_SPEED_MPS));
    if (cfg::HAS_BLOWER) Serial.println("  BLOWER_PWM:<0-100>   blower, %");
    Serial.println(
        "  TRAVEL_MAX:<mm>      longest allowed leg, 0 = off\n"
        "  STATUS               print one telemetry line\n"
        "  COUNTS               encoder counts since boot / COUNTS_RESET (drive calibration)\n"
        "  CAL_CPM:<n>          store the measured encoder counts per metre (0 = back to the built-in value)");
    if (cfg::HAS_LORA) {
        Serial.println(
            "  LORA                 radio state\n"
            "  LORA_KEYS:<DevEUI>:<JoinEUI>:<AppKey>   store the LoRaWAN keys (hex) in flash");
    }
    Serial.println(
        "  HELP                 this list\n"
        "[ARC] Firmware update: join Wi-Fi ARC_GANTRY_SCADA, open http://192.168.4.1/update");
}

// ============================================================================
// 7b. DRIVE CALIBRATION AND LoRaWAN STATUS UPLINK (network task)
// ============================================================================
static float g_cpmPending = 0.0f;   // value waiting for the control task (0 = none)
static bool  g_cpmClear   = false;  // CAL_CPM:0 -> forget the stored value

static void printCounts() {
    const int32_t l = g_encTotalLeft, r = g_encTotalRight;
    const float cpm = g_ctrl.countsPerMeter();
    Serial.printf("[CAL] counts left=%ld right=%ld mean=%.0f -> %.1f mm at %.0f counts/m\n", static_cast<long>(l),
                  static_cast<long>(r), 0.5 * (static_cast<double>(l) + r),
                  500.0 * (static_cast<double>(l) + r) / static_cast<double>(cpm), static_cast<double>(cpm));
}

static void requestCountsPerMeter(const char *arg) {
    char *end = nullptr;
    const float v = strtof(arg, &end);
    if (end == arg || *end != '\0' || !(v >= 0.0f)) {
        Serial.println("[CAL] CAL_CPM needs a number, e.g. CAL_CPM:49800");
        return;
    }
    if (!readSnapshot().atRest) {
        Serial.println("[CAL] refused: stop the robot first");
        return;
    }
    if (v == 0.0f) {
        g_cpmClear = true;
        g_cpmPending = cfg::COUNTS_PER_METER;
    } else if (v < cfg::CPM_MIN || v > cfg::CPM_MAX) {
        Serial.printf("[CAL] refused: %.0f is outside %.0f..%.0f (model %.0f counts/m)\n", static_cast<double>(v),
                      static_cast<double>(cfg::CPM_MIN), static_cast<double>(cfg::CPM_MAX),
                      static_cast<double>(cfg::COUNTS_PER_METER_MODEL));
        return;
    } else {
        g_cpmClear = false;
        g_cpmPending = v;
    }
    g_cpmResult = 0;
    g_cpmRequest = g_cpmPending;
}

// Finishes a CAL_CPM once the control task has applied it (saves it to flash).
static void calibrationStep() {
    const int result = g_cpmResult;
    if (result == 0 || g_cpmPending == 0.0f) return;
    if (result > 0) {
        if (g_cpmClear) {
            g_prefs.remove("cpm");
            Serial.printf("[CAL] back to the built-in %.0f counts/m\n", static_cast<double>(g_cpmPending));
        } else {
            g_prefs.putFloat("cpm", g_cpmPending);
            Serial.printf("[CAL] %.0f counts/m saved (model %.0f)\n", static_cast<double>(g_cpmPending),
                          static_cast<double>(cfg::COUNTS_PER_METER_MODEL));
        }
    } else {
        Serial.println("[CAL] refused: the robot is moving");
    }
    g_cpmResult = 0;
    g_cpmPending = 0.0f;
    g_cpmClear = false;
}

#if !defined(ARC_PROTO)
static lora::Rak3172 g_lora;
static HardwareSerial &g_loraUart = Serial2;
static lora::State g_loraLogged = lora::State::OFF;
static char g_loraLine[lora::CMD_LINE_MAX];
static size_t g_loraLineLen = 0;

static lora::Keys loraKeys() {
    lora::Keys k;
    Preferences p;
    if (p.begin("lora", true)) {
        p.getString("deveui", k.devEui, sizeof(k.devEui));
        p.getString("appeui", k.appEui, sizeof(k.appEui));
        p.getString("appkey", k.appKey, sizeof(k.appKey));
        p.end();
    }
    if (!lora::keysValid(k)) {
        strlcpy(k.devEui, ARC_LORA_DEVEUI, sizeof(k.devEui));
        strlcpy(k.appEui, ARC_LORA_APPEUI, sizeof(k.appEui));
        strlcpy(k.appKey, ARC_LORA_APPKEY, sizeof(k.appKey));
    }
    return k;
}

static void loraBegin() {
    pinMode(Pins::LORA_RESET, INPUT);  // the board's 10k pull-up holds NRST high
    g_loraUart.begin(Pins::LORA_BAUD, SERIAL_8N1, Pins::LORA_RX, Pins::LORA_TX);
    g_lora.begin(loraKeys(), millis());
    if (g_lora.state() == lora::State::OFF) {
        Serial.println("[LORA] no LoRaWAN keys: radio off (README, 'LoRaWAN radio')");
    }
}

static void loraStep(const SharedSnapshot &s) {
    const uint32_t now = millis();
    if (g_lora.takeResetRequest()) {
        pinMode(Pins::LORA_RESET, OUTPUT);
        digitalWrite(Pins::LORA_RESET, LOW);
        vTaskDelay(pdMS_TO_TICKS(10));
        pinMode(Pins::LORA_RESET, INPUT);
        while (g_loraUart.available() > 0) g_loraUart.read();
        g_loraLineLen = 0;
    }
    while (g_loraUart.available() > 0) {
        const int c = g_loraUart.read();
        if (c == '\r') continue;
        if (c == '\n') {
            g_loraLine[g_loraLineLen] = '\0';
            if (g_loraLineLen) g_lora.onLine(g_loraLine, now);
            g_loraLineLen = 0;
        } else if (g_loraLineLen < sizeof(g_loraLine) - 1) {
            g_loraLine[g_loraLineLen++] = static_cast<char>(c);
        }
    }

    // A status frame every LORA_UPLINK_PERIOD_MS, and at once when a new fault latches.
    static uint32_t lastUplink = 0;
    static bool sentOnce = false;
    static uint8_t lastFaults = 0;
    const bool newFault = (s.telem.faultMask & ~lastFaults) != 0;
    lastFaults = s.telem.faultMask;
    if (g_lora.joined() && (newFault || !sentOnce || now - lastUplink >= cfg::LORA_UPLINK_PERIOD_MS)) {
        uint8_t frame[lora::STATUS_LEN];
        if (lora::encodeStatus(s.telem, frame, sizeof(frame)) && g_lora.queueUplink(frame, sizeof(frame))) {
            lastUplink = now;
            sentOnce = true;
        }
    }

    if (const char *cmd = g_lora.poll(now)) {
        g_loraUart.print(cmd);
        g_loraUart.print("\r\n");
    }
    if (g_lora.state() != g_loraLogged) {
        g_loraLogged = g_lora.state();
        Serial.printf("[LORA] %s%s%s\n", lora::stateName(g_loraLogged), *g_lora.lastError() ? ": " : "",
                      g_lora.lastError());
    }
}

static void loraPrintStatus() {
    Serial.printf("[LORA] %s, joined=%s, joins=%lu, sent=%lu, failed=%lu, resets=%lu, last error: %s\n",
                  lora::stateName(g_lora.state()), g_lora.joined() ? "yes" : "no",
                  static_cast<unsigned long>(g_lora.joinAttempts()), static_cast<unsigned long>(g_lora.uplinksSent()),
                  static_cast<unsigned long>(g_lora.uplinksFailed()), static_cast<unsigned long>(g_lora.moduleResets()),
                  *g_lora.lastError() ? g_lora.lastError() : "none");
}

// LORA_KEYS:<DevEUI>:<JoinEUI>:<AppKey>
static void loraStoreKeys(const char *arg) {
    lora::Keys k;
    char buf[80];
    strlcpy(buf, arg, sizeof(buf));
    char *save = nullptr;
    const char *a = strtok_r(buf, ":", &save);
    const char *b = strtok_r(nullptr, ":", &save);
    const char *c = strtok_r(nullptr, ":", &save);
    if (a) strlcpy(k.devEui, a, sizeof(k.devEui));
    if (b) strlcpy(k.appEui, b, sizeof(k.appEui));
    if (c) strlcpy(k.appKey, c, sizeof(k.appKey));
    if (!a || !b || !c || strtok_r(nullptr, ":", &save) || !lora::keysValid(k)) {
        Serial.println("[LORA] keys refused: need LORA_KEYS:<16 hex>:<16 hex>:<32 hex>, not all zeros");
        return;
    }
    if (!readSnapshot().atRest) {
        Serial.println("[LORA] keys refused: stop the robot first (flash write)");
        return;
    }
    Preferences p;
    if (!p.begin("lora", false)) {
        Serial.println("[LORA] could not open flash");
        return;
    }
    p.putString("deveui", k.devEui);
    p.putString("appeui", k.appEui);
    p.putString("appkey", k.appKey);
    p.end();
    Serial.printf("[LORA] keys saved for DevEUI %s, joining again\n", k.devEui);
    g_lora.begin(k, millis());
}
#endif  // !ARC_PROTO

static void handleSerialLine(char *line) {
    while (*line == ' ' || *line == '\t') line++;
    if (!*line) return;
    g_operatorSeen = true;
    if (strcasecmp(line, "HELP") == 0 || strcmp(line, "?") == 0) {
        printHelp();
        return;
    }
    if (strcasecmp(line, "STATUS") == 0) {
        char buf[TELEMETRY_MAX_LEN];
        const SharedSnapshot s = readSnapshot();
        if (formatTelemetry(s.telem, activeRssi(), buf, sizeof(buf))) Serial.println(buf);
        return;
    }
    if (strcasecmp(line, "COUNTS") == 0) {
        printCounts();
        return;
    }
    if (strcasecmp(line, "COUNTS_RESET") == 0) {
        g_encTotalReset = true;
        Serial.println("[CAL] encoder totals set to 0");
        return;
    }
    if (strncasecmp(line, "CAL_CPM:", 8) == 0) {
        requestCountsPerMeter(line + 8);
        return;
    }
    if (strcasecmp(line, "LORA") == 0 || strncasecmp(line, "LORA_KEYS:", 10) == 0) {
#if defined(ARC_PROTO)
        Serial.println("[LORA] this build has no radio (proto)");
#else
        if (strcasecmp(line, "LORA") == 0) loraPrintStatus();
        else loraStoreKeys(line + 10);
#endif
        return;
    }
    ControlCommand cmd;
    if (parseCommand(line, strlen(line), cmd)) {
        enqueueCommand(cmd);
        Serial.printf("[ARC] > %s\n", line);
    } else {
        Serial.printf("[ARC] unknown command or bad value: '%s' (type HELP)\n", line);
    }
}

static void pollSerial() {
    static char line[128];
    static size_t n = 0;
    while (Serial.available() > 0) {
        const int c = Serial.read();
        if (c == '\r' || c == '\n') {
            line[n] = '\0';
            handleSerialLine(line);
            n = 0;
        } else if (n < sizeof(line) - 1) {
            line[n++] = static_cast<char>(c);
        }
    }
}

static void describeFaults(uint8_t f, char *buf, size_t size) {
    static const char *const NAMES[8] = {"OVERCURRENT", "INA219", "LIMIT_CONFLICT", "RACK_SKEW",
                                         "UNDERVOLTAGE", "DRIVE_STALL", "TRAVEL_LIMIT", "UNEXPECTED_RESET"};
    buf[0] = '\0';
    for (int i = 0; i < 8; i++) {
        if (f & (1u << i)) {
            if (buf[0]) strlcat(buf, "+", size);
            strlcat(buf, NAMES[i], size);
        }
    }
    if (!buf[0]) strlcpy(buf, "none", size);
}

// Logs state and fault changes to the serial port, so a bench session leaves a record.
static void logChanges(const TelemetrySnapshot &t) {
    static GantryState lastState = GantryState::IDLE;
    static uint8_t lastFaults = 0xFF, lastWarn = 0;
    if (t.state != lastState || t.faultMask != lastFaults || t.warnMask != lastWarn) {
        char faults[96];
        describeFaults(t.faultMask, faults, sizeof(faults));
        Serial.printf("[ARC] %8lu ms  %-16s  faults=%s  warn=0x%02X  V=%.2f  I=%ldmA  duty=%lus\n",
                      static_cast<unsigned long>(millis()), stateName(t.state), faults, t.warnMask,
                      static_cast<double>(t.v_bat), static_cast<long>(lroundf(t.i_mA)),
                      static_cast<unsigned long>(t.dutyS));
        lastState = t.state;
        lastFaults = t.faultMask;
        lastWarn = t.warnMask;
    }
}

// Writes settings to flash only while nothing moves: a flash write stalls both
// cores' caches for a few ms, and encoder edges would be lost mid-pass.
static void persistSettings(const SharedSnapshot &s) {
    Settings &saved = g_savedSettings;
    const Settings &now = s.telem.settings;
    if (!s.atRest) return;
    if (now.speedPct == saved.speedPct && now.blowerPct == saved.blowerPct && now.travelMaxMm == saved.travelMaxMm) {
        return;
    }
    g_prefs.putFloat("speed", now.speedPct);
    g_prefs.putFloat("blower", now.blowerPct);
    g_prefs.putUInt("travel", now.travelMaxMm);
    saved = now;
    Serial.printf("[ARC] settings saved: speed=%.0f%% blower=%.0f%% travel_max=%lumm\n",
                  static_cast<double>(now.speedPct), static_cast<double>(now.blowerPct),
                  static_cast<unsigned long>(now.travelMaxMm));
}

static void taskNetwork(void *) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.setSleep(false);  // no modem sleep: low-jitter WebSocket
    WiFi.softAP(Link::AP_SSID, Link::AP_PASS);
    if (strlen(Link::STA_SSID) > 0) WiFi.begin(Link::STA_SSID, Link::STA_PASS);
    Serial.printf("[LINK] SoftAP '%s' at %s, ws://%s/ws\n", Link::AP_SSID, WiFi.softAPIP().toString().c_str(),
                  WiFi.softAPIP().toString().c_str());

    g_ws.onEvent(onWsEvent);
    g_server.addHandler(&g_ws);
    g_server.on("/health", HTTP_GET, [](AsyncWebServerRequest *req) {
        g_operatorSeen = true;
        const SharedSnapshot s = readSnapshot();
        char body[384];
#if defined(ARC_PROTO)
        const char *radio = "none";
#else
        const char *radio = lora::stateName(g_lora.state());
#endif
        snprintf(body, sizeof(body),
                 "{\"status\":\"ok\",\"target\":\"Project A.R.C.\",\"fw\":\"%s\",\"build\":\"%s\",\"uptime_s\":%lu,"
                 "\"reset\":\"%s\",\"state\":\"%s\",\"fault\":%u,\"warn\":%u,\"clients\":%u,\"ota\":\"%s\","
                 "\"lora\":\"%s\"}",
                 ARC_FW_VERSION, cfg::PROTO ? "proto" : "product", static_cast<unsigned long>(millis() / 1000),
                 resetReasonName(g_resetReason), stateName(s.telem.state), static_cast<unsigned>(s.telem.faultMask),
                 static_cast<unsigned>(s.telem.warnMask), static_cast<unsigned>(g_ws.count()), otaStatusName(), radio);
        req->send(200, "application/json", body);
    });
    g_server.on("/update", HTTP_GET, [](AsyncWebServerRequest *req) {
        g_operatorSeen = true;
        if (!req->authenticate(Link::OTA_USER, Link::OTA_PASS)) {
            req->requestAuthentication(AsyncAuthType::AUTH_BASIC, "A.R.C. firmware update");
            return;
        }
        req->send(200, "text/html", reinterpret_cast<const uint8_t *>(UPDATE_PAGE), sizeof(UPDATE_PAGE) - 1);
    });
    g_server.on("/update", HTTP_POST, onUpdateDone, onUpdateUpload);
    g_server.begin();
#if !defined(ARC_PROTO)
    loraBegin();
#endif

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(Link::TELEMETRY_PERIOD_MS);
    char buf[TELEMETRY_MAX_LEN];

    for (;;) {
        g_ws.cleanupClients();
        pollSerial();

        const SharedSnapshot s = readSnapshot();
        logChanges(s.telem);
        persistSettings(s);
        calibrationStep();
#if !defined(ARC_PROTO)
        loraStep(s);
#endif
        otaTrialStep(s.atRest);
        if (g_restartAtMs != 0 && static_cast<int32_t>(millis() - g_restartAtMs) >= 0) {
            Serial.println("[OTA] restarting into the new firmware");
            Serial.flush();
            ESP.restart();
        }

        LinkEvent e;
        while (xQueueReceive(g_evtQueue, &e, 0) == pdTRUE) {
            Serial.printf("[ARC] %s refused: %s\n", commandName(e.cmd), e.reason);
            if (g_ws.count() > 0) {
                snprintf(buf, sizeof(buf), "{\"event\":\"rejected\",\"cmd\":\"%s\",\"reason\":\"%s\"}",
                         commandName(e.cmd), e.reason);
                g_ws.textAll(buf);
            }
        }

        if (g_ws.count() > 0 && formatTelemetry(s.telem, activeRssi(), buf, sizeof(buf))) {
            g_ws.textAll(buf);
        }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ============================================================================
// 8. BOOT
// ============================================================================
void setup() {
    Serial.begin(115200);
    g_resetReason = esp_reset_reason();
    Serial.printf("\n[ARC] Project A.R.C. gantry controller, firmware %s (%s build), reset reason %s\n", ARC_FW_VERSION,
                  cfg::PROTO ? "proto" : "product", resetReasonName(g_resetReason));

    // 1. Outputs safe before anything else.
    pwmInit(Pins::LEFT_IN1, Pwm::CH_LEFT_IN1);
    pwmInit(Pins::LEFT_IN2, Pwm::CH_LEFT_IN2);
    pwmInit(Pins::RIGHT_IN1, Pwm::CH_RIGHT_IN1);
    pwmInit(Pins::RIGHT_IN2, Pwm::CH_RIGHT_IN2);
    if (cfg::HAS_BLOWER) pwmInit(Pins::BLOWER, Pwm::CH_BLOWER);
    pwmInit(Pins::ROLLER, Pwm::CH_ROLLER);
    driveCoast();
    setBlowerPct(0);
    setRollerRpm(0);

    // 2. Inputs.
    pinMode(Pins::LIMIT_FRONT, INPUT_PULLUP);
    pinMode(Pins::LIMIT_REAR, INPUT_PULLUP);
    pinMode(Pins::ENC_LEFT_A, INPUT);
    pinMode(Pins::ENC_LEFT_B, INPUT);
    pinMode(Pins::ENC_RIGHT_A, INPUT);
    pinMode(Pins::ENC_RIGHT_B, INPUT);
    attachInterrupt(digitalPinToInterrupt(Pins::ENC_LEFT_A), isrEncLeftA, CHANGE);
    attachInterrupt(digitalPinToInterrupt(Pins::ENC_RIGHT_A), isrEncRightA, CHANGE);

    // 3. Task watchdog (3 s, panic + reboot on expiry).
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    const esp_task_wdt_config_t wdtCfg = {
        .timeout_ms = Link::WDT_TIMEOUT_S * 1000, .idle_core_mask = 0, .trigger_panic = true};
    esp_task_wdt_reconfigure(&wdtCfg);
#else
    esp_task_wdt_init(Link::WDT_TIMEOUT_S, true);
#endif

    // 4. Settings from flash, thermal budget from RTC memory.
    g_prefs.begin("arc", false);
    Settings settings;
    settings.speedPct    = g_prefs.getFloat("speed", 100.0f);
    settings.blowerPct   = g_prefs.getFloat("blower", cfg::HAS_BLOWER ? 100.0f : 0.0f);
    settings.travelMaxMm = g_prefs.getUInt("travel", cfg::TRAVEL_MAX_DEFAULT_MM);

    const uint8_t bootFaults = isUnexpectedReset(g_resetReason) ? FAULT_UNEXPECTED_RESET : FAULT_NONE;
    g_ctrl.begin(bootFaults, settings);
    g_savedSettings = g_ctrl.settings();
    const float cpm = g_prefs.getFloat("cpm", 0.0f);
    if (cpm > 0.0f) {
        if (g_ctrl.setCountsPerMeter(cpm)) {
            Serial.printf("[ARC] drive calibration: %.0f counts/m (model %.0f)\n", static_cast<double>(cpm),
                          static_cast<double>(cfg::COUNTS_PER_METER_MODEL));
        } else {
            Serial.printf("[ARC] stored drive calibration %.0f counts/m ignored: out of range\n", static_cast<double>(cpm));
        }
    }
    ThermalState thermal;
    if (g_resetReason != ESP_RST_POWERON && rtcLoadThermal(thermal)) {
        g_ctrl.restoreThermal(thermal);
        Serial.printf("[ARC] thermal budget restored: %lus used%s\n", static_cast<unsigned long>(thermal.dutyMs / 1000),
                      thermal.lock ? ", resting" : "");
    }
    rtcSaveThermal(g_ctrl.thermal());
    if (bootFaults) Serial.println("[ARC] booted after a crash/watchdog/brown-out: send STOP to acknowledge");

    // A firmware that arrived over Wi-Fi boots on trial (see otaTrialStep).
    esp_ota_img_states_t imgState;
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running && esp_ota_get_state_partition(running, &imgState) == ESP_OK && imgState == ESP_OTA_IMG_PENDING_VERIFY) {
        g_otaBoot = OtaBoot::TRIAL;
        Serial.println("[OTA] new firmware on trial: kept once it has run 20 s and a client connects, "
                       "otherwise the previous firmware comes back after 10 min");
    } else if (esp_ota_get_last_invalid_partition() != nullptr) {
        g_otaBoot = OtaBoot::ROLLED_BACK;
        Serial.println("[OTA] the last firmware update failed its trial and was undone");
    }

    {
        SharedSnapshot s;
        s.telem = g_ctrl.telemetry();
        s.atRest = true;
        g_snapshot = s;
    }

    // 5. Queues and tasks.
    g_cmdQueue = xQueueCreate(16, sizeof(ControlCommand));
    g_evtQueue = xQueueCreate(8, sizeof(LinkEvent));
    configASSERT(g_cmdQueue && g_evtQueue);

    g_ctrlStartMs = millis();
    xTaskCreatePinnedToCore(taskControl, "ARC_RT_Ctrl", 6144, nullptr, 5, &g_rtTask, 1);
    xTaskCreatePinnedToCore(taskNetwork, "ARC_SCADA_Net", 8192, nullptr, 1, &g_netTask, 0);
    printHelp();
}

void loop() {
    vTaskDelete(nullptr);  // the Arduino loop task is unused
}
