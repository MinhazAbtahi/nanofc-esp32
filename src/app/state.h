// Shared flight state and command plumbing. Single-writer-per-field rule
// (SPEC §10): g_state written by the flight task, g_ctrl written by the
// comms task; 32-bit aligned values so cross-task reads are word-atomic on
// RISC-V. Telemetry-only consumers tolerate tearing across field groups.
#pragma once

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "../estimation/quaternion.h"

namespace fc {

enum class FlightMode : uint8_t { Raw = 0, Acro, Stab, Auto };

inline const char* modeName(FlightMode m) {
    switch (m) {
        case FlightMode::Raw: return "RAW";
        case FlightMode::Acro: return "ACRO";
        case FlightMode::Stab: return "STAB";
        case FlightMode::Auto: return "AUTO";
    }
    return "STAB";
}

inline bool modeFromName(const char* s, FlightMode& out) {
    if (!s) return false;
    if (!strcasecmp(s, "RAW")) out = FlightMode::Raw;
    else if (!strcasecmp(s, "ACRO")) out = FlightMode::Acro;
    else if (!strcasecmp(s, "STAB")) out = FlightMode::Stab;
    else if (!strcasecmp(s, "AUTO")) out = FlightMode::Auto;
    else return false;
    return true;
}

// Commands cross from comms -> flight via this queue.
enum class CmdType : uint8_t {
    Arm = 0, Disarm, SetMode, MotorTest, MotorTestOff, CalibGyro,
    ToggleAltHold, ClearCrash, Reboot
};

struct Command {
    CmdType type;
    FlightMode mode = FlightMode::Stab;
    uint8_t idx = 0;
    float value = 0;
};

// Last control input (written by comms task only).
struct ControlInput {
    volatile FlightMode mode = FlightMode::Stab;
    volatile float thrust = 0;
    volatile float roll = 0, pitch = 0, yaw = 0;  // meaning depends on mode
    volatile bool altholdReq = false;
    volatile bool everReceived = false;
    volatile uint32_t lastMs = 0;
};

// Live flight state (written by flight task only).
struct FlightState {
    volatile bool armed = false, landed = true;
    volatile bool imuOk = false, baroOk = false, calibrated = false;
    volatile bool otaPending = false;            // unconfirmed OTA image: arming locked
    volatile FlightMode mode = FlightMode::Stab;
    volatile float roll = 0, pitch = 0, yaw = 0;  // deg
    volatile float qw = 1, qx = 0, qy = 0, qz = 0;
    volatile float rates[3] = {0, 0, 0};         // deg/s (filtered)
    volatile float ratesTarget[3] = {0, 0, 0};   // deg/s
    volatile float gyro[3] = {0, 0, 0};          // deg/s (raw)
    volatile float acc[3] = {0, 0, 0};           // g
    volatile float motors[4] = {0, 0, 0, 0};     // duty 0..1
    volatile float voltage = 0;                  // pack V
    volatile float loopRate = 0, jitterUs = 0;
    volatile uint8_t failsafeFlags = 0;
    volatile uint8_t armRefusal = 0;             // Arming::Refusal of the last arm request
    volatile uint8_t altHoldState = 0;           // AltitudeCtrl::State
    volatile float agl = 0, vz = 0, baroConf = 0;
    volatile uint32_t uptimeMs = 0, linkAgeMs = 0;
};

extern FlightState g_state;
extern ControlInput g_ctrl;
extern QueueHandle_t g_cmdQueue;

inline void queueCommand(const Command& c) {
    xQueueSend(g_cmdQueue, &c, 0);
}
inline void queueCommandSimple(CmdType t) {
    Command c{};
    c.type = t;
    queueCommand(c);
}

}  // namespace fc
