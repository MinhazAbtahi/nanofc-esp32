// Shared flight state and command plumbing. Single-writer-per-field rule
// (SPEC §10): g_state is written by the flight task only, g_ctrl by the
// comms side only (comms and HTTP tasks, under CommsGuard). Anything the comms side wants the flight task to change (mode,
// altitude-hold request, arm, ...) goes through the command queue, so no field
// ever has two writers. 32-bit aligned values are word-atomic on RISC-V;
// telemetry-only consumers tolerate tearing across field groups.
#pragma once

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "../estimation/quaternion.h"
#include "flight_mode.h"

namespace fc {

// Commands cross from comms -> flight via this queue.
enum class CmdType : uint8_t {
    Arm = 0, Disarm, SetMode, MotorTest, MotorTestOff, CalibGyro,
    ToggleAltHold, ClearCrash, Reboot, SetAltHold,
    TuneStart, TuneStop   // relay auto-tuner: idx = axis, value = amplitude
};

struct Command {
    CmdType type;
    FlightMode mode = FlightMode::Stab;
    uint8_t idx = 0;
    float value = 0;   // MotorTest duty, or SetAltHold 0/1
};

// Last stick input (written by the comms task only; read by the flight task).
// Mode and altitude-hold request are NOT here: they are flight-task state
// (g_state.mode / g_state.altholdReq) changed through the command queue.
struct ControlInput {
    volatile float thrust = 0;
    volatile float roll = 0, pitch = 0, yaw = 0;  // meaning depends on mode
    volatile bool everReceived = false;
    volatile uint32_t lastMs = 0;
};

// Live flight state (written by flight task only).
struct FlightState {
    volatile bool armed = false, landed = true;
    volatile bool imuOk = false, baroOk = false, calibrated = false;
    volatile bool otaPending = false;            // unconfirmed OTA image: arming locked
    volatile FlightMode mode = FlightMode::Stab;
    volatile bool altholdReq = false;            // pilot's altitude-hold request
    volatile bool outputsOk = false;             // motor PWM channels attached
    volatile float roll = 0, pitch = 0, yaw = 0;  // deg
    volatile float qw = 1, qx = 0, qy = 0, qz = 0;
    volatile float rates[3] = {0, 0, 0};         // deg/s (filtered)
    volatile float ratesTarget[3] = {0, 0, 0};   // deg/s
    volatile float gyro[3] = {0, 0, 0};          // deg/s (raw)
    volatile float acc[3] = {0, 0, 0};           // g
    volatile float motors[4] = {0, 0, 0, 0};     // duty 0..1
    volatile float voltage = 0;                  // pack V
    volatile float loopRate = 0, jitterUs = 0;
    volatile float loopBodyUs = 0, loopBodyMaxUs = 0;  // flight-loop execution time
    volatile float tImuUs = 0, tEstUs = 0, tCtlUs = 0, tPwmUs = 0;  // per-section average [us]
    volatile uint32_t missedTicks = 0;           // timer ticks lost to overruns
    volatile uint8_t failsafeFlags = 0;
    volatile uint8_t armRefusal = 0;             // Arming::Refusal of the last arm request
    volatile uint8_t altHoldState = 0;           // AltitudeCtrl::State
    volatile float agl = 0, vz = 0, baroConf = 0;
    volatile uint32_t uptimeMs = 0, linkAgeMs = 0;
    // Relay auto-tuner (RelayTuner::State / Reason), results when state == Done.
    volatile uint8_t tuneState = 0, tuneAxis = 0, tuneReason = 0, tuneCycles = 0;
    volatile float tuneKu = 0, tuneTu = 0, tuneAmp = 0, tuneKp = 0, tuneKi = 0, tuneKd = 0;
    volatile bool descending = false;            // link-loss controlled descent running
};

extern FlightState g_state;
extern ControlInput g_ctrl;
extern QueueHandle_t g_cmdQueue;
// Firmware upload in progress (written by the HTTP task only): the flight task
// refuses arming and motor tests while set.
extern volatile bool g_otaBusy;

inline void queueCommand(const Command& c) {
    xQueueSend(g_cmdQueue, &c, 0);
}
inline void queueCommandSimple(CmdType t) {
    Command c{};
    c.type = t;
    queueCommand(c);
}

}  // namespace fc
