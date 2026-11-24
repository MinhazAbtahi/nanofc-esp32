// NanoFC-ESP32 board configuration — stock board pin set, compile-time constants.
// Runtime-tunable values live in the parameter system (src/storage/params.h).
#pragma once

#include <stdint.h>

namespace config {

constexpr const char* FIRMWARE_NAME = "nanofc-esp32";
constexpr const char* FIRMWARE_VERSION = "0.1.0";

// ---- Motors: 38 kHz PWM, 10-bit duty (stock board). Index order matches the
// stock firmware: 0=Rear-Left 1=Rear-Right 2=Front-Right 3=Front-Left.
// VERIFY against the physical board with props off (BENCH_CHECKLIST §3).
constexpr int PIN_MOTOR[4] = {4, 3, 1, 0};

// ---- I2C bus: MPU6050 + BMP280 (stock board).
constexpr int PIN_I2C_SDA = 6;
constexpr int PIN_I2C_SCL = 7;
constexpr uint32_t I2C_HZ = 400000;

// ---- Battery ADC (unassigned on the stock board; chosen here, see BENCH_CHECKLIST).
// ADC1_CH2. GPIO2 is a strapping pin: verify boot/flashing with divider wired.
constexpr int PIN_BAT_ADC = 2;

// ---- Status LED (common C3 dev boards wire the LED to GPIO8, active low).
constexpr int PIN_STATUS_LED = 8;
constexpr bool LED_ACTIVE_LOW = true;

// ---- IMU ranges (raw register config; LPF is done in software per SPEC §3).
constexpr float IMU_GYRO_FS_DPS = 500.0f;
constexpr float IMU_ACC_FS_G = 4.0f;
constexpr uint8_t MPU_HW_DLPF_CFG = 1;  // 188 Hz

// ---- Body axis convention: X forward, Y right, Z down.
// Map from MPU6050 chip axes (X fwd, Y left, Z up when mounted flat):
// body = sign * chip[axis]. Edit if the IMU is rotated on your frame.
constexpr uint8_t AXIS_MAP_SRC[3] = {0, 1, 2};   // chip axis feeding body axis
constexpr int8_t AXIS_MAP_SIGN[3] = {1, -1, -1};

// ---- AP fallback credentials (WIFI_SSID param non-empty selects STA first).
// Default for the WIFI_PASS parameter. WPA2 needs 8..63 characters; a shorter
// WIFI_PASS makes the AP fall back to this value (see web_server.h).
// Change it (CLI / dashboard WIFI_PASS) before flying anywhere public.
constexpr const char* AP_PASS_DEFAULT = "abc12345";
constexpr unsigned AP_PASS_MIN_LEN = 8;

// ---- Flight loop (override at runtime with LOOP_RATE_HZ before boot).
constexpr uint32_t LOOP_HZ_DEFAULT = 500;

// Per-step filter/estimator constants (ACC_WEIGHT, RATE_LPF, PID_*_DLPF, ...)
// are specified for a loop running at this rate and are rescaled to the real
// rate, so changing LOOP_RATE_HZ (or a slow loop) does not silently retune.
constexpr float REF_LOOP_HZ = 1000.0f;

// The FPU-less C3 pays dearly for trig and I2C, so the slow parts of the loop
// run decimated (loop counts, i.e. fractions of the loop rate):
constexpr uint32_t ACC_DECIM = 2;    // full 14-byte IMU read every Nth loop, gyro-only otherwise
constexpr uint32_t ATT_DECIM = 4;    // Euler angles + angle controller every Nth loop
constexpr uint32_t BARO_POLL_MS = 16;     // BMP280 outputs ~13 samples/s; duplicates are discarded
constexpr uint32_t STATE_PUBLISH_MS = 10; // float telemetry fields published to g_state

// Task watchdog on the flight task: a hung loop must reboot (and release the
// motors) well within a second, not after the 5 s core default. 500 ms leaves
// margin over the worst-case SPI-flash sector erase (up to ~300 ms on common
// parts), which stalls every task running from flash during OTA uploads.
constexpr uint32_t FLIGHT_WDT_MS = 500;

}  // namespace config
