# NanoFC-ESP32 — ESP32-C3 flight controller

An open-source flight controller for ESP32-C3 brushed micro quadcopters
(MPU6050 IMU + BMP280 barometer, Wi-Fi control), written from scratch in C++.
It is compatible with the stock board's pinout, default tuning and HTTP API,
so it can be flashed as a drop-in replacement. See [SPEC.md](SPEC.md) for the
full behaviour contract, [LICENSING.md](LICENSING.md) for provenance, and
[BENCH_CHECKLIST.md](BENCH_CHECKLIST.md) before powering anything.

```text
src/
  hal/        i2c_bus, pwm_out (38 kHz LEDC), adc_battery, status_led
  drivers/    mpu6050, bmp280
  estimation/ quaternion math, attitude estimator, baro altitude, filters
  control/    pid, rate_ctrl, attitude_ctrl, altitude_ctrl, failsafe, arming, mixer
  comms/      web server + dashboard, telemetry JSON, OTA, CLI, MAVLink (opt.)
  storage/    typed/versioned NVS parameter registry, calibration
  app/        main, tasks (500 Hz flight loop + comms task), pins/config
test/         host unit tests (plain g++, no toolchain needed)
tools/        telemetry logger, plotter
```

## What it does

- **Modes**: RAW (direct torque) / ACRO (rate) / STAB (angle, 30° tilt limit) /
  AUTO (external control via `/control`) — same semantics as the stock firmware.
- **Estimator**: gyro-integrated quaternion, accel correction 0.003
  (0.0002 while armed), level correction 0.0002 while landed, rates LPF 0.2, gyro-bias LPF 0.001 — stock
  defaults, all runtime-tunable.
- **Scheduling** (the main improvement over a free-running loop):
  timer-driven 500 Hz flight task (IMU → estimate → control → PWM only) +
  low-priority comms and HTTP tasks; loop rate and jitter reported in telemetry.
- **Web**: dashboard at `http://nanofc-esp32.local/` (or `192.168.4.1` in AP mode)
  with live telemetry, live PID tuning (no reboot), OTA upload, and a
  full-screen **touch controller** for phones (dual virtual sticks, hold-to-arm,
  big DISARM, expo/rate settings, Bluetooth gamepad support).
- **Fast link**: WebSocket on port 81 (sticks at 50 Hz, telemetry pushed at
  20 Hz) and UDP on port 4210 for native apps, with a pilot lock so only one
  device steers at a time (any device can always disarm). See SPEC §7.
- **API** (compatible with the stock firmware): `/telemetry /params /param /cmd
  /control /update` — OTA refuses uploads while armed or motors active.
- **Link-loss descent**: if the link drops while flying (thrust above the
  ground-idle floor, IMU healthy) the craft levels off and ramps thrust down
  over `FS_DESC_S` seconds (default 4, `FS_DESC_FRAC` start fraction, never
  above the hover thrust learned in flight), then disarms; control returns to
  the pilot if the link recovers first with the throttle up; `FS_DESC_S=0` restores disarm-at-once. IMU fault, critical battery
  and crash still cut the motors immediately. Open loop (no baro on this board).
- **Rate auto-tune**: dashboard *Tune* tab or CLI `tune <axis> [amp]`. A relay
  test runs on the flight task at loop rate, aborts on 35° tilt / link loss /
  disarm / 12 s, and proposes conservative Tyreus-Luyben gains.
- **Gyro notch**: `GYRO_NOTCH_HZ` (0 = off) / `GYRO_NOTCH_Q`, one biquad per
  axis ahead of the estimator, redesigned for the real loop rate.
- **Safety**: link-loss / IMU / low-battery / sustained-tilt failsafes,
  motor-test-only-while-disarmed, arming preconditions (incl. throttle-low)
  with crash latch, rate I-term held at zero until real thrust.
- **Robustness**: flight task is registered with the ESP32 task watchdog (500 ms),
  so a hung loop panics and reboots instead of freezing with motors energized;
  panics, brownouts and WDT events all just reset the chip — see
  "What happens if the firmware fails" below.
- **Altitude hold** (BMP280): stock-compatible gates (AGL ≥ 0.5 m, tilt ≤ 25°,
  |vz| ≤ 1 m/s, confidence ≥ 0.4, target clamp 0.2–15 m, ENGAGING/ACTIVE/
  EXITING) with NanoFC-ESP32's own PD+I control law.

## Build & flash

```bash
pio run -e nanofc_c3              # build (downloads the pioarduino platform)
pio run -e nanofc_c3 -t upload    # flash over USB
pio device monitor                # 115200 8n1, CLI: help
```

PlatformIO handles arduino-esp32 3.3.13 (pioarduino tag `55.03.313`) — no
library dependencies; JSON and MAVLink are built in. Footprint on the default
4 MB layout: **RAM 15.3 %, flash 93.0 %** of the 1.25 MB OTA app slot
(measured with MAVLink enabled). CI (`.github/workflows/ci.yml`) builds the
firmware and runs the host tests on every push.

## Host tests (no hardware needed)

```bash
bash tools/run_tests.sh           # 1655 checks across 16 suites
```

## What happens if the firmware fails

The short version: **a firmware failure can never permanently brick the
board, and while flying it means motors stop** — the same physical outcome as
every other flight controller.

| Failure | What happens | Recovery |
| --- | --- | --- |
| Flight loop hangs (I2C lock-up, deadlock) | Task watchdog (500 ms) fires, panic, chip resets | Reboots into normal firmware; Wi-Fi AP comes back |
| Software crash (bad pointer, stack overflow) | Panic handler prints backtrace (decodable via `monitor_filters = esp32_exception_decoder`) and reboots | Same |
| Battery sags below brownout threshold | Hardware brownout detector resets the chip | Same |
| Bad `/update` upload (truncated/corrupt) | `Update.end()` verifies the image and rejects it; nothing is activated | Old firmware keeps running |
| Uploaded image flashes but misbehaves | Arming stays locked for 30 s (NVS `ota_pend` latch) until the flight loop proves healthy; if the new image crashes before confirming, it just keeps rebooting | Reflash over USB, or upload the previous `.bin` again |
| Worst case: flash the wrong file entirely | The ROM bootloader lives in mask ROM and cannot be erased by any firmware bug | Hold GPIO9 (BOOT) at reset → USB download mode → reflash the factory image |

Motor semantics under failure: PWM outputs stop on reset (the ESP32-C3's
pins float, the external MOSFET driver needs active PWM to run), so any
reset — watchdog, panic or power loss — cuts thrust. That is why the bench
checklist demands a tether until phase 5 passes.

## First flight path

1. Flash, connect to Wi-Fi, open the dashboard, check `loopRate ≈ 500`.
2. Follow [BENCH_CHECKLIST.md](BENCH_CHECKLIST.md) top to bottom — motor index
   verification (props off) and the yaw-sign hop are the two things that must
   be checked on your own board.
3. Bench-tune `PID_RP_*` on a tether; log with `tools/telemetry_logger.py` and
   plot with `tools/plot_telemetry.py`.

## License

MIT — see [LICENSE](LICENSE). Provenance notes are in
[LICENSING.md](LICENSING.md).

## Status / known unknowns

- Motor pins, I2C pins and default tuning match the stock board; motor order
  and yaw direction still need bench verification.
- The app image fills 93.0 % of the default 1.25 MB OTA slot. If a future
  feature outgrows it, the options are a larger-app partition table (losing
  A/B OTA) or dropping MAVLink; both are one-line changes in
  `platformio.ini` / the partition CSV.
- The stock firmware's dashboard should connect to this firmware (same
  endpoints); if it expects `CTL_*` parameter keys by exact name, add alias
  entries in `src/storage/params.cpp` — see SPEC §9.
- Not yet implemented (roadmap in SPEC §12 / the rewrite plan): blackbox
  logging (needed to find the notch frequency), ESP-NOW control, simulator link. The core
  is structured so all of those are additive modules.
