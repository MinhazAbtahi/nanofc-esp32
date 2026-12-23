# NanoFC-ESP32 behaviour specification

This is the contract the firmware implements. Everything marked **[compat]**
matches the stock firmware shipped on the board (pinout, defaults, API) and must
stay behaviour-compatible. Everything marked **[ours]** is a NanoFC-ESP32 design
decision.

## 1. Platform and hardware

| Item | Value | Source |
|---|---|---|
| MCU | ESP32-C3, single RISC-V core, no FPU, 4 MB flash | [compat] |
| Motor pins (38 kHz PWM, 10-bit duty) | RL=GPIO4, RR=GPIO3, FR=GPIO1, FL=GPIO0 | [compat] |
| Motor index order | 0=RL, 1=RR, 2=FR, 3=FL (Rear-Left, Rear-Right, Front-Right, Front-Left) | [compat] |
| Prop rotation (from top) | FL and RR clockwise, RL and FR counter-clockwise (`YAW_REVERSE` = 0) | [compat] |
| I2C | SDA=GPIO6, SCL=GPIO7, 400 kHz | [compat] |
| IMU | MPU6050 (addr 0x68/0x69) | [compat] |
| Barometer | BMP280 (addr 0x76/0x77) | [compat] |
| Battery ADC | GPIO2 (ADC1_CH2), resistor divider, `BATT_DIV` ratio | [ours] |
| Status LED | GPIO8 (active-low on common C3 boards) | [ours] |
| RC receiver | none — control over Wi-Fi only | [compat] |

Constraints: no FPU (float math is software), Wi-Fi shares the single core,
flash 4 MB. GPIO2 is a strapping pin — see BENCH_CHECKLIST.md before wiring a
divider to it.

## 2. Units and conventions

Internal computation uses **radians / seconds** and normalized thrust/torque:

- Body frame: X forward, Y right, Z down (NED-style). `roll +` = right bank,
  `pitch +` = nose up, `yaw +` = nose right.
- Stock gains (0.05/0.2/0.001, attitude P 6/6/3) are
  interpreted against **rad/s** and **rad**. If bench tuning shows they were
  meant for deg/s, rescale gains by π/180 via the parameter system — no
  code change needed.
- Thrust and torque are normalized: thrust ∈ [0,1] (motor duty), torque ∈
  [−1,1] per axis (added to motors by the mixer).
- The HTTP API and telemetry use **degrees** for angles and **deg/s** for rates
  (human-friendly, matches the stock dashboard).

MPU6050 axis map (compile-time, `config.h`): body = (chipX, −chipY, −chipZ),
i.e. chip mounted flat with X toward the nose, Z up. If your IMU is rotated,
edit `AXIS_MAP_SRC` / `AXIS_MAP_SIGN` in `src/app/config.h`.

## 3. Estimator [compat values, ours structure]

Gyro-integrated attitude quaternion with accel correction:

- Integrate quaternion with **filtered** body rates each loop.
- Accel correction weight `ACC_WEIGHT` = 0.003 per step while disarmed,
  `ACC_WEIGHT_FLY` = 0.0002 [ours] while armed (under thrust the accelerometer
  reads "level" at any tilt, so a strong weight makes a held bank run away),
  applied only when
  |acc| ∈ [0.6, 1.6] g, as a small body-frame rotation toward the measured
  gravity direction.
- Level correction weight `LEVEL_WEIGHT` = 0.0002 per step, applied **only when
  landed and disarmed**, pulling roll/pitch toward 0 (yaw untouched).
- Rates low-pass `RATE_LPF` = 0.2 (per-sample α at loop rate).
- Gyro bias low-pass `GYRO_BIAS_LPF` = 0.001 toward raw gyro, updated **only
  when landed and disarmed**; bias applied before integration.
- Landed detection [ours]: |acc−1g| < `LANDED_ACC_TH` (0.1 g) AND
  |filtered rates| < `LANDED_RATE_TH` (15 deg/s) sustained 1.0 s → landed;
  exit when acc deviates > 0.2 g or rates > 30 deg/s sustained 0.2 s.
  [the stock firmware reports a `landed` telemetry flag; this law is ours]

## 4. Control chain (per loop, flight task)

```
read IMU → estimate attitude → process commands → failsafe check
→ interpret control input (mode) → [STAB: attitude P → rate PID]
→ [altitude hold may override thrust] → mixer → PWM
```

### Modes

| Mode | Behaviour | Source |
|---|---|---|
| `RAW` | `/control` roll/pitch/yaw are **torque** values (−1..1) summed by the mixer directly | [compat] |
| `ACRO` | roll/pitch/yaw are **rate targets** (deg/s), tracked by the rate PID | [compat] |
| `STAB` | roll/pitch are **angle targets** (deg), tracked via attitude-P → rate PID; yaw is a rate target; tilt clamped to `TILT_MAX` | [compat] |
| `AUTO` | external control via `/control`: angle targets + direct thrust (same inner loops as STAB) | [compat] |

### Gains and limits [compat]

| Parameter | Default |
|---|---|
| Rate PID roll/pitch P/I/D | 0.05 / 0.2 / 0.001 |
| Rate PID roll/pitch integrator windup | 0.3 |
| Rate PID roll/pitch D-term LPF α | 0.2 |
| Rate PID yaw P/I/D | 0.3 / 0 / 0 |
| Attitude P (roll/pitch/yaw) | 6 / 6 / 3 |
| Max rates (roll/pitch/yaw) | 360 / 360 / 300 deg/s |
| Tilt max (STAB) | 30 deg |

Derivative acts **on measurement** (no setpoint kick), low-passed by `DLPF α`.
Integrator is clamped to ±windup.

## 5. Altitude hold [compat gates, ours control law]

Gates and states follow the stock firmware (BMP280, ENGAGING/ACTIVE/EXITING,
confidence ≥ 0.4, AGL ≥ 0.5 m, tilt ≤ 25°, |vz| ≤ 1 m/s, target clamped
0.2–15 m). The control law is NanoFC-ESP32's own:

- Gates checked continuously. Engage requires: baro ready + healthy + fresh,
  armed, STAB mode, not landed, AGL ≥ 0.5 m, tilt ≤ 25°, |vz| ≤ 1 m/s,
  attitude valid, baro confidence ≥ `ALT_CONF_MIN` (0.4).
- On engage: capture hover thrust (current manual thrust) and target =
  clamp(current AGL, 0.2, 15) m; 0.3 s stabilizing in ENGAGING → ACTIVE.
- ACTIVE law: `vzTarget = clamp(ALT_KP·(target − AGL), ±ALT_VZ_MAX)`;
  `thrust = hoverThrust + ALT_KV·(vzTarget − vz) + ALT_KI·∫(vzTarget − vz)`
  (integrator clamp ±0.25, output clamp [0.05, 0.95]).
- Any gate failure → EXITING: thrust ramps back to manual over 0.5 s → Idle.
- Defaults: ALT_KP 0.8, ALT_KV 0.35, ALT_KI 0.12, ALT_VZ_MAX 1.5.
- AGL from BMP280 (see §8), baseline captured at arm time (vehicle level).

## 6. Arming, failsafe, safety

- Arming: CLI/web command (or `/control {"arm":true}`). Allowed only when
  landed, upright within ~30° [ours], no firmware upload running, IMU OK, gyro calibrated, no failsafe flags, not already armed,
  and commanded thrust ≤ `ARM_THR_MAX` (default 0.05) [ours]. A `/control`
  packet carrying both `arm` and `thrust` is judged on its own thrust. The
  reason for the last refusal is reported as `state.armRefusal`.
- Rate-loop integrators [ours]: held at zero unless armed with thrust ≥
  `I_THR_MIN` (default 0.15; set it below hover thrust). Prevents I-term
  wind-up while sitting armed at idle. Not gated on `landed`, because the
  landed detector can also read true in a steady hover.
- Disarm: immediate, always allowed, motors forced to 0.
- Motor test: accepted **only while disarmed** (CLI `motortest <i> <0-100>`,
  auto-cancels after 2 s or on any cmd).
- Failsafe [compat behaviour, ours thresholds]:
  - **Link loss**: no `/control` update for `CTRL_LINK_TIMEOUT` ms (default
    1000) while armed → controlled descent if thrust ≥ `I_THR_MIN`, else
    disarm. The descent starts at `FS_DESC_FRAC` × the last thrust, capped at
    the hover thrust learned in flight, and ramps to idle over `FS_DESC_S`, then
    disarms. If the link is steady again for 0.3 s with the throttle up (not in
    RAW), the pilot gets control back. Telemetry polling does NOT count as control.
  - **IMU error**: N consecutive read failures (`IMU_FAIL_N` = 50 loops)
    or 100 ms without a good sample → disarm. All-zero or frozen data counts as
    a failure. While disarmed a failed IMU is re-initialised once a second.
  - **Battery**: cell voltage < `BATT_LOW` (3.4 V) → warn (LED pattern);
    < `BATT_CRIT` (3.2 V) → disarm.
  - **Tilt**: |tilt| > `TILT_FAIL` (85°) sustained 0.3 s while flying → disarm
    (crash detection).
- OTA upload is **rejected while armed or motors active** [compat].

## 7. HTTP API [compat endpoints]

All responses JSON unless noted. CORS `*` enabled.

| Endpoint | Method | Purpose |
|---|---|---|
| `/` | GET | dashboard (single self-contained HTML page) |
| `/telemetry` | GET | state snapshot, see below |
| `/params` | GET | all parameters: `[{"name","value","type","min","max","desc"}]` |
| `/param` | POST | `{"name":"PID_RP_P","value":0.06}` (clamped, persisted) |
| `/cmd` | POST | `{"cmd":"arm"|"disarm"|"reboot"|"calgyro"|"althold"}` |
| `/control` | POST | flight control input, see below |
| `/update` | POST | OTA firmware upload (while armed or motors active: HTTP 409 and the connection is closed at once) |

### `/control` body (partial updates allowed)

```json
{"mode":"STAB","arm":true,"thrust":0.55,
 "roll":10.0,"pitch":-5.0,"yaw":90.0,"althold":true}
```

Field meaning depends on mode: STAB/AUTO roll/pitch = deg angles; ACRO = deg/s;
RAW = −1..1 torque. `yaw` is always deg/s except RAW (torque). Any update
resets the link-loss timer.

### `/telemetry` fields [compat + ours]

`roll pitch yaw` (deg), `qw..qz`, `rates[3]` + `ratesTarget[3]` (deg/s),
`gyro[3]` (deg/s raw), `acc[3]` (g), `motors[4]`, `voltage` (V pack),
`loopRate`, `armed`, `mode`, `landed`, plus ours: `rc{...}` (last control input
+ age), `baro{agl,vz,conf}`,
`state{jitterUs,loopBodyUs,loopBodyMaxUs,missedTicks,imuOk,failsafeFlags,armRefusal,uptimeMs}`,
`link{pilot,ws,udp}` (who holds the pilot lock, WebSocket client count, UDP active).

### Fast control link [ours]

HTTP POST is too slow for flying, so the same messages also travel over:

| Transport | Port | Use | Direction |
|---|---|---|---|
| WebSocket (RFC 6455, text frames) | 81 | browser dashboard / phones | client → sticks at ~50 Hz; server → telemetry at 20 Hz |
| UDP (one JSON object per datagram) | 4210 | native apps (Android, Unity, PC) | client → sticks; server → telemetry at 20 Hz to the last sender (2 s) |

Messages are the `/control` body plus `"cmd"` (same names as `/cmd`) and
`"ping":<int>`, answered with `{"t":"pong","ping":<int>,"pilot":bool}`.
Errors come back as `{"t":"err","error":"..."}`. All transports share one
handler (`src/comms/link.h`), so the rules are identical everywhere:

- **Pilot lock**: the first link that sends control (sticks, mode, arm, cmd)
  becomes the pilot; others get `"another device is in control"` until the
  pilot disconnects or is silent for `CTRL_LINK_MS` + 0.5 s (so a silent pilot
  is always disarmed by the link-loss failsafe before anyone can take over).
- **Disarm is never locked**: any connected device can always stop the motors.
- Only control fields refresh the link-loss timer; pings do not.
- Mode changes go through the flight task (rate loop reset on change). When the
  stick units change, sticks read as zero for 300 ms; in RAW, values beyond ±1
  are treated as zero (they were meant as degrees).
- Limits: WebSocket frames ≤ 512 bytes, unfragmented; 3 WebSocket clients.
  One UDP peer at a time: while it is active (sent within 2 s), datagrams
  from any other address may disarm but cannot steer or take the telemetry.

## 8. Sensors

- **MPU6050**: ±500 dps / ±4 g, hardware DLPF 188 Hz. Gyro (6-byte burst) is
  read every loop; the full 14-byte accel+gyro burst every `ACC_DECIM`-th loop
  (accel is a slow correction signal, the last sample is held). Software LPF
  per §3. Gyro calibration command averages 2 s at rest and
  stores `CAL_GYR_X/Y/Z` (persisted).
- **BMP280**: normal mode, temperature ×1 / pressure ×4 oversampling, IIR ×4,
  62.5 ms standby (`ctrl_meas` = 0x2F, `config` = 0x28; ~13 samples/s). The
  flight task polls every `BARO_POLL_MS` and discards duplicate conversions, so
  each sample is fed once. Compensation is the datasheet float variant
  (`bmp280_comp.h`, unit-tested against the datasheet reference).
  Altitude from calibrated pressure with QNH
  (`BMP_QNH`, default 101325 Pa), low-passed; climb rate = LPF'd derivative.
  Confidence [ours]: 1.0 decaying with altitude sample jitter and staleness
  (fresh = < 300 ms, fully stale at 900 ms); feeds the ≥ 0.4 gate. Staleness is
  evaluated every loop (`BaroAltitude::tick`), so a baro that stops delivering
  drops `ready()`/confidence to 0 and releases altitude hold.

## 9. Parameters

Typed registry (F32 / U8 / I32 / STR), NVS-backed (namespace `nanofc`),
versioned (`PARAM_VER`; mismatch → reset to defaults). Names ≤ 15 chars (NVS
key limit). All values live-clamped to declared min/max; `WIFI_TX_POWER`
(dBm 2–20) is applied to the Wi-Fi driver.

Live application: every successful set bumps a generation counter; the
flight task re-applies its control configuration (gains, filters, limits,
failsafe thresholds, battery divider/cells, idle/arm/I thresholds) on the
next loop when it changes. Exceptions that need a reboot: `LOOP_RATE_HZ`,
`PWM_FREQ`, `PWM_RES`, `PWM_INVERT`, `WIFI_*`, `MAV_ENABLE`.

Per-step filter/estimator constants (`ACC_WEIGHT`, `LEVEL_WEIGHT`, `RATE_LPF`,
`GYRO_BIAS_LPF`, `PID_*_DLPF`) are specified for a 1000 Hz loop
(`config::REF_LOOP_HZ`) and rescaled to the rate the loop actually runs at, so
changing `LOOP_RATE_HZ` — or a loop that cannot keep up — does not retune the
aircraft. While disarmed the rescale follows the measured rate; armed it holds.

NVS commits stall the CPU (and the flight loop) for tens of ms, so they are
only ever made by the comms task and never while armed: parameter edits are
applied immediately and flushed ≤ 2 s after disarm; gyro-cal results and the
OTA-confirm latch are handed to the comms task by the flight task.

The stock dashboard exposes only `WIFI_TX_POWER` and has `CTL_*` sliders
that have no effect in the stock firmware. NanoFC-ESP32 makes them real: define aliases in
`src/storage/params.cpp` if your dashboard's exact `CTL_*` names differ from
the names here. Full table: run `params` over CLI or `GET /params`.

## 10. Scheduling [ours — main improvement over a free-running loop]

- `flight_task` (priority 10): fixed-loop, driven by `esp_timer` at
  `LOOP_RATE_HZ` (default 500; measured loop body ~1 ms on the C3, so 1 kHz saturates it) via task notification. IMU read + estimate +
  control + mixer + PWM only. Measured dt clamped to [0.2, 5] ms. Loop rate
  (1/mean dt), jitter peak, loop-body execution time (avg/peak) and the count
  of timer ticks lost to overruns are reported in telemetry. Euler angles and
  the angle controller run every `ATT_DECIM` loops (trig is software-float on
  the FPU-less C3). The task is subscribed to the task watchdog with a
  `FLIGHT_WDT_MS` (500 ms) timeout.
- `web_task` (priority 1): HTTP only. The web server blocks while a client is
  slow, so it is kept apart from the sticks; shared state is accessed under
  `CommsGuard` (`src/comms/comms_lock.h`).
- `comms_task` (priority 2): Wi-Fi, WebSocket, UDP, CLI, MAVLink, param persistence
  (dirty values flushed every 2 s, only while disarmed), battery ADC, LED
  patterns. WebSocket sends are non-blocking (a stalled client is skipped, then
  dropped after 2 s; it can never hold up `/control` handling). Never blocks the flight task;
  flight task preempts it.
- Cross-task data: `g_state` (written by flight, read by comms) and `g_ctrl`
  (stick values only; written by comms, read by flight) — single-writer per
  field, 32-bit aligned values, torn reads acceptable for telemetry only.
  Flight-owned state that comms wants changed (mode, altitude-hold request,
  arm, ...) crosses via the FreeRTOS command queue; comms never writes it.
- No `double` in the hot path; `powf` only in the ~13 Hz baro read.
- Time base: the flight task derives milliseconds from the 64-bit
  `esp_timer`, the same source as `millis()`, so link-age maths against comms
  timestamps survives uptimes beyond 71 min (`micros()/1000` would wrap).

## 11. MAVLink (optional, `NANO_ENABLE_MAVLINK`)

Minimal v2 sender (no dependencies): HEARTBEAT + ATTITUDE at 10 Hz over UDP
port 14550 to the last HTTP client (fallback: AP subnet broadcast). Receive
side not implemented — Wi-Fi is the control link.

## 12. Known deviations from the stock firmware (intentional)

- Parameter system is complete (all keys exposed + persisted), not trimmed.
- Dashboard sliders really change gains.
- Deterministic timer-driven loop instead of free-running loop.
- Battery monitor + low-voltage action added.
- NVS namespace is `nanofc`, distinct from the stock firmware's, so the two
  never clobber each other's settings on the same flash.
