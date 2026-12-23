# Bench checklist — do these with props OFF unless stated

Work top to bottom. Do not skip a failed item; fix and repeat before the next.

## 0. Before power-up

- [ ] Motor pins verified against the board silkscreen/pads: RL=GPIO4, RR=GPIO3,
      FR=GPIO1, FL=GPIO0. This is the stock map, but it is not yet proven on your
      board — `motortest` below will reveal mistakes safely (props off).
- [ ] Battery sensing is OFF by default (`BATT_SENSE` = 0): GPIO2 is not wired on the
      stock board and floats. After fitting a divider, `set BATT_SENSE 1`.
- [ ] Battery divider on GPIO2: **GPIO2 is a strapping pin**. Confirm the board
      still boots and still enters flashing mode with the divider wired and
      battery plugged (2:1 divider holds ~1.7–2.1 V; if your board refuses to
      flash with battery connected, raise the divider ratio or gate it through
      a MOSFET).
- [ ] I2C pull-ups present (most breakouts have them): SDA=GPIO6, SCL=GPIO7.
- [ ] Status LED on GPIO8 is active-low on common C3 boards (`config.h`).
- [ ] USB data available for CLI at 115200.

## 1. Boot & heartbeat (phase 1)

- [ ] Firmware flashes and boots; serial prints banner + driver probe results.
- [ ] Wi-Fi AP appears: SSID `nanofc-esp32-<chipid>`, password `abc12345`,
      dashboard at http://192.168.4.1/ (or `nanofc-esp32.local` on an STA network).
- [ ] `/telemetry` answers and `loopRate` ≈ 500, `jitterUs` small (< 150),
      `missedTicks` not climbing, `loopBodyMaxUs` well below the 2000 us period. If the rate
      is low: `loopBodyUs` ≥ ~900 means the loop body is too slow for the
      period; a small `loopBodyUs` with high `jitterUs`/`missedTicks` means
      Wi-Fi preemption. `get LOOP_RATE_HZ` over CLI confirms the configured rate.

## 2. Sensors (phase 2)

- [ ] MPU6050 found; at rest, `gyro` drift < 0.5 deg/s after 30 s (bias filter
      converges; level correction active when landed).
- [ ] Tilting the board slowly moves `roll/pitch` by the same amount and signs
      match: nose-up → `pitch +`; right-bank → `roll +`. If inverted, fix the
      axis map in `config.h` (NOT the mixer).
- [ ] BMP280 found (if fitted): `baro.conf` ≥ 0.4 within a few seconds; AGL
      ≈ 0 when parked, responds to lifting the board ~1 m.

## 3. Motors & mixer (phase 3–4, props OFF)

- [ ] `motortest 0 30` spins **rear-left** only; 1=RR, 2=FR, 3=FL. Any other
      mapping → fix `PIN_MOTOR` order in `config.h`.
- [ ] Motors stop instantly on disarm, link loss (kill Wi-Fi), and `motortest`
      timeout (2 s auto-off). Any other command (or `motortest off`) also
      cancels a running motor test.
- [ ] Mixer sign check (disarmed, bench rig, IMU only): tilt right by hand →
      rate PID should drive **left** motors up in telemetry preview
      (`motors` preview is overridden by motor test; use a debug build or
      temporarily read torques via CLI `status`). Final verification is the
      tethered hover in phase 5.

- [ ] Arming is refused with the board on its side or upside down
      (`armRefusal` = "not level") and works when flat.
- [ ] Armed at ~0.3 thrust with sticks streaming, start a firmware upload from a
      second device: it is refused and the sticks keep working (no failsafe).
- [ ] Armed at ~0.3 thrust, drop Wi-Fi for ~2 s and restore it: AUTO-DESCENT
      appears, then control comes back.
- [ ] Armed for 5+ minutes with sticks streaming: no unexplained LINK failsafe.

## 4. Rate & attitude loops (phase 5, TETHERED, props on only if contained)

- [ ] Keep the dashboard's virtual sticks enabled (or any ~10 Hz `/control`
      sender) while armed — otherwise the 1 s link failsafe will disarm on you.
- [ ] Tethered hover in STAB: small roll/pitch offsets hold steady; oscillation
      → lower PID_RP_* by halves until calm, then restore gradually.
- [ ] Yaw direction check (first untethered hop): command `yaw +` (nose right).
      If the craft yaws left, flip `YAW_REVERSE`. This is the one sign that
      cannot be checked with props off — verify with 10 cm of altitude.
- [ ] Failsafe drill: arm (props off), kill Wi-Fi → failsafe within
      `CTRL_LINK_MS` (1 s): disarm at idle, descent then disarm with thrust up. Repeat with `/update` while armed → rejected
      with HTTP 409.
- [ ] Battery drill: set `BATT_CRIT` above actual voltage → disarm triggers;
      restore after test.

## 5. Altitude hold (phase 7, tethered)

- [ ] Hover manually ≥ 0.7 m, arm gates shown in telemetry (`baro.conf ≥ 0.4`),
      then `/control {"althold":true}`. Hold should stay within ±0.5 m.
- [ ] Nudge with `thrust` — override releases smoothly (0.5 s ramp, EXITING).
- [ ] Tilt > 25° or |vz| > 1 m/s → hold exits to manual, no thrust jump.

## 6. OTA (any time, disarmed)

- [ ] Dashboard → upload .bin → board reboots into new firmware.
- [ ] Same upload while armed → HTTP 409, no flash write.

## Standing rules

- Props off until phase 5 passes on a restrained rig.
- Every phase keeps a hardware kill path: pulling battery > any software path.
- Never test a PID tuner or autotune with props mounted.
