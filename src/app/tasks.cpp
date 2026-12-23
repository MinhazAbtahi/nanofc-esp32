// Scheduling core: flight task (fixed loop via esp_timer + task notification),
// comms task (Wi-Fi/WebSocket/UDP/CLI/MAVLink) and web task (HTTP). SPEC §10.
#include <Arduino.h>
#include "tasks.h"
#include "config.h"
#include "state.h"
#include "../hal/i2c_bus.h"
#include "../hal/pwm_out.h"
#include "../hal/adc_battery.h"
#include "../hal/status_led.h"
#include "../drivers/mpu6050.h"
#include "../drivers/bmp280.h"
#include "../estimation/attitude.h"
#include "../estimation/baro_altitude.h"
#include "../control/rate_ctrl.h"
#include "../control/attitude_ctrl.h"
#include "../control/altitude_ctrl.h"
#include "../control/failsafe.h"
#include "../control/descent.h"
#include "../control/autotune.h"
#include "../control/arming.h"
#include "../control/stick_gate.h"
#include "../control/mixer.h"
#include "../storage/params.h"
#include "../storage/calibration.h"
#include "../comms/comms_lock.h"
#include "../comms/web_server.h"
#include "../comms/ota.h"
#include "../comms/cli.h"
#include "../comms/mavlink.h"
#include "../comms/ws_server.h"
#include "../comms/udp_link.h"
#include "util.h"

#include <esp_timer.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <stdlib.h>

namespace fc {

// ---- Shared state (declared in state.h) ----
FlightState g_state;
ControlInput g_ctrl;
QueueHandle_t g_cmdQueue = nullptr;
volatile bool g_otaBusy = false;

// ---- Flight-task-owned modules ----
static I2cBus i2c;
static Mpu6050 mpu;
static Bmp280 bmp;
static PwmOut pwm;
static AdcBattery battery;
static AttitudeEstimator est;
static LandedDetector landedDet;
static RateCtrl rateCtrl;
static AttitudeCtrl attCtrl;
static AltitudeCtrl altCtrl;
static Mixer mixer;
static FailsafeMonitor failsafe;
static Arming arming;
static BaroAltitude baro;
static AutoDescent descent;       // link-loss controlled descent
static HoverEstimator hoverEst;   // hover thrust learned in flight, caps the descent
static StickGate stickGate;       // drops stick values sent for the previous mode
static RelayTuner tuner;          // relay auto-tuner (runs in the flight loop)
static NotchFilter notch[3];      // gyro notch, one biquad per axis
static bool s_notchOn = false;

// Auto-tuner guard rails: tuning needs enough thrust for torque authority and
// is aborted well before the craft can flip.
constexpr float kTuneMinThrust = 0.20f;
constexpr float kTuneTiltMax = 35.0f * DEG2RAD;

// ---- Comms-task-owned modules ----
static WebComms web;
static WsServer wsLink;    // port 81: browser/phone control + telemetry push
static UdpLink udpLink;    // port 4210: native-app control + telemetry
static Cli cli;
static MavlinkOut mavlink;
static StatusLed led;

static TaskHandle_t s_flightTask = nullptr;
static esp_timer_handle_t s_loopTimer = nullptr;

// ---- Flight-side scratch ----
static Vec3 s_accBiasG;            // from CAL_ACC_*
static Vec3 s_acc;                 // last full accel sample (bias-corrected), held between full reads
static bool s_imuPresent = false;  // detected at boot (g_state.imuOk reports live health)
static Vec3 s_gyr;                 // last good gyro sample [rad/s]
static uint32_t s_imuGoodMs = 0;   // time of the last good IMU sample
static float s_thrustCmd = 0;      // collective applied in the previous loop, before the idle floor (0 = disarmed)
static bool s_calibrating = false;
static float s_calSum[3] = {0, 0, 0};
static int s_calN = 0;
static uint32_t s_calStartMs = 0;
static uint8_t s_motTestIdx = 0;
static float s_motTestVal = 0;
static uint32_t s_motTestEndMs = 0;
static bool s_rebootPending = false;
static uint32_t s_rebootAtMs = 0;
static bool s_otaConfirmWait = false;
static uint32_t s_otaConfirmAtMs = 0;

// Loop statistics.
static float s_nominalUs = 1000.0f;  // timer period, fixed at boot
static float s_dtAvg = 0.001f;       // EMA of the (clamped) loop interval [s]
static float s_effHz = 1000.0f;      // rate the per-step constants are currently scaled for
static float s_jitterPeak = 0, s_bodyPeak = 0, s_bodyAvg = 0;
static float s_jitterWin = 0, s_bodyWin = 0;
static uint32_t s_missed = 0;
static float s_tImu = 0, s_tEst = 0, s_tCtl = 0, s_tPwm = 0;   // per-section EMAs [us]
static bool s_battSense = false;
static inline uint32_t nowUsRaw() { return (uint32_t)esp_timer_get_time(); }

// Outer-loop cache (Euler angles + attitude-controller output), refreshed every
// ATT_DECIM loops; trig is slow on this FPU-less core.
static float s_roll = 0, s_pitch = 0, s_yaw = 0;
static Vec3 s_rateT;

// Hand-off from the flight task to the comms task for anything that touches
// NVS: a flash commit can stall the CPU for tens of ms, which must never
// happen inside the 1 kHz loop (and not at all while armed).
static struct {
    volatile bool pending = false;
    float bias[3] = {0, 0, 0};
} s_calOut;
static volatile bool s_otaConfirmReq = false;

// Parameter values the hot loop needs, cached by applyControlParams() so the
// 1 kHz loop does no name lookups. Re-applied whenever Params::generation()
// changes (web /param, CLI, calibration), so parameter edits are live.
static uint32_t s_paramGen = 0;
static float s_thrIdle = 0.06f;
static float s_armThrMax = 0.05f;
static float s_iThrMin = 0.15f;
static bool s_altHoldEnabled = true;

static void applyControlParams() {
    Params& p = Params::instance();

    // Per-step weights/alphas are specified at REF_LOOP_HZ; rescale them to the
    // rate the loop really runs at so the response (time constants) stays put.
    auto A = [](float a) { return scaleAlpha(a, config::REF_LOOP_HZ, s_effHz); };

    AttitudeEstimator::Weights w;
    w.accWeight = A(p.f32("ACC_WEIGHT"));
    w.accWeightFly = A(p.f32("ACC_WEIGHT_FLY"));
    w.levelWeight = A(p.f32("LEVEL_WEIGHT"));
    w.rateAlpha = A(p.f32("RATE_LPF"));
    w.biasAlpha = A(p.f32("GYRO_BIAS_LPF"));
    est.configure(w);

    RateCtrl::Gains rg;
    rg.rpP = p.f32("PID_RP_P"); rg.rpI = p.f32("PID_RP_I"); rg.rpD = p.f32("PID_RP_D");
    rg.rpWindup = p.f32("PID_RP_WIND"); rg.rpDAlpha = A(p.f32("PID_RP_DLPF"));
    rg.yP = p.f32("PID_Y_P"); rg.yI = p.f32("PID_Y_I"); rg.yD = p.f32("PID_Y_D");
    rg.yWindup = p.f32("PID_Y_WIND"); rg.yDAlpha = A(p.f32("PID_Y_DLPF"));
    rateCtrl.configure(rg);

    AttitudeCtrl::Gains ag;
    ag.roll = p.f32("ATT_P_R");
    ag.pitch = p.f32("ATT_P_P");
    Vec3 maxRates{p.f32("MAX_RATE_R") * DEG2RAD, p.f32("MAX_RATE_P") * DEG2RAD,
                  p.f32("MAX_RATE_Y") * DEG2RAD};
    attCtrl.configure(ag, p.f32("TILT_MAX") * DEG2RAD, maxRates);

    AltitudeCtrl::Params ap;
    ap.kp = p.f32("ALT_KP"); ap.kv = p.f32("ALT_KV"); ap.ki = p.f32("ALT_KI");
    ap.vzMax = p.f32("ALT_VZ_MAX"); ap.confMin = p.f32("ALT_CONF_MIN");
    altCtrl.configure(ap);

    mixer.setYawReverse(p.u8("YAW_REVERSE") != 0);

    AutoDescent::Params dp;
    dp.durationS = p.f32("FS_DESC_S");
    dp.startFrac = p.f32("FS_DESC_FRAC");
    dp.idle = p.f32("THR_IDLE");
    descent.configure(dp);

    // Notch designed for the rate the loop really runs at (this function re-runs
    // when that rate changes). Inactive when 0 Hz or above ~0.45 * fs.
    float nHz = p.f32("GYRO_NOTCH_HZ");
    s_notchOn = nHz > 0 && nHz < 0.45f * s_effHz;
    for (auto& n : notch) {
        if (s_notchOn) n.design(s_effHz, nHz, p.f32("GYRO_NOTCH_Q"));
        else n.reset();
    }

    FailsafeMonitor::Params fp;
    fp.linkTimeoutMs = (uint32_t)p.f32("CTRL_LINK_MS");
    fp.imuFailLimit = p.u8("IMU_FAIL_N");
    fp.battLowV = p.f32("BATT_LOW");
    fp.battCritV = p.f32("BATT_CRIT");
    fp.tiltFailRad = p.f32("TILT_FAIL") * DEG2RAD;
    failsafe.configure(fp);

    LandedDetector::Params lp;
    lp.accTh = p.f32("LANDED_ACC_TH");
    lp.rateTh = p.f32("LANDED_RATE_TH") * DEG2RAD;
    landedDet.configure(lp);

    baro.setQnh((float)p.i32("BMP_QNH"));

    s_accBiasG = Vec3{p.f32("CAL_ACC_X"), p.f32("CAL_ACC_Y"), p.f32("CAL_ACC_Z")};

    // BATT_CELLS is a U8 parameter (reading it with f32() returned 0).
    battery.configure(p.f32("BATT_DIV"), p.f32("BATT_CAL"), p.u8("BATT_CELLS"));

    s_thrIdle = p.f32("THR_IDLE");
    s_armThrMax = p.f32("ARM_THR_MAX");
    s_iThrMin = p.f32("I_THR_MIN");
    s_altHoldEnabled = p.u8("ALT_HOLD") != 0;
    s_battSense = p.u8("BATT_SENSE") != 0;
}

static void startGyroCalib() {
    if (arming.armed() || !g_state.landed || !g_state.imuOk) return;
    s_calibrating = true;
    s_calSum[0] = s_calSum[1] = s_calSum[2] = 0;
    s_calN = 0;
    s_calStartMs = millis();
    Serial.println("cal: collecting gyro bias (2 s, keep still)...");
}

static void processCommands(uint32_t nowMs) {
    Command c;
    while (xQueueReceive(g_cmdQueue, &c, 0) == pdTRUE) {
        // Any command other than a (re)issued motor test cancels a running one
        // (BENCH_CHECKLIST: "any command cancels it").
        if (c.type != CmdType::MotorTest) s_motTestVal = 0;

        switch (c.type) {
            case CmdType::Arm: {
                uint8_t fs = failsafe.flags();
                Arming::Preconditions pc;
                pc.landed = g_state.landed;
                pc.imuOk = g_state.imuOk;
                pc.calibrated = g_state.calibrated;
                pc.failsafeActive = FailsafeMonitor::disarmFlags(fs) &&
                                    (fs & FailsafeMonitor::TILT) == 0;  // tilt handled via crash latch
                pc.crashFlag = arming.crashLatched();
                pc.otaPending = g_state.otaPending || g_otaBusy;
                pc.level = Arming::uprightLevel(s_acc.x, s_acc.y, s_acc.z,
                                                fmaxf(fabsf(s_roll), fabsf(s_pitch)));
                pc.outputsOk = g_state.outputsOk;
                // Thrust is read when the command is processed. /control commits
                // its thrust before queueing arm (web_server.h), so a combined
                // {"arm":true,"thrust":x} packet is judged on x.
                pc.throttleLow = g_ctrl.thrust <= s_armThrMax;
                Arming::Refusal r = arming.requestArm(pc);
                g_state.armRefusal = (uint8_t)r;
                if (r == Arming::Refusal::None) {
                    baro.captureBaseline();
                    altCtrl.reset();
                    Serial.println("arm ok");
                } else if (r == Arming::Refusal::OtaPending) {
                    Serial.printf("arm refused: OTA upload active or image unconfirmed (locked for %u s after boot)\n",
                                  (unsigned)(OtaSession::OTA_CONFIRM_MS / 1000));
                } else {
                    Serial.printf("arm refused: %s\n", Arming::refusalName(r));
                }
                break;
            }
            case CmdType::Disarm:
                arming.requestDisarm();
                g_state.altholdReq = false;
                altCtrl.reset();
                break;
            case CmdType::SetMode:
                if (g_state.mode != c.mode) {
                    rateCtrl.reset();
                    stickGate.onModeChange(g_state.mode, c.mode, nowMs);
                    if (c.mode != FlightMode::Stab) {
                        g_state.altholdReq = false;
                        altCtrl.reset();
                    }
                    g_state.mode = c.mode;
                }
                break;
            case CmdType::MotorTest:
                if (!arming.armed() && !s_calibrating && !g_otaBusy) {
                    s_motTestIdx = c.idx % 4;
                    s_motTestVal = clampf(c.value, 0.0f, 1.0f);
                    s_motTestEndMs = nowMs + 2000;
                }
                break;
            case CmdType::MotorTestOff:
                break;  // already cancelled above
            case CmdType::CalibGyro:
                startGyroCalib();
                break;
            case CmdType::ToggleAltHold:
                g_state.altholdReq = !g_state.altholdReq;
                break;
            case CmdType::SetAltHold:
                g_state.altholdReq = c.value > 0.5f;
                break;
            case CmdType::ClearCrash:
                arming.clearCrash();
                break;
            case CmdType::TuneStart: {
                RelayTuner::Config tc;
                tc.amp = clampf(c.value, 0.01f, 0.25f);
                RelayTuner::Reason why = RelayTuner::Reason::None;
                if (!arming.armed()) why = RelayTuner::Reason::Disarmed;
                else if (descent.active()) why = RelayTuner::Reason::Failsafe;
                else if (g_state.mode == FlightMode::Raw) why = RelayTuner::Reason::BadMode;
                else if (g_ctrl.thrust < kTuneMinThrust) why = RelayTuner::Reason::LowThrust;
                g_state.tuneAxis = c.idx % 3;
                g_state.tuneCycles = 0;
                g_state.tuneKu = g_state.tuneTu = g_state.tuneAmp = 0;
                g_state.tuneKp = g_state.tuneKi = g_state.tuneKd = 0;
                if (why != RelayTuner::Reason::None) {
                    g_state.tuneReason = (uint8_t)why;
                    g_state.tuneState = (uint8_t)RelayTuner::State::Aborted;
                    Serial.printf("tune refused: %s\n", RelayTuner::reasonName(why));
                } else {
                    g_state.altholdReq = false;
                    altCtrl.reset();
                    tuner.start(tc, c.idx % 3);
                    rateCtrl.resetAxis(c.idx % 3);
                    g_state.tuneReason = 0;
                    g_state.tuneState = (uint8_t)RelayTuner::State::Running;
                    Serial.printf("tune: axis %u amp %.3f started\n", (unsigned)(c.idx % 3), (double)tc.amp);
                }
                break;
            }
            case CmdType::TuneStop:
                tuner.abort(RelayTuner::Reason::UserStop);
                break;
            case CmdType::Reboot:
                arming.requestDisarm();
                s_rebootPending = true;
                s_rebootAtMs = nowMs + 300;
                break;
        }
    }
}

static void flightLoopOnce(uint32_t nowUs, uint32_t nowMs) {
    static uint32_t lastUs = 0;
    static uint32_t lastBaroMs = 0, lastPubMs = 0, lastRateChkMs = 0, lastImuInitMs = 0;
    static uint32_t loopCount = 0;
    static bool havePrev = false;

    // Live parameter changes: re-apply when the registry generation moved.
    uint32_t gen = Params::instance().generation();
    if (gen != s_paramGen) {
        s_paramGen = gen;
        applyControlParams();
    }

    float rawDtUs = havePrev ? (float)(uint32_t)(nowUs - lastUs) : s_nominalUs;
    havePrev = true;
    lastUs = nowUs;
    float dt = rawDtUs * 1e-6f;
    if (dt < 0.0002f) dt = 0.0002f;
    if (dt > 0.005f) dt = 0.005f;

    // Loop-rate statistics. The rate is 1/mean(dt) (not the mean of 1/dt, which
    // overstates it under jitter). Jitter uses the unclamped interval so long
    // stalls are visible.
    s_dtAvg += 0.01f * (dt - s_dtAvg);
    float jitter = fabsf(rawDtUs - s_nominalUs);
    if (jitter > s_jitterWin) s_jitterWin = jitter;

    // Slow loop (or a LOOP_RATE_HZ change): rescale the per-step constants to the
    // rate we are really running at. Only while disarmed, never mid-flight.
    if (nowMs - lastRateChkMs >= 250) {
        lastRateChkMs = nowMs;
        float meas = 1.0f / s_dtAvg;
        if (!arming.armed() && fabsf(meas - s_effHz) > 0.1f * s_effHz) {
            s_effHz = meas;
            applyControlParams();
        }
    }

    const uint32_t tA = nowUsRaw();

    // ---- Estimator ----
    // Gyro every loop; the 14-byte accel+gyro burst only every ACC_DECIM-th
    // loop (accel is a slow correction signal; the last sample is held). After a
    // bad read only full frames count, since only those can be validated.
    // Dropouts of a few loops reuse the last rate; beyond that assume no
    // rotation (raw = bias) until the failsafe acts.
    Vec3 gyrRad = est.bias();
    bool imuOk = false;
    if (s_imuPresent) {
        Mpu6050::Data imu;
        bool full = (loopCount % config::ACC_DECIM) == 0 || mpu.failStreak() > 0;
        if (full ? mpu.read(imu) : mpu.readGyro(imu)) {
            imuOk = true;
            if (full) s_acc = imu.accG + s_accBiasG;
            s_gyr = gyrRad = imu.gyrDps * DEG2RAD;
            s_imuGoodMs = nowMs;
        } else if (mpu.failStreak() <= 5) {
            gyrRad = s_gyr;
        }
    }
    // Missing or misbehaving IMU: re-initialise it, on the ground only.
    if (!arming.armed() && !s_calibrating && (!s_imuPresent || mpu.failStreak() >= 3) &&
        nowMs - lastImuInitMs >= 1000) {
        lastImuInitMs = nowMs;
        if (mpu.begin(i2c)) s_imuPresent = true;
    }
    g_state.imuOk = s_imuPresent && mpu.failStreak() < 3;   // live health, not a boot snapshot
    const uint32_t tB = nowUsRaw();
    Vec3 acc = s_acc;
    Vec3 gyrEst = gyrRad;
    if (imuOk && s_notchOn) {
        gyrEst.x = notch[0].step(gyrRad.x);
        gyrEst.y = notch[1].step(gyrRad.y);
        gyrEst.z = notch[2].step(gyrRad.z);
    }
    est.step(gyrEst, acc, dt, g_state.landed, arming.armed());
    g_state.landed = landedDet.step(acc, est.rates(), dt);

    // ---- Gyro calibration capture ----
    if (s_calibrating) {
        if (!g_state.landed || arming.armed() || !g_state.imuOk) {
            s_calibrating = false;
            Serial.println("cal: aborted (moved, armed or imu fault)");
        } else if (imuOk) {
            s_calSum[0] += gyrRad.x; s_calSum[1] += gyrRad.y; s_calSum[2] += gyrRad.z;
            s_calN++;
            if (nowMs - s_calStartMs >= 2000 && s_calN > 0 &&
                !__atomic_load_n(&s_calOut.pending, __ATOMIC_ACQUIRE)) {
                Vec3 b{s_calSum[0] / s_calN, s_calSum[1] / s_calN, s_calSum[2] / s_calN};
                est.setBias(b);
                // Persisted by the comms task (NVS commit stalls the CPU).
                s_calOut.bias[0] = b.x; s_calOut.bias[1] = b.y; s_calOut.bias[2] = b.z;
                __atomic_store_n(&s_calOut.pending, true, __ATOMIC_RELEASE);  // publish after the data
                g_state.calibrated = true;
                s_calibrating = false;
                Serial.printf("cal: bias %.4f %.4f %.4f rad/s\n", b.x, b.y, b.z);
            }
        }
    }

    const uint32_t tC = nowUsRaw();

    // ---- Commands ----
    processCommands(nowMs);

    // ---- Outer loop: Euler angles + attitude controller, every ATT_DECIM loops ----
    // During a link-loss descent the sticks are ignored: level, no yaw.
    FlightMode mode = descent.active() ? FlightMode::Stab : g_state.mode;
    const Vec3 stick = descent.active()
        ? Vec3{}
        : stickGate.filter(mode, Vec3{g_ctrl.roll, g_ctrl.pitch, g_ctrl.yaw}, nowMs);
    if (loopCount % config::ATT_DECIM == 0) {
        est.euler(s_roll, s_pitch, s_yaw);
        if (mode == FlightMode::Stab || mode == FlightMode::Auto) {
            Vec3 angT{stick.x * DEG2RAD, stick.y * DEG2RAD, 0};
            s_rateT = attCtrl.stepAngles(s_roll, s_pitch, angT, stick.z * DEG2RAD);
        }
    }

    // ---- Failsafe ----
    FailsafeMonitor::Input fi;
    fi.armed = arming.armed();
    fi.flying = arming.armed() && !g_state.landed;
    fi.controlAgeMs = g_ctrl.everReceived ? ageMs(nowMs, g_ctrl.lastMs) : 0xFFFFFFFF / 2;
    fi.imuFailStreak = mpu.failStreak();
    fi.imuAgeMs = nowMs - s_imuGoodMs;
    fi.cellVoltage = (s_battSense && battery.valid()) ? battery.cellV() : 4.0f;  // unknown = no fault
    fi.tilt = fmaxf(fabsf(s_roll), fabsf(s_pitch));
    uint8_t fsFlags = failsafe.update(fi, dt);
    if (fsFlags & FailsafeMonitor::TILT) arming.latchCrash();
    if (arming.armed()) {
        bool disarm = false;
        if (FailsafeMonitor::hardFlags(fsFlags)) {
            disarm = true;                      // IMU / critical battery / crash: cut now
        } else if (descent.active()) {
            if (descent.finished()) {
                disarm = true;                  // ramp done: stop the motors
            } else if (descent.resume(fi.controlAgeMs <= 250 && g_state.mode != FlightMode::Raw,
                                      g_ctrl.thrust, s_iThrMin, dt)) {
                descent.reset();
                Serial.println("failsafe: link back, pilot has control");
            }
        } else if (fsFlags & FailsafeMonitor::LINK) {
            // Link lost. If we were really flying (thrust above the hover-ish
            // floor, link had been up) level off and sink instead of dropping.
            // Uses the thrust really applied, which altitude hold may have set.
            if (descent.shouldDescend(g_ctrl.everReceived, s_thrustCmd, s_iThrMin, g_state.imuOk)) {
                descent.start(s_thrustCmd, hoverEst.value(), s_iThrMin);
                s_rateT = Vec3{};
                g_state.altholdReq = false;
                altCtrl.reset();
                Serial.printf("failsafe: link lost, controlled descent from thrust %.2f (hover %.2f)\n",
                              (double)s_thrustCmd, (double)hoverEst.value());
            } else {
                disarm = true;
            }
        }
        if (disarm) {
            arming.requestDisarm();
            g_state.altholdReq = false;
            altCtrl.reset();
            descent.reset();
            Serial.printf("failsafe disarm flags=0x%02X\n", fsFlags);
        }
    }
    if (!arming.armed()) descent.reset();
    const bool desc = descent.active();
    if (desc) {
        fsFlags |= FailsafeMonitor::DESCEND;
        mode = FlightMode::Stab;
    }

    // ---- Control ----
    Vec3 torque;
    float thrust = desc ? descent.step(dt) : g_ctrl.thrust;

    // Auto-tuner guard rails (checked every loop while it runs).
    if (tuner.running()) {
        RelayTuner::Reason why = RelayTuner::Reason::None;
        if (!arming.armed()) why = RelayTuner::Reason::Disarmed;
        else if (desc) why = RelayTuner::Reason::Failsafe;
        else if (mode == FlightMode::Raw) why = RelayTuner::Reason::BadMode;
        else if (thrust < kTuneMinThrust) why = RelayTuner::Reason::LowThrust;
        else if (fi.tilt > kTuneTiltMax) why = RelayTuner::Reason::Tilt;
        if (why != RelayTuner::Reason::None) tuner.abort(why);
    }

    // Baro freshness clock: runs every loop, with or without new samples.
    baro.tick(nowMs);

    // Altitude hold first (STAB only, feature-gated): it can only change
    // thrust, and the rate loop's integrator gate below needs the final value.
    if (mode == FlightMode::Stab && s_altHoldEnabled && !desc && !tuner.running()) {
        AltitudeCtrl::Gates g;
        g.baroReady = g_state.baroOk && baro.ready();
        g.conf = baro.confidence();
        g.armed = arming.armed();
        g.stabMode = true;
        g.landed = g_state.landed;
        g.agl = baro.agl();
        g.tilt = fi.tilt;
        g.vz = baro.climbRate();
        g.attValid = imuOk;
        float ov = altCtrl.update(g, g_state.altholdReq, thrust, dt);
        if (ov > 0) thrust = ov;
    } else if (altCtrl.state() != AltitudeCtrl::State::Idle) {
        altCtrl.reset();
    }

    // Rate-loop integrators run only while armed with real thrust. Disarmed,
    // or armed at idle on the ground, they are held at zero so a slightly
    // unlevel pad or gyro offset cannot wind up torque that flips the craft
    // on takeoff. (Not gated on `landed`: the landed detector can also read
    // true in a steady hover, which would starve the I-term in flight.)
    rateCtrl.setIntegratorActive(arming.armed() && thrust >= s_iThrMin);

    if (mode == FlightMode::Raw) {
        torque = stick;  // -1..1 torque
        s_rateT = Vec3{};
    } else {
        if (mode == FlightMode::Acro) {
            s_rateT = stick * DEG2RAD;
        }  // STAB / AUTO: s_rateT comes from the outer loop above
        torque = rateCtrl.step(s_rateT, est.rates(), dt);
    }

    // Relay auto-tuner: replaces the torque on the tuned axis with the relay.
    if (tuner.running()) {
        const int ax = tuner.axis();
        const Vec3 rr = est.rates();
        (&torque.x)[ax] = tuner.step((&rr.x)[ax], dt);
    }
    if (!tuner.running() && g_state.tuneState == (uint8_t)RelayTuner::State::Running) {
        // Just ended (done or aborted): publish, and drop the wound-up I-term.
        rateCtrl.resetAxis(tuner.axis());
        g_state.tuneReason = (uint8_t)tuner.reason();
        if (tuner.state() == RelayTuner::State::Done) {
            const RelayTuner::Result& tr = tuner.result();
            g_state.tuneKu = tr.ku; g_state.tuneTu = tr.tu; g_state.tuneAmp = tr.amp;
            g_state.tuneKp = tr.kp; g_state.tuneKi = tr.ki; g_state.tuneKd = tr.kd;
            Serial.printf("tune: done Ku=%.3f Tu=%.4f s -> P=%.4f I=%.4f D=%.5f\n",
                          (double)tr.ku, (double)tr.tu, (double)tr.kp, (double)tr.ki, (double)tr.kd);
        } else {
            Serial.printf("tune: aborted (%s)\n", RelayTuner::reasonName(tuner.reason()));
        }
        g_state.tuneState = (uint8_t)tuner.state();
    }

    // ---- Mixer / outputs ----
    float mot[4] = {0, 0, 0, 0};
    if (arming.armed()) {
        s_thrustCmd = thrust;
        mixer.mix(fmaxf(thrust, s_thrIdle), torque, mot);
        if (!desc) hoverEst.step(s_thrustCmd, -acc.z, dt);
    } else if (s_motTestVal > 0 && !s_calibrating) {
        if (timeReached(nowMs, s_motTestEndMs)) {
            s_motTestVal = 0;
        } else {
            mot[s_motTestIdx] = s_motTestVal;  // motor test only while disarmed
        }
    }
    if (!arming.armed()) { s_thrustCmd = 0; hoverEst.reset(); }
    const uint32_t tD = nowUsRaw();
    for (int i = 0; i < 4; i++) pwm.write(i, mot[i]);
    const uint32_t tE = nowUsRaw();
    s_tImu += 0.01f * ((float)(tB - tA) - s_tImu);
    s_tEst += 0.01f * ((float)(tC - tB) - s_tEst);
    s_tCtl += 0.01f * ((float)(tD - tC) - s_tCtl);
    s_tPwm += 0.01f * ((float)(tE - tD) - s_tPwm);

    // ---- Slow sensors ----
    // BMP280 makes ~13 samples/s; poll faster than that and drop duplicates
    // (Bmp280::read returns false unless the conversion is new).
    if (g_state.baroOk && nowMs - lastBaroMs >= config::BARO_POLL_MS) {
        lastBaroMs = nowMs;
        float pa, tc;
        if (bmp.read(pa, tc)) baro.feed(pa, nowMs);
    }
    // (battery ADC sampling lives in the comms task: a blocking ADC read does
    //  not belong in the 1 kHz path.)

    // ---- OTA confirmation: healthy loop ran for the confirm window ----
    if (g_state.otaPending && s_otaConfirmWait && timeReached(nowMs, s_otaConfirmAtMs)) {
        s_otaConfirmWait = false;
        g_state.otaPending = false;
        s_otaConfirmReq = true;   // comms task clears the NVS latch
        Serial.println("ota: image confirmed healthy, arming unlocked");
    }

    // ---- Publish state ----
    g_state.armed = arming.armed();
    g_state.failsafeFlags = fsFlags;
    g_state.descending = desc;
    if (tuner.running()) g_state.tuneCycles = (uint8_t)tuner.cycles();
    g_state.altHoldState = (uint8_t)altCtrl.state();
    g_state.uptimeMs = nowMs;
    g_state.linkAgeMs = g_ctrl.everReceived ? ageMs(nowMs, g_ctrl.lastMs) : 0;
    for (int i = 0; i < 4; i++) g_state.motors[i] = pwm.commanded(i);

    // Float-heavy telemetry fields are only consumed at ~20 Hz: publish at 100 Hz.
    if (nowMs - lastPubMs >= config::STATE_PUBLISH_MS) {
        lastPubMs = nowMs;
        g_state.roll = s_roll * RAD2DEG;
        g_state.pitch = s_pitch * RAD2DEG;
        g_state.yaw = wrapPi(s_yaw) * RAD2DEG;
        g_state.qw = est.quat().w; g_state.qx = est.quat().x;
        g_state.qy = est.quat().y; g_state.qz = est.quat().z;
        Vec3 r = est.rates() * RAD2DEG;
        Vec3 rtv = s_rateT * RAD2DEG;
        float* rr = &r.x;
        float* rtt = &rtv.x;
        float* gg = &gyrRad.x;
        float* aa = &acc.x;
        for (int i = 0; i < 3; i++) {
            g_state.rates[i] = rr[i];
            g_state.ratesTarget[i] = rtt[i];
            g_state.gyro[i] = gg[i] * RAD2DEG;
            g_state.acc[i] = aa[i];
        }
        g_state.voltage = (s_battSense && battery.valid()) ? battery.packV() : 0.0f;
        g_state.agl = baro.agl();
        g_state.vz = baro.climbRate();
        g_state.baroConf = baro.confidence();

        // Peak-hold with decay so a 20 Hz reader still sees short spikes.
        s_jitterPeak = fmaxf(s_jitterPeak * 0.98f, s_jitterWin);
        s_bodyPeak = fmaxf(s_bodyPeak * 0.98f, s_bodyWin);
        s_jitterWin = 0;
        s_bodyWin = 0;
        g_state.loopRate = 1.0f / s_dtAvg;
        g_state.jitterUs = s_jitterPeak;
        g_state.loopBodyUs = s_bodyAvg;
        g_state.loopBodyMaxUs = s_bodyPeak;
        g_state.missedTicks = s_missed;
        g_state.tImuUs = s_tImu; g_state.tEstUs = s_tEst;
        g_state.tCtlUs = s_tCtl; g_state.tPwmUs = s_tPwm;
    }

    loopCount++;

    // Reboot request.
    if (s_rebootPending && timeReached(nowMs, s_rebootAtMs)) esp_restart();
}

static void flightTask(void*) {
    // The loop timer period is fixed at boot; LOOP_RATE_HZ changes need a reboot.
    int32_t hz = Params::instance().i32("LOOP_RATE_HZ");
    if (hz < 100) hz = 100;
    s_nominalUs = 1000000.0f / (float)hz;
    s_dtAvg = s_nominalUs * 1e-6f;
    s_effHz = (float)hz;
    s_acc = Vec3{0, 0, 0};
    s_paramGen = Params::instance().generation();
    applyControlParams();
    Calibration::loadInto(est);
    {
        Params& p = Params::instance();
        g_state.calibrated = fabsf(p.f32("CAL_GYR_X")) + fabsf(p.f32("CAL_GYR_Y")) +
                             fabsf(p.f32("CAL_GYR_Z")) > 0.0f;
    }

    // Watchdog: subscribe this task to the TWDT so a hung flight loop (I2C
    // lock-up, stuck loop) reboots instead of silently freezing with motors in
    // their last command. The Arduino core already initialises the TWDT with a
    // 5 s timeout, in which case esp_task_wdt_init() would fail and the long
    // default would stand; reconfigure it instead and check the result.
    esp_task_wdt_config_t wcfg = {};
    wcfg.timeout_ms = config::FLIGHT_WDT_MS;
    wcfg.idle_core_mask = 0;      // only the flight task is watched
    wcfg.trigger_panic = true;
    esp_err_t we = esp_task_wdt_reconfigure(&wcfg);
    if (we == ESP_ERR_INVALID_STATE) we = esp_task_wdt_init(&wcfg);   // not running yet
    if (we != ESP_OK) Serial.printf("wdt: configure failed (%d): default timeout in effect\n", (int)we);
    we = esp_task_wdt_add(nullptr);
    if (we != ESP_OK) Serial.printf("wdt: flight task not subscribed (%d)\n", (int)we);

    // Unconfirmed OTA image: keep arming locked until the loop ran healthy
    // for the confirm window (motors/motor-test remain available on the bench).
    if (OtaSession::pendingFlag()) {
        g_state.otaPending = true;
        s_otaConfirmWait = true;
        s_otaConfirmAtMs = millis() + OtaSession::OTA_CONFIRM_MS;
        Serial.println("ota: unconfirmed image, arming locked for 30 s");
    }

    // esp_timer callbacks run in the esp_timer task (not an ISR), so use the
    // task-context notify call.
    esp_timer_create_args_t targs = {};
    targs.callback = [](void*) { xTaskNotifyGive(s_flightTask); };
    targs.name = "loop";
    esp_timer_create(&targs, &s_loopTimer);
    esp_timer_start_periodic(s_loopTimer, (uint64_t)s_nominalUs);

    uint32_t wdtDiv = 0;
    for (;;) {
        // The notification value counts timer ticks since the last take; a
        // value > 1 means the previous iteration overran and ticks collapsed.
        uint32_t ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (ticks > 1) s_missed += ticks - 1;

        // Same time base as millis() (comms side). micros()/1000 would wrap
        // every 71.6 min and break link-age comparisons against millis().
        int64_t t = esp_timer_get_time();
        uint32_t nowUs = (uint32_t)t;
        uint32_t nowMs = (uint32_t)(t / 1000);
        flightLoopOnce(nowUs, nowMs);

        float body = (float)(uint32_t)((uint32_t)esp_timer_get_time() - nowUs);
        s_bodyAvg += 0.01f * (body - s_bodyAvg);
        if (body > s_bodyWin) s_bodyWin = body;

        if ((++wdtDiv & 7) == 0) esp_task_wdt_reset();
    }
}

// HTTP in its own task, below the comms task: see comms_lock.h.
static void webTask(void*) {
    for (;;) {
        web.poll();
        delay(2);
    }
}

static void commsTask(void*) {
    web.begin();
    xTaskCreate(webTask, "web", 12288, nullptr, 1, nullptr);
    wsLink.begin();
    udpLink.begin();
    mavlink.begin(Params::instance().u8("MAV_ENABLE") != 0);
    Params& p = Params::instance();
    uint32_t lastSaveMs = 0, lastBattMs = 0;
    bool battStarted = false;

    for (;;) {
        uint32_t nowMs;
        {
            CommsGuard g;
            nowMs = millis();   // after the wait for the lock, not before
            wsLink.poll(nowMs);
            udpLink.poll(nowMs);
            cli.poll();
        }
        if (p.u8("MAV_ENABLE")) mavlink.poll(nowMs);

        if (nowMs - lastBattMs >= 50 && p.u8("BATT_SENSE")) {
            lastBattMs = nowMs;
            if (!battStarted) { battery.begin(config::PIN_BAT_ADC); battStarted = true; }
            battery.sample();
        }

        // All NVS commits happen here, and never while armed: a flash write
        // stalls the CPU (and with it the flight loop) for tens of ms.
        if (!g_state.armed) {
            CommsGuard g;
            if (__atomic_load_n(&s_calOut.pending, __ATOMIC_ACQUIRE)) {
                p.setF32("CAL_GYR_X", s_calOut.bias[0]);
                p.setF32("CAL_GYR_Y", s_calOut.bias[1]);
                p.setF32("CAL_GYR_Z", s_calOut.bias[2]);
                p.save();
                __atomic_store_n(&s_calOut.pending, false, __ATOMIC_RELEASE);
            }
            if (s_otaConfirmReq) {
                OtaSession::setPendingFlag(false);
                s_otaConfirmReq = false;
            }
            if (p.dirty() && nowMs - lastSaveMs >= 2000) {
                lastSaveMs = nowMs;
                p.save();
            }
        }

        // LED pattern: failsafe > armed > AP provisioning > heartbeat.
        if (g_state.failsafeFlags) led.setPattern(StatusLed::Pattern::Failsafe);
        else if (g_state.armed) led.setPattern(StatusLed::Pattern::Armed);
        else if (WiFi.getMode() & WIFI_MODE_AP) led.setPattern(StatusLed::Pattern::ApProvision);
        else led.setPattern(StatusLed::Pattern::Heartbeat);
        led.update(nowMs);

        delay(2);
    }
}

bool i2cProbe(uint8_t addr) { return i2c.probe(addr); }
bool i2cReadReg(uint8_t addr, uint8_t reg, uint8_t& value) { return i2c.readRegs(addr, reg, &value, 1); }

void startTasks() {
    // Hardware bring-up (single ownership of every instance).
    Params& p = Params::instance();
    if (i2c.begin(config::PIN_I2C_SDA, config::PIN_I2C_SCL, config::I2C_HZ)) {
        for (int i = 0; i < 3 && !s_imuPresent; i++) s_imuPresent = mpu.begin(i2c);
        g_state.imuOk = s_imuPresent;
        g_state.baroOk = bmp.begin(i2c);
    }
    Serial.printf("imu_ok=%d baro_ok=%d\n", g_state.imuOk, g_state.baroOk);

    // LEDC derives its counter from an 80 MHz clock: freq * 2^bits must fit.
    uint32_t pwmFreq = (uint32_t)p.i32("PWM_FREQ");
    uint8_t pwmRes = pwmMaxResolution(pwmFreq, p.u8("PWM_RES"));
    if (pwmRes != p.u8("PWM_RES"))
        Serial.printf("pwm: %u-bit @ %u Hz not possible, using %u bits\n",
                      (unsigned)p.u8("PWM_RES"), (unsigned)pwmFreq, (unsigned)pwmRes);
    g_state.outputsOk = pwm.begin(config::PIN_MOTOR, pwmFreq, pwmRes, p.u8("PWM_INVERT") != 0);
    if (!g_state.outputsOk)
        Serial.println("pwm: ledcAttach FAILED - arming locked (check PWM_FREQ / PWM_RES)");

    // Battery ADC is started lazily by the comms task once BATT_SENSE is enabled.
    led.begin(config::PIN_STATUS_LED, config::LED_ACTIVE_LOW);

    g_cmdQueue = xQueueCreate(16, sizeof(Command));
    commsMutex() = xSemaphoreCreateMutex();
    xTaskCreate(flightTask, "flight", 8192, nullptr, 10, &s_flightTask);
    xTaskCreate(commsTask, "comms", 16384, nullptr, 2, nullptr);
}

}  // namespace fc
