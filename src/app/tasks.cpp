// Scheduling core: flight task (fixed loop via esp_timer + task notification)
// and comms task (Wi-Fi/HTTP/CLI/MAVLink). SPEC §10.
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
#include "../control/arming.h"
#include "../control/mixer.h"
#include "../storage/params.h"
#include "../storage/calibration.h"
#include "../comms/web_server.h"
#include "../comms/ota.h"
#include "../comms/cli.h"
#include "../comms/mavlink.h"
#include "../comms/ws_server.h"
#include "../comms/udp_link.h"

#include <esp_timer.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <stdlib.h>

namespace fc {

// ---- Shared state (declared in state.h) ----
FlightState g_state;
ControlInput g_ctrl;
QueueHandle_t g_cmdQueue = nullptr;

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
static bool s_calibrating = false;
static float s_calSum[3] = {0, 0, 0};
static int s_calN = 0;
static uint32_t s_calStartMs = 0;
static uint8_t s_motTestIdx = 0;
static float s_motTestVal = 0;
static uint32_t s_motTestEndMs = 0;
static uint32_t s_rebootAtMs = 0;
static uint32_t s_otaConfirmAtMs = 0;
static float s_loopRate = 0;
static float s_jitterMaxUs = 0;
static float s_nominalUs = 1000.0f;  // timer period, fixed at boot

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

    AttitudeEstimator::Weights w;
    w.accWeight = p.f32("ACC_WEIGHT");
    w.levelWeight = p.f32("LEVEL_WEIGHT");
    w.rateAlpha = p.f32("RATE_LPF");
    w.biasAlpha = p.f32("GYRO_BIAS_LPF");
    est.configure(w);

    RateCtrl::Gains rg;
    rg.rpP = p.f32("PID_RP_P"); rg.rpI = p.f32("PID_RP_I"); rg.rpD = p.f32("PID_RP_D");
    rg.rpWindup = p.f32("PID_RP_WIND"); rg.rpDAlpha = p.f32("PID_RP_DLPF");
    rg.yP = p.f32("PID_Y_P"); rg.yI = p.f32("PID_Y_I"); rg.yD = p.f32("PID_Y_D");
    rg.yWindup = p.f32("PID_Y_WIND"); rg.yDAlpha = p.f32("PID_Y_DLPF");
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
                pc.otaPending = g_state.otaPending;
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
                    Serial.printf("arm refused: unconfirmed OTA image (armed locked for %u s)\n",
                                  (unsigned)(OtaSession::OTA_CONFIRM_MS / 1000));
                } else {
                    Serial.printf("arm refused: %s\n", Arming::refusalName(r));
                }
                break;
            }
            case CmdType::Disarm:
                arming.requestDisarm();
                g_ctrl.altholdReq = false;
                altCtrl.reset();
                break;
            case CmdType::SetMode:
                if (g_ctrl.mode != c.mode) {
                    rateCtrl.reset();
                    if (c.mode != FlightMode::Stab) {
                        g_ctrl.altholdReq = false;
                        altCtrl.reset();
                    }
                    g_ctrl.mode = c.mode;
                    g_ctrl.lastMs = nowMs;
                }
                break;
            case CmdType::MotorTest:
                if (!arming.armed() && !s_calibrating) {
                    s_motTestIdx = c.idx % 4;
                    s_motTestVal = clampf(c.value, 0.0f, 1.0f);
                    s_motTestEndMs = nowMs + 2000;
                }
                break;
            case CmdType::MotorTestOff:
                s_motTestVal = 0;
                break;
            case CmdType::CalibGyro:
                startGyroCalib();
                break;
            case CmdType::ToggleAltHold:
                g_ctrl.altholdReq = !g_ctrl.altholdReq;
                break;
            case CmdType::ClearCrash:
                arming.clearCrash();
                break;
            case CmdType::Reboot:
                arming.requestDisarm();
                s_rebootAtMs = nowMs + 300;
                break;
        }
    }
}

static void flightLoopOnce(uint32_t nowUs, uint32_t nowMs) {
    static uint32_t lastUs = 0;
    static uint32_t lastBaroMs = 0, lastBatteryMs = 0;

    // Live parameter changes: re-apply when the registry generation moved.
    uint32_t gen = Params::instance().generation();
    if (gen != s_paramGen) {
        s_paramGen = gen;
        applyControlParams();
    }

    float rawDtUs = (lastUs == 0) ? s_nominalUs : (float)(nowUs - lastUs);
    lastUs = nowUs;
    float dt = rawDtUs * 1e-6f;
    if (dt < 0.0002f) dt = 0.0002f;
    if (dt > 0.005f) dt = 0.005f;

    // Loop-rate statistics: EMA of loop rate + worst jitter vs nominal period
    // (jitter uses the unclamped interval so long stalls are visible).
    float rate = 1.0f / dt;
    s_loopRate = (s_loopRate < 1.0f) ? rate : s_loopRate + 0.01f * (rate - s_loopRate);
    float jitter = fabsf(rawDtUs - s_nominalUs);
    if (jitter > s_jitterMaxUs) s_jitterMaxUs = jitter;

    // ---- Estimator ----
    Mpu6050::Data imu;
    Vec3 acc = s_accBiasG, gyrRad;
    bool imuOk = false;
    if (g_state.imuOk && mpu.read(imu)) {
        imuOk = true;
        acc = imu.accG + s_accBiasG;
        gyrRad = imu.gyrDps * DEG2RAD;
    }
    if (!imuOk) {
        // estimator holds; failsafe handles the failure count below
    }
    est.step(gyrRad, acc, dt, g_state.landed);
    g_state.landed = landedDet.step(acc, est.rates(), dt);

    // ---- Gyro calibration capture ----
    if (s_calibrating) {
        if (!g_state.landed || arming.armed()) {
            s_calibrating = false;
            Serial.println("cal: aborted (moved or armed)");
        } else {
            s_calSum[0] += gyrRad.x; s_calSum[1] += gyrRad.y; s_calSum[2] += gyrRad.z;
            s_calN++;
            if (nowMs - s_calStartMs >= 2000 && s_calN > 0) {
                Vec3 b{s_calSum[0] / s_calN, s_calSum[1] / s_calN, s_calSum[2] / s_calN};
                est.setBias(b);
                Params& p = Params::instance();
                p.setF32("CAL_GYR_X", b.x);
                p.setF32("CAL_GYR_Y", b.y);
                p.setF32("CAL_GYR_Z", b.z);
                p.save();
                g_state.calibrated = true;
                s_calibrating = false;
                Serial.printf("cal: bias %.4f %.4f %.4f rad/s\n", b.x, b.y, b.z);
            }
        }
    }

    // ---- Commands ----
    processCommands(nowMs);

    // ---- Failsafe ----
    FailsafeMonitor::Input fi;
    fi.armed = arming.armed();
    fi.flying = arming.armed() && !g_state.landed;
    fi.controlAgeMs = g_ctrl.everReceived ? nowMs - g_ctrl.lastMs : 0xFFFFFFFF / 2;
    fi.imuFailStreak = mpu.failStreak();
    fi.cellVoltage = battery.valid() ? battery.cellV() : 4.0f;  // unknown = no fault
    float rollR, pitchR, yawR;
    est.euler(rollR, pitchR, yawR);
    fi.tilt = fmaxf(fabsf(rollR), fabsf(pitchR));
    uint8_t fsFlags = failsafe.update(fi, dt);
    if (fsFlags & FailsafeMonitor::TILT) arming.latchCrash();
    if (arming.armed() && FailsafeMonitor::disarmFlags(fsFlags)) {
        arming.requestDisarm();
        g_ctrl.altholdReq = false;
        altCtrl.reset();
        Serial.printf("failsafe disarm flags=0x%02X\n", fsFlags);
    }

    // ---- Control ----
    FlightMode mode = g_ctrl.mode;
    Vec3 torque;
    Vec3 rateT;  // published to telemetry
    float thrust = g_ctrl.thrust;

    // Altitude hold first (STAB only, feature-gated): it can only change
    // thrust, and the rate loop's integrator gate below needs the final value.
    if (mode == FlightMode::Stab && s_altHoldEnabled) {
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
        float ov = altCtrl.update(g, g_ctrl.altholdReq, thrust, dt);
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
        torque = Vec3{g_ctrl.roll, g_ctrl.pitch, g_ctrl.yaw};  // -1..1 torque
    } else {
        if (mode == FlightMode::Acro) {
            rateT = Vec3{g_ctrl.roll * DEG2RAD, g_ctrl.pitch * DEG2RAD, g_ctrl.yaw * DEG2RAD};
        } else {  // STAB / AUTO: angle targets, yaw rate
            Vec3 angT{g_ctrl.roll * DEG2RAD, g_ctrl.pitch * DEG2RAD, 0};
            rateT = attCtrl.step(est.quat(), angT, g_ctrl.yaw * DEG2RAD);
        }
        torque = rateCtrl.step(rateT, est.rates(), dt);
    }

    // ---- Mixer / outputs ----
    float mot[4] = {0, 0, 0, 0};
    if (arming.armed()) {
        mixer.mix(fmaxf(thrust, s_thrIdle), torque, mot);
    } else if (s_motTestVal > 0 && !s_calibrating) {
        if (nowMs >= s_motTestEndMs) {
            s_motTestVal = 0;
        } else {
            mot[s_motTestIdx] = s_motTestVal;  // motor test only while disarmed
        }
    }
    for (int i = 0; i < 4; i++) pwm.write(i, mot[i]);

    // ---- Slow sensors ----
    if (g_state.baroOk && nowMs - lastBaroMs >= 25) {
        lastBaroMs = nowMs;
        float pa, tc;
        if (bmp.read(pa, tc)) baro.feed(pa, nowMs);
    }
    if (nowMs - lastBatteryMs >= 50) {
        lastBatteryMs = nowMs;
        battery.sample();
    }

    // ---- OTA confirmation: healthy loop ran for the confirm window ----
    if (g_state.otaPending && s_otaConfirmAtMs && nowMs >= s_otaConfirmAtMs) {
        OtaSession::setPendingFlag(false);
        g_state.otaPending = false;
        s_otaConfirmAtMs = 0;
        Serial.println("ota: image confirmed healthy, arming unlocked");
    }

    // ---- Publish state ----
    g_state.armed = arming.armed();
    g_state.mode = mode;
    g_state.roll = rollR * RAD2DEG;
    g_state.pitch = pitchR * RAD2DEG;
    g_state.yaw = wrapPi(yawR) * RAD2DEG;
    g_state.qw = est.quat().w; g_state.qx = est.quat().x;
    g_state.qy = est.quat().y; g_state.qz = est.quat().z;
    Vec3 r = est.rates() * RAD2DEG;
    Vec3 rtv = rateT * RAD2DEG;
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
    for (int i = 0; i < 4; i++) g_state.motors[i] = pwm.commanded(i);
    g_state.voltage = battery.packV();
    g_state.loopRate = s_loopRate;
    g_state.jitterUs = s_jitterMaxUs;
    s_jitterMaxUs = 0;
    g_state.failsafeFlags = fsFlags;
    g_state.altHoldState = (uint8_t)altCtrl.state();
    g_state.agl = baro.agl();
    g_state.vz = baro.climbRate();
    g_state.baroConf = baro.confidence();
    g_state.uptimeMs = nowMs;
    g_state.linkAgeMs = g_ctrl.everReceived ? nowMs - g_ctrl.lastMs : 0;

    // Reboot request.
    if (s_rebootAtMs && nowMs >= s_rebootAtMs) esp_restart();
}

static void flightTask(void*) {
    // The loop timer period is fixed at boot; LOOP_RATE_HZ changes need a reboot.
    s_nominalUs = 1000000.0f / (float)Params::instance().i32("LOOP_RATE_HZ");
    s_paramGen = Params::instance().generation();
    applyControlParams();
    Calibration::loadInto(est);
    {
        Params& p = Params::instance();
        g_state.calibrated = fabsf(p.f32("CAL_GYR_X")) + fabsf(p.f32("CAL_GYR_Y")) +
                             fabsf(p.f32("CAL_GYR_Z")) > 0.0f;
    }

    // Watchdog: subscribe this task to the TWDT so a hung flight loop (I2C
    // lock-up, stuck loop) panics and reboots instead of silently freezing
    // with motors in their last command. Arduino core normally has the TWDT
    // initialized; init defensively for the case where it is not.
    esp_task_wdt_config_t wcfg = {};
    wcfg.timeout_ms = 5000;
    wcfg.idle_core_mask = 0;
    wcfg.trigger_panic = true;
    esp_task_wdt_init(&wcfg);   // ESP_ERR_INVALID_STATE here means: already running, fine
    esp_task_wdt_add(nullptr);

    // Unconfirmed OTA image: keep arming locked until the loop ran healthy
    // for the confirm window (motors/motor-test remain available on the bench).
    if (OtaSession::pendingFlag()) {
        g_state.otaPending = true;
        s_otaConfirmAtMs = millis() + OtaSession::OTA_CONFIRM_MS;
        Serial.println("ota: unconfirmed image, arming locked for 30 s");
    }

    esp_timer_create_args_t targs = {};
    targs.callback = [](void*) {
        BaseType_t hpw = pdFALSE;
        vTaskNotifyGiveFromISR(s_flightTask, &hpw);
        portYIELD_FROM_ISR(hpw);
    };
    targs.name = "loop";
    esp_timer_create(&targs, &s_loopTimer);
    esp_timer_start_periodic(s_loopTimer, 1000000 / (uint32_t)Params::instance().i32("LOOP_RATE_HZ"));

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint32_t nowUs = micros();
        flightLoopOnce(nowUs, nowUs / 1000);
        esp_task_wdt_reset();
    }
}

static void commsTask(void*) {
    web.begin();
    wsLink.begin();
    udpLink.begin();
    mavlink.begin(Params::instance().u8("MAV_ENABLE") != 0);
    Params& p = Params::instance();
    uint32_t lastSaveMs = 0;

    for (;;) {
        uint32_t nowMs = millis();
        web.poll();
        wsLink.poll(nowMs);
        udpLink.poll(nowMs);
        cli.poll();
        if (p.u8("MAV_ENABLE")) mavlink.poll(nowMs);
        if (p.dirty() && nowMs - lastSaveMs >= 2000) {
            lastSaveMs = nowMs;
            p.save();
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

void startTasks() {
    // Hardware bring-up (single ownership of every instance).
    Params& p = Params::instance();
    if (i2c.begin(config::PIN_I2C_SDA, config::PIN_I2C_SCL, config::I2C_HZ)) {
        g_state.imuOk = mpu.begin(i2c);
        g_state.baroOk = bmp.begin(i2c);
    }
    Serial.printf("imu_ok=%d baro_ok=%d\n", g_state.imuOk, g_state.baroOk);
    pwm.begin(config::PIN_MOTOR, (uint32_t)p.i32("PWM_FREQ"), p.u8("PWM_RES"),
              p.u8("PWM_INVERT") != 0);
    battery.begin(config::PIN_BAT_ADC);  // divider/cells set in applyControlParams()
    led.begin(config::PIN_STATUS_LED, config::LED_ACTIVE_LOW);

    g_cmdQueue = xQueueCreate(16, sizeof(Command));
    xTaskCreate(flightTask, "flight", 8192, nullptr, 10, &s_flightTask);
    xTaskCreate(commsTask, "comms", 16384, nullptr, 2, nullptr);
}

}  // namespace fc
