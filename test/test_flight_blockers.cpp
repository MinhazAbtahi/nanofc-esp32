// Regression tests for the pre-flight review: estimator under thrust, link-age
// underflow, dead-IMU detection, descent thrust cap / resume, level arming and
// stick units across mode changes.
#include "test_harness.h"
#include "../src/app/util.h"
#include "../src/comms/link_proto.h"
#include "../src/control/arming.h"
#include "../src/control/attitude_ctrl.h"
#include "../src/control/descent.h"
#include "../src/control/failsafe.h"
#include "../src/control/mixer.h"
#include "../src/control/rate_ctrl.h"
#include "../src/control/stick_gate.h"
#include "../src/drivers/mpu6050_decode.h"
#include "../src/estimation/attitude.h"

using namespace fc;

namespace {

struct TiltResult { float maxTrue, endTrue; };

// Closed loop at 500 Hz with the flight-loop decimation: a rigid quad with
// 40 ms motor lag and linear drag [1/s], holding a pitch command at hover thrust.
TiltResult holdPitch(float cmdDeg, float drag, float authority, float biasDps, bool armedWeights) {
    const float hz = 500, dt = 1 / hz, g = 9.81f, hover = 0.4f;
    auto A = [&](float a) { return scaleAlpha(a, 1000, hz); };
    AttitudeEstimator est;
    AttitudeEstimator::Weights w;
    w.accWeight = A(w.accWeight); w.accWeightFly = A(w.accWeightFly);
    w.levelWeight = A(w.levelWeight); w.rateAlpha = A(w.rateAlpha); w.biasAlpha = A(w.biasAlpha);
    est.configure(w);
    RateCtrl rc;
    RateCtrl::Gains rg;
    rg.rpDAlpha = A(rg.rpDAlpha); rg.yDAlpha = A(rg.yDAlpha);
    rc.configure(rg);
    AttitudeCtrl ac;
    LandedDetector ld;
    ld.reset(false);
    Mixer mixer;
    Quat q;
    Vec3 om, v, acc{0, 0, -1}, rateT;
    float mot[4] = {hover, hover, hover, hover};
    bool landed = false;
    TiltResult r{0, 0};
    for (int i = 0; i < 4 * (int)hz; i++) {
        float sum = mot[0] + mot[1] + mot[2] + mot[3];
        Vec3 force = quatRotate(q, Vec3{0, 0, -g * (sum / 4) / hover}) + v * (-drag);
        if (i % 2 == 0) acc = quatRotateInv(q, force) * (1 / g);
        est.step(om + Vec3{0, biasDps * DEG2RAD, 0}, acc, dt, landed, armedWeights);
        landed = ld.step(acc, est.rates(), dt);
        if (i % 4 == 0) {
            float ro, pi, ya;
            est.euler(ro, pi, ya);
            rateT = ac.stepAngles(ro, pi, Vec3{0, cmdDeg * DEG2RAD, 0}, 0);
        }
        Vec3 tq = rc.step(rateT, est.rates(), dt);
        float m[4];
        mixer.mix(hover, tq, m);
        Vec3 al;
        for (int k = 0; k < 4; k++) {
            mot[k] += (m[k] - mot[k]) * dt / 0.04f;
            al.x += Mixer::S_ROLL[k] * mot[k];
            al.y += Mixer::S_PITCH[k] * mot[k];
        }
        om += al * (authority / 2 * dt);
        q = (q * quatFromRotVec(om * dt)).normalized();
        v += (force + Vec3{0, 0, g}) * dt;
        r.endTrue = acosf(clampf(quatRotate(q, Vec3{0, 0, 1}).z, -1, 1)) * RAD2DEG;
        if (r.endTrue > r.maxTrue) r.maxTrue = r.endTrue;
    }
    return r;
}

}  // namespace

void test_flight_blockers() {
    // ---- 1. Held tilt must stay near the command ----
    CHECK(holdPitch(-20, 0.3f, 300, 0, false).maxTrue > 50);   // the bug: ground weight in flight
    for (float authority : {150.0f, 300.0f})
        for (float drag : {0.3f, 1.0f}) {
            TiltResult r = holdPitch(-20, drag, authority, 0, true);
            CHECK(r.maxTrue < 35);
            CHECK(r.endTrue > 12);
        }
    CHECK(holdPitch(0, 0.3f, 300, 0.3f, true).maxTrue < 4);    // still corrects gyro drift
    {   // Armed: a hover that reads "landed" must not learn a slow turn as bias.
        AttitudeEstimator e;
        for (int i = 0; i < 2000; i++) e.step(Vec3{0, 0, 0.1f}, Vec3{0, 0, -1}, 0.002f, true, true);
        CHECK(e.bias().z == 0.0f);
        for (int i = 0; i < 2000; i++) e.step(Vec3{0, 0, 0.1f}, Vec3{0, 0, -1}, 0.002f, true, false);
        CHECK(e.bias().z > 0.05f);
    }

    // ---- 2. Timestamps from a task that ran while we were blocked ----
    CHECK(ageMs(5000, 4000) == 1000);
    CHECK(ageMs(5000, 5001) == 0);
    CHECK(ageMs(5, 0xFFFFFFFBu) == 10);      // counter wrap
    CHECK(ageMs(0xFFFFFFFFu, 2) == 0);       // "ahead" across the wrap
    CHECK(ageMs(60000, 0) == 60000);         // real silence still counts
    {
        PilotLock pl;
        CHECK(pl.claim(20, 1005));
        CHECK(!pl.claim(1, 1000));           // older timestamp cannot steal it
        CHECK(pl.holder(1000) == 20);
        CHECK(pl.claim(1, 1005 + 1501));     // a silent pilot still expires
    }

    // ---- 3. IMU that ACKs but is not measuring ----
    {
        mpudec::FrameCheck fc;
        uint8_t zero[14] = {0};
        CHECK(!fc.ok(zero));
        uint8_t f[14] = {0, 1, 0, 2, 32, 0, 9, 9, 0, 1, 0, 1, 0, 1};
        for (int i = 0; i < 50; i++) { f[1] = (uint8_t)(i & 1); CHECK(fc.ok(f)); }   // live noise
        int bad = 0;
        for (int i = 0; i < 10; i++) bad += !fc.ok(f);                                // frozen
        CHECK(bad >= 5);
        f[13] ^= 1;
        CHECK(fc.ok(f));                                                               // recovers
        FailsafeMonitor fm;
        fm.configure(FailsafeMonitor::Params{});
        FailsafeMonitor::Input in;
        in.armed = true;
        in.imuAgeMs = 100;
        CHECK(fm.update(in, 0.002f) == 0);
        in.imuAgeMs = 101;                   // slow timeouts: few failures, much time
        in.imuFailStreak = 9;
        CHECK(fm.update(in, 0.002f) & FailsafeMonitor::IMU);
    }

    // ---- 5. Descent: cap at hover, give control back ----
    {
        HoverEstimator h;
        for (int i = 0; i < 2000; i++) h.step(0.4f, 1.0f, 0.002f);
        CHECK_NEAR(h.value(), 0.4f, 0.01f);
        for (int i = 0; i < 1000; i++) h.step(1.0f, 2.5f, 0.002f);   // punch-out: ignored
        CHECK_NEAR(h.value(), 0.4f, 0.01f);

        AutoDescent d;
        d.configure(AutoDescent::Params{});
        d.start(1.0f, h.value(), 0.15f);
        CHECK(d.step(0.0f) < 0.4f);          // below hover from the first step
        d.start(0.3f, h.value(), 0.15f);
        CHECK_NEAR(d.step(0.0f), 0.3f * 0.85f, 1e-4f);   // never raised above the pilot's thrust
        d.start(1.0f, 0.05f, 0.15f);
        CHECK_NEAR(d.step(0.0f), 0.15f * 0.85f, 1e-4f);  // floor for a poor estimate

        d.start(0.4f, 0.4f, 0.15f);
        bool back = false;
        for (int i = 0; i < 100; i++) back = back || d.resume(true, 0.4f, 0.15f, 0.002f);
        CHECK(!back);                        // 0.2 s: not yet
        back = d.resume(false, 0.4f, 0.15f, 0.002f);         // dropout restarts the wait
        for (int i = 0; i < 100; i++) back = back || d.resume(true, 0.4f, 0.15f, 0.002f);
        CHECK(!back);
        for (int i = 0; i < 60; i++) back = back || d.resume(true, 0.4f, 0.15f, 0.002f);
        CHECK(back);
        d.start(0.4f, 0.4f, 0.15f);
        for (int i = 0; i < 1000; i++) CHECK(!d.resume(true, 0.0f, 0.15f, 0.002f));  // reloaded page
    }

    // ---- 6a. Arm only upright and level ----
    CHECK(Arming::uprightLevel(0, 0, -1, 0));
    CHECK(Arming::uprightLevel(0.34f, 0, -0.94f, 20 * DEG2RAD));   // 20 deg slope
    CHECK(!Arming::uprightLevel(0, 0, 1, 0));                      // upside down
    CHECK(!Arming::uprightLevel(0, 1, 0, 0));                      // on its side
    CHECK(!Arming::uprightLevel(0, 0, 0, 0));                      // no accel data
    CHECK(!Arming::uprightLevel(0, 0, -1, 45 * DEG2RAD));          // estimator disagrees
    {
        Arming a;
        Arming::Preconditions c;
        c.landed = c.imuOk = c.calibrated = c.throttleLow = c.outputsOk = true;
        CHECK(a.requestArm(c) == Arming::Refusal::NotLevel);       // safe default
        c.level = true;
        CHECK(a.requestArm(c) == Arming::Refusal::None);
    }

    // ---- 6b. Sticks across mode changes ----
    {
        StickGate s;
        const Vec3 deg{10, -5, 40}, tq{0.2f, -0.1f, 0.1f};
        CHECK(s.filter(FlightMode::Stab, deg, 0).x == 10);
        s.onModeChange(FlightMode::Stab, FlightMode::Raw, 1000);
        CHECK(s.filter(FlightMode::Raw, tq, 1100).x == 0);         // muted
        CHECK(s.filter(FlightMode::Raw, deg, 1400).x == 0);        // degrees are not torque
        CHECK(s.filter(FlightMode::Raw, Vec3{0, 0, NAN}, 1400).x == 0);
        CHECK(s.filter(FlightMode::Raw, tq, 1400).x == 0.2f);
        s.onModeChange(FlightMode::Stab, FlightMode::Auto, 2000);  // same units: no gap
        CHECK(s.filter(FlightMode::Auto, deg, 2001).x == 10);
    }
}
