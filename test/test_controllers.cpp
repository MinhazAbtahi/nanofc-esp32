#include "test_harness.h"
#include "../src/control/attitude_ctrl.h"
#include "../src/control/rate_ctrl.h"
#include "../src/control/altitude_ctrl.h"

using namespace fc;

void test_controllers() {
    // ---- Attitude controller ----
    AttitudeCtrl ac;
    AttitudeCtrl::Gains g;
    g.roll = 6; g.pitch = 6;
    ac.configure(g, 30 * DEG2RAD,
                 Vec3{360 * DEG2RAD, 360 * DEG2RAD, 300 * DEG2RAD});

    // Level attitude, 10 deg roll target -> 60 deg/s rate target.
    Quat level = quatFromEuler(0, 0, 0);
    Vec3 rt = ac.step(level, Vec3{10 * DEG2RAD, 0, 0}, 0);
    CHECK_NEAR(rt.x, 60 * DEG2RAD, 0.5 * DEG2RAD);
    CHECK_NEAR(rt.y, 0, 1e-6);

    // Max rate clamp: target beyond tilt (100 deg) is first tilt-clamped to
    // 30 deg -> 180 deg/s; with a 90 deg tilt envelope the rate clamp binds.
    rt = ac.step(level, Vec3{100 * DEG2RAD, 0, 0}, 0);
    CHECK_NEAR(rt.x, 180 * DEG2RAD, 0.1 * DEG2RAD);
    AttitudeCtrl ac2;
    ac2.configure(g, 90 * DEG2RAD,
                  Vec3{360 * DEG2RAD, 360 * DEG2RAD, 300 * DEG2RAD});
    rt = ac2.step(level, Vec3{100 * DEG2RAD, 0, 0}, 0);
    CHECK_NEAR(rt.x, 360 * DEG2RAD, 1e-6);

    // Tilt clamp: 50 deg targets shrink to the 30 deg envelope.
    rt = ac.step(level, Vec3{50 * DEG2RAD, 50 * DEG2RAD, 0}, 0);
    CHECK_NEAR(sqrtf(rt.x * rt.x + rt.y * rt.y) / 6.0f, 30 * DEG2RAD, 0.2 * DEG2RAD);

    // Yaw rate passthrough + clamp.
    rt = ac.step(level, Vec3{0, 0, 0}, 500 * DEG2RAD);
    CHECK_NEAR(rt.z, 300 * DEG2RAD, 1e-6);

    // ---- Rate controller ----
    RateCtrl rc;
    RateCtrl::Gains rp0;  // pure P: zero out the default I for a clean check
    rp0.rpI = 0;
    rc.configure(rp0);
    Vec3 tq = rc.step(Vec3{0, 0, 0}, Vec3{1.0f, 0, 0}, 0.001f);
    CHECK_NEAR(tq.x, -0.05f, 1e-6);  // P*err, err = 0 - 1
    CHECK(tq.x < 0);                 // negative feedback

    // With the stock defaults the I term also starts pushing.
    RateCtrl rc0;
    rc0.configure({});
    Vec3 tqd = rc0.step(Vec3{0, 0, 0}, Vec3{1.0f, 0, 0}, 0.001f);
    CHECK(tqd.x < -0.0501f);  // P - I*dt

    // Integrator winds up at the default 0.3 clamp.
    RateCtrl rc2;
    rc2.configure({});
    for (int i = 0; i < 5000; i++) rc2.step(Vec3{1, 0, 0}, Vec3{0, 0, 0}, 0.001f);
    CHECK_NEAR(rc2.pid(0).integrator(), 0.3f, 1e-5);

    // Ground wind-up scenario: armed at idle on a tilted pad with a steady
    // rate error for 10 s. With the gate closed (thrust < I_THR_MIN) all
    // three integrators stay at zero, so takeoff starts with zero I torque.
    RateCtrl rg;
    rg.configure({});
    rg.setIntegratorActive(false);
    Vec3 tg;
    for (int i = 0; i < 10000; i++) tg = rg.step(Vec3{0.5f, -0.5f, 0.2f}, Vec3{0, 0, 0}, 0.001f);
    for (int a = 0; a < 3; a++) CHECK_NEAR(rg.pid(a).integrator(), 0.0f, 1e-9);
    CHECK_NEAR(tg.x, 0.05f * 0.5f, 1e-6);   // P only
    // Throttle up past I_THR_MIN: integrators resume from zero.
    rg.setIntegratorActive(true);
    for (int i = 0; i < 100; i++) rg.step(Vec3{0.5f, 0, 0}, Vec3{0, 0, 0}, 0.001f);
    CHECK_NEAR(rg.pid(0).integrator(), 0.2f * 0.5f * 0.1f, 1e-5);  // I*err*t

    // ---- Altitude hold ----
    AltitudeCtrl ah;
    AltitudeCtrl::Params ap;
    ah.configure(ap);
    AltitudeCtrl::Gates good;
    good.baroReady = true;
    good.conf = 0.8f;
    good.armed = true;
    good.stabMode = true;
    good.landed = false;
    good.agl = 1.0f;
    good.tilt = 0;
    good.vz = 0;
    good.attValid = true;

    // Refused while confidence is low.
    AltitudeCtrl::Gates lowConf = good;
    lowConf.conf = 0.2f;
    CHECK(ah.update(lowConf, true, 0.55f, 0.01f) == 0);
    CHECK(ah.state() == AltitudeCtrl::State::Idle);

    // Engage -> Active after 0.3 s; at target -> hover thrust.
    float ov = ah.update(good, true, 0.55f, 0.01f);
    CHECK(ah.state() == AltitudeCtrl::State::Engaging);
    CHECK(ov > 0.5f);
    for (int i = 0; i < 35; i++) ov = ah.update(good, true, 0.55f, 0.01f);
    CHECK(ah.state() == AltitudeCtrl::State::Active);
    CHECK_NEAR(ov, 0.55f, 0.05f);  // at target, no error yet

    // Below target -> more thrust.
    good.agl = 0.9f;
    for (int i = 0; i < 20; i++) ov = ah.update(good, true, 0.55f, 0.01f);
    CHECK(ov > 0.55f);
    good.agl = 1.0f;

    // Gate failure -> Exiting, ramps to manual within ~0.5 s.
    AltitudeCtrl::Gates bad = good;
    bad.conf = 0.1f;
    for (int i = 0; i < 60; i++) ov = ah.update(bad, true, 0.55f, 0.01f);
    CHECK(ah.state() == AltitudeCtrl::State::Idle);
    CHECK(ov == 0);  // back to manual
}
