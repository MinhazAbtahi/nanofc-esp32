#include "test_harness.h"
#include "../src/estimation/attitude.h"

using namespace fc;

namespace {
// Run n steps of 1 ms with fixed inputs; returns final euler in deg.
struct Out {
    float roll, pitch, yaw;
    Vec3 rates;
};
Out run(AttitudeEstimator& e, Vec3 gyroDps, Vec3 acc, int steps, bool landed = false) {
    Vec3 g{gyroDps.x * DEG2RAD, gyroDps.y * DEG2RAD, gyroDps.z * DEG2RAD};
    for (int i = 0; i < steps; i++) e.step(g, acc, 0.001f, landed);
    Out o{};
    e.euler(o.roll, o.pitch, o.yaw);
    o.roll *= RAD2DEG;
    o.pitch *= RAD2DEG;
    o.yaw *= RAD2DEG;
    o.rates = e.rates();
    return o;
}
}  // namespace

void test_attitude() {
    // Static: zero gyro, level acc -> stays level.
    AttitudeEstimator e;
    e.configure({});
    Out o = run(e, {0, 0, 0}, {0, 0, -1}, 5000);
    CHECK_NEAR(o.roll, 0, 0.5);
    CHECK_NEAR(o.pitch, 0, 0.5);

    // Accel correction recovers a 30 deg initial tilt.
    e.reset();
    e.setAttitude(quatFromEuler(30 * DEG2RAD, 0, 0));
    o = run(e, {0, 0, 0}, {0, 0, -1}, 5000);
    CHECK_NEAR(o.roll, 0, 1.0);

    // Gyro integration: 90 deg/s yaw for 1 s (small lag from the rate LPF).
    e.reset();
    o = run(e, {0, 0, 90}, {0, 0, -1}, 1000);
    CHECK_NEAR(o.yaw, 88.0, 3.0);

    // Bias learning while landed: zero raw gyro -> bias stays ~0; a real
    // offset converges into bias and the reported rates go to ~0.
    AttitudeEstimator e1;
    e1.configure({});
    run(e1, {0, 0, 0}, {0, 0, -1}, 10000, true);
    CHECK_NEAR(e1.bias().z, 0.0f, 0.005f);
    AttitudeEstimator e2;
    e2.configure({});
    Vec3 offsetGyro{0, 0, 0.02f * RAD2DEG};  // 1.15 deg/s offset
    run(e2, offsetGyro, {0, 0, -1}, 10000, true);
    CHECK_NEAR(e2.bias().z, 0.02f, 0.003f);
    CHECK_NEAR(e2.rates().z, 0.0f, 0.005f);

    // Level pull while landed (10 deg tilt -> < 1 deg).
    AttitudeEstimator e3;
    e3.configure({});
    e3.setAttitude(quatFromEuler(10 * DEG2RAD, 0, 0));
    o = run(e3, {0, 0, 0}, {0, 0, -1}, 20000, true);
    CHECK_NEAR(o.roll, 0, 1.0);

    // Landed detector: still -> landed; shaken -> flying.
    LandedDetector ld;
    ld.configure({});
    ld.reset(true);
    Vec3 still{0, 0, -1};
    for (int i = 0; i < 1500; i++) ld.step(still, Vec3{0, 0, 0}, 0.001f);
    CHECK(ld.landed());
    for (int i = 0; i < 300; i++) ld.step(Vec3{0, 0, -1.4f}, Vec3{0, 0, 0}, 0.001f);
    CHECK(!ld.landed());
    // And back: still for 1.5 s -> landed again.
    for (int i = 0; i < 1500; i++) ld.step(still, Vec3{0, 0, 0}, 0.001f);
    CHECK(ld.landed());
}
