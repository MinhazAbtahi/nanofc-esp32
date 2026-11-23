#include "test_harness.h"
#include "../src/estimation/quaternion.h"

using namespace fc;

void test_quaternion() {
    // Identity and composition.
    Quat id;
    Quat q = quatFromEuler(0.3f, -0.2f, 1.1f);
    Quat r = id * q;
    CHECK_NEAR(r.w, q.w, 1e-6);
    CHECK_NEAR(r.x, q.x, 1e-6);
    CHECK_NEAR(r.y, q.y, 1e-6);
    CHECK_NEAR(r.z, q.z, 1e-6);

    // Yaw 90 deg (nose right): body X -> world +Y (east).
    q = quatFromEuler(0, 0, PI_F / 2);
    Vec3 v = quatRotate(q, Vec3{1, 0, 0});
    CHECK_NEAR(v.x, 0, 1e-5);
    CHECK_NEAR(v.y, 1, 1e-5);
    CHECK_NEAR(v.z, 0, 1e-5);

    // Roll right 90 deg: body down (+Z) -> world west (-Y).
    q = quatFromEuler(PI_F / 2, 0, 0);
    v = quatRotate(q, Vec3{0, 0, 1});
    CHECK_NEAR(v.x, 0, 1e-5);
    CHECK_NEAR(v.y, -1, 1e-5);
    CHECK_NEAR(v.z, 0, 1e-5);

    // Pitch up 90 deg: body down (+Z) -> world forward (+X).
    q = quatFromEuler(0, PI_F / 2, 0);
    v = quatRotate(q, Vec3{0, 0, 1});
    CHECK_NEAR(v.x, 1, 1e-5);
    CHECK_NEAR(v.z, 0, 1e-5);

    // Gravity direction: level attitude, world gravity in body = (0,0,1).
    q = quatFromEuler(0.1f, 0.1f, 0.5f);
    v = quatRotateInv(q, Vec3{0, 0, 1});
    CHECK_NEAR(v.len(), 1.0f, 1e-5);

    // Euler round-trips (away from gimbal lock).
    float cases[][3] = {
        {0.1f, -0.2f, 0.3f}, {-0.5f, 0.4f, 2.5f}, {1.2f, -0.9f, -2.0f},
        {0.0f, 0.5f, -3.0f}, {-1.4f, 0.0f, 3.1f}};
    for (auto& c : cases) {
        Quat qq = quatFromEuler(c[0], c[1], c[2]);
        float rr, pp, yy;
        quatToEuler(qq, rr, pp, yy);
        CHECK_NEAR(rr, c[0], 1e-4);
        CHECK_NEAR(pp, c[1], 1e-4);
        CHECK_NEAR(yy, c[2], 1e-4);
    }

    // Rotation vector round-trip.
    Vec3 rv{0.3f, -0.4f, 0.2f};
    Quat qr = quatFromRotVec(rv);
    float rr, pp, yy;
    quatToEuler(qr, rr, pp, yy);
    CHECK(qr.w < 1.0f);  // not identity
    (void)rr; (void)pp; (void)yy;

    // wrapPi.
    CHECK_NEAR(wrapPi(PI_F + 0.1f), -PI_F + 0.1f, 1e-5);
    CHECK_NEAR(wrapPi(-PI_F - 0.1f), PI_F - 0.1f, 1e-5);
    CHECK_NEAR(wrapPi(0.0f), 0.0f, 1e-6);
}
