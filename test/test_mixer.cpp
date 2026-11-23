#include "test_harness.h"
#include "../src/control/mixer.h"

using namespace fc;

void test_mixer() {
    Mixer m;

    // Hover: all equal.
    float out[4];
    m.mix(0.5f, Vec3{0, 0, 0}, out);
    for (int i = 0; i < 4; i++) CHECK_NEAR(out[i], 0.5f, 1e-6);

    // Roll right (+): left motors up, right motors down.
    m.mix(0.5f, Vec3{0.4f, 0, 0}, out);
    CHECK(out[0] > out[1]);                  // RL > RR
    CHECK(out[0] > out[2]);                  // RL > FR
    CHECK(out[3] > out[1]);                  // FL > RR
    CHECK(out[3] > out[2]);                  // FL > FR

    // Pitch up (+): front motors up, rear down.
    m.mix(0.5f, Vec3{0, 0.4f, 0}, out);
    CHECK(out[2] > out[1]);  // FR > RR
    CHECK(out[3] > out[0]);  // FL > RL
    CHECK(out[2] > out[0]);  // FR > RL
    CHECK(out[3] > out[1]);  // FL > RR

    // Yaw: diagonal pairs move oppositely.
    m.mix(0.5f, Vec3{0, 0, 0.4f}, out);
    CHECK((out[0] - 0.5f) * (out[2] - 0.5f) > 0);   // RL & FR same sign
    CHECK((out[1] - 0.5f) * (out[3] - 0.5f) > 0);   // RR & FL same sign
    CHECK((out[0] - 0.5f) * (out[1] - 0.5f) < 0);   // RL vs RR opposite
    float rlSign = out[0] - 0.5f;
    m.setYawReverse(true);
    m.mix(0.5f, Vec3{0, 0, 0.4f}, out);
    CHECK((out[0] - 0.5f) * rlSign < 0);            // reversed
    m.setYawReverse(false);

    // Saturation clamp.
    m.mix(0.9f, Vec3{1, 1, 1}, out);
    for (int i = 0; i < 4; i++) {
        CHECK(out[i] >= 0.0f && out[i] <= 1.0f);
    }
    m.mix(0.0f, Vec3{-1, -1, -1}, out);
    for (int i = 0; i < 4; i++) {
        CHECK(out[i] >= 0.0f && out[i] <= 1.0f);
    }
}
