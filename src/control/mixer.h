// Quad-X mixer. Motor index order matches the stock firmware:
// 0 = Rear-Left, 1 = Rear-Right, 2 = Front-Right, 3 = Front-Left.
//
// Convention (SPEC §2): roll + = right bank, pitch + = nose up, yaw + = nose
// right. Roll/pitch signs are fixed by geometry; the yaw signs depend on prop
// rotation direction, which the stock configuration does not record — they are set to the
// assumption "(RL, FR) spin CW, (RR, FL) spin CCW (viewed from top)" and can
// be flipped at runtime with the YAW_REVERSE parameter (bench-verified hop).
#pragma once

#include "../estimation/quaternion.h"

namespace fc {

class Mixer {
public:
    // torque: per-axis command in [-1, 1]. Output duties in [0, 1].
    void mix(float throttle, const Vec3& torque, float out[4]) const {
        for (int i = 0; i < 4; i++) {
            float m = throttle + 0.5f * (S_ROLL[i] * torque.x + S_PITCH[i] * torque.y +
                                         yawSign(i) * torque.z);
            out[i] = clampf(m, 0.0f, 1.0f);
        }
    }

    void setYawReverse(bool r) { yawRev_ = r; }

    // Exposed for unit tests.
    static constexpr float S_ROLL[4] = {1, -1, -1, 1};    // RL RR FR FL
    static constexpr float S_PITCH[4] = {-1, -1, 1, 1};

private:
    float yawSign(int i) const {
        static const float kS[4] = {1, -1, 1, -1};  // (RL,FR) vs (RR,FL) pairs
        return yawRev_ ? -kS[i] : kS[i];
    }
    bool yawRev_ = false;
};

}  // namespace fc
