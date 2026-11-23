// Quad-X mixer. Motor index order matches the stock firmware:
// 0 = Rear-Left, 1 = Rear-Right, 2 = Front-Right, 3 = Front-Left.
//
// Convention (SPEC §2): roll + = right bank, pitch + = nose up, yaw + = nose
// right. Roll/pitch signs are fixed by geometry; the yaw signs depend on prop
// rotation. Stock layout (viewed from top): FL and RR spin CW, RL and FR spin
// CCW. A prop's reaction torque turns the body opposite to its spin, so yaw +
// (nose right, CW) speeds up the CCW pair RL+FR: signs {+1, -1, +1, -1}.
// For a frame with all props reversed, set YAW_REVERSE = 1.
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
