// Attitude (angle) controller: P law producing rate targets, with tilt and
// max-rate clamps. Yaw input is a rate target already (stock behaviour); the
// stock attitude-P-yaw value (3) is retained as a parameter but unused until
// a yaw-angle mode is added.
#pragma once

#include "../estimation/quaternion.h"

namespace fc {

class AttitudeCtrl {
public:
    struct Gains {
        float roll = 6, pitch = 6, yawRate = 3;  // interpreted per rad (SPEC §2)
    };

    void configure(const Gains& g, float tiltMaxRad, const Vec3& maxRatesRadS) {
        g_ = g;
        tiltMax_ = tiltMaxRad;
        maxRates_ = maxRatesRadS;
    }

    // angleTarget: roll/pitch angle targets [rad] (+ = right bank / nose up),
    // yawRateTarget [rad/s]. Returns rate targets [rad/s], all clamped.
    Vec3 step(const Quat& q, const Vec3& angleTarget, float yawRateTarget) const {
        float roll, pitch, yaw;
        quatToEuler(q, roll, pitch, yaw);
        return stepAngles(roll, pitch, angleTarget, yawRateTarget);
    }

    // Same law from already-computed roll/pitch [rad]. The flight loop computes
    // Euler angles once per outer-loop update and shares them (trig is slow on
    // the FPU-less C3).
    Vec3 stepAngles(float roll, float pitch, const Vec3& angleTarget, float yawRateTarget) const {

        // Clamp the angle targets to the tilt envelope (preserves direction).
        float ar = angleTarget.x, ap = angleTarget.y;
        float t = sqrtf(ar * ar + ap * ap);
        if (t > tiltMax_ && t > 1e-9f) {
            float s = tiltMax_ / t;
            ar *= s; ap *= s;
        }

        Vec3 out;
        out.x = clampf(g_.roll * wrapOnce(ar - roll), -maxRates_.x, maxRates_.x);
        out.y = clampf(g_.pitch * wrapOnce(ap - pitch), -maxRates_.y, maxRates_.y);
        out.z = clampf(yawRateTarget, -maxRates_.z, maxRates_.z);
        return out;
    }

private:
    // Inputs are within ~+-(pi + tilt limit), so one conditional wrap is exact
    // and avoids the slow fmodf in wrapPi().
    static float wrapOnce(float a) {
        if (a > PI_F) a -= 2.0f * PI_F;
        else if (a < -PI_F) a += 2.0f * PI_F;
        return a;
    }

    Gains g_{};
    float tiltMax_ = 30.0f * DEG2RAD;
    Vec3 maxRates_{360 * DEG2RAD, 360 * DEG2RAD, 300 * DEG2RAD};
};

}  // namespace fc
