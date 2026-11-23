// Attitude estimator: gyro-integrated quaternion + accel correction
// (complementary), level correction while landed, gyro bias filter.
// Constants default to the stock values (SPEC §3); weights injectable.
#pragma once

#include "quaternion.h"

namespace fc {

class AttitudeEstimator {
public:
    struct Weights {
        float accWeight = 0.003f;    // per-step accel correction
        float levelWeight = 0.0002f; // per-step level pull while landed
        float rateAlpha = 0.2f;      // rates low-pass
        float biasAlpha = 0.001f;    // gyro bias low-pass while landed
    };

    void configure(const Weights& w) { w_ = w; rateLpA_ = clampf(w.rateAlpha, 1e-4f, 1.0f); }

    void reset() {
        q_ = Quat{};
        ratesLp_.zero();
        bias_.zero();
    }

    void setBias(const Vec3& b) { bias_ = b; }
    void setAttitude(const Quat& q) { q_ = q.normalized(); }

    // gyroBody: raw gyro [rad/s, body frame]; accBody: acceleration [g].
    // landed: current landed state (controls level/bias updates).
    void step(const Vec3& gyroBody, const Vec3& accBody, float dt, bool landed) {
        // Bias-compensated, low-passed rates.
        Vec3 g = gyroBody - bias_;
        ratesLp_.x += rateLpA_ * (g.x - ratesLp_.x);
        ratesLp_.y += rateLpA_ * (g.y - ratesLp_.y);
        ratesLp_.z += rateLpA_ * (g.z - ratesLp_.z);

        // Integrate attitude with filtered rates (body-frame rotation).
        q_ = q_ * quatFromRotVec(ratesLp_ * dt);
        q_.normalize();

        // Accel correction: rotate toward measured gravity when plausible.
        // We need the body-frame rotation d with d*meas = pred (see derivation
        // in test_attitude), i.e. the error rotation from measured to
        // predicted gravity, applied as q = q * d^accWeight.
        float am = accBody.len();
        if (am > 0.6f && am < 1.6f) {
            Vec3 pred = quatRotateInv(q_, Vec3{0, 0, 1});  // gravity dir in body (NED)
            Vec3 meas = accBody * (-1.0f / am);            // proper accel up -> gravity down
            Vec3 c = meas.cross(pred);
            float sinA = c.len();
            float cosA = clampf(meas.dot(pred), -1.0f, 1.0f);
            float angle = atan2f(sinA, cosA);
            if (sinA > 1e-8f && fabsf(angle) > 1e-8f) {
                Quat corr = quatFromAxisAngle(c * (1.0f / sinA), angle * w_.accWeight);
                q_ = (q_ * corr).normalized();
            }
        }

        // Level correction while landed: pull roll/pitch to 0, keep yaw.
        if (landed) {
            float roll, pitch, yaw;
            quatToEuler(q_, roll, pitch, yaw);
            q_ = (q_ * quatFromAxisAngle(Vec3{1, 0, 0}, -roll * w_.levelWeight) *
                  quatFromAxisAngle(Vec3{0, 1, 0}, -pitch * w_.levelWeight))
                     .normalized();

            // Learn gyro bias from raw measurements (vehicle assumed still).
            bias_.x += w_.biasAlpha * (gyroBody.x - bias_.x);
            bias_.y += w_.biasAlpha * (gyroBody.y - bias_.y);
            bias_.z += w_.biasAlpha * (gyroBody.z - bias_.z);
        }
    }

    const Quat& quat() const { return q_; }
    Vec3 rates() const { return ratesLp_; }   // rad/s, bias-compensated, filtered
    Vec3 bias() const { return bias_; }       // rad/s
    void euler(float& roll, float& pitch, float& yaw) const { quatToEuler(q_, roll, pitch, yaw); }

private:
    Weights w_{};
    Quat q_{};
    Vec3 ratesLp_{}, bias_{};
    float rateLpA_ = 0.2f;
};

// Landed detector: acc magnitude near 1 g and low rates, with hysteresis.
class LandedDetector {
public:
    struct Params {
        float accTh = 0.1f;        // g, |acc|-1g tolerance
        float rateTh = 15.0f * DEG2RAD;  // rad/s, filtered rates
        float accExitTh = 0.2f;
        float rateExitTh = 30.0f * DEG2RAD;
        float enterTime = 1.0f;    // s
        float exitTime = 0.2f;     // s
    };

    void configure(const Params& p) { p_ = p; }
    void reset(bool landed) { landed_ = landed; t_ = 0; }
    bool landed() const { return landed_; }

    bool step(const Vec3& accBody, const Vec3& ratesLp, float dt) {
        float dev = fabsf(accBody.len() - 1.0f);
        float rate = ratesLp.len();

        if (landed_) {
            if (dev > p_.accExitTh || rate > p_.rateExitTh) t_ += dt; else t_ = 0;
            if (t_ >= p_.exitTime) { landed_ = false; t_ = 0; }
        } else {
            if (dev < p_.accTh && rate < p_.rateTh) t_ += dt; else t_ = 0;
            if (t_ >= p_.enterTime) { landed_ = true; t_ = 0; }
        }
        return landed_;
    }

private:
    Params p_{};
    float t_ = 0;
    bool landed_ = true;
};

}  // namespace fc
