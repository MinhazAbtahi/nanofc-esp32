// Attitude estimator: gyro-integrated quaternion + accel correction
// (complementary), level correction while landed, gyro bias filter.
// Constants default to the stock values (SPEC §3); weights injectable.
#pragma once

#include "quaternion.h"

namespace fc {

class AttitudeEstimator {
public:
    struct Weights {
        float accWeight = 0.003f;    // per-step accel correction, disarmed
        // Same, while armed. Under thrust the accelerometer mostly measures the
        // thrust axis, i.e. it reads "level" at any tilt until drag builds up,
        // so a strong correction makes a held bank angle run away.
        float accWeightFly = 0.0002f;
        float levelWeight = 0.0002f; // per-step level pull while landed
        float rateAlpha = 0.2f;      // rates low-pass
        float biasAlpha = 0.001f;    // gyro bias low-pass while landed
    };

    void configure(const Weights& w) { w_ = w; rateLpA_ = clampf(w.rateAlpha, 1e-4f, 1.0f); }

    void reset() {
        q_ = Quat{};
        ratesLp_.zero();
        bias_.zero();
        biasRef_.zero();
    }

    // Sets the gyro bias and remembers it as the calibration reference that
    // learning is confined to (see step()).
    void setBias(const Vec3& b) { bias_ = b; biasRef_ = b; }
    void setAttitude(const Quat& q) { q_ = q.normalized(); }

    // gyroBody: raw gyro [rad/s, body frame]; accBody: acceleration [g].
    // landed: current landed state (controls level/bias updates).
    // armed: motors may be running. Selects the in-flight accel weight and
    // blocks level pull / bias learning (`landed` also reads true in a hover).
    void step(const Vec3& gyroBody, const Vec3& accBody, float dt, bool landed, bool armed = false) {
        // Bias-compensated, low-passed rates.
        Vec3 g = gyroBody - bias_;
        ratesLp_.x += rateLpA_ * (g.x - ratesLp_.x);
        ratesLp_.y += rateLpA_ * (g.y - ratesLp_.y);
        ratesLp_.z += rateLpA_ * (g.z - ratesLp_.z);

        // Integrate attitude with filtered rates (body-frame rotation).
        // Fast small-angle forms: this runs every loop on an FPU-less core.
        q_ = q_ * quatFromRotVecFast(ratesLp_ * dt);
        quatRenormFast(q_);

        // Accel correction (Mahony-style): rotate toward measured gravity when
        // plausible. The error rotation is the cross product of the measured
        // and predicted gravity directions (magnitude sin(angle), exact enough
        // for the small per-step weights used); applied as q = q * d^accWeight.
        float a2 = accBody.dot(accBody);
        if (a2 > 0.36f && a2 < 2.56f) {   // |a| within 0.6..1.6 g
            float inv = 1.0f / sqrtf(a2);
            Vec3 pred = quatRotateInv(q_, Vec3{0, 0, 1});  // gravity dir in body (NED)
            Vec3 meas = accBody * (-inv);                  // proper accel up -> gravity down
            Vec3 c = meas.cross(pred);
            float h = 0.5f * (armed ? w_.accWeightFly : w_.accWeight);
            q_ = q_ * Quat{1.0f, c.x * h, c.y * h, c.z * h};
            quatRenormFast(q_);
        }

        // Level correction while landed: pull roll/pitch to 0, keep yaw.
        // Small-angle (the craft sits near level when landed): roll ~ 2(wx+yz),
        // pitch ~ 2(wy-zx), no trig.
        if (landed && !armed) {
            float roll = 2.0f * (q_.w * q_.x + q_.y * q_.z);
            float pitch = 2.0f * (q_.w * q_.y - q_.z * q_.x);
            float h = -0.5f * w_.levelWeight;
            q_ = q_ * Quat{1.0f, roll * h, pitch * h, 0.0f};
            quatRenormFast(q_);

            // Learn gyro bias from raw measurements (vehicle assumed still).
            // Two guards against the "shake while landed" deadlock (a dragged
            // bias keeps rates above the landed threshold, and bias only
            // learns while landed): ignore samples that are clearly motion,
            // and keep the learned value near the calibrated reference.
            const float gate = 0.17f;   // rad/s (~10 deg/s) from the current bias
            float ex = gyroBody.x - bias_.x, ey = gyroBody.y - bias_.y, ez = gyroBody.z - bias_.z;
            if (fabsf(ex) < gate && fabsf(ey) < gate && fabsf(ez) < gate) {
                // Uncalibrated (reference 0): MPU6050 zero-rate offsets can be large.
                const float lim = (biasRef_.x == 0.0f && biasRef_.y == 0.0f && biasRef_.z == 0.0f) ? 0.5f : 0.1f;
                bias_.x = clampf(bias_.x + w_.biasAlpha * ex, biasRef_.x - lim, biasRef_.x + lim);
                bias_.y = clampf(bias_.y + w_.biasAlpha * ey, biasRef_.y - lim, biasRef_.y + lim);
                bias_.z = clampf(bias_.z + w_.biasAlpha * ez, biasRef_.z - lim, biasRef_.z + lim);
            }
        }
    }

    const Quat& quat() const { return q_; }
    Vec3 rates() const { return ratesLp_; }   // rad/s, bias-compensated, filtered
    Vec3 bias() const { return bias_; }       // rad/s
    void euler(float& roll, float& pitch, float& yaw) const { quatToEuler(q_, roll, pitch, yaw); }

private:
    Weights w_{};
    Quat q_{};
    Vec3 ratesLp_{}, bias_{}, biasRef_{};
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
        // Squared comparisons: |  |a| - 1 | < th  <=>  (1-th)^2 < |a|^2 < (1+th)^2,
        // so no sqrt per loop on the FPU-less core.
        float a2 = accBody.dot(accBody);
        float r2 = ratesLp.dot(ratesLp);
        auto accWithin = [&](float th) {
            if (th > 0.99f) th = 0.99f;
            return a2 > (1.0f - th) * (1.0f - th) && a2 < (1.0f + th) * (1.0f + th);
        };
        const bool accNear = accWithin(p_.accTh), accFar = !accWithin(p_.accExitTh);
        const bool rateNear = r2 < p_.rateTh * p_.rateTh;
        const bool rateFar = r2 > p_.rateExitTh * p_.rateExitTh;

        if (landed_) {
            if (accFar || rateFar) t_ += dt; else t_ = 0;
            if (t_ >= p_.exitTime) { landed_ = false; t_ = 0; }
        } else {
            if (accNear && rateNear) t_ += dt; else t_ = 0;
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
