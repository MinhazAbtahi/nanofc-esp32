// PID with integrator windup clamp, derivative-on-measurement and D low-pass.
// Pure; gains are injected (from the parameter system) so host tests can drive it.
#pragma once

#include "../estimation/filters.h"

namespace fc {

class Pid {
public:
    struct Config {
        float p = 0, i = 0, d = 0;
        float windup = 0;    // integrator clamp, 0 = unlimited
        float dAlpha = 1;    // per-sample alpha of the D-term low-pass
        float outLimit = 0;  // output clamp, 0 = unlimited
    };

    void configure(const Config& c) { cfg_ = c; dFilt_.setAlpha(c.dAlpha); }
    const Config& config() const { return cfg_; }

    void reset() {
        integ_ = 0; dFilt_.reset(0); prevMeas_ = 0; hasPrev_ = false;
    }

    // Integrator gate. While inactive the integrator is held at zero (not
    // frozen), so error accumulated while sitting on the ground or disarmed
    // can never be carried into takeoff. P and D keep running.
    void setIntegratorActive(bool on) {
        iActive_ = on;
        if (!on) integ_ = 0;
    }
    bool integratorActive() const { return iActive_; }

    // One update. dt in seconds (clamped by caller).
    float step(float target, float meas, float dt) {
        float err = target - meas;

        // Derivative on measurement (negative sign so it damps response).
        float dTerm = 0;
        if (cfg_.d > 0 && dt > 1e-6f) {
            float dMeas = hasPrev_ ? (meas - prevMeas_) / dt : 0.0f;
            dTerm = -cfg_.d * dFilt_.step(dMeas);
        }

        // Integrator with windup clamp.
        if (cfg_.i != 0 && iActive_) {
            integ_ += cfg_.i * err * dt;
            if (cfg_.windup > 0) {
                if (integ_ > cfg_.windup) integ_ = cfg_.windup;
                if (integ_ < -cfg_.windup) integ_ = -cfg_.windup;
            }
        }

        prevMeas_ = meas;
        hasPrev_ = true;

        float out = cfg_.p * err + integ_ + dTerm;
        if (cfg_.outLimit > 0) {
            if (out > cfg_.outLimit) out = cfg_.outLimit;
            if (out < -cfg_.outLimit) out = -cfg_.outLimit;
        }
        return out;
    }

    float integrator() const { return integ_; }

private:
    Config cfg_{};
    Lpf1 dFilt_;
    float integ_ = 0, prevMeas_ = 0;
    bool hasPrev_ = false;
    bool iActive_ = true;
};

}  // namespace fc
