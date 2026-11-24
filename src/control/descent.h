// Controlled descent used by the link-loss failsafe: instead of cutting the
// motors at altitude, the craft self-levels and thrust ramps down to idle over
// a fixed time, after which the app disarms. Pure and host-testable; the app
// supplies attitude levelling (STAB with zero stick input) and the disarm.
#pragma once

#include <math.h>

namespace fc {

class AutoDescent {
public:
    struct Params {
        float durationS = 4.0f;    // ramp length; 0 disables (link loss = immediate disarm)
        float startFrac = 0.85f;   // first thrust = last pilot thrust * this (slightly under hover)
        float idle = 0.06f;        // thrust the ramp ends at
    };

    void configure(const Params& p) { p_ = p; }
    bool enabled() const { return p_.durationS > 0.05f; }

    // Link loss while armed: sink under control only if we are plausibly in the
    // air (link had been up, thrust above the ground-idle floor) and the
    // attitude estimate can be trusted; otherwise the caller disarms at once.
    bool shouldDescend(bool linkWasUp, float lastThrust, float minThrust, bool imuOk) const {
        return enabled() && linkWasUp && imuOk && lastThrust >= minThrust;
    }

    // Begin from the last pilot thrust (0..1).
    void start(float lastThrust) {
        float t0 = lastThrust * p_.startFrac;
        thr0_ = (t0 < p_.idle) ? p_.idle : (t0 > 1.0f ? 1.0f : t0);
        t_ = 0;
        active_ = true;
    }

    // Advance by dt, returns the thrust to command.
    float step(float dt) {
        if (!active_) return 0;
        t_ += dt;
        if (t_ >= p_.durationS) return p_.idle;
        return thr0_ + (p_.idle - thr0_) * (t_ / p_.durationS);
    }

    bool active() const { return active_; }
    bool finished() const { return active_ && t_ >= p_.durationS; }
    float elapsed() const { return t_; }
    void reset() { active_ = false; t_ = 0; }

private:
    Params p_{};
    float thr0_ = 0, t_ = 0;
    bool active_ = false;
};

}  // namespace fc
