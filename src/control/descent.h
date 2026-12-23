// Controlled descent used by the link-loss failsafe: instead of cutting the
// motors at altitude, the craft self-levels and thrust ramps down to idle over
// a fixed time, after which the app disarms. Pure and host-testable; the app
// supplies attitude levelling (STAB with zero stick input) and the disarm.
#pragma once

#include <math.h>

namespace fc {

// Learns the hover thrust from flight: whenever the measured specific force is
// close to 1 g the thrust in use is (nearly) balancing the weight. Accelerating
// climbs and drops are outside the window and are ignored.
class HoverEstimator {
public:
    void reset() { est_ = 0; }
    // thrust: commanded 0..1; upG: specific force along body-up [g].
    void step(float thrust, float upG, float dt) {
        if (upG < 0.85f || upG > 1.15f) return;
        est_ += (dt / (kTau + dt)) * (thrust - est_);
    }
    float value() const { return est_; }

private:
    static constexpr float kTau = 0.5f;   // s
    float est_ = 0;
};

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

    // Begin from the last thrust (0..1), capped at the learned hover thrust so
    // a link lost during a full-throttle climb sinks instead of climbing on.
    // hover <= 0: unknown, no cap. minThrust: floor for the cap.
    void start(float lastThrust, float hover = 0, float minThrust = 0) {
        float cap = (hover > minThrust) ? hover : minThrust;
        if (hover > 0 && lastThrust > cap) lastThrust = cap;
        float t0 = lastThrust * p_.startFrac;
        freshT_ = 0;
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

    // Hand control back? True once the pilot link has been steady for
    // kResumeS with the throttle up. A reloaded page (throttle 0) must not cut
    // the thrust mid-air, so the descent simply continues in that case.
    bool resume(bool linkFresh, float pilotThrust, float minThrust, float dt) {
        if (!active_ || !linkFresh || pilotThrust < minThrust) { freshT_ = 0; return false; }
        freshT_ += dt;
        return freshT_ >= kResumeS;
    }

    bool active() const { return active_; }
    bool finished() const { return active_ && t_ >= p_.durationS; }
    float elapsed() const { return t_; }
    void reset() { active_ = false; t_ = 0; freshT_ = 0; }

private:
    Params p_{};
    static constexpr float kResumeS = 0.3f;
    float thr0_ = 0, t_ = 0, freshT_ = 0;
    bool active_ = false;
};

}  // namespace fc
