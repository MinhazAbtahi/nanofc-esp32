// Relay-feedback (Astrom-Hagglund) rate-loop auto-tuner. Pure and host-testable.
//
// The relay runs on the flight task at the loop rate (not in the browser: a
// 20-50 Hz WebSocket round trip would put its own delay into the measurement
// and give gains that are wrong for the 500 Hz loop). While it runs, the tuned
// axis' torque is +/-amp, switching when the measured rate crosses +/-hyst.
// The resulting limit cycle gives the ultimate gain Ku and period Tu of the
// rate loop, from which conservative Tyreus-Luyben PID gains are derived.
#pragma once

#include <stdint.h>
#include <math.h>

namespace fc {

class RelayTuner {
public:
    enum class State : uint8_t { Idle = 0, Running, Done, Aborted };
    enum class Reason : uint8_t {
        None = 0, Timeout, Tilt, RateLimit, Disarmed, LowThrust, UserStop,
        NoOscillation, Inconsistent, Failsafe, BadMode
    };

    static const char* reasonName(Reason r) {
        switch (r) {
            case Reason::None: return "none";
            case Reason::Timeout: return "timeout";
            case Reason::Tilt: return "tilt limit";
            case Reason::RateLimit: return "rate too high (lower amplitude)";
            case Reason::Disarmed: return "disarmed";
            case Reason::LowThrust: return "thrust too low";
            case Reason::UserStop: return "stopped";
            case Reason::NoOscillation: return "no oscillation (raise amplitude)";
            case Reason::Inconsistent: return "oscillation not steady";
            case Reason::Failsafe: return "failsafe";
            case Reason::BadMode: return "need STAB or ACRO mode";
        }
        return "?";
    }

    struct Config {
        float amp = 0.06f;       // relay torque amplitude (normalised -1..1)
        float hyst = 0.05f;      // switching threshold on the measured rate [rad/s] (~3 deg/s, above gyro noise)
        float maxRate = 8.0f;    // abort above this |rate| [rad/s] (~460 deg/s)
        float timeoutS = 12.0f;
        float noOscS = 2.5f;     // abort if the rate never crosses +/-hyst by then
        int skipCycles = 2;      // settling cycles ignored
        int useCycles = 5;       // cycles averaged
    };

    struct Result {
        float ku = 0, tu = 0, amp = 0;       // ultimate gain, period [s], rate amplitude [rad/s]
        float kp = 0, ki = 0, kd = 0;        // Tyreus-Luyben PID for the rate loop
    };

    // Tyreus-Luyben (no-overshoot): Kp = Ku/2.2, Ti = 2.2 Tu, Td = Tu/6.3.
    static Result gainsFrom(float ku, float tu, float rateAmp) {
        Result r;
        r.ku = ku; r.tu = tu; r.amp = rateAmp;
        r.kp = ku / 2.2f;
        r.ki = (tu > 0) ? r.kp / (2.2f * tu) : 0;
        r.kd = r.kp * tu / 6.3f;
        return r;
    }

    void start(const Config& c, int axis) {
        cfg_ = c;
        axis_ = axis;
        state_ = State::Running;
        reason_ = Reason::None;
        out_ = cfg_.amp;
        t_ = 0;
        switches_ = 0;
        nPer_ = 0;
        pkMax_ = -1e9f; pkMin_ = 1e9f;
        lastSwitchT_[0] = lastSwitchT_[1] = 0;
        haveMax_ = haveMin_ = false;
        res_ = Result{};
    }

    // One loop step: feed the measured rate on the tuned axis [rad/s], returns
    // the torque to apply on that axis. No-op unless Running.
    float step(float rate, float dt) {
        if (state_ != State::Running) return 0;
        t_ += dt;

        if (fabsf(rate) > cfg_.maxRate) { abort(Reason::RateLimit); return 0; }
        if (t_ > cfg_.timeoutS) { abort(Reason::Timeout); return 0; }
        if (switches_ == 0 && t_ > cfg_.noOscS) { abort(Reason::NoOscillation); return 0; }

        if (rate > pkMax_) pkMax_ = rate;
        if (rate < pkMin_) pkMin_ = rate;

        // Torque +amp drives the rate up; once it passes +hyst flip to -amp, and
        // vice versa. The swing between two flips gives the amplitude/period.
        if (out_ > 0 && rate > cfg_.hyst) {
            onSwitch(/*upward=*/true);
            out_ = -cfg_.amp;
        } else if (out_ < 0 && rate < -cfg_.hyst) {
            onSwitch(/*upward=*/false);
            out_ = cfg_.amp;
        }
        return state_ == State::Running ? out_ : 0;
    }

    void abort(Reason r) {
        if (state_ != State::Running) return;
        state_ = State::Aborted;
        reason_ = r;
    }
    void reset() { state_ = State::Idle; reason_ = Reason::None; }

    State state() const { return state_; }
    Reason reason() const { return reason_; }
    int axis() const { return axis_; }
    bool running() const { return state_ == State::Running; }
    const Result& result() const { return res_; }
    int cycles() const { return nPer_; }
    const Config& config() const { return cfg_; }

private:
    // A flip at time t_. `upward` = rate just crossed +hyst, so the preceding
    // low swing (min) is complete; otherwise the preceding high swing (max).
    void onSwitch(bool upward) {
        const int dir = upward ? 1 : 0;
        switches_++;
        if (upward) { lastMin_ = pkMin_; haveMin_ = true; }
        else        { lastMax_ = pkMax_; haveMax_ = true; }
        pkMax_ = -1e9f; pkMin_ = 1e9f;

        // Full period = time between two flips in the same direction.
        float prev = lastSwitchT_[dir];
        lastSwitchT_[dir] = t_;
        if (switches_ > 2 * cfg_.skipCycles + 1 && prev > 0 && haveMax_ && haveMin_ && upward) {
            // One complete cycle: store period and peak-to-peak/2.
            if (nPer_ < kMax) {
                per_[nPer_] = t_ - prev;
                amp_[nPer_] = 0.5f * (lastMax_ - lastMin_);
                nPer_++;
            }
            if (nPer_ >= cfg_.useCycles) finish();
        }
    }

    void finish() {
        float sp = 0, sa = 0, pMin = 1e9f, pMax = 0;
        for (int i = 0; i < nPer_; i++) {
            sp += per_[i]; sa += amp_[i];
            if (per_[i] < pMin) pMin = per_[i];
            if (per_[i] > pMax) pMax = per_[i];
        }
        float tu = sp / nPer_, a = sa / nPer_;
        if (tu <= 0 || a <= 1e-4f) { abort(Reason::NoOscillation); return; }
        if (pMax > 1.5f * pMin) { abort(Reason::Inconsistent); return; }
        float ku = 4.0f * cfg_.amp / (3.14159265f * a);
        res_ = gainsFrom(ku, tu, a);
        state_ = State::Done;
    }

    static constexpr int kMax = 16;
    Config cfg_{};
    State state_ = State::Idle;
    Reason reason_ = Reason::None;
    int axis_ = 0;
    float out_ = 0, t_ = 0;
    int switches_ = 0, nPer_ = 0;
    float pkMax_ = -1e9f, pkMin_ = 1e9f, lastMax_ = 0, lastMin_ = 0;
    bool haveMax_ = false, haveMin_ = false;
    float lastSwitchT_[2] = {0, 0};
    float per_[kMax] = {}, amp_[kMax] = {};
    Result res_{};
};

}  // namespace fc
