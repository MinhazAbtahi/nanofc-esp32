// Barometric altitude: BMP280 pressure -> filtered altitude, climb rate and
// a 0..1 confidence value used by the altitude-hold gates.
#pragma once

#include <stdint.h>
#include <math.h>
#include "filters.h"
#include "quaternion.h"

namespace fc {

class BaroAltitude {
public:
    struct Params {
        float lpfAltAlpha = 0.35f;   // per-sample altitude LPF (~15 Hz feed)
        float lpfVzAlpha = 0.2f;     // climb-rate LPF
        float jitterToConf = 0.3f;   // m of stddev that eats all confidence
        uint32_t freshMs = 300;      // samples older than this decay confidence
        uint32_t staleMs = 900;      // fully stale after this
    };

    void configure(const Params& p) { p_ = p; altFilt_.setAlpha(p.lpfAltAlpha); vzFilt_.setAlpha(p.lpfVzAlpha); }
    void setQnh(float pa) { qnh_ = pa; }

    void reset() {
        ready_ = false; samples_ = 0; conf_ = 0; vz_ = 0;
        baseline_ = 0; jitter_ = 0; lastMs_ = 0;
        altFilt_.reset(0); vzFilt_.reset(0);
    }

    // feed one calibrated pressure sample [Pa]. nowMs: millis() timestamp.
    void feed(float pressurePa, uint32_t nowMs) {
        // International barometric formula, sea-level QNH.
        float ratio = pressurePa / qnh_;
        float alt = 44330.0f * (1.0f - powf(ratio, 0.19029496f));  // ~1/5.255

        if (!ready_) {
            altFilt_.reset(alt);
            lastAlt_ = alt;
            lastMs_ = nowMs;
            ready_ = true;
        }

        float f = altFilt_.step(alt);

        // Jitter (noise) estimate: EWMA of squared deviation, ~m^2.
        float d = f - alt;
        jitter_ = 0.95f * jitter_ + 0.05f * (d * d);

        // Climb rate from consecutive filtered samples.
        float dt = (nowMs - lastMs_) * 0.001f;
        if (dt > 0.005f && dt < 1.0f) {
            vz_ = vzFilt_.step((f - lastAlt_) / dt);
        }
        lastAlt_ = f;
        lastMs_ = nowMs;
        samples_++;

        // Confidence: penalize noise and staleness.
        float conf = clampf(1.0f - sqrtf(jitter_) / p_.jitterToConf, 0.0f, 1.0f);
        uint32_t age = nowMs - lastMs_;
        if (age > p_.freshMs) {
            conf *= 1.0f - (float)(age - p_.freshMs) / (float)(p_.staleMs - p_.freshMs);
            if (conf < 0) conf = 0;
        }
        conf_ = (samples_ < 5) ? 0.0f : conf;
    }

    bool ready() const { return ready_; }
    uint32_t sampleCount() const { return samples_; }
    float altitude() const { return altFilt_.value(); }  // m ASL estimate
    float climbRate() const { return vz_; }              // m/s
    float confidence() const { return conf_; }

    void captureBaseline() { baseline_ = altitude(); }
    float agl() const { return altitude() - baseline_; }

private:
    Params p_{};
    Lpf1 altFilt_, vzFilt_;
    float qnh_ = 101325.0f;
    float baseline_ = 0, lastAlt_ = 0, vz_ = 0, jitter_ = 0, conf_ = 0;
    uint32_t lastMs_ = 0, samples_ = 0;
    bool ready_ = false;
};

}  // namespace fc
