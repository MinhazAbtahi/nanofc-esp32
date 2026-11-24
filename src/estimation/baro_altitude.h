// Barometric altitude: BMP280 pressure -> filtered altitude, climb rate and
// a 0..1 confidence value used by the altitude-hold gates.
//
// Freshness: feed() is only called when a new sample arrives, so staleness has
// to be evaluated from a clock that keeps running without samples. Call
// tick(nowMs) every flight loop; a baro that stops delivering decays the
// confidence to 0 and drops ready(), which releases altitude hold.
#pragma once

#include <stdint.h>
#include <math.h>
#include "filters.h"
#include "quaternion.h"

namespace fc {

class BaroAltitude {
public:
    struct Params {
        float lpfAltAlpha = 0.35f;   // per-sample altitude LPF (~13 Hz feed)
        float lpfVzAlpha = 0.2f;     // climb-rate LPF
        float jitterToConf = 0.3f;   // m of stddev that eats all confidence
        uint32_t freshMs = 300;      // samples older than this decay confidence
        uint32_t staleMs = 900;      // fully stale (ready() false) after this
        uint32_t minSamples = 5;     // samples before confidence is non-zero
    };

    void configure(const Params& p) { p_ = p; altFilt_.setAlpha(p.lpfAltAlpha); vzFilt_.setAlpha(p.lpfVzAlpha); }
    void setQnh(float pa) { if (pa > 1000.0f) qnh_ = pa; }

    void reset() {
        ready_ = false; samples_ = 0; conf_ = 0; baseConf_ = 0; vz_ = 0;
        baseline_ = 0; jitter_ = 0; lastMs_ = 0; lastAlt_ = 0; haveSample_ = false;
        altFilt_.reset(0); vzFilt_.reset(0);
    }

    // Feed one calibrated pressure sample [Pa]. nowMs: millis() timestamp.
    void feed(float pressurePa, uint32_t nowMs) {
        // International barometric formula, sea-level QNH.
        float ratio = pressurePa / qnh_;
        float alt = 44330.0f * (1.0f - powf(ratio, 0.19029496f));  // ~1/5.255

        // Sampling resumed after a gap long enough to have gone stale: the old
        // filter state and climb rate are meaningless, start over.
        if (haveSample_ && nowMs - lastMs_ > p_.staleMs) restart();

        float dt = haveSample_ ? (nowMs - lastMs_) * 0.001f : 0.0f;
        if (!haveSample_) {
            altFilt_.reset(alt);
            vzFilt_.reset(0);
            lastAlt_ = alt;
            haveSample_ = true;
        }

        float f = altFilt_.step(alt);

        // Jitter (noise) estimate: EWMA of squared deviation, ~m^2.
        float d = f - alt;
        jitter_ = 0.95f * jitter_ + 0.05f * (d * d);

        // Climb rate from consecutive filtered samples.
        if (dt > 0.005f && dt < 1.0f) {
            vz_ = vzFilt_.step((f - lastAlt_) / dt);
        }
        lastAlt_ = f;
        lastMs_ = nowMs;
        samples_++;

        baseConf_ = clampf(1.0f - sqrtf(jitter_) / p_.jitterToConf, 0.0f, 1.0f);
        if (samples_ >= p_.minSamples) ready_ = true;
        conf_ = (samples_ < p_.minSamples) ? 0.0f : baseConf_;
    }

    // Advance the freshness clock. Call every loop with the current time,
    // whether or not a sample arrived.
    void tick(uint32_t nowMs) {
        if (!haveSample_) return;
        uint32_t age = nowMs - lastMs_;   // lastMs_ = time of the last real sample
        if (age >= p_.staleMs) {
            ready_ = false;
            conf_ = 0;
            vz_ = 0;                      // a frozen climb rate must not be acted on
            return;
        }
        float c = (samples_ < p_.minSamples) ? 0.0f : baseConf_;
        if (age > p_.freshMs) {
            c *= 1.0f - (float)(age - p_.freshMs) / (float)(p_.staleMs - p_.freshMs);
            if (c < 0) c = 0;
        }
        conf_ = c;
    }

    bool ready() const { return ready_; }
    uint32_t sampleCount() const { return samples_; }
    float altitude() const { return altFilt_.value(); }  // m ASL estimate
    float climbRate() const { return vz_; }              // m/s
    float confidence() const { return conf_; }

    void captureBaseline() { baseline_ = altitude(); }
    float agl() const { return altitude() - baseline_; }

private:
    void restart() {
        haveSample_ = false;
        samples_ = 0;
        jitter_ = 0;
        vz_ = 0;
        conf_ = baseConf_ = 0;
        ready_ = false;
    }

    Params p_{};
    Lpf1 altFilt_, vzFilt_;
    float qnh_ = 101325.0f;
    float baseline_ = 0, lastAlt_ = 0, vz_ = 0, jitter_ = 0, conf_ = 0, baseConf_ = 0;
    uint32_t lastMs_ = 0, samples_ = 0;
    bool ready_ = false, haveSample_ = false;
};

}  // namespace fc
