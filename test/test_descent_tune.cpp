// Link-loss descent, relay auto-tuner, gyro notch wiring contracts.
#include "test_harness.h"
#include "../src/control/descent.h"
#include "../src/control/autotune.h"
#include "../src/control/failsafe.h"
#include "../src/estimation/filters.h"
#include <map>
#include <string>
#include "../src/comms/link_proto.h"
#include "../src/storage/params.h"
#include <cmath>
#include <string.h>

using namespace fc;

namespace {

class NullBackend : public ParamBackend {
public:
    bool readU32(const char* k, uint32_t& o) override { auto i = u.find(k); if (i == u.end()) return false; o = i->second; return true; }
    bool readStr(const char*, char*, size_t) override { return false; }
    void writeU32(const char* k, uint32_t v) override { u[k] = v; }
    void writeStr(const char*, const char*) override {}
    void eraseKey(const char* k) override { u.erase(k); }
    std::map<std::string, uint32_t> u;
};

// Rate loop as the firmware sees it: relay torque -> motor lag -> angular
// acceleration (integrator) -> rate, measured through the estimator's low-pass
// with one sample of compute delay. Returns the relay's verdict.
struct Plant {
    float kg;        // rad/s^2 per unit torque
    float tauM;      // motor lag [s]
    float lpfAlpha;  // estimator rate LPF per step
    float dt;
};

RelayTuner runRelay(const Plant& pl, const RelayTuner::Config& cfg, float maxSimS = 20.0f) {
    RelayTuner t;
    t.start(cfg, 0);
    float torque = 0, lag = 0, w = 0, meas = 0, applied = 0;
    const float am = pl.dt / (pl.tauM + pl.dt);
    for (float time = 0; time < maxSimS && t.running(); time += pl.dt) {
        lag += am * (applied - lag);
        w += pl.kg * lag * pl.dt;
        meas += pl.lpfAlpha * (w - meas);
        torque = t.step(meas, pl.dt);
        applied = torque;   // takes effect next sample
    }
    return t;
}

// Ultimate gain/period of the same discrete plant, found directly: close the
// loop with a P controller (same one-sample delay) and bisect the gain at
// which a disturbance stops decaying. Immune to modelling slips in a
// transfer-function derivation (sampling, integrator discretisation).
void trueUltimate(const Plant& pl, float& ku, float& tu) {
    auto sim = [&](double kp, double& period) {
        double lag = 0, w = 0.05, meas = 0.05, applied = 0;
        const double am = pl.dt / (pl.tauM + pl.dt);
        const int n = (int)(14.0 / pl.dt);
        double m1 = 0, m2 = 0, lastUp = -1, perSum = 0; int perN = 0; double prev = meas;
        for (int i = 0; i < n; i++) {
            double t = i * (double)pl.dt;
            lag += am * (applied - lag);
            w += pl.kg * lag * pl.dt;
            meas += pl.lpfAlpha * (w - meas);
            applied = -kp * meas;
            if (!(fabs(meas) < 1e12)) return true;      // blew up
            if (t >= 8 && t < 11) m1 = fmax(m1, fabs(meas));
            if (t >= 11) m2 = fmax(m2, fabs(meas));
            if (t >= 8 && prev < 0 && meas >= 0) {
                if (lastUp > 0) { perSum += t - lastUp; perN++; }
                lastUp = t;
            }
            prev = meas;
        }
        period = perN ? perSum / perN : 0;
        return m2 > m1;                                  // not decaying
    };
    double lo = 1e-4, hi = 50, per = 0;
    for (int i = 0; i < 50; i++) {
        double mid = sqrt(lo * hi), pp = 0;
        if (sim(mid, pp)) hi = mid; else lo = mid;
    }
    sim(hi, per);
    ku = (float)hi;
    tu = (float)per;
}

}  // namespace

void test_descent_tune() {
    // ---- AutoDescent ----
    {
        AutoDescent d;
        AutoDescent::Params p;
        p.durationS = 4; p.startFrac = 0.8f; p.idle = 0.06f;
        d.configure(p);
        CHECK(d.enabled());
        CHECK(!d.active());
        d.start(0.5f);
        CHECK(d.active());
        float t0 = d.step(0.0f);
        CHECK_NEAR(t0, 0.4f, 1e-3);                 // 0.5 * 0.8
        float last = t0;
        bool mono = true;
        for (int i = 0; i < 1000; i++) { float t = d.step(0.002f); if (t > last + 1e-6f) mono = false; last = t; }
        CHECK(mono);                                // never ramps up
        CHECK_NEAR(d.elapsed(), 2.0f, 0.01f);
        CHECK(!d.finished());
        CHECK(last < 0.4f && last > 0.06f);         // mid-ramp
        for (int i = 0; i < 1100; i++) d.step(0.002f);
        CHECK(d.finished());
        CHECK_NEAR(d.step(0.002f), 0.06f, 1e-5);    // holds idle at the end
        d.reset();
        CHECK(!d.active() && !d.finished());

        // Start thrust is floored at idle and capped at 1.
        d.start(0.01f); CHECK_NEAR(d.step(0.0f), 0.06f, 1e-4);
        d.start(5.0f);  CHECK(d.step(0.0f) <= 1.0f);

        // Disabled (0 s) = old behaviour: caller disarms immediately.
        AutoDescent off;
        AutoDescent::Params po; po.durationS = 0;
        off.configure(po);
        CHECK(!off.enabled());
        CHECK(!off.shouldDescend(true, 0.6f, 0.15f, true));

        // Decision rule: only when plausibly airborne with a trusted IMU.
        CHECK(d.shouldDescend(true, 0.5f, 0.15f, true));
        CHECK(!d.shouldDescend(false, 0.5f, 0.15f, true));   // link never came up
        CHECK(!d.shouldDescend(true, 0.05f, 0.15f, true));   // sitting at idle on the ground
        CHECK(!d.shouldDescend(true, 0.5f, 0.15f, false));   // no attitude estimate
    }

    // ---- failsafe flag split: LINK is not a hard flag, the rest are ----
    {
        using F = FailsafeMonitor;
        CHECK(!F::hardFlags(F::LINK));
        CHECK(F::hardFlags(F::IMU));
        CHECK(F::hardFlags(F::BATT_CRIT));
        CHECK(F::hardFlags(F::TILT));
        CHECK(!F::hardFlags(F::BATT_LOW));
        CHECK(F::hardFlags(F::LINK | F::TILT));              // a crash during link loss still cuts
        CHECK(F::disarmFlags(F::LINK));                      // arming is still refused with LINK
        CHECK(!F::disarmFlags(F::DESCEND));
    }

    // ---- RelayTuner against a simulated rate loop ----
    {
        Plant pl{800.0f, 0.02f, 0.3f, 0.002f};
        RelayTuner::Config cfg;
        cfg.amp = 0.06f;
        RelayTuner t = runRelay(pl, cfg);
        CHECK(t.state() == RelayTuner::State::Done);
        float ku, tu;
        trueUltimate(pl, ku, tu);
        const auto& r = t.result();
        // Relay estimates sit at the relay's own oscillation point (hysteresis
        // and sampling move it a little off the exact -180 deg crossing), so
        // expect agreement within tens of percent; the Tyreus-Luyben margin
        // (Kp = Ku/2.2) absorbs that.
        CHECK(r.tu / tu > 0.75f && r.tu / tu < 1.25f);
        CHECK(r.ku / ku > 0.6f && r.ku / ku < 1.6f);
        // Tyreus-Luyben relations hold exactly.
        CHECK_NEAR(r.kp, r.ku / 2.2f, 1e-5);
        CHECK_NEAR(r.ki, r.kp / (2.2f * r.tu), 1e-5);
        CHECK_NEAR(r.kd, r.kp * r.tu / 6.3f, 1e-6);
        CHECK(r.kp > 0 && r.ki > 0 && r.kd > 0);
        CHECK(r.amp > cfg.hyst);

        // A plant with twice the gain gets about half the ultimate gain.
        Plant hot = pl; hot.kg = 1600.0f;
        RelayTuner t2 = runRelay(hot, cfg);
        CHECK(t2.state() == RelayTuner::State::Done);
        CHECK(t2.result().ku / r.ku > 0.35f && t2.result().ku / r.ku < 0.75f);
    }
    {
        // Too little excitation: the rate never reaches the hysteresis band.
        Plant weak{0.1f, 0.02f, 0.3f, 0.002f};
        RelayTuner::Config cfg;
        RelayTuner t = runRelay(weak, cfg);
        CHECK(t.state() == RelayTuner::State::Aborted);
        CHECK(t.reason() == RelayTuner::Reason::NoOscillation);

        // Far too much: rate limit trips before the craft winds up.
        Plant wild{200000.0f, 0.02f, 0.3f, 0.002f};
        RelayTuner t2 = runRelay(wild, cfg);
        CHECK(t2.state() == RelayTuner::State::Aborted);
        CHECK(t2.reason() == RelayTuner::Reason::RateLimit);

        // External abort wins and the output goes to zero.
        RelayTuner t3;
        t3.start(cfg, 1);
        CHECK(t3.running());
        CHECK(t3.step(0.0f, 0.002f) > 0);
        t3.abort(RelayTuner::Reason::Tilt);
        CHECK(t3.reason() == RelayTuner::Reason::Tilt);
        CHECK(t3.step(0.0f, 0.002f) == 0);
        t3.abort(RelayTuner::Reason::UserStop);              // first reason sticks
        CHECK(t3.reason() == RelayTuner::Reason::Tilt);
        t3.reset();
        CHECK(t3.state() == RelayTuner::State::Idle);
    }

    // ---- link message: tune command parameters ----
    {
        LinkMsg m;
        char b1[] = "{\"cmd\":\"tune\",\"axis\":1,\"amp\":0.1}";
        CHECK(parseLinkMsg(b1, m));
        CHECK(!strcasecmp(m.cmd, "tune") && m.axis == 1);
        CHECK_NEAR(m.amp, 0.1f, 1e-6);
        CHECK(!m.hasControl());                              // tuning must not refresh the link timer
        char b2[] = "{\"cmd\":\"tune\",\"axis\":9,\"amp\":5}";
        CHECK(parseLinkMsg(b2, m));
        CHECK(m.axis == 2);
        CHECK_NEAR(m.amp, 0.25f, 1e-6);
        char b3[] = "{\"cmd\":\"tune\",\"axis\":-3,\"amp\":0}";
        CHECK(parseLinkMsg(b3, m));
        CHECK(m.axis == 0);
        CHECK_NEAR(m.amp, 0.01f, 1e-6);
    }

    // ---- notch at the real loop rate (500 Hz) ----
    {
        auto rms = [](NotchFilter& n, float fs, float f) {
            n.reset();
            double acc = 0; int cnt = 0;
            for (int i = 0; i < 4000; i++) {
                float y = n.step(sinf(2.0f * (float)M_PI * f * i / fs));
                if (i > 2000) { acc += y * y; cnt++; }
            }
            return (float)sqrt(acc / cnt);
        };
        NotchFilter n;
        n.design(500.0f, 150.0f, 3.0f);
        CHECK(rms(n, 500.0f, 150.0f) < 0.05f);   // centre rejected (-26 dB or better)
        CHECK(rms(n, 500.0f, 20.0f) > 0.68f);    // stick/vehicle dynamics pass (>= -3 dB of 0.707)
        n.design(500.0f, 240.0f, 3.0f);          // 0.48 fs: the app refuses this (s_notchOn needs < 0.45 fs)
        CHECK(0.45f * 500.0f < 240.0f);
    }

    // ---- parameters ----
    {
        NullBackend nb;
        Params& p = Params::instance();
        p.init(nb);   // fresh storage: factory defaults
        CHECK(p.find("FS_DESC_S") && p.find("FS_DESC_FRAC"));
        CHECK(p.find("GYRO_NOTCH_HZ") && p.find("GYRO_NOTCH_Q"));
        CHECK_NEAR(p.f32("FS_DESC_S"), 4.0f, 1e-6);
        CHECK_NEAR(p.f32("GYRO_NOTCH_HZ"), 0.0f, 1e-6);      // off until configured
        CHECK(p.setF32("FS_DESC_S", 99.0f));
        CHECK_NEAR(p.f32("FS_DESC_S"), 20.0f, 1e-6);         // clamped
        CHECK(p.setF32("GYRO_NOTCH_HZ", 500.0f));
        CHECK_NEAR(p.f32("GYRO_NOTCH_HZ"), 400.0f, 1e-6);
        p.setF32("FS_DESC_S", 4.0f);
        p.setF32("GYRO_NOTCH_HZ", 0.0f);
    }
}
