#include "test_harness.h"
#include "../src/estimation/filters.h"
#include <cmath>

using namespace fc;

void test_filters() {
    // LPF: alpha 1 = passthrough.
    Lpf1 l;
    l.setAlpha(1.0f);
    CHECK_NEAR(l.step(3.14f), 3.14f, 1e-6);

    // LPF: converges to constant; alpha 0.5 halves the gap each step.
    l.setAlpha(0.5f);
    l.reset(0);
    l.step(0);
    float y = l.step(8);
    CHECK_NEAR(y, 4.0f, 1e-6);
    CHECK_NEAR(l.step(8), 6.0f, 1e-6);
    for (int i = 0; i < 60; i++) l.step(8);
    CHECK_NEAR(l.value(), 8.0f, 1e-3);

    // Notch: passes DC at steady state.
    NotchFilter nf;
    nf.design(1000, 100, 2.0f);
    float dc = 0;
    for (int i = 0; i < 200; i++) dc = nf.step(1.0f);
    CHECK_NEAR(dc, 1.0f, 0.02f);

    // Notch: attenuates f0 strongly, passes nearby frequencies.
    auto runSine = [&](float freq) {
        nf.reset();
        float rms = 0;
        int n = 4000;
        for (int i = 0; i < n; i++) {
            float t = i / 1000.0f;
            float y = nf.step(sinf(2.0f * (float)M_PI * freq * t));
            if (i > n / 2) rms += y * y;
        }
        return sqrtf(rms / (n / 2));
    };
    float atF0 = runSine(100);
    float near = runSine(60);
    CHECK(atF0 < 0.05f);   // strong attenuation at the notch frequency
    CHECK(near > 0.5f);    // mostly passed
    // Invalid design is a pass-through.
    NotchFilter bad;
    bad.design(1000, 1500, 2.0f);  // f0 >= Nyquist
    CHECK_NEAR(bad.step(0.7f), 0.7f, 1e-6);
}
