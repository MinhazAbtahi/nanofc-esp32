// First-order low-pass and biquad notch filters (pure, host-testable).
#pragma once

#include <math.h>

namespace fc {

// y += alpha * (x - y), alpha in (0, 1]; alpha = 1 passes through.
class Lpf1 {
public:
    void setAlpha(float a) { a_ = clampA(a); }
    void reset(float y = 0) { y_ = y; }
    float step(float x) {
        y_ += a_ * (x - y_);
        return y_;
    }
    float value() const { return y_; }

private:
    static float clampA(float a) { return (a < 1e-4f) ? 1e-4f : (a > 1.0f) ? 1.0f : a; }
    float a_ = 1.0f, y_ = 0.0f;
};

// RBJ biquad notch, direct form 1.
class NotchFilter {
public:
    // fs sample rate [Hz], f0 notch center [Hz], q quality (higher = narrower).
    void design(float fs, float f0, float q) {
        if (f0 <= 0 || f0 >= fs * 0.5f || q <= 0) { active_ = false; return; }
        float w0 = 2.0f * 3.14159265f * f0 / fs;
        float cw = cosf(w0), sw = sinf(w0);
        float al = sw / (2.0f * q), n = 1.0f / (1.0f + al);
        b0_ = n; b1_ = -2.0f * cw * n; b2_ = n;
        a1_ = -2.0f * cw * n; a2_ = (1.0f - al) * n;
        active_ = true;
    }
    float step(float x) {
        if (!active_) return x;
        float y = b0_ * x + b1_ * x1_ + b2_ * x2_ - a1_ * y1_ - a2_ * y2_;
        x2_ = x1_; x1_ = x; y2_ = y1_; y1_ = y;
        return y;
    }
    void reset() { x1_ = x2_ = y1_ = y2_ = 0; }

private:
    bool active_ = false;
    float b0_ = 1, b1_ = 0, b2_ = 0, a1_ = 0, a2_ = 0;
    float x1_ = 0, x2_ = 0, y1_ = 0, y2_ = 0;
};

}  // namespace fc
