// Small pure helpers shared by the app layer (host-testable, no Arduino).
#pragma once

#include <stdint.h>
#include <math.h>

namespace fc {

// Wrap-safe "has `now` reached `target`" for 32-bit millisecond counters.
// Correct across the 49.7-day wrap as long as the two are < 24.8 days apart.
inline bool timeReached(uint32_t now, uint32_t target) {
    return (int32_t)(now - target) >= 0;
}

// Age of timestamp `then` at `now`. Another task may stamp `then` slightly after
// this task sampled `now` (it runs while we wait on I2C); plain unsigned
// subtraction would turn that into ~49 days. Up to 10 s ahead reads as age 0.
inline uint32_t ageMs(uint32_t now, uint32_t then) {
    uint32_t d = now - then;
    return d > 0xFFFFFFFFu - 10000u ? 0 : d;
}

// A per-step low-pass / blend weight `alphaAtRef` is specified for a loop
// running at refHz. Return the weight giving the same time response at hz:
// 1 - (1 - a)^(refHz/hz). Identity when hz == refHz.
inline float scaleAlpha(float alphaAtRef, float refHz, float hz) {
    if (alphaAtRef <= 0.0f) return 0.0f;
    if (alphaAtRef >= 1.0f) return 1.0f;
    if (hz < 1.0f || refHz < 1.0f) return alphaAtRef;
    float ratio = refHz / hz;
    if (ratio > 0.999f && ratio < 1.001f) return alphaAtRef;
    return 1.0f - powf(1.0f - alphaAtRef, ratio);
}

// LEDC derives its counter from an 80 MHz source: freq * 2^bits must not
// exceed it. Largest resolution (<= wantBits, >= 1) that is valid at freq.
inline uint8_t pwmMaxResolution(uint32_t freqHz, uint8_t wantBits) {
    if (freqHz == 0) return wantBits;
    uint8_t bits = wantBits;
    while (bits > 1 && ((uint64_t)freqHz << bits) > 80000000ull) bits--;
    return bits;
}

}  // namespace fc
