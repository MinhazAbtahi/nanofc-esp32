// BMP280 compensation (pure math, host-testable). Datasheet (BST-BMP280-DS001)
// section 8.2 floating-point variant, kept in float32: the target has no FPU
// and no hardware double either, and float is accurate to well under 1 Pa here
// (verified against a double reference in test_baro.cpp).
#pragma once

#include <stdint.h>

namespace fc {

struct Bmp280Trim {
    uint16_t t1 = 0, p1 = 0;
    int16_t t2 = 0, t3 = 0, p2 = 0, p3 = 0, p4 = 0, p5 = 0, p6 = 0, p7 = 0, p8 = 0, p9 = 0;
};

// Raw 20-bit ADC values -> temperature [C] and pressure [Pa].
// Returns false when the sample is unusable (skipped measurement, bad trim).
inline bool bmp280Compensate(const Bmp280Trim& t, uint32_t adcP, uint32_t adcT,
                             float& pressurePa, float& tempC) {
    if (adcP == 0x80000 || adcT == 0x80000) return false;  // measurement skipped
    float fT = (float)adcT, fP = (float)adcP;

    float var1 = (fT / 16384.0f - (float)t.t1 / 1024.0f) * (float)t.t2;
    float var2 = fT / 131072.0f - (float)t.t1 / 8192.0f;
    var2 = var2 * var2 * (float)t.t3;
    float tFine = var1 + var2;
    tempC = tFine / 5120.0f;

    var1 = tFine / 2.0f - 64000.0f;
    var2 = var1 * var1 * (float)t.p6 / 32768.0f;
    var2 = var2 + var1 * (float)t.p5 * 2.0f;
    var2 = var2 / 4.0f + (float)t.p4 * 65536.0f;
    var1 = ((float)t.p3 * var1 * var1 / 524288.0f + (float)t.p2 * var1) / 524288.0f;
    var1 = (1.0f + var1 / 32768.0f) * (float)t.p1;
    if (var1 <= 0.0f) return false;  // also catches P1 == 0 (trim read failed)

    float p = 1048576.0f - fP;
    p = (p - var2 / 4096.0f) * 6250.0f / var1;
    var1 = (float)t.p9 * p * p / 2147483648.0f;
    var2 = p * (float)t.p8 / 32768.0f;
    p = p + (var1 + var2 + (float)t.p7) / 16.0f;

    // BMP280 operating range 300..1100 hPa; anything else is a bad sample.
    if (!(p > 30000.0f && p < 110000.0f)) return false;
    pressurePa = p;
    return true;
}

}  // namespace fc
