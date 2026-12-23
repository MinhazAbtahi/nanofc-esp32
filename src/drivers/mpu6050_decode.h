// MPU6050 raw-register decoding (pure, host-testable): big-endian int16 words,
// LSB scaling for the configured ranges (+-500 dps, +-4 g) and the chip->body
// axis map (chip: X fwd, Y left, Z up  ->  body: X fwd, Y right, Z down).
#pragma once

#include <stdint.h>
#include <string.h>
#include "../estimation/quaternion.h"

namespace fc {
namespace mpudec {

constexpr float GYRO_LSB_PER_DPS = 65.5f;   // GYRO_CONFIG = 0x08 (+-500 dps)
constexpr float ACC_LSB_PER_G = 8192.0f;    // ACCEL_CONFIG = 0x08 (+-4 g)

inline float s16(const uint8_t* p) { return (float)(int16_t)(((uint16_t)p[0] << 8) | p[1]); }

inline Vec3 mapAxes(const Vec3& c) { return Vec3{c.x, -c.y, -c.z}; }

// 6 bytes (X,Y,Z high/low) -> body-frame vector scaled by 1/lsb.
inline Vec3 decodeVec(const uint8_t* b, float lsb) {
    const float k = 1.0f / lsb;
    return mapAxes(Vec3{s16(b) * k, s16(b + 2) * k, s16(b + 4) * k});
}

inline float decodeTempC(const uint8_t* b) { return s16(b) / 340.0f + 36.53f; }

// Plausibility check on full 14-byte frames. An MPU that lost power and came
// back sleeps with its registers at zero, and one put to sleep repeats its last
// sample; both still ACK, so the bus alone reports success.
class FrameCheck {
public:
    static constexpr uint8_t FROZEN_LIMIT = 5;   // identical frames in a row (noise makes even 2 unlikely)

    void reset() { have_ = false; same_ = 0; }

    bool ok(const uint8_t b[14]) {
        bool accZero = true;
        for (int i = 0; i < 6; i++) accZero = accZero && b[i] == 0;
        if (have_ && memcmp(b, last_, 14) == 0) { if (same_ < 255) same_++; }
        else same_ = 0;
        memcpy(last_, b, 14);
        have_ = true;
        return !accZero && same_ < FROZEN_LIMIT;
    }

private:
    uint8_t last_[14] = {0};
    uint8_t same_ = 0;
    bool have_ = false;
};

}  // namespace mpudec
}  // namespace fc
