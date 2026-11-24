// Motor PWM output: LEDC, 38 kHz / 10-bit duty (stock board settings).
// arduino-esp32 core 3.x API: ledcAttach(pin, freq, res) auto-allocates.
#pragma once

#include <stdint.h>
#include <Arduino.h>
#include "../estimation/quaternion.h"

namespace fc {

class PwmOut {
public:
    bool begin(const int pins[4], uint32_t freq, uint8_t resBits, bool invert) {
        freq_ = freq;
        res_ = resBits;
        invert_ = invert;
        maxDuty_ = (1u << resBits) - 1u;
        bool ok = true;
        for (int i = 0; i < 4; i++) {
            pins_[i] = pins[i];
            ok &= ledcAttach(pins[i], freq, resBits);
            write(i, 0.0f);
        }
        return ok;
    }

    // duty01 in [0, 1].
    void write(int idx, float duty01) {
        if (idx < 0 || idx > 3) return;
        float d = clampf(duty01, 0.0f, 1.0f);
        uint32_t duty = (uint32_t)(d * maxDuty_ + 0.5f);
        if (invert_) duty = maxDuty_ - duty;
        out_[idx] = d;
        if (duty == lastDuty_[idx]) return;   // skip the LEDC call when nothing changed
        lastDuty_[idx] = duty;
        ledcWrite(pins_[idx], duty);
    }

    void allOff() { for (int i = 0; i < 4; i++) write(i, invert_ ? 1.0f : 0.0f); }

    float commanded(int idx) const { return out_[idx]; }  // pre-invert duty
    uint32_t freq() const { return freq_; }
    uint8_t resolution() const { return res_; }

private:
    int pins_[4] = {-1, -1, -1, -1};
    uint32_t freq_ = 38000, maxDuty_ = 1023;
    uint8_t res_ = 10;
    bool invert_ = false;
    float out_[4] = {0, 0, 0, 0};
    uint32_t lastDuty_[4] = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};
};

}  // namespace fc
