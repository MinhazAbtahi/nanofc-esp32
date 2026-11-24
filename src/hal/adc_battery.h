// Battery voltage via ADC + resistor divider, EMA-smoothed.
// GPIO2 (ADC1_CH2) per SPEC §1; note the strapping-pin caveat in the checklist.
#pragma once

#include <stdint.h>
#include <Arduino.h>
#include "../estimation/quaternion.h"

namespace fc {

class AdcBattery {
public:
    void begin(int pin) {
        pin_ = pin;
        pinMode(pin_, ANALOG);   // configure as an ADC channel first (else the core logs an error)
        analogSetPinAttenuation(pin_, ADC_11db);
        started_ = true;
        readOnce();  // first read primes the ADC
    }

    // Divider/calibration/cell count; safe to call at any time (the flight
    // task re-applies it whenever parameters change).
    void configure(float dividerRatio, float calFactor, uint8_t cells) {
        div_ = dividerRatio;
        cal_ = calFactor;
        cells_ = (cells < 1) ? 1.0f : (float)cells;
    }

    // Take one sample; smooths internally. Call at ~20 Hz from the flight task.
    void sample() {
        if (!started_) return;
        float v = readOnce();
        packV_ = (packV_ < 0.1f) ? v : packV_ + 0.05f * (v - packV_);
    }

    float packV() const { return packV_; }
    float cellV() const { return packV_ / cells_; }
    bool valid() const { return packV_ > 0.5f; }

private:
    float readOnce() {
        uint32_t mv = analogReadMilliVolts(pin_);
        return mv * 0.001f * div_ * cal_;
    }

    int pin_ = -1;
    float div_ = 2.0f, cal_ = 1.0f, cells_ = 1.0f;
    float packV_ = -1;  // invalid until first sample
    bool started_ = false;
};

}  // namespace fc
