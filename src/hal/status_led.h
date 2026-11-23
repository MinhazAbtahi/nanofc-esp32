// Status LED patterns: solid (armed), heartbeat (disarmed), fast blink
// (failsafe), double blink (AP provisioning). Non-blocking.
#pragma once

#include <stdint.h>
#include <Arduino.h>

namespace fc {

class StatusLed {
public:
    enum class Pattern : uint8_t { Off = 0, Armed, Heartbeat, Failsafe, ApProvision };

    void begin(int pin, bool activeLow) {
        pin_ = pin;
        activeLow_ = activeLow;
        pinMode(pin_, OUTPUT);
        apply(false);
    }

    void setPattern(Pattern p) { pat_ = p; }

    void update(uint32_t nowMs) {
        bool on = false;
        switch (pat_) {
            case Pattern::Armed: on = true; break;
            case Pattern::Off: on = false; break;
            case Pattern::Heartbeat:  // 80 ms pulse every 1000 ms
                on = (nowMs % 1000) < 80;
                break;
            case Pattern::Failsafe:  // 5 Hz
                on = (nowMs % 200) < 100;
                break;
            case Pattern::ApProvision:  // double blink
                on = ((nowMs % 800) < 70) || ((nowMs % 800) >= 140 && (nowMs % 800) < 210);
                break;
        }
        apply(on);
    }

private:
    void apply(bool on) {
        if (activeLow_) on = !on;
        digitalWrite(pin_, on ? HIGH : LOW);
    }

    int pin_ = -1;
    bool activeLow_ = false;
    Pattern pat_ = Pattern::Off;
};

}  // namespace fc
