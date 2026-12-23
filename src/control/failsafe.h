// Failsafe monitor: accumulates evidence and produces flags. Pure logic;
// the app layer maps flags to actions (disarm / warn / LED).
#pragma once

#include <stdint.h>
#include <math.h>
#include "../estimation/quaternion.h"

namespace fc {

class FailsafeMonitor {
public:
    // Bit flags (telemetry-exposed as a numeric mask).
    static constexpr uint8_t LINK = 1 << 0;
    static constexpr uint8_t IMU = 1 << 1;
    static constexpr uint8_t BATT_LOW = 1 << 2;
    static constexpr uint8_t BATT_CRIT = 1 << 3;
    static constexpr uint8_t TILT = 1 << 4;
    // Set by the app (not by update()) while the link-loss descent runs.
    static constexpr uint8_t DESCEND = 1 << 5;

    struct Params {
        uint32_t linkTimeoutMs = 1000;  // no /control update while armed
        uint8_t imuFailLimit = 50;      // consecutive failed IMU reads
        uint32_t imuTimeoutMs = 100;    // no good IMU sample for this long (reads may time out slowly)
        float battLowV = 3.4f;          // per cell
        float battCritV = 3.2f;         // per cell
        float tiltFailRad = 85.0f * DEG2RAD;
        float tiltTimeS = 0.3f;         // sustained tilt before flagging
    };

    struct Input {
        bool armed = false;
        bool flying = false;        // armed and not landed
        uint32_t controlAgeMs = 0;  // since last /control update
        uint8_t imuFailStreak = 0;
        uint32_t imuAgeMs = 0;      // since the last good IMU sample
        float cellVoltage = 4.0f;
        float tilt = 0;             // rad
    };

    void configure(const Params& p) {
        p_ = p;
        tiltT_ = 0;  // param change / boot resets the sustained-tilt timer
    }

    uint8_t update(const Input& in, float dt) {
        uint8_t f = 0;

        if (in.armed && in.controlAgeMs > p_.linkTimeoutMs) f |= LINK;

        if (in.imuFailStreak >= p_.imuFailLimit || in.imuAgeMs > p_.imuTimeoutMs) f |= IMU;

        if (in.cellVoltage > 0.1f && in.cellVoltage < p_.battCritV) f |= BATT_CRIT;
        else if (in.cellVoltage > 0.1f && in.cellVoltage < p_.battLowV) f |= BATT_LOW;

        // Sustained-tilt detector (crash indicator) while flying.
        if (in.flying && fabsf(in.tilt) > p_.tiltFailRad) {
            tiltT_ += dt;
            if (tiltT_ >= p_.tiltTimeS) f |= TILT;
        } else {
            tiltT_ = 0;
        }

        flags_ = f;
        return f;
    }

    // Flags that force a disarm.
    static bool disarmFlags(uint8_t f) {
        return (f & (LINK | IMU | BATT_CRIT | TILT)) != 0;
    }
    // Flags that must disarm at once. LINK is excluded: the app may answer
    // link loss with a controlled descent first (control/descent.h).
    static bool hardFlags(uint8_t f) {
        return (f & (IMU | BATT_CRIT | TILT)) != 0;
    }
    uint8_t flags() const { return flags_; }

private:
    Params p_{};
    float tiltT_ = 0;
    uint8_t flags_ = 0;
};

}  // namespace fc
