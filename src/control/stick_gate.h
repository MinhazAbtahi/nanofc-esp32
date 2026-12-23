// Guards the stick values across flight-mode changes. The same roll/pitch/yaw
// fields mean degrees (STAB/AUTO), deg/s (ACRO) or -1..1 torque (RAW), so a
// value sent for the old mode must never be applied in the new one.
#pragma once

#include <math.h>
#include <stdint.h>
#include "../app/flight_mode.h"
#include "../app/util.h"
#include "../estimation/quaternion.h"

namespace fc {

class StickGate {
public:
    // Long enough for the sender to see the new mode in telemetry (20 Hz).
    static constexpr uint32_t MUTE_MS = 300;

    void onModeChange(FlightMode from, FlightMode to, uint32_t nowMs) {
        if (units(from) == units(to)) return;
        muted_ = true;
        sinceMs_ = nowMs;
    }

    Vec3 filter(FlightMode mode, const Vec3& s, uint32_t nowMs) {
        if (muted_ && ageMs(nowMs, sinceMs_) < MUTE_MS) return Vec3{};
        muted_ = false;
        // Torque beyond +-1 can only be a value meant as an angle or rate.
        if (mode == FlightMode::Raw &&
            !(fabsf(s.x) <= 1.0f && fabsf(s.y) <= 1.0f && fabsf(s.z) <= 1.0f)) return Vec3{};
        return s;
    }

private:
    static int units(FlightMode m) {
        return m == FlightMode::Raw ? 0 : m == FlightMode::Acro ? 1 : 2;
    }
    bool muted_ = false;
    uint32_t sinceMs_ = 0;
};

}  // namespace fc
