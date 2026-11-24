// Arming state machine. Arm is refused unless preconditions hold; disarm is
// unconditional. Motor test is permitted only while disarmed.
#pragma once

#include <stdint.h>

namespace fc {

class Arming {
public:
    enum class Refusal : uint8_t {
        None = 0,
        AlreadyArmed,
        NotLanded,
        ImuFault,
        NotCalibrated,
        Failsafe,
        Crash,
        OtaPending,
        ThrottleHigh,
        OutputFault
    };

    static const char* refusalName(Refusal r) {
        switch (r) {
            case Refusal::None: return "ok";
            case Refusal::AlreadyArmed: return "already armed";
            case Refusal::NotLanded: return "not landed";
            case Refusal::ImuFault: return "imu fault";
            case Refusal::NotCalibrated: return "gyro not calibrated";
            case Refusal::Failsafe: return "failsafe active";
            case Refusal::Crash: return "crash latched (armreset)";
            case Refusal::OtaPending: return "unconfirmed ota image";
            case Refusal::ThrottleHigh: return "throttle not low";
            case Refusal::OutputFault: return "motor outputs not ready";
        }
        return "unknown";
    }

    struct Preconditions {
        bool landed = false;
        bool imuOk = false;
        bool calibrated = false;
        bool failsafeActive = false;   // any disarm-grade flag set
        bool crashFlag = false;        // tilt fail latched; needs reset below
        bool otaPending = false;       // unconfirmed OTA image: flight locked
        // Commanded thrust at or below ARM_THR_MAX. Defaults to false so a
        // caller that forgets to fill it in can never arm into high thrust.
        bool throttleLow = false;
        // Motor PWM channels attached. Defaults to false for the same reason.
        bool outputsOk = false;
    };

    Refusal requestArm(const Preconditions& c) {
        if (armed_) return Refusal::AlreadyArmed;
        if (crashFlag_) return Refusal::Crash;
        if (c.otaPending) return Refusal::OtaPending;
        if (!c.landed) return Refusal::NotLanded;
        if (!c.imuOk) return Refusal::ImuFault;
        if (!c.calibrated) return Refusal::NotCalibrated;
        if (c.failsafeActive) return Refusal::Failsafe;
        if (!c.throttleLow) return Refusal::ThrottleHigh;
        if (!c.outputsOk) return Refusal::OutputFault;
        armed_ = true;
        return Refusal::None;
    }

    void requestDisarm() { armed_ = false; }

    // Crash flag latches after a tilt failsafe; cleared only while disarmed
    // via clearCrash() (CLI `arm reset` / web cmd).
    void latchCrash() { crashFlag_ = true; }
    void clearCrash() { if (!armed_) crashFlag_ = false; }
    bool crashLatched() const { return crashFlag_; }

    bool armed() const { return armed_; }
    static bool motorTestAllowed(bool armed) { return !armed; }

private:
    bool armed_ = false;
    bool crashFlag_ = false;
};

}  // namespace fc
