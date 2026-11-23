// Altitude hold state machine (ENGAGING / ACTIVE / EXITING) and control law.
// Gates and states follow the stock firmware for compatibility; the control
// law is NanoFC-ESP32's own design (SPEC §5).
#pragma once

#include "../estimation/quaternion.h"

namespace fc {

class AltitudeCtrl {
public:
    enum class State : uint8_t { Idle = 0, Engaging, Active, Exiting };
    const char* stateName() const {
        switch (st_) {
            case State::Engaging: return "ENGAGING";
            case State::Active: return "ACTIVE";
            case State::Exiting: return "EXITING";
            default: return "IDLE";
        }
    }

    // All gate inputs as measured by the app layer (SPEC §5).
    struct Gates {
        bool baroReady = false;   // sensor up and producing samples
        float conf = 0;           // baro confidence 0..1
        bool armed = false;
        bool stabMode = false;
        bool landed = false;
        float agl = 0;            // above-ground level [m]
        float tilt = 0;           // tilt angle [rad]
        float vz = 0;             // climb rate [m/s]
        bool attValid = false;
    };

    struct Params {
        float kp = 0.8f, kv = 0.35f, ki = 0.12f;
        float vzMax = 1.5f;       // m/s
        float confMin = 0.4f;     // confidence gate
        float targetMin = 0.2f, targetMax = 15.0f;
        float aglMin = 0.5f;      // engage gate
        float tiltMax = 25.0f * DEG2RAD;
        float vzGate = 1.0f;      // m/s, engage gate
        float engageTime = 0.3f;  // s in ENGAGING before ACTIVE
        float exitRamp = 0.5f;    // s ramp back to manual
    };

    void configure(const Params& p) { p_ = p; }
    State state() const { return st_; }
    float target() const { return target_; }

    static bool gatesOk(const Gates& g, const Params& p) {
        return g.baroReady && g.conf >= p.confMin && g.armed && g.stabMode &&
               !g.landed && g.agl >= p.aglMin && g.tilt <= p.tiltMax &&
               fabsf(g.vz) <= p.vzGate && g.attValid;
    }

    // Returns the thrust override [0,1], or 0 when manual thrust should be used.
    float update(const Gates& g, bool requested, float manualThrust, float dt) {
        bool ok = gatesOk(g, p_);

        switch (st_) {
            case State::Idle:
                if (requested && ok) engage(g, manualThrust);
                break;

            case State::Engaging:
                if (!ok) { st_ = State::Idle; break; }
                tEngage_ += dt;
                if (tEngage_ >= p_.engageTime) st_ = State::Active;
                break;

            case State::Active:
                if (!ok || !requested) { beginExit(); break; }
                active(g, dt);
                break;

            case State::Exiting:
                tExit_ += dt;
                if (tExit_ >= p_.exitRamp) st_ = State::Idle;
                if (ok && requested) st_ = State::Idle;  // re-engage next loop
                break;
        }

        if (st_ == State::Engaging || st_ == State::Active) return thrust_;
        if (st_ == State::Exiting) {
            // Ramp from the last held thrust back to manual.
            float a = tExit_ / p_.exitRamp;
            return clampf(thrust_ + (manualThrust - thrust_) * a, 0.0f, 1.0f);
        }
        return 0;  // no override
    }

    void reset() { st_ = State::Idle; integ_ = 0; }

private:
    void engage(const Gates& g, float manualThrust) {
        hover_ = clampf(manualThrust, 0.05f, 0.95f);
        target_ = clampf(g.agl, p_.targetMin, p_.targetMax);
        integ_ = 0; tEngage_ = 0; thrust_ = hover_;
        st_ = State::Engaging;
    }

    void active(const Gates& g, float dt) {
        float vzT = clampf(p_.kp * (target_ - g.agl), -p_.vzMax, p_.vzMax);
        float err = vzT - g.vz;
        integ_ = clampf(integ_ + err * dt, -0.25f, 0.25f);
        thrust_ = clampf(hover_ + p_.kv * err + p_.ki * integ_, 0.05f, 0.95f);
    }

    void beginExit() { tExit_ = 0; st_ = State::Exiting; }

    Params p_{};
    State st_ = State::Idle;
    float target_ = 0, hover_ = 0, thrust_ = 0, integ_ = 0;
    float tEngage_ = 0, tExit_ = 0;
};

}  // namespace fc
