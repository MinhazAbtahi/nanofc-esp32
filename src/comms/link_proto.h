// Control-link message format, shared by every transport (HTTP /control and
// /cmd, WebSocket port 81, UDP port 4210). Pure: host-testable, no Arduino.
//
// A message is one flat JSON object. Any subset of these keys may appear:
//   "mode":"RAW|ACRO|STAB|AUTO"   flight mode
//   "thrust":0..1                 collective thrust
//   "roll","pitch":deg | deg/s | torque   (meaning depends on mode, SPEC §7)
//   "yaw":deg/s | torque
//   "althold":true|false          altitude-hold request
//   "arm":true|false              arm / disarm
//   "cmd":"arm|disarm|calgyro|althold|reboot|armreset|tune|tunestop"
//   "axis":0|1|2, "amp":0.01..0.25   parameters of cmd "tune" (roll/pitch/yaw, relay torque)
//   "ping":<int>                  echoed back as {"t":"pong","ping":<int>}
#pragma once

#include <string.h>
#include <strings.h>
#include "json.h"
#include "../app/flight_mode.h"
#include "../app/util.h"
#include "../estimation/quaternion.h"

namespace fc {

struct LinkMsg {
    bool hasMode = false;
    FlightMode mode = FlightMode::Stab;
    int8_t arm = -1;  // -1 = absent, 0 = disarm, 1 = arm
    bool hasThrust = false, hasRoll = false, hasPitch = false, hasYaw = false;
    bool hasAlthold = false;
    float thrust = 0, roll = 0, pitch = 0, yaw = 0;
    bool althold = false;
    char cmd[24] = {0};
    bool hasPing = false;
    int32_t ping = 0;
    int8_t axis = 0;         // auto-tune axis
    float amp = 0.06f;       // auto-tune relay amplitude

    // Fields that steer the vehicle (refresh the link-loss timer, need the pilot lock).
    bool hasControl() const {
        return hasMode || hasThrust || hasRoll || hasPitch || hasYaw || hasAlthold;
    }
    bool wantsDisarm() const { return arm == 0 || !strcasecmp(cmd, "disarm"); }
    bool wantsArm() const { return arm == 1 || !strcasecmp(cmd, "arm"); }
};

// Parses body (mutated in place). Values are clamped to safe ranges.
// Returns false only for malformed JSON.
inline bool parseLinkMsg(char* body, LinkMsg& m) {
    m = LinkMsg{};
    return json::parseFlat(body, [&](char* k, json::Val& v) {
        using K = json::Val::Kind;
        if (!strcasecmp(k, "mode")) {
            FlightMode fm;
            if (v.kind == K::Str && modeFromName(v.str, fm)) { m.hasMode = true; m.mode = fm; }
        } else if (!strcasecmp(k, "arm")) {
            if (v.kind == K::Bool) m.arm = v.boolean ? 1 : 0;
            else if (v.kind == K::Num) m.arm = v.num != 0 ? 1 : 0;
        } else if (!strcasecmp(k, "thrust") && v.kind == K::Num) {
            m.hasThrust = true; m.thrust = clampf(v.num, 0.0f, 1.0f);
        } else if (!strcasecmp(k, "roll") && v.kind == K::Num) {
            m.hasRoll = true; m.roll = clampf(v.num, -180.0f, 180.0f);
        } else if (!strcasecmp(k, "pitch") && v.kind == K::Num) {
            m.hasPitch = true; m.pitch = clampf(v.num, -180.0f, 180.0f);
        } else if (!strcasecmp(k, "yaw") && v.kind == K::Num) {
            m.hasYaw = true; m.yaw = clampf(v.num, -500.0f, 500.0f);
        } else if (!strcasecmp(k, "althold") && v.kind == K::Bool) {
            m.hasAlthold = true; m.althold = v.boolean;
        } else if (!strcasecmp(k, "cmd") && v.kind == K::Str) {
            snprintf(m.cmd, sizeof(m.cmd), "%.23s", v.str);
        } else if (!strcasecmp(k, "axis") && v.kind == K::Num) {
            m.axis = (int8_t)clampf(v.num, 0.0f, 2.0f);
        } else if (!strcasecmp(k, "amp") && v.kind == K::Num) {
            m.amp = clampf(v.num, 0.01f, 0.25f);
        } else if (!strcasecmp(k, "ping") && v.kind == K::Num) {
            m.hasPing = true; m.ping = (int32_t)v.num;
        }
    });
}

// Only one controller ("pilot") may steer at a time. The first link that
// sends control claims the lock; other links are refused until the pilot
// releases it (disconnect) or goes silent for timeoutMs. Disarm is never
// subject to the lock (any connected device can always stop the motors).
class PilotLock {
public:
    static constexpr uint8_t NONE = 0;

    void setTimeout(uint32_t ms) { timeoutMs_ = ms; }

    bool claim(uint8_t id, uint32_t nowMs) {
        if (id == NONE) return false;
        if (holder_ == NONE || holder_ == id || ageMs(nowMs, lastMs_) > timeoutMs_) {
            holder_ = id;
            lastMs_ = nowMs;
            return true;
        }
        return false;
    }
    void release(uint8_t id) { if (holder_ == id) holder_ = NONE; }
    uint8_t holder(uint32_t nowMs) const {
        return (holder_ != NONE && ageMs(nowMs, lastMs_) <= timeoutMs_) ? holder_ : NONE;
    }

private:
    uint8_t holder_ = NONE;
    uint32_t lastMs_ = 0;
    uint32_t timeoutMs_ = 1500;
};

}  // namespace fc
