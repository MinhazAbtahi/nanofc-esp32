// Shared control-link handler: every transport (HTTP, WebSocket, UDP) feeds
// its messages through handleLinkMessage(), so arming rules, the pilot lock
// and link-loss timing are identical everywhere. Runs in the comms task only.
#pragma once

#include <Arduino.h>
#include "link_proto.h"
#include "../app/state.h"
#include "../storage/params.h"

namespace fc {

// Link ids (pilot-lock owners). WebSocket slots use LINK_WS + slot index.
// LINK_UDP is the current UDP peer; any other UDP sender is LINK_UDP_OTHER,
// so a second app can never steer while the first one is active.
enum : uint8_t { LINK_WS = 1, LINK_UDP = 10, LINK_UDP_OTHER = 11, LINK_HTTP = 20 };

inline const char* linkName(uint8_t id) {
    if (id == PilotLock::NONE) return "none";
    if (id >= LINK_WS && id < LINK_UDP) return "ws";
    if (id == LINK_UDP || id == LINK_UDP_OTHER) return "udp";
    if (id == LINK_HTTP) return "http";
    return "?";
}

inline PilotLock& pilotLock() {
    static PilotLock lock;
    return lock;
}

// Live counters for telemetry (written by the transports, comms task only).
struct LinkStats {
    uint8_t wsClients = 0;
    bool udpActive = false;
};
inline LinkStats& linkStats() {
    static LinkStats s;
    return s;
}

struct LinkReply {
    bool ok = true;
    int httpStatus = 200;
    const char* error = nullptr;
    bool queued = false;   // a command was queued for the flight task
    bool pong = false;
    int32_t ping = 0;
};

inline LinkReply handleLinkMessage(uint8_t linkId, char* body, uint32_t nowMs) {
    LinkReply r;
    LinkMsg m;
    if (!parseLinkMsg(body, m)) {
        r.ok = false; r.httpStatus = 400; r.error = "bad request";
        return r;
    }
    if (m.hasPing) { r.pong = true; r.ping = m.ping; }

    // Disarm first and unconditionally: any device can always stop the motors.
    const bool disarm = m.wantsDisarm();
    if (disarm) {
        queueCommandSimple(CmdType::Disarm);
        r.queued = true;
    }

    // Validate the command name before touching anything else.
    const bool hasCmd = m.cmd[0] != '\0';
    const bool knownCmd = !hasCmd || !strcasecmp(m.cmd, "arm") || !strcasecmp(m.cmd, "disarm") ||
                          !strcasecmp(m.cmd, "calgyro") || !strcasecmp(m.cmd, "althold") ||
                          !strcasecmp(m.cmd, "reboot") || !strcasecmp(m.cmd, "armreset") ||
                          !strcasecmp(m.cmd, "tune") || !strcasecmp(m.cmd, "tunestop");
    if (!knownCmd) {
        r.ok = false; r.httpStatus = 400; r.error = "unknown cmd";
        return r;
    }

    // Everything except disarm and ping needs the pilot lock.
    const bool steering = m.hasControl() || (m.wantsArm() && !disarm) ||
                          (hasCmd && strcasecmp(m.cmd, "disarm") != 0);
    if (!steering) return r;

    // Lock outlives the link-loss failsafe so a silent pilot is disarmed
    // before anyone else can take over.
    uint32_t linkMs = (uint32_t)Params::instance().f32("CTRL_LINK_MS");
    pilotLock().setTimeout((linkMs > 1000 ? linkMs : 1000) + 500);
    if (!pilotLock().claim(linkId, nowMs)) {
        r.ok = false; r.httpStatus = 409; r.error = "another device is in control";
        return r;
    }

    // Commit stick values before queueing arm or mode change: the flight task
    // (higher priority) may process the queue immediately and must see this
    // message's thrust when it runs the throttle-low arming check.
    if (m.hasThrust) g_ctrl.thrust = m.thrust;
    if (m.hasRoll) g_ctrl.roll = m.roll;
    if (m.hasPitch) g_ctrl.pitch = m.pitch;
    if (m.hasYaw) g_ctrl.yaw = m.yaw;
    if (m.hasAlthold) {
        Command c{};
        c.type = CmdType::SetAltHold;
        c.value = m.althold ? 1.0f : 0.0f;
        queueCommand(c);   // flight task owns the request flag
        r.queued = true;
    }
    if (m.hasControl()) {
        g_ctrl.everReceived = true;
        g_ctrl.lastMs = nowMs;
    }

    if (m.hasMode) {
        // Through the flight task so it can reset the rate loop on a change.
        Command c{};
        c.type = CmdType::SetMode;
        c.mode = m.mode;
        queueCommand(c);
        r.queued = true;
    }
    if (m.wantsArm() && !disarm) {
        g_ctrl.lastMs = nowMs;  // operator input counts toward the link timer
        queueCommandSimple(CmdType::Arm);
        r.queued = true;
    }
    if (hasCmd) {
        if (!strcasecmp(m.cmd, "calgyro")) queueCommandSimple(CmdType::CalibGyro);
        else if (!strcasecmp(m.cmd, "althold")) queueCommandSimple(CmdType::ToggleAltHold);
        else if (!strcasecmp(m.cmd, "reboot")) queueCommandSimple(CmdType::Reboot);
        else if (!strcasecmp(m.cmd, "armreset")) queueCommandSimple(CmdType::ClearCrash);
        else if (!strcasecmp(m.cmd, "tunestop")) queueCommandSimple(CmdType::TuneStop);
        else if (!strcasecmp(m.cmd, "tune")) {
            Command c{};
            c.type = CmdType::TuneStart;
            c.idx = (uint8_t)m.axis;
            c.value = m.amp;
            queueCommand(c);
        }
        r.queued = true;
    }
    return r;
}

}  // namespace fc
