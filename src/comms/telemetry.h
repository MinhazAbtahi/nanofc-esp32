// Telemetry JSON builders (comms task side; reads g_state / g_ctrl / params).
#pragma once

#include <string>
#include "../app/state.h"
#include "../storage/params.h"
#include "../control/arming.h"
#include "../control/autotune.h"
#include "json.h"
#include "link.h"

namespace fc {

inline void buildTelemetry(std::string& out) {
    json::Writer w(out);
    w.num("roll", g_state.roll).num("pitch", g_state.pitch).num("yaw", g_state.yaw);
    w.num("qw", g_state.qw).num("qx", g_state.qx).num("qy", g_state.qy).num("qz", g_state.qz);
    w.beginArr("rates");
    for (int i = 0; i < 3; i++) w.el(g_state.rates[i]);
    w.endArr();
    w.beginArr("ratesTarget");
    for (int i = 0; i < 3; i++) w.el(g_state.ratesTarget[i]);
    w.endArr();
    w.beginArr("gyro");
    for (int i = 0; i < 3; i++) w.el(g_state.gyro[i]);
    w.endArr();
    w.beginArr("acc");
    for (int i = 0; i < 3; i++) w.el(g_state.acc[i]);
    w.endArr();
    w.beginArr("motors");
    for (int i = 0; i < 4; i++) w.el(g_state.motors[i]);
    w.endArr();
    w.num("voltage", g_state.voltage);
    w.num("loopRate", g_state.loopRate);
    w.boolean("armed", g_state.armed);
    w.str("mode", modeName(g_state.mode));
    w.boolean("landed", g_state.landed);
    w.beginObj("rc");
    w.num("thrust", g_ctrl.thrust);
    w.num("roll", g_ctrl.roll);
    w.num("pitch", g_ctrl.pitch);
    w.num("yaw", g_ctrl.yaw);
    w.boolean("althold", g_state.altholdReq);
    w.numi("ageMs", (int32_t)g_state.linkAgeMs);
    w.endObj();
    w.beginObj("baro");
    w.num("agl", g_state.agl);
    w.num("vz", g_state.vz);
    w.num("conf", g_state.baroConf);
    w.endObj();
    w.beginObj("state");
    w.num("jitterUs", g_state.jitterUs);
    w.num("loopBodyUs", g_state.loopBodyUs);
    w.num("loopBodyMaxUs", g_state.loopBodyMaxUs);
    w.num("tImuUs", g_state.tImuUs);
    w.num("tEstUs", g_state.tEstUs);
    w.num("tCtlUs", g_state.tCtlUs);
    w.num("tPwmUs", g_state.tPwmUs);
    w.numi("missedTicks", (int32_t)g_state.missedTicks);
    w.boolean("imuOk", g_state.imuOk);
    w.boolean("baroOk", g_state.baroOk);
    w.boolean("calibrated", g_state.calibrated);
    w.boolean("otaPending", g_state.otaPending);
    w.numi("failsafeFlags", (int32_t)g_state.failsafeFlags);
    w.str("armRefusal", Arming::refusalName((Arming::Refusal)g_state.armRefusal));
    w.numi("altHoldState", (int32_t)g_state.altHoldState);
    w.numi("uptimeMs", (int32_t)g_state.uptimeMs);
    w.endObj();
    w.beginObj("link");
    w.str("pilot", linkName(pilotLock().holder(millis())));
    w.numi("ws", (int32_t)linkStats().wsClients);
    w.boolean("udp", linkStats().udpActive);
    w.endObj();
    w.beginObj("tune");
    w.numi("state", (int32_t)g_state.tuneState);        // 0 idle, 1 running, 2 done, 3 aborted
    w.numi("axis", (int32_t)g_state.tuneAxis);
    w.numi("cycles", (int32_t)g_state.tuneCycles);
    w.str("reason", RelayTuner::reasonName((RelayTuner::Reason)g_state.tuneReason));
    w.num("ku", g_state.tuneKu).num("tu", g_state.tuneTu).num("amp", g_state.tuneAmp);
    w.num("kp", g_state.tuneKp).num("ki", g_state.tuneKi).num("kd", g_state.tuneKd);
    w.endObj();
}

inline void buildParams(std::string& out) {
    json::Writer w(out);
    w.beginArr("params");
    Params& p = Params::instance();
    for (int i = 0; i < p.count(); i++) {
        const Param& prm = p.at(i);
        w.elObj();
        w.str("name", prm.name);
        switch (prm.type) {
            case PType::F32: w.num("value", *(float*)prm.ptr); w.str("type", "f32"); break;
            case PType::U8: w.numi("value", (int32_t) * (uint8_t*)prm.ptr); w.str("type", "u8"); break;
            case PType::I32: w.numi("value", *(int32_t*)prm.ptr); w.str("type", "i32"); break;
            case PType::STR: w.str("value", (const char*)prm.ptr); w.str("type", "str"); break;
        }
        w.num("min", prm.mn).num("max", prm.mx);
        w.str("desc", prm.desc);
        w.endObj();
    }
    w.endArr();
}

}  // namespace fc
