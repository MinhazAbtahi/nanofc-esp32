// OTA safety gate (pure, host-testable): no firmware upload while armed or
// while any motor output is non-zero (motor test, idle, throttle).
#pragma once

#include "../app/state.h"

namespace fc {

inline bool otaGateOk() {
    if (g_state.armed) return false;
    for (int i = 0; i < 4; i++) {
        if (g_state.motors[i] > 0.001f) return false;
    }
    return true;
}

inline const char* otaGateError() {
    return g_state.armed ? "armed" : "motors active";
}

}  // namespace fc
