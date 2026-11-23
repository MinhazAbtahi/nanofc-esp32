// Flight mode enum and name mapping (pure; shared by firmware and host tests).
#pragma once

#include <stdint.h>
#include <strings.h>

namespace fc {

enum class FlightMode : uint8_t { Raw = 0, Acro, Stab, Auto };

inline const char* modeName(FlightMode m) {
    switch (m) {
        case FlightMode::Raw: return "RAW";
        case FlightMode::Acro: return "ACRO";
        case FlightMode::Stab: return "STAB";
        case FlightMode::Auto: return "AUTO";
    }
    return "STAB";
}

inline bool modeFromName(const char* s, FlightMode& out) {
    if (!s) return false;
    if (!strcasecmp(s, "RAW")) out = FlightMode::Raw;
    else if (!strcasecmp(s, "ACRO")) out = FlightMode::Acro;
    else if (!strcasecmp(s, "STAB")) out = FlightMode::Stab;
    else if (!strcasecmp(s, "AUTO")) out = FlightMode::Auto;
    else return false;
    return true;
}

}  // namespace fc
