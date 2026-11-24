// Host-test stub: just enough of Arduino.h for headers that only need millis()
// and the C string helpers (link.h, telemetry.h, state.h users).
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>

inline uint32_t& stubMillisRef() { static uint32_t t = 0; return t; }
inline uint32_t millis() { return stubMillisRef(); }
