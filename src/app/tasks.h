// Task startup API (see tasks.cpp for the implementation).
#pragma once

#include <stdint.h>

namespace fc {

void startTasks();

// Bench diagnostics (used by the CLI `i2cscan` / `i2creg`): thread-safe via the
// bus mutex. Not for use while flying.
bool i2cProbe(uint8_t addr);
bool i2cReadReg(uint8_t addr, uint8_t reg, uint8_t& value);

}  // namespace fc
