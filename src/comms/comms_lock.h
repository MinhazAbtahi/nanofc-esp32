// Serialises the two comms-side tasks. HTTP runs in its own task because the
// Arduino WebServer blocks for as long as a slow client takes (seconds); the
// comms task (WebSocket/UDP sticks, CLI, parameter saves) must keep running.
// Everything both of them touch (pilot lock, g_ctrl, link stats, parameters)
// is accessed under this lock. Never hold it across HTTP socket I/O, and never
// take it from the flight task.
#pragma once

#include <Arduino.h>

namespace fc {

inline SemaphoreHandle_t& commsMutex() {
    static SemaphoreHandle_t m = nullptr;   // created in startTasks()
    return m;
}

struct CommsGuard {
    CommsGuard() { xSemaphoreTake(commsMutex(), portMAX_DELAY); }
    ~CommsGuard() { xSemaphoreGive(commsMutex()); }
    CommsGuard(const CommsGuard&) = delete;
    CommsGuard& operator=(const CommsGuard&) = delete;
};

}  // namespace fc
