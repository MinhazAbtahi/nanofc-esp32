// OTA firmware update via HTTP POST /update, with the stock firmware's safety gate:
// rejected while armed or motors active. A successful upload latches an
// NVS "pending" flag: the new image boots unlocked-for-bench but arming stays
// locked until the flight loop confirms it ran healthy for OTA_CONFIRM_MS.
#pragma once

#include <Arduino.h>
#include <Update.h>
#include <Preferences.h>
#include "../app/state.h"
#include "ota_gate.h"

namespace fc {

// Upload state machine driven by the WebServer upload callback.
class OtaSession {
public:
    void start() {
        // Lock arming first, then let the flight task finish any command it is
        // already processing, then check: no window to arm in between.
        g_otaBusy = true;
        delay(10);
        ready_ = otaGateOk();
        written_ = 0;
        if (ready_) {
            if (!Update.begin(UPDATE_SIZE_UNKNOWN)) ready_ = false;
        }
    }
    void feed(uint8_t* data, size_t len) {
        if (!ready_ || !len) return;
        if (Update.write(data, len) != len) ready_ = false;
        written_ += len;
    }
    bool finish() {
        if (!ready_) return false;
        ready_ = false;
        if (Update.end(true)) {
            setPendingFlag(true);
            return true;
        }
        return false;
    }
    void abort() {
        if (Update.isRunning()) Update.abort();
        ready_ = false;
        g_otaBusy = false;
    }
    bool ready() const { return ready_; }
    size_t written() const { return written_; }

    // OTA-pending latch (namespace "sys" in NVS). Read by the flight task at
    // boot; cleared after OTA_CONFIRM_MS of healthy loop time.
    static constexpr uint32_t OTA_CONFIRM_MS = 30000;
    static void setPendingFlag(bool v) {
        Preferences p;
        p.begin("sys", false);
        p.putBool("ota_pend", v);
        p.end();
    }
    static bool pendingFlag() {
        Preferences p;
        p.begin("sys", true);
        bool v = p.getBool("ota_pend", false);
        p.end();
        return v;
    }

private:
    bool ready_ = false;
    size_t written_ = 0;
};

}  // namespace fc
