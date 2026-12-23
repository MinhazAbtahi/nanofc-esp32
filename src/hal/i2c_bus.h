// Shared I2C bus wrapper (Arduino Wire) with a mutex, since reads happen in
// the flight task while CLI/OTA may poke the bus in the comms task.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <Arduino.h>
#include <Wire.h>

namespace fc {

class I2cBus {
public:
    bool begin(int sda, int scl, uint32_t hz) {
        if (started_) return true;
        started_ = Wire.begin(sda, scl, hz);
        // Longest legitimate transfer is ~0.5 ms. Keep this short: it is how long
        // the flight loop freezes per read on a stuck bus.
        Wire.setTimeOut(10);  // ms
        mutex_ = xSemaphoreCreateMutex();
        return started_;
    }

    bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) {
        if (!started_) return false;
        lock();
        Wire.beginTransmission(addr);
        Wire.write(reg);
        bool ok = (Wire.endTransmission(false) == 0);  // repeated start
        if (ok) {
            size_t got = Wire.requestFrom((uint8_t)addr, (uint8_t)n);
            ok = got == n;
            for (size_t i = 0; ok && i < n; i++) buf[i] = Wire.read();
        }
        unlock();
        return ok;
    }

    // True if a device ACKs its address (diagnostics / bus scan).
    bool probe(uint8_t addr) {
        if (!started_) return false;
        lock();
        Wire.beginTransmission(addr);
        bool ok = (Wire.endTransmission() == 0);
        unlock();
        return ok;
    }

    bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
        if (!started_) return false;
        lock();
        Wire.beginTransmission(addr);
        Wire.write(reg);
        Wire.write(val);
        bool ok = (Wire.endTransmission() == 0);
        unlock();
        return ok;
    }

private:
    void lock() { if (mutex_) xSemaphoreTake(mutex_, portMAX_DELAY); }
    void unlock() { if (mutex_) xSemaphoreGive(mutex_); }

    bool started_ = false;
    SemaphoreHandle_t mutex_ = nullptr;
};

}  // namespace fc
