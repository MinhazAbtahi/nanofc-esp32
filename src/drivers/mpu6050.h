// MPU6050 driver (I2C, 400 kHz burst read per loop).
// Chip axes are remapped to body axes via config AXIS_MAP (SPEC §2).
#pragma once

#include <stdint.h>
#include <Arduino.h>
#include "../hal/i2c_bus.h"
#include "../estimation/quaternion.h"

namespace fc {

class Mpu6050 {
public:
    struct Data {
        Vec3 accG;      // body frame, g
        Vec3 gyrDps;    // body frame, deg/s
        float tempC = 0;
    };

    bool begin(I2cBus& bus) {
        bus_ = &bus;
        static const uint8_t kAddrs[2] = {0x68, 0x69};
        for (uint8_t a : kAddrs) {
            uint8_t id = 0;
            if (bus_->readRegs(a, REG_WHO_AM_I, &id, 1) && (id == 0x68 || id == 0x70 || id == 0x98)) {
                addr_ = a;
                ok_ = true;
                break;
            }
        }
        if (!ok_) return false;

        bus_->writeReg(addr_, REG_PWR_MGMT_1, 0x01);       // clock = PLL gyro X
        delay(10);
        bus_->writeReg(addr_, REG_PWR_MGMT_1, 0x01);
        bus_->writeReg(addr_, REG_SMPLRT_DIV, 0x00);       // 1 kHz internal
        bus_->writeReg(addr_, REG_CONFIG, 0x01);           // hw DLPF 188 Hz
        bus_->writeReg(addr_, REG_GYRO_CONFIG, 0x08);      // ±500 dps
        bus_->writeReg(addr_, REG_ACCEL_CONFIG, 0x08);     // ±4 g
        return true;
    }

    bool ok() const { return ok_; }

    // Burst read 14 bytes: acc(6) temp(2) gyro(6). Returns false on bus error.
    bool read(Data& out) {
        uint8_t b[14];
        if (!bus_->readRegs(addr_, REG_ACCEL_XOUT_H, b, 14)) {
            failStreak_++;
            return false;
        }
        failStreak_ = 0;
        Vec3 rawAcc = s16toVec(b[0], b[1], b[2], b[3], b[4], b[5]) * (1.0f / accLsb());
        Vec3 rawGyr = s16toVec(b[8], b[9], b[10], b[11], b[12], b[13]) * (1.0f / gyrLsb());
        int16_t tr = (int16_t)((b[6] << 8) | b[7]);
        out.tempC = tr / 340.0f + 36.53f;
        out.accG = mapAxes(rawAcc);
        out.gyrDps = mapAxes(rawGyr);
        return true;
    }

    uint8_t failStreak() const { return failStreak_; }

private:
    static constexpr uint8_t REG_WHO_AM_I = 0x75;
    static constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
    static constexpr uint8_t REG_SMPLRT_DIV = 0x19;
    static constexpr uint8_t REG_CONFIG = 0x1A;
    static constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
    static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
    static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;

    float gyrLsb() const { return 65.5f; }  // ±500 dps
    float accLsb() const { return 8192.0f; }  // ±4 g

    static Vec3 s16toVec(uint8_t xh, uint8_t xl, uint8_t yh, uint8_t yl, uint8_t zh, uint8_t zl) {
        auto s16 = [](uint8_t h, uint8_t l) {
            return (float)(int16_t)(((uint16_t)h << 8) | l);
        };
        return Vec3{s16(xh, xl), s16(yh, yl), s16(zh, zl)};
    }

    // chip (X fwd, Y left, Z up) -> body (X fwd, Y right, Z down)
    static Vec3 mapAxes(const Vec3& c) {
        return Vec3{c.x, -c.y, -c.z};
    }

    I2cBus* bus_ = nullptr;
    uint8_t addr_ = 0x68;
    uint8_t failStreak_ = 0;
    bool ok_ = false;
};

}  // namespace fc
