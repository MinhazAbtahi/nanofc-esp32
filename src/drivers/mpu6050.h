// MPU6050 driver (I2C, 400 kHz burst read per loop).
// Chip axes are remapped to body axes via config AXIS_MAP (SPEC §2).
#pragma once

#include <stdint.h>
#include <Arduino.h>
#include "../hal/i2c_bus.h"
#include "../estimation/quaternion.h"
#include "mpu6050_decode.h"

namespace fc {

class Mpu6050 {
public:
    struct Data {
        Vec3 accG;      // body frame, g
        Vec3 gyrDps;    // body frame, deg/s
        float tempC = 0;
    };

    // Safe to call again to recover a chip that reset (blocks ~10 ms).
    bool begin(I2cBus& bus) {
        bus_ = &bus;
        ok_ = false;
        check_.reset();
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

        // Read back: a chip still asleep or at default ranges would answer
        // normally with zeros or wrongly scaled data.
        uint8_t pwr = 0, gc = 0, ac = 0;
        ok_ = bus_->readRegs(addr_, REG_PWR_MGMT_1, &pwr, 1) && (pwr & 0x40) == 0 &&
              bus_->readRegs(addr_, REG_GYRO_CONFIG, &gc, 1) && (gc & 0x18) == 0x08 &&
              bus_->readRegs(addr_, REG_ACCEL_CONFIG, &ac, 1) && (ac & 0x18) == 0x08;
        return ok_;
    }

    bool ok() const { return ok_; }

    // Burst read 14 bytes: acc(6) temp(2) gyro(6). Returns false on bus error
    // or on data a running sensor cannot produce (all-zero / frozen).
    bool read(Data& out) {
        uint8_t b[14];
        if (!bus_->readRegs(addr_, REG_ACCEL_XOUT_H, b, 14) || !check_.ok(b)) {
            if (failStreak_ < 255) failStreak_++;
            return false;
        }
        failStreak_ = 0;
        out.accG = mpudec::decodeVec(b, mpudec::ACC_LSB_PER_G);
        out.tempC = mpudec::decodeTempC(b + 6);
        out.gyrDps = mpudec::decodeVec(b + 8, mpudec::GYRO_LSB_PER_DPS);
        return true;
    }

    // Gyro-only burst (6 bytes, ~0.2 ms vs ~0.4 ms for the full read). Updates
    // out.gyrDps only; accel/temp keep their previous values.
    bool readGyro(Data& out) {
        uint8_t b[6];
        if (!bus_->readRegs(addr_, REG_GYRO_XOUT_H, b, 6)) {
            if (failStreak_ < 255) failStreak_++;
            return false;
        }
        failStreak_ = 0;
        out.gyrDps = mpudec::decodeVec(b, mpudec::GYRO_LSB_PER_DPS);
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
    static constexpr uint8_t REG_GYRO_XOUT_H = 0x43;

    I2cBus* bus_ = nullptr;
    uint8_t addr_ = 0x68;
    uint8_t failStreak_ = 0;
    mpudec::FrameCheck check_;
    bool ok_ = false;
};

}  // namespace fc
