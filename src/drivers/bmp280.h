// BMP280 driver: normal mode, temperature x1 / pressure x4, IIR x4,
// standby 62.5 ms (~15 Hz effective feed). Compensation formulas are the
// public BMP280 datasheet integer variant.
#pragma once

#include <stdint.h>
#include <Arduino.h>
#include "../hal/i2c_bus.h"
#include "../estimation/quaternion.h"

namespace fc {

class Bmp280 {
public:
    bool begin(I2cBus& bus) {
        bus_ = &bus;
        static const uint8_t kAddrs[2] = {0x76, 0x77};
        for (uint8_t a : kAddrs) {
            uint8_t id = 0;
            if (bus_->readRegs(a, REG_ID, &id, 1) && id == 0x58) {
                addr_ = a;
                ok_ = true;
                break;
            }
        }
        if (!ok_) return false;

        uint8_t trim[24];
        if (!bus_->readRegs(addr_, REG_TRIM_START, trim, 24)) return false;
        t1_ = u16(trim[0], trim[1]);
        t2_ = s16(trim[2], trim[3]);
        t3_ = s16(trim[4], trim[5]);
        p1_ = u16(trim[6], trim[7]);
        p2_ = s16(trim[8], trim[9]);
        p3_ = s16(trim[10], trim[11]);
        p4_ = s16(trim[12], trim[13]);
        p5_ = s16(trim[14], trim[15]);
        p6_ = s16(trim[16], trim[17]);
        p7_ = s16(trim[18], trim[19]);
        p8_ = s16(trim[20], trim[21]);
        p9_ = s16(trim[22], trim[23]);

        // ctrl_meas: temp x1 (001<<5) | press x4 (100<<4) | normal mode (11)
        ok_ &= bus_->writeReg(addr_, REG_CTRL_MEAS, 0x27 | 0x03);
        // config: standby 62.5 ms (001<<5) | IIR x4 (100<<2)
        ok_ &= bus_->writeReg(addr_, REG_CONFIG, 0x20 | 0x10);
        return ok_;
    }

    bool ok() const { return ok_; }

    // Read compensated pressure [Pa] and temperature [C]. ~15 Hz max.
    // BMP280 datasheet float compensation variant.
    bool read(float& pressurePa, float& tempC) {
        uint8_t b[6];
        if (!bus_->readRegs(addr_, REG_PRESS_OUT, b, 6)) return false;
        float adcP = (float)((uint32_t)b[0] << 12 | (uint32_t)b[1] << 4 | (b[2] >> 4));
        float adcT = (float)((uint32_t)b[3] << 12 | (uint32_t)b[4] << 4 | (b[5] >> 4));

        float var1 = (adcT / 16384.0f - (float)t1_ / 1024.0f) * (float)t2_;
        float var2 = adcT / 131072.0f - (float)t1_ / 8192.0f;
        var2 = var2 * var2 * (float)t3_;
        float tFine = var1 + var2;
        tempC = tFine / 5120.0f;

        var1 = (tFine / 2.0f - 64000.0f);
        var2 = var1 * var1 * (float)p6_ / 32768.0f;
        var2 = var2 + var1 * (float)p5_ * 2.0f;
        var2 = var2 / 4.0f + (float)p4_ * 65536.0f;
        var1 = ((float)p3_ * var1 * var1 / 524288.0f + (float)p2_ * var1) / 524288.0f;
        var1 = (1.0f - var1 / (float)p1_) * var1;
        if (var1 <= 0.0f) return false;
        float den = var1;
        float p = 1048576.0f - adcP;
        p = ((p - var2 / 4096.0f) * 6250.0f) / den;
        var2 = (float)p9_ * p * p / 2147483648.0f;
        float var3 = p * (float)p8_ / 32768.0f;
        pressurePa = p + (var2 + var3 + (float)p7_) / 16.0f;
        return true;
    }

private:
    static constexpr uint8_t REG_ID = 0xD0;
    static constexpr uint8_t REG_TRIM_START = 0x88;
    static constexpr uint8_t REG_CTRL_MEAS = 0xF4;
    static constexpr uint8_t REG_CONFIG = 0xF5;
    static constexpr uint8_t REG_PRESS_OUT = 0xF7;

    static uint16_t u16(uint8_t l, uint8_t h) { return (uint16_t)l | ((uint16_t)h << 8); }
    static int16_t s16(uint8_t l, uint8_t h) { return (int16_t)u16(l, h); }

    I2cBus* bus_ = nullptr;
    uint8_t addr_ = 0x76;
    uint16_t t1_ = 0, p1_ = 0;
    int16_t t2_ = 0, t3_ = 0, p2_ = 0, p3_ = 0, p4_ = 0, p5_ = 0, p6_ = 0, p7_ = 0, p8_ = 0, p9_ = 0;
    bool ok_ = false;
};

}  // namespace fc
