// BMP280 driver: normal mode, temperature x1 / pressure x4, IIR x4,
// standby 62.5 ms (~13 Hz output data rate). Compensation lives in
// bmp280_comp.h so it can be unit-tested against the datasheet.
#pragma once

#include <stdint.h>
#include <Arduino.h>
#include "../hal/i2c_bus.h"
#include "bmp280_comp.h"

namespace fc {

class Bmp280 {
public:
    // ctrl_meas: osrs_t[7:5]=001 (x1) | osrs_p[4:2]=011 (x4) | mode[1:0]=11 (normal)
    static constexpr uint8_t CTRL_MEAS = (0x1 << 5) | (0x3 << 2) | 0x3;   // 0x2F
    // config: t_sb[7:5]=001 (62.5 ms) | filter[4:2]=010 (IIR x4) | spi3w off
    static constexpr uint8_t CONFIG = (0x1 << 5) | (0x2 << 2);            // 0x28

    bool begin(I2cBus& bus) {
        bus_ = &bus;
        ok_ = false;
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
        if (!bus_->readRegs(addr_, REG_TRIM_START, trim, 24)) return ok_ = false;
        trim_.t1 = u16(trim[0], trim[1]);
        trim_.t2 = s16(trim[2], trim[3]);
        trim_.t3 = s16(trim[4], trim[5]);
        trim_.p1 = u16(trim[6], trim[7]);
        trim_.p2 = s16(trim[8], trim[9]);
        trim_.p3 = s16(trim[10], trim[11]);
        trim_.p4 = s16(trim[12], trim[13]);
        trim_.p5 = s16(trim[14], trim[15]);
        trim_.p6 = s16(trim[16], trim[17]);
        trim_.p7 = s16(trim[18], trim[19]);
        trim_.p8 = s16(trim[20], trim[21]);
        trim_.p9 = s16(trim[22], trim[23]);
        // A dead/unprogrammed trim block reads as all 0x00 or 0xFF.
        if (trim_.p1 == 0 || trim_.p1 == 0xFFFF || trim_.t1 == 0 || trim_.t1 == 0xFFFF)
            return ok_ = false;

        // config first, then ctrl_meas (config writes are ignored in normal mode).
        ok_ = bus_->writeReg(addr_, REG_CONFIG, CONFIG);
        ok_ = bus_->writeReg(addr_, REG_CTRL_MEAS, CTRL_MEAS) && ok_;
        return ok_;
    }

    bool ok() const { return ok_; }

    // Read the latest conversion. Returns true only for a NEW, valid sample:
    // the sensor produces ~13 samples/s, so a faster poll re-reads the same
    // registers; duplicates (identical raw ADC words) return false so callers
    // never feed the same sample twice (which would corrupt the climb rate).
    bool read(float& pressurePa, float& tempC) {
        uint8_t b[6];
        if (!ok_ || !bus_->readRegs(addr_, REG_PRESS_OUT, b, 6)) return false;
        uint32_t adcP = (uint32_t)b[0] << 12 | (uint32_t)b[1] << 4 | (b[2] >> 4);
        uint32_t adcT = (uint32_t)b[3] << 12 | (uint32_t)b[4] << 4 | (b[5] >> 4);
        if (haveLast_ && adcP == lastP_ && adcT == lastT_) return false;  // not a new conversion
        lastP_ = adcP;
        lastT_ = adcT;
        haveLast_ = true;
        return bmp280Compensate(trim_, adcP, adcT, pressurePa, tempC);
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
    Bmp280Trim trim_;
    uint32_t lastP_ = 0, lastT_ = 0;
    bool haveLast_ = false;
    bool ok_ = false;
};

}  // namespace fc
