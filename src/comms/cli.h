// Serial CLI (115200, line-based, non-blocking). Runs in the comms task.
#pragma once

#include <Arduino.h>
#include "../storage/params.h"
#include "../app/state.h"
#include "../estimation/quaternion.h"
#include "../app/config.h"
#include "../app/tasks.h"

namespace fc {

class Cli {
public:
    void poll() {
        while (Serial.available()) {
            char c = (char)Serial.read();
            if (c == '\r') continue;
            if (c == '\n') {
                line_[len_] = '\0';
                if (len_ > 0) dispatch(line_);
                len_ = 0;
                return;  // one command per poll keeps comms task responsive
            }
            if (len_ < kMax - 1) line_[len_++] = c;
            else len_ = 0;  // overflow, drop line
        }
    }

private:
    static constexpr size_t kMax = 96;
    char line_[kMax] = {0};
    size_t len_ = 0;

    static void print(const char* s) { Serial.println(s); }

    void dispatch(char* line) {
        char* save = nullptr;
        char* cmd = strtok_r(line, " ", &save);
        if (!cmd) return;
        char* a1 = strtok_r(nullptr, " ", &save);
        char* a2 = strtok_r(nullptr, " ", &save);

        if (!strcasecmp(cmd, "help")) {
            print("help status att ver mode <m> arm disarm armreset");
            print("motortest <0-3> <0-100> | motortest off | calgyro | alt");
            print("tune <axis 0-2> [amp] | tunestop | tuneres");
            print("set <name> <val> | get <name> | params [f] | save");
            print("reboot");
        } else if (!strcasecmp(cmd, "status")) {
            Serial.printf("mode=%s armed=%d landed=%d imu=%d cal=%d batt=%.2fV loop=%.0fHz jit=%.0fus body=%.0f/%.0fus missed=%u imu/est/ctl/pwm=%.0f/%.0f/%.0f/%.0fus fs=0x%02X agl=%.2f conf=%.2f althold=%d\n",
                          modeName(g_state.mode), g_state.armed, g_state.landed,
                          g_state.imuOk, g_state.calibrated, g_state.voltage,
                          g_state.loopRate, g_state.jitterUs, g_state.loopBodyUs,
                          g_state.loopBodyMaxUs, (unsigned)g_state.missedTicks,
                          g_state.tImuUs, g_state.tEstUs, g_state.tCtlUs, g_state.tPwmUs,
                          g_state.failsafeFlags, g_state.agl, g_state.baroConf,
                          g_state.altholdReq);
        } else if (!strcasecmp(cmd, "att")) {
            Serial.printf("roll=%.1f pitch=%.1f yaw=%.1f acc=%.2f,%.2f,%.2f gyro=%.1f,%.1f,%.1f deg/s m=%.2f,%.2f,%.2f,%.2f rates=%.1f,%.1f,%.1f landed=%d\n",
                          g_state.roll, g_state.pitch, g_state.yaw,
                          g_state.acc[0], g_state.acc[1], g_state.acc[2],
                          g_state.gyro[0], g_state.gyro[1], g_state.gyro[2],
                          g_state.motors[0], g_state.motors[1], g_state.motors[2], g_state.motors[3],
                          g_state.rates[0], g_state.rates[1], g_state.rates[2], g_state.landed);
        } else if (!strcasecmp(cmd, "i2cscan")) {
            if (g_state.armed) { print("refused while armed"); return; }
            int n = 0;
            for (int a = 0x08; a <= 0x77; a++) {
                if (i2cProbe((uint8_t)a)) { Serial.printf("i2c device at 0x%02X\n", a); n++; }
            }
            Serial.printf("i2c scan done: %d device(s) on SDA=%d SCL=%d\n", n, config::PIN_I2C_SDA, config::PIN_I2C_SCL);
        } else if (!strcasecmp(cmd, "i2creg")) {
            if (!a1 || !a2) { print("usage: i2creg <addr hex> <reg hex>"); return; }
            if (g_state.armed) { print("refused while armed"); return; }
            uint8_t v = 0;
            uint8_t ad = (uint8_t)strtoul(a1, nullptr, 16), rg = (uint8_t)strtoul(a2, nullptr, 16);
            if (i2cReadReg(ad, rg, v)) Serial.printf("0x%02X[0x%02X] = 0x%02X\n", ad, rg, v);
            else print("read failed");
        } else if (!strcasecmp(cmd, "ver")) {
            Serial.printf("%s %s\n", config::FIRMWARE_NAME, config::FIRMWARE_VERSION);
        } else if (!strcasecmp(cmd, "mode")) {
            FlightMode m;
            if (a1 && modeFromName(a1, m)) {
                Command c{};
                c.type = CmdType::SetMode;
                c.mode = m;
                queueCommand(c);
            } else print("usage: mode RAW|ACRO|STAB|AUTO");
        } else if (!strcasecmp(cmd, "arm")) {
            queueCommandSimple(CmdType::Arm);
        } else if (!strcasecmp(cmd, "disarm")) {
            queueCommandSimple(CmdType::Disarm);
        } else if (!strcasecmp(cmd, "armreset")) {
            queueCommandSimple(CmdType::ClearCrash);
        } else if (!strcasecmp(cmd, "motortest")) {
            if (a1 && !strcasecmp(a1, "off")) { queueCommandSimple(CmdType::MotorTestOff); return; }
            if (!a1 || !a2) { print("usage: motortest <0-3> <0-100> | off"); return; }
            Command c{};
            c.type = CmdType::MotorTest;
            c.idx = atoi(a1);
            c.value = atoi(a2) / 100.0f;
            queueCommand(c);
        } else if (!strcasecmp(cmd, "calgyro")) {
            queueCommandSimple(CmdType::CalibGyro);
        } else if (!strcasecmp(cmd, "tune")) {
            // tune <0=roll|1=pitch|2=yaw> [amp 0.01-0.25]: relay auto-tune (armed, props on, tethered)
            Command c{};
            c.type = CmdType::TuneStart;
            c.idx = a1 ? (uint8_t)atoi(a1) : 0;
            c.value = a2 ? (float)atof(a2) : 0.06f;
            queueCommand(c);
        } else if (!strcasecmp(cmd, "tunestop")) {
            queueCommandSimple(CmdType::TuneStop);
        } else if (!strcasecmp(cmd, "tuneres")) {
            Serial.printf("tune state=%d axis=%d cycles=%d ku=%.3f tu=%.4f amp=%.3f -> P=%.4f I=%.4f D=%.5f\n",
                          (int)g_state.tuneState, (int)g_state.tuneAxis, (int)g_state.tuneCycles,
                          (double)g_state.tuneKu, (double)g_state.tuneTu, (double)g_state.tuneAmp,
                          (double)g_state.tuneKp, (double)g_state.tuneKi, (double)g_state.tuneKd);
        } else if (!strcasecmp(cmd, "alt")) {
            queueCommandSimple(CmdType::ToggleAltHold);  // flight task owns the flag
            print("althold toggle sent (see 'status')");
        } else if (!strcasecmp(cmd, "set")) {
            if (!a1 || !a2) { print("usage: set <name> <val>"); return; }
            const Param* p = Params::instance().find(a1);
            if (!p) { print("unknown param"); return; }
            if (p->type == PType::STR) {
                Params::instance().setStr(a1, a2);
            } else if (p->type == PType::U8) {
                Params::instance().setU8(a1, (uint8_t)atoi(a2));
            } else if (p->type == PType::I32) {
                Params::instance().setI32(a1, (int32_t)atoi(a2));
            } else {
                Params::instance().setF32(a1, strtof(a2, nullptr));
            }
            // Persisted by the comms-task saver (within 2 s, never while armed).
            Serial.printf("%s set\n", a1);
        } else if (!strcasecmp(cmd, "get")) {
            if (!a1) { print("usage: get <name>"); return; }
            const Param* p = Params::instance().find(a1);
            if (!p) { print("unknown param"); return; }
            if (p->type == PType::STR) Serial.printf("%s=%s\n", p->name, Params::instance().str(a1));
            else if (p->type == PType::U8) Serial.printf("%s=%u\n", p->name, Params::instance().u8(a1));
            else if (p->type == PType::I32) Serial.printf("%s=%ld\n", p->name, (long)Params::instance().i32(a1));
            else Serial.printf("%s=%g\n", p->name, Params::instance().f32(a1));
        } else if (!strcasecmp(cmd, "params")) {
            Params& p = Params::instance();
            for (int i = 0; i < p.count(); i++) {
                const Param& pm = p.at(i);
                if (a1 && !strstr(pm.name, a1)) continue;
                if (pm.type == PType::STR) Serial.printf("%s=%s\n", pm.name, (const char*)pm.ptr);
                else if (pm.type == PType::U8) Serial.printf("%s=%u\n", pm.name, *(uint8_t*)pm.ptr);
                else if (pm.type == PType::I32) Serial.printf("%s=%ld\n", pm.name, (long)*(int32_t*)pm.ptr);
                else Serial.printf("%s=%g\n", pm.name, *(float*)pm.ptr);
            }
        } else if (!strcasecmp(cmd, "save")) {
            if (g_state.armed) print("armed: save deferred until disarm (a flash write stalls the flight loop)");
            else { Params::instance().save(); print("saved"); }
        } else if (!strcasecmp(cmd, "reboot")) {
            queueCommandSimple(CmdType::Reboot);
        } else {
            print("unknown, try help");
        }
    }
};

}  // namespace fc
