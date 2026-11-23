// Serial CLI (115200, line-based, non-blocking). Runs in the comms task.
#pragma once

#include <Arduino.h>
#include "../storage/params.h"
#include "../app/state.h"
#include "../estimation/quaternion.h"
#include "../app/config.h"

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
            print("help status ver mode <m> arm disarm armreset");
            print("motortest <0-3> <0-100> | calgyro | alt");
            print("set <name> <val> | get <name> | params [f] | save");
            print("reboot");
        } else if (!strcasecmp(cmd, "status")) {
            Serial.printf("mode=%s armed=%d landed=%d imu=%d cal=%d batt=%.2fV loop=%.0fHz jit=%.0fus fs=0x%02X agl=%.2f conf=%.2f\n",
                          modeName(g_state.mode), g_state.armed, g_state.landed,
                          g_state.imuOk, g_state.calibrated, g_state.voltage,
                          g_state.loopRate, g_state.jitterUs, g_state.failsafeFlags,
                          g_state.agl, g_state.baroConf);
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
            if (!a1 || !a2) { print("usage: motortest <0-3> <0-100>"); return; }
            Command c{};
            c.type = CmdType::MotorTest;
            c.idx = atoi(a1);
            c.value = atoi(a2) / 100.0f;
            queueCommand(c);
        } else if (!strcasecmp(cmd, "calgyro")) {
            queueCommandSimple(CmdType::CalibGyro);
        } else if (!strcasecmp(cmd, "alt")) {
            g_ctrl.altholdReq = !g_ctrl.altholdReq;
            Serial.printf("althold=%d\n", g_ctrl.altholdReq);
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
            Params::instance().save();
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
            Params::instance().save();
            print("saved");
        } else if (!strcasecmp(cmd, "reboot")) {
            queueCommandSimple(CmdType::Reboot);
        } else {
            print("unknown, try help");
        }
    }
};

}  // namespace fc
