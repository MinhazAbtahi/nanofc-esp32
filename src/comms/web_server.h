// Wi-Fi + HTTP server: dashboard, telemetry, params, cmd, control, OTA.
// Runs in the low-priority comms task; never blocks the flight task.
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <string>
#include "../app/config.h"
#include "../storage/params.h"
#include "../comms/telemetry.h"
#include "../comms/dashboard.h"
#include "../comms/ota.h"

namespace fc {

inline void applyWifiTxPower() {
    float dbm = Params::instance().f32("WIFI_TX_POWER");
    static const std::pair<float, wifi_power_t> table[] = {
        {2, WIFI_POWER_2dBm}, {5, WIFI_POWER_5dBm}, {7, WIFI_POWER_7dBm},
        {8.5f, WIFI_POWER_8_5dBm}, {11, WIFI_POWER_11dBm}, {13, WIFI_POWER_13dBm},
        {15, WIFI_POWER_15dBm}, {17, WIFI_POWER_17dBm}, {18.5f, WIFI_POWER_18_5dBm},
        {19, WIFI_POWER_19dBm}, {19.5f, WIFI_POWER_19_5dBm}, {20, WIFI_POWER_19_5dBm}};
    wifi_power_t best = WIFI_POWER_19_5dBm;
    float bestD = 1e9f;
    for (auto& t : table) {
        float d = fabsf(t.first - dbm);
        if (d < bestD) { bestD = d; best = t.second; }
    }
    WiFi.setTxPower(best);
}

inline bool setParamByType(const char* name, const json::Val& v) {
    Params& p = Params::instance();
    const Param* prm = p.find(name);
    if (!prm) return false;
    switch (prm->type) {
        case PType::STR: return p.setStr(name, (v.kind == json::Val::Kind::Str) ? v.str : "");
        case PType::U8: return p.setU8(name, (uint8_t)(v.kind == json::Val::Kind::Num ? v.num : 0));
        case PType::I32: return p.setI32(name, (int32_t)(v.kind == json::Val::Kind::Num ? v.num : 0));
        case PType::F32: return p.setF32(name, v.kind == json::Val::Kind::Num ? v.num : 0.0f);
    }
    return false;
}

class WebComms {
public:
    void begin() {
        setupWifi();
        if (MDNS.begin("nanofc-esp32")) MDNS.addService("http", "tcp", 80);
        applyWifiTxPower();
        WiFi.setSleep(false);  // control link latency > power saving

        server_.on("/", [this]() { sendDashboard(); });
        server_.on("/telemetry", HTTP_GET, [this]() {
            std::string s;
            s.reserve(512);
            buildTelemetry(s);
            server_.send(200, "application/json", s.c_str());
        });
        server_.on("/params", HTTP_GET, [this]() {
            std::string s;
            s.reserve(4096);
            buildParams(s);
            server_.send(200, "application/json", s.c_str());
        });
        server_.on("/param", HTTP_POST, [this]() { handleParam(); });
        server_.on("/cmd", HTTP_POST, [this]() { handleCmd(); });
        server_.on("/control", HTTP_POST, [this]() { handleControl(); });
        server_.on("/update", HTTP_POST,
                   [this]() { handleUpdateDone(); },
                   [this]() { handleUpdateUpload(); });
        server_.onNotFound([this]() {
            server_.sendHeader("Access-Control-Allow-Origin", "*");
            server_.send(404, "application/json", "{\"ok\":false,\"error\":\"not found\"}");
        });
        server_.begin();
    }

    void poll() { server_.handleClient(); }

    IPAddress clientPeer() const { return peer_; }

private:
    void setupWifi() {
        Params& p = Params::instance();
        const char* ssid = p.str("WIFI_SSID");
        applyWifiTxPower();
        int mode = p.u8("WIFI_MODE");
        if (mode > 0 && strlen(ssid) > 0) {
            WiFi.mode(WIFI_STA);
            WiFi.begin(ssid, p.str("WIFI_PASS"));
            uint32_t t0 = millis();
            while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(100);
            if (WiFi.status() == WL_CONNECTED) return;
        }
        if (mode != 2) {
            char ssidAp[32];
            snprintf(ssidAp, sizeof(ssidAp), "nanofc-esp32-%06llX", (unsigned long long)(ESP.getEfuseMac() & 0xFFFFFF));
            // WPA2 rejects passwords under 8 chars and the AP would not start
            // at all (no way back in except USB), so fall back to the default.
            const char* pass = p.str("WIFI_PASS");
            if (strlen(pass) < config::AP_PASS_MIN_LEN) {
                Serial.printf("wifi: WIFI_PASS shorter than %u chars, AP uses default password\n",
                              config::AP_PASS_MIN_LEN);
                pass = config::AP_PASS_DEFAULT;
            }
            WiFi.mode(WIFI_AP);
            WiFi.softAP(ssidAp, pass);
        }
    }

    void cors() {
        server_.sendHeader("Access-Control-Allow-Origin", "*");
        server_.sendHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
        server_.sendHeader("Access-Control-Allow-Headers", "Content-Type");
    }

    void sendDashboard() {
        peer_ = server_.client().remoteIP();
        cors();
        server_.send_P(200, "text/html", DASHBOARD_HTML);
    }

    void handleParam() {
        peer_ = server_.client().remoteIP();
        char body[192];
        snprintf(body, sizeof(body), "%s", server_.arg("plain").c_str());
        char name[20] = {0};
        json::Val val;
        bool ok = json::parseFlat(body, [&](char* k, json::Val& v) {
            if (!strcasecmp(k, "name")) {
                snprintf(name, sizeof(name), "%s", v.str);
            } else if (!strcasecmp(k, "value")) {
                val = v;
            }
        });
        if (!ok || !name[0]) {
            cors();
            server_.send(400, "application/json", "{\"ok\":false,\"error\":\"bad request\"}");
            return;
        }
        bool set = setParamByType(name, val);
        if (set) {
            Params::instance().save();  // small writes; comms task pacing ok
        }
        cors();
        std::string resp = set ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"unknown param\"}";
        server_.send(set ? 200 : 404, "application/json", resp.c_str());
    }

    void handleCmd() {
        peer_ = server_.client().remoteIP();
        char body[128];
        snprintf(body, sizeof(body), "%s", server_.arg("plain").c_str());
        char cmd[24] = {0};
        json::parseFlat(body, [&](char* k, json::Val& v) {
            if (!strcasecmp(k, "cmd")) snprintf(cmd, sizeof(cmd), "%s", v.str);
        });
        bool ok = true;
        if (!cmd[0]) ok = false;
        else if (!strcasecmp(cmd, "arm")) {
            queueCommandSimple(CmdType::Arm);
            g_ctrl.lastMs = millis();  // operator input counts toward the link timer
        }
        else if (!strcasecmp(cmd, "disarm")) queueCommandSimple(CmdType::Disarm);
        else if (!strcasecmp(cmd, "calgyro")) queueCommandSimple(CmdType::CalibGyro);
        else if (!strcasecmp(cmd, "althold")) { g_ctrl.altholdReq = !g_ctrl.altholdReq; }
        else if (!strcasecmp(cmd, "reboot")) queueCommandSimple(CmdType::Reboot);
        else ok = false;
        cors();
        std::string resp = ok ? "{\"ok\":true,\"queued\":true}"
                              : "{\"ok\":false,\"error\":\"unknown cmd\"}";
        server_.send(ok ? 200 : 400, "application/json", resp.c_str());
    }

    void handleControl() {
        peer_ = server_.client().remoteIP();
        char body[256];
        snprintf(body, sizeof(body), "%s", server_.arg("plain").c_str());
        ControlInput c;  // apply in one shot, then commit
        c.mode = g_ctrl.mode;
        c.thrust = g_ctrl.thrust;
        c.roll = g_ctrl.roll;
        c.pitch = g_ctrl.pitch;
        c.yaw = g_ctrl.yaw;
        c.altholdReq = g_ctrl.altholdReq;
        int armReq = -1;  // -1 none, 0 disarm, 1 arm
        bool ok = json::parseFlat(body, [&](char* k, json::Val& v) {
            if (!strcasecmp(k, "mode")) {
                FlightMode m;
                if (modeFromName(v.str, m)) c.mode = m;
            } else if (!strcasecmp(k, "arm")) {
                armReq = v.boolean ? 1 : 0;
            } else if (!strcasecmp(k, "thrust")) {
                c.thrust = clampf(v.num, 0.0f, 1.0f);
            } else if (!strcasecmp(k, "roll")) {
                c.roll = clampf(v.num, -180.0f, 180.0f);
            } else if (!strcasecmp(k, "pitch")) {
                c.pitch = clampf(v.num, -180.0f, 180.0f);
            } else if (!strcasecmp(k, "yaw")) {
                c.yaw = clampf(v.num, -500.0f, 500.0f);
            } else if (!strcasecmp(k, "althold")) {
                c.altholdReq = v.boolean;
            }
        });
        if (ok) {
            g_ctrl.mode = c.mode;
            g_ctrl.thrust = c.thrust;
            g_ctrl.roll = c.roll;
            g_ctrl.pitch = c.pitch;
            g_ctrl.yaw = c.yaw;
            g_ctrl.altholdReq = c.altholdReq;
            g_ctrl.everReceived = true;
            g_ctrl.lastMs = millis();
        }
        // Queue arm/disarm only after the thrust above is committed: the
        // flight task (higher priority) may run the arm check the instant the
        // command is queued, and must judge it on this packet's thrust, not
        // the previous one. Disarm is honoured even if the body was malformed.
        if (armReq == 1 && ok) queueCommandSimple(CmdType::Arm);
        else if (armReq == 0) queueCommandSimple(CmdType::Disarm);
        cors();
        server_.send(ok ? 200 : 400, ok ? "application/json" : "application/json",
                     ok ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"bad request\"}");
    }

    // ---- OTA ----
    void handleUpdateUpload() {
        HTTPUpload& up = server_.upload();
        if (up.status == UPLOAD_FILE_START) {
            rejected_ = !otaGateOk();
            if (!rejected_) session_.start();
            if (!session_.ready()) rejected_ = true;
        } else if (up.status == UPLOAD_FILE_WRITE) {
            if (!rejected_) session_.feed(up.buf, up.currentSize);
        } else if (up.status == UPLOAD_FILE_END) {
            if (rejected_) {
                session_.abort();
            } else if (session_.finish()) {
                updateOk_ = true;
            } else {
                session_.abort();
            }
        }
    }

    void handleUpdateDone() {
        peer_ = server_.client().remoteIP();
        cors();
        if (updateOk_) {
            server_.send(200, "application/json", "{\"ok\":true,\"rebooting\":true}");
            queueCommandSimple(CmdType::Reboot);
        } else {
            server_.send(409, "application/json",
                         (std::string("{\"ok\":false,\"error\":\"") +
                          (rejected_ ? otaGateError() : "flash failed") + "\"}").c_str());
        }
        rejected_ = false;
        updateOk_ = false;
    }

    WebServer server_{80};
    OtaSession session_;
    IPAddress peer_{};
    bool rejected_ = false, updateOk_ = false;
};

}  // namespace fc
