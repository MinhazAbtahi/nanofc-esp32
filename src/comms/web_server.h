// Wi-Fi + HTTP server: dashboard, telemetry, params, cmd, control, OTA.
// begin() runs in the comms task; poll() runs in its own lowest-priority task,
// because WebServer blocks while a client is slow. Handlers take CommsGuard
// around shared state, never around socket I/O.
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
#include "../comms/link.h"
#include "../comms/comms_lock.h"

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
            { CommsGuard g; buildTelemetry(s); }
            server_.send(200, "application/json", s.c_str());
        });
        server_.on("/params", HTTP_GET, [this]() {
            std::string s;
            s.reserve(4096);
            { CommsGuard g; buildParams(s); }
            server_.send(200, "application/json", s.c_str());
        });
        server_.on("/param", HTTP_POST, [this]() { handleParam(); });
        server_.on("/cmd", HTTP_POST, [this]() { handleLink(true); });
        server_.on("/control", HTTP_POST, [this]() { handleLink(false); });
        server_.on("/update", HTTP_POST,
                   [this]() { handleUpdateDone(); },
                   [this]() { handleUpdateUpload(); });
        server_.onNotFound([this]() {
            server_.sendHeader("Access-Control-Allow-Origin", "*");
            server_.send(404, "application/json", "{\"ok\":false,\"error\":\"not found\"}");
        });
        server_.begin();
    }

    void poll() {
        server_.handleClient();   // a whole upload runs inside this call
        if (updateOk_) {          // flashed, but the client left before the reply
            updateOk_ = false;
            rebooting_ = true;
            queueCommandSimple(CmdType::Reboot);
        }
        // Upload ended without a completed image (lost client, broken form).
        if (g_otaBusy && !rebooting_) session_.abort();
    }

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

    void tooLarge() {
        cors();
        server_.send(413, "application/json", "{\"ok\":false,\"error\":\"body too large\"}");
    }

    void sendDashboard() {
        peer_ = server_.client().remoteIP();
        cors();
        server_.send_P(200, "text/html", DASHBOARD_HTML);
    }

    void handleParam() {
        peer_ = server_.client().remoteIP();
        char body[192];
        const String& plain = server_.arg("plain");
        if (plain.length() >= sizeof(body)) { tooLarge(); return; }   // never parse a truncated body
        snprintf(body, sizeof(body), "%s", plain.c_str());
        char name[20] = {0};
        json::Val val;
        bool ok = json::parseFlat(body, [&](char* k, json::Val& v) {
            if (!strcasecmp(k, "name")) {
                snprintf(name, sizeof(name), "%.19s", v.str);
            } else if (!strcasecmp(k, "value")) {
                val = v;
            }
        });
        if (!ok || !name[0]) {
            cors();
            server_.send(400, "application/json", "{\"ok\":false,\"error\":\"bad request\"}");
            return;
        }
        // Persisting is deferred to the comms-task saver (<= 2 s, and never
        // while armed): an NVS commit stalls the flight loop.
        bool set;
        { CommsGuard g; set = setParamByType(name, val); }
        cors();
        std::string resp = set ? "{\"ok\":true}" : "{\"ok\":false,\"error\":\"unknown param\"}";
        server_.send(set ? 200 : 404, "application/json", resp.c_str());
    }

    // /cmd and /control share the link handler (link.h) with WebSocket/UDP.
    void handleLink(bool isCmd) {
        peer_ = server_.client().remoteIP();
        char body[256];
        const String& plain = server_.arg("plain");
        if (plain.length() >= sizeof(body)) { tooLarge(); return; }
        snprintf(body, sizeof(body), "%s", plain.c_str());
        LinkReply r;
        { CommsGuard g; r = handleLinkMessage(LINK_HTTP, body, millis()); }
        cors();
        std::string resp;
        if (r.ok) {
            resp = (isCmd && r.queued) ? "{\"ok\":true,\"queued\":true}" : "{\"ok\":true}";
        } else {
            resp = std::string("{\"ok\":false,\"error\":\"") + r.error + "\"}";
        }
        server_.send(r.ok ? 200 : r.httpStatus, "application/json", resp.c_str());
    }

    // ---- OTA ----
    void handleUpdateUpload() {
        HTTPUpload& up = server_.upload();
        if (up.status == UPLOAD_FILE_START) {
            rejected_ = !otaGateOk();
            if (!rejected_) session_.start();
            if (!session_.ready()) rejected_ = true;
            if (rejected_) {
                // Answer now and hang up instead of receiving (and discarding)
                // a megabyte of image over the air while flying.
                session_.abort();
                cors();
                sendUpdateError();
                server_.client().stop();
            }
        } else if (up.status == UPLOAD_FILE_WRITE) {
            if (!rejected_) session_.feed(up.buf, up.currentSize);
        } else if (up.status == UPLOAD_FILE_END) {
            if (rejected_) return;
            if (session_.finish()) {
                updateOk_ = true;
            } else {
                session_.abort();
            }
        } else if (up.status == UPLOAD_FILE_ABORTED) {
            session_.abort();   // else Update stays "running" and blocks the next upload
        }
    }

    void sendUpdateError() {
        server_.send(409, "application/json",
                     (std::string("{\"ok\":false,\"error\":\"") +
                      (!otaGateOk() ? otaGateError() : "flash failed") + "\"}").c_str());
    }

    void handleUpdateDone() {
        peer_ = server_.client().remoteIP();
        cors();
        if (updateOk_) {
            server_.send(200, "application/json", "{\"ok\":true,\"rebooting\":true}");
            rebooting_ = true;
            queueCommandSimple(CmdType::Reboot);
        } else {
            sendUpdateError();
        }
        rejected_ = false;
        updateOk_ = false;
    }

    WebServer server_{80};
    OtaSession session_;
    IPAddress peer_{};
    bool rejected_ = false, updateOk_ = false, rebooting_ = false;
};

}  // namespace fc
