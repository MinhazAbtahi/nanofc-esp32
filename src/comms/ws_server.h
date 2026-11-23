// WebSocket control/telemetry link on port 81 (browser dashboard, phones).
// Clients send link messages (link_proto.h) as text frames, typically sticks
// at ~50 Hz; the server pushes telemetry JSON to every client at 20 Hz.
// Non-blocking: polled from the comms task, never touches the flight task.
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <string>
#include "ws_codec.h"
#include "link.h"
#include "telemetry.h"

namespace fc {

class WsServer {
public:
    static constexpr uint16_t PORT = 81;
    static constexpr int MAX_CLIENTS = 3;
    static constexpr uint32_t TELEMETRY_MS = 50;   // 20 Hz push
    static constexpr uint32_t IDLE_MS = 5000;      // dashboard pings every 1 s
    static constexpr uint32_t HANDSHAKE_MS = 3000;

    void begin() { server_.begin(); server_.setNoDelay(true); }

    void poll(uint32_t nowMs) {
        acceptNew(nowMs);
        uint8_t open = 0;
        for (int i = 0; i < MAX_CLIENTS; i++) {
            Slot& s = slots_[i];
            if (!s.used) continue;
            if (!s.c.connected()) { drop(i); continue; }
            serviceRx(i, nowMs);
            if (!s.used) continue;
            uint32_t limit = s.open ? IDLE_MS : HANDSHAKE_MS;
            if (nowMs - s.lastRxMs > limit) { drop(i); continue; }
            if (s.open) open++;
        }
        linkStats().wsClients = open;

        if (open && nowMs - lastTelMs_ >= TELEMETRY_MS) {
            lastTelMs_ = nowMs;
            tel_.clear();
            buildTelemetry(tel_);
            for (int i = 0; i < MAX_CLIENTS; i++) {
                if (slots_[i].used && slots_[i].open) sendText(i, tel_.data(), tel_.size());
            }
        }
    }

private:
    struct Slot {
        bool used = false, open = false;
        WiFiClient c;
        char hs[1024];
        size_t hsLen = 0;
        ws::Decoder dec;
        uint32_t lastRxMs = 0;
    };

    void acceptNew(uint32_t nowMs) {
        WiFiClient nc = server_.accept();
        if (!nc) return;
        for (int i = 0; i < MAX_CLIENTS; i++) {
            Slot& s = slots_[i];
            if (s.used) continue;
            s.c = nc;
            s.c.setNoDelay(true);
            s.used = true;
            s.open = false;
            s.hsLen = 0;
            s.dec.reset();
            s.lastRxMs = nowMs;
            return;
        }
        nc.stop();  // all slots busy
    }

    void drop(int i) {
        Slot& s = slots_[i];
        s.c.stop();
        s.used = s.open = false;
        pilotLock().release(LINK_WS + i);  // pilot gone: others may take over
    }

    void serviceRx(int i, uint32_t nowMs) {
        Slot& s = slots_[i];
        int budget = 1024;  // bound work per poll
        while (budget-- > 0 && s.used && s.c.available() > 0) {
            int b = s.c.read();
            if (b < 0) break;
            s.lastRxMs = nowMs;
            if (!s.open) {
                if (s.hsLen >= sizeof(s.hs) - 1) { drop(i); return; }
                s.hs[s.hsLen++] = (char)b;
                s.hs[s.hsLen] = '\0';
                if (s.hsLen >= 4 && !memcmp(s.hs + s.hsLen - 4, "\r\n\r\n", 4)) handshake(i);
                continue;
            }
            switch (s.dec.feed((uint8_t)b)) {
                case ws::Decoder::Ev::None: break;
                case ws::Decoder::Ev::Error: sendClose(i, 1002); drop(i); return;
                case ws::Decoder::Ev::Frame: onFrame(i, nowMs); break;
            }
        }
    }

    void handshake(int i) {
        Slot& s = slots_[i];
        char key[64], accept[29];
        if (!ws::parseClientKey(s.hs, key, sizeof(key))) {
            s.c.print("HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\n");
            drop(i);
            return;
        }
        ws::acceptKey(key, accept);
        char resp[192];
        int n = snprintf(resp, sizeof(resp),
                         "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n"
                         "Connection: Upgrade\r\nSec-WebSocket-Accept: %s\r\n\r\n", accept);
        s.c.write((const uint8_t*)resp, n);
        s.open = true;
    }

    void onFrame(int i, uint32_t nowMs) {
        Slot& s = slots_[i];
        switch (s.dec.opcode()) {
            case ws::OP_TEXT: {
                LinkReply r = handleLinkMessage(LINK_WS + i, s.dec.payload(), nowMs);
                char out[96];
                int n = 0;
                if (!r.ok) {
                    n = snprintf(out, sizeof(out), "{\"t\":\"err\",\"error\":\"%s\"}", r.error);
                } else if (r.pong) {
                    n = snprintf(out, sizeof(out), "{\"t\":\"pong\",\"ping\":%d,\"pilot\":%s}",
                                 (int)r.ping,
                                 pilotLock().holder(nowMs) == LINK_WS + i ? "true" : "false");
                }
                if (n > 0) sendText(i, out, (size_t)n);
                break;
            }
            case ws::OP_PING:
                sendFrame(i, ws::OP_PONG, s.dec.payload(), s.dec.length());
                break;
            case ws::OP_CLOSE:
                sendClose(i, 1000);
                drop(i);
                break;
            default:
                break;  // binary / pong: ignored
        }
    }

    void sendText(int i, const char* d, size_t n) { sendFrame(i, ws::OP_TEXT, d, n); }

    void sendFrame(int i, uint8_t op, const char* d, size_t n) {
        Slot& s = slots_[i];
        uint8_t hdr[10];
        size_t hl = ws::encodeHeader(op, n, hdr);
        if (s.c.write(hdr, hl) != hl || (n && s.c.write((const uint8_t*)d, n) != n)) {
            drop(i);  // short write would desync the stream
        }
    }

    void sendClose(int i, uint16_t code) {
        char p[2] = {(char)(code >> 8), (char)(code & 0xFF)};
        sendFrame(i, ws::OP_CLOSE, p, 2);
    }

    WiFiServer server_{PORT};
    Slot slots_[MAX_CLIENTS];
    std::string tel_;
    uint32_t lastTelMs_ = 0;
};

}  // namespace fc
