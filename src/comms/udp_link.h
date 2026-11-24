// UDP control/telemetry link on port 4210 for native apps (Android, Unity,
// PC tools) where a browser is not involved. Same JSON messages as the
// WebSocket link (link_proto.h), one message per datagram. Telemetry is sent
// back to the last sender at 20 Hz for as long as it keeps sending (2 s).
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <string>
#include "link.h"
#include "telemetry.h"

namespace fc {

class UdpLink {
public:
    static constexpr uint16_t PORT = 4210;
    static constexpr uint32_t TELEMETRY_MS = 50;
    static constexpr uint32_t PEER_TIMEOUT_MS = 2000;

    void begin() { udp_.begin(PORT); }

    void poll(uint32_t nowMs) {
        int budget = 8;  // datagrams per poll
        while (budget-- > 0) {
            int size = udp_.parsePacket();
            if (size <= 0) break;
            char buf[513];
            if (size > (int)sizeof(buf) - 1) {   // oversized: reject, never parse a truncated message
                static const char kTooBig[] = "{\"t\":\"err\",\"error\":\"too large\"}";
                sendTo(udp_.remoteIP(), udp_.remotePort(), kTooBig, sizeof(kTooBig) - 1);
                continue;
            }
            int n = udp_.read((uint8_t*)buf, sizeof(buf) - 1);
            if (n <= 0) continue;
            buf[n] = '\0';
            IPAddress ip = udp_.remoteIP();
            uint16_t port = udp_.remotePort();

            // One UDP peer at a time: while it is active, other senders are
            // handled as LINK_UDP_OTHER (they can still disarm, never steer)
            // and do not take over the telemetry stream.
            bool peerActive = havePeer_ && nowMs - peerMs_ <= PEER_TIMEOUT_MS;
            bool isPeer = !peerActive || (ip == peerIp_ && port == peerPort_);
            if (isPeer) {
                peerIp_ = ip;
                peerPort_ = port;
                peerMs_ = nowMs;
                havePeer_ = true;
            }

            LinkReply r = handleLinkMessage(isPeer ? LINK_UDP : LINK_UDP_OTHER, buf, nowMs);
            char out[96];
            int m = 0;
            if (!r.ok) m = snprintf(out, sizeof(out), "{\"t\":\"err\",\"error\":\"%s\"}", r.error);
            else if (r.pong) m = snprintf(out, sizeof(out), "{\"t\":\"pong\",\"ping\":%d}", (int)r.ping);
            if (m > 0) sendTo(ip, port, out, (size_t)m);
        }

        bool active = havePeer_ && nowMs - peerMs_ <= PEER_TIMEOUT_MS;
        if (havePeer_ && !active) {
            havePeer_ = false;
            pilotLock().release(LINK_UDP);
        }
        linkStats().udpActive = active;

        if (active && nowMs - lastTelMs_ >= TELEMETRY_MS) {
            lastTelMs_ = nowMs;
            tel_.clear();
            buildTelemetry(tel_);
            send(tel_.data(), tel_.size());
        }
    }

private:
    void send(const char* d, size_t n) { sendTo(peerIp_, peerPort_, d, n); }

    void sendTo(const IPAddress& ip, uint16_t port, const char* d, size_t n) {
        udp_.beginPacket(ip, port);
        udp_.write((const uint8_t*)d, n);
        udp_.endPacket();
    }

    WiFiUDP udp_;
    IPAddress peerIp_;
    uint16_t peerPort_ = 0;
    uint32_t peerMs_ = 0, lastTelMs_ = 0;
    bool havePeer_ = false;
    std::string tel_;
};

}  // namespace fc
