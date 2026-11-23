// Minimal MAVLink v2 sender (no library dependency): HEARTBEAT + ATTITUDE at
// 10 Hz over UDP to the last HTTP client (fallback: AP broadcast). Optional,
// compiled only when NANO_ENABLE_MAVLINK is defined.
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <string.h>
#include "../app/state.h"
#include "../estimation/quaternion.h"

namespace fc {

constexpr uint8_t MAV_STX = 0xFD;
constexpr uint8_t MAV_SYSID = 1, MAV_COMPID = 1;
constexpr uint32_t MSG_HEARTBEAT = 0, MSG_ATTITUDE = 30;
constexpr uint8_t CRC_HEARTBEAT_EXTRA = 50, CRC_ATTITUDE_EXTRA = 22;

inline uint16_t crc16x25(const uint8_t* d, size_t n, uint16_t crc = 0xFFFF) {
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ ((crc & 1) ? 0x8408 : 0);
        }
    }
    return crc ^ 0xFFFF;
}

class MavlinkOut {
public:
    void begin(bool enabled) {
        enabled_ = enabled;
        if (!enabled_) return;
        udp_.begin(14550);
    }

    void setPeer(IPAddress ip) {
        peer_ = ip;
        havePeer_ = true;
    }

    void poll(uint32_t nowMs) {
        if (!enabled_) return;
        if (nowMs - lastSent_ < 100) return;
        lastSent_ = nowMs;

        IPAddress target = havePeer_ ? peer_ : IPAddress(192, 168, 4, 255);
        udp_.beginPacket(target, 14550);
        sendHeartbeat();
        sendAttitude();
        udp_.endPacket();
    }

private:
    template <typename Fill>
    void send(uint32_t msgId, uint8_t crcExtra, uint8_t payloadLen, Fill fill) {
        uint8_t buf[280] = {0};
        buf[0] = MAV_STX;
        buf[1] = payloadLen;
        buf[2] = 0;  // incompat flags
        buf[3] = 0;  // compat flags
        buf[4] = seq_++;
        buf[5] = MAV_SYSID;
        buf[6] = MAV_COMPID;
        buf[7] = msgId & 0xFF;
        buf[8] = (msgId >> 8) & 0xFF;
        buf[9] = (msgId >> 16) & 0xFF;
        fill(buf + 10, payloadLen);
        uint16_t crc = crc16x25(buf + 1, 9 + payloadLen, 0xFFFF);
        crc = crc16x25(&crcExtra, 1, crc);
        buf[10 + payloadLen] = crc & 0xFF;
        buf[11 + payloadLen] = (crc >> 8) & 0xFF;
        udp_.write(buf, 12 + payloadLen);
    }

    void sendHeartbeat() {
        send(MSG_HEARTBEAT, CRC_HEARTBEAT_EXTRA, 9, [](uint8_t* p, uint8_t) {
            memset(p, 0, 9);
            p[0] = 2;  // MAV_TYPE_QUADROTOR
            p[1] = 12; // MAV_AUTOPILOT_GENERIC
            p[2] = g_state.armed ? 128 : 0;  // base_mode: MAV_MODE_FLAG_SAFETY_ARMED
            p[7] = g_state.armed ? 4 : 3;    // system_status ACTIVE/STANDBY
        });
    }

    void sendAttitude() {
        send(MSG_ATTITUDE, CRC_ATTITUDE_EXTRA, 28, [](uint8_t* p, uint8_t) {
            uint32_t t = (uint32_t)millis();
            memcpy(p + 0, &t, 4);
            float roll = g_state.roll * DEG2RAD, pitch = g_state.pitch * DEG2RAD,
                  yaw = g_state.yaw * DEG2RAD;
            float rr = g_state.rates[0] * DEG2RAD, rp = g_state.rates[1] * DEG2RAD,
                  ry = g_state.rates[2] * DEG2RAD;
            memcpy(p + 4, &roll, 4);
            memcpy(p + 8, &pitch, 4);
            memcpy(p + 12, &yaw, 4);
            memcpy(p + 16, &rr, 4);
            memcpy(p + 20, &rp, 4);
            memcpy(p + 24, &ry, 4);
        });
    }

    WiFiUDP udp_;
    IPAddress peer_{};
    bool enabled_ = false, havePeer_ = false;
    uint8_t seq_ = 0;
    uint32_t lastSent_ = 0;
};

}  // namespace fc
