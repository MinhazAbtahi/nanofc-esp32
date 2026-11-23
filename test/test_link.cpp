#include "test_harness.h"
#include "../src/comms/ws_codec.h"
#include "../src/comms/link_proto.h"
#include <string.h>
#include <string>

using namespace fc;

namespace {
std::string hex(const uint8_t* d, size_t n) {
    static const char* H = "0123456789abcdef";
    std::string s;
    for (size_t i = 0; i < n; i++) { s += H[d[i] >> 4]; s += H[d[i] & 15]; }
    return s;
}
std::string sha1hex(const char* s) {
    uint8_t d[20];
    ws::sha1((const uint8_t*)s, strlen(s), d);
    return hex(d, 20);
}
// Build a masked client frame (what a browser sends).
std::string clientFrame(uint8_t op, const std::string& payload, const uint8_t mask[4], bool fin = true) {
    std::string f;
    f += (char)((fin ? 0x80 : 0) | op);
    size_t n = payload.size();
    if (n < 126) f += (char)(0x80 | n);
    else { f += (char)(0x80 | 126); f += (char)(n >> 8); f += (char)(n & 0xFF); }
    for (int i = 0; i < 4; i++) f += (char)mask[i];
    for (size_t i = 0; i < n; i++) f += (char)(payload[i] ^ mask[i & 3]);
    return f;
}
ws::Decoder::Ev feedAll(ws::Decoder& d, const std::string& f, int* frames = nullptr) {
    ws::Decoder::Ev last = ws::Decoder::Ev::None;
    for (unsigned char c : f) {
        last = d.feed(c);
        if (last == ws::Decoder::Ev::Error) return last;
        if (last == ws::Decoder::Ev::Frame && frames) (*frames)++;
    }
    return last;
}
}  // namespace

void test_link() {
    // ---- SHA-1 / base64 known vectors ----
    CHECK(sha1hex("abc") == "a9993e364706816aba3e25717850c26c9cd0d89d");
    CHECK(sha1hex("") == "da39a3ee5e6b4b0d3255bfef95601890afd80709");
    CHECK(sha1hex("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") ==
          "84983e441c3bd26ebaae4aa1f95129e5e54670f1");  // 56 bytes: two-block padding
    char b64[16];
    ws::base64((const uint8_t*)"Man", 3, b64);   CHECK(std::string(b64) == "TWFu");
    ws::base64((const uint8_t*)"Ma", 2, b64);    CHECK(std::string(b64) == "TWE=");
    ws::base64((const uint8_t*)"M", 1, b64);     CHECK(std::string(b64) == "TQ==");

    // ---- Handshake (RFC 6455 §1.3 example) ----
    char acc[29];
    ws::acceptKey("dGhlIHNhbXBsZSBub25jZQ==", acc);
    CHECK(std::string(acc) == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");
    char key[64];
    const char* req = "GET / HTTP/1.1\r\nHost: 192.168.4.1:81\r\nUpgrade: websocket\r\n"
                      "sec-WebSocket-KEY:   dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n";
    CHECK(ws::parseClientKey(req, key, sizeof(key)));
    CHECK(std::string(key) == "dGhlIHNhbXBsZSBub25jZQ==");
    CHECK(!ws::parseClientKey("GET / HTTP/1.1\r\nHost: x\r\n\r\n", key, sizeof(key)));
    // Header name must start a line (no match inside another header's value).
    CHECK(!ws::parseClientKey("GET / HTTP/1.1\r\nX: sec-websocket-key: abc\r\n\r\n", key, sizeof(key)));

    // ---- Decoder: RFC example masked "Hello" ----
    ws::Decoder d;
    const uint8_t rfc[] = {0x81, 0x85, 0x37, 0xfa, 0x21, 0x3d, 0x7f, 0x9f, 0x4d, 0x51, 0x58};
    ws::Decoder::Ev ev = ws::Decoder::Ev::None;
    for (uint8_t b : rfc) ev = d.feed(b);
    CHECK(ev == ws::Decoder::Ev::Frame);
    CHECK(d.opcode() == ws::OP_TEXT);
    CHECK(std::string(d.payload()) == "Hello");

    // Several frames back to back, incl. a 16-bit length one.
    const uint8_t mk[4] = {1, 2, 3, 4};
    std::string big(300, 'x');
    std::string stream = clientFrame(ws::OP_TEXT, "{\"thrust\":0.3}", mk) +
                         clientFrame(ws::OP_TEXT, big, mk) + clientFrame(ws::OP_PING, "", mk);
    int frames = 0;
    ws::Decoder d2;
    CHECK(feedAll(d2, stream, &frames) == ws::Decoder::Ev::Frame);
    CHECK(frames == 3);
    CHECK(d2.opcode() == ws::OP_PING && d2.length() == 0);

    // Protocol errors: unmasked, fragmented, oversized.
    ws::Decoder d3;
    CHECK(d3.feed(0x81) == ws::Decoder::Ev::None);
    CHECK(d3.feed(0x05) == ws::Decoder::Ev::Error);              // no mask bit
    ws::Decoder d4;
    CHECK(feedAll(d4, clientFrame(ws::OP_TEXT, "hi", mk, false)) == ws::Decoder::Ev::Error);
    ws::Decoder d5;
    CHECK(feedAll(d5, clientFrame(ws::OP_TEXT, std::string(600, 'y'), mk)) == ws::Decoder::Ev::Error);
    // Decoder recovers after an error.
    CHECK(feedAll(d5, clientFrame(ws::OP_TEXT, "ok", mk)) == ws::Decoder::Ev::Frame);
    CHECK(std::string(d5.payload()) == "ok");

    // ---- Encoder header sizes ----
    uint8_t h[10];
    CHECK(ws::encodeHeader(ws::OP_TEXT, 5, h) == 2 && h[0] == 0x81 && h[1] == 5);
    CHECK(ws::encodeHeader(ws::OP_TEXT, 700, h) == 4 && h[1] == 126 && h[2] == 2 && h[3] == 188);
    CHECK(ws::encodeHeader(ws::OP_TEXT, 70000, h) == 10 && h[1] == 127);

    // ---- Link message parsing ----
    LinkMsg m;
    char b1[] = "{\"thrust\":1.7,\"roll\":-400,\"pitch\":12.5,\"yaw\":900,\"mode\":\"acro\",\"ping\":42}";
    CHECK(parseLinkMsg(b1, m));
    CHECK(m.hasThrust && m.thrust == 1.0f);                       // clamped
    CHECK(m.hasRoll && m.roll == -180.0f);
    CHECK_NEAR(m.pitch, 12.5f, 1e-6);
    CHECK(m.yaw == 500.0f);
    CHECK(m.hasMode && m.mode == FlightMode::Acro);
    CHECK(m.hasPing && m.ping == 42);
    CHECK(m.hasControl() && !m.wantsArm() && !m.wantsDisarm());

    char b2[] = "{\"ping\":7}";
    CHECK(parseLinkMsg(b2, m));
    CHECK(!m.hasControl() && m.hasPing);                          // ping alone does not steer

    char b3[] = "{\"arm\":true,\"thrust\":0}";
    CHECK(parseLinkMsg(b3, m) && m.wantsArm() && m.hasThrust && m.thrust == 0);
    char b4[] = "{\"cmd\":\"DISARM\"}";
    CHECK(parseLinkMsg(b4, m) && m.wantsDisarm() && !m.wantsArm());
    char b5[] = "{\"arm\":false}";
    CHECK(parseLinkMsg(b5, m) && m.wantsDisarm());
    char b6[] = "{\"mode\":\"WARP\",\"thrust\":\"0.5\"}";            // bad mode, string thrust
    CHECK(parseLinkMsg(b6, m) && !m.hasMode && !m.hasThrust);
    char b7[] = "not json";
    CHECK(!parseLinkMsg(b7, m));

    // ---- Pilot lock ----
    PilotLock pl;
    pl.setTimeout(1500);
    CHECK(pl.claim(1, 1000));                  // first claimer wins
    CHECK(!pl.claim(2, 1100));                 // second device refused
    CHECK(pl.claim(1, 1200));                  // holder keeps refreshing
    CHECK(pl.holder(1300) == 1);
    CHECK(!pl.claim(2, 2600));                 // 1.4 s silent: still locked
    CHECK(pl.claim(2, 2800));                  // 1.6 s silent: taken over
    CHECK(pl.holder(2800) == 2);
    pl.release(1);                              // non-holder release is a no-op
    CHECK(pl.holder(2900) == 2);
    pl.release(2);                              // disconnect frees it at once
    CHECK(pl.holder(2900) == PilotLock::NONE);
    CHECK(pl.claim(3, 2950));
    CHECK(!pl.claim(PilotLock::NONE, 9999));    // id 0 can never hold it
    CHECK(pl.holder(10000) == PilotLock::NONE); // expired holder reads as none
}
