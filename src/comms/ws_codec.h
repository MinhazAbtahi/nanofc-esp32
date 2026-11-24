// Minimal WebSocket (RFC 6455) server-side codec: handshake key, frame
// decoder for client frames, header encoder for server frames. Pure and
// dependency-free (own SHA-1/base64) so it is unit-tested on the host.
//
// Scope: small unfragmented frames (control messages are < 512 bytes).
// Fragmented, unmasked or oversized client frames are protocol errors.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <ctype.h>
#include <string>

namespace fc {
namespace ws {

// ---- SHA-1 (only used for the handshake accept key) ----
inline void sha1(const uint8_t* data, size_t len, uint8_t out[20]) {
    uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
    auto rol = [](uint32_t x, int n) { return (x << n) | (x >> (32 - n)); };
    uint64_t bitLen = (uint64_t)len * 8;
    size_t total = ((len + 8) / 64 + 1) * 64;
    uint8_t blk[64];
    for (size_t off = 0; off < total; off += 64) {
        for (size_t i = 0; i < 64; i++) {
            size_t idx = off + i;
            uint8_t b;
            if (idx < len) b = data[idx];
            else if (idx == len) b = 0x80;
            else if (idx >= total - 8) b = (uint8_t)(bitLen >> (8 * (total - 1 - idx)));
            else b = 0;
            blk[i] = b;
        }
        uint32_t w[80];
        for (int i = 0; i < 16; i++)
            w[i] = (uint32_t)blk[4 * i] << 24 | (uint32_t)blk[4 * i + 1] << 16 |
                   (uint32_t)blk[4 * i + 2] << 8 | blk[4 * i + 3];
        for (int i = 16; i < 80; i++) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
        for (int i = 0; i < 80; i++) {
            uint32_t f, k;
            if (i < 20) { f = (b & c) | (~b & d); k = 0x5A827999; }
            else if (i < 40) { f = b ^ c ^ d; k = 0x6ED9EBA1; }
            else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDC; }
            else { f = b ^ c ^ d; k = 0xCA62C1D6; }
            uint32_t t = rol(a, 5) + f + e + k + w[i];
            e = d; d = c; c = rol(b, 30); b = a; a = t;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
    }
    for (int i = 0; i < 5; i++) {
        out[4 * i] = h[i] >> 24; out[4 * i + 1] = h[i] >> 16;
        out[4 * i + 2] = h[i] >> 8; out[4 * i + 3] = h[i];
    }
}

// ---- base64 encode; out must hold 4*ceil(len/3)+1 bytes ----
inline size_t base64(const uint8_t* in, size_t len, char* out) {
    static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < len; i += 3) {
        uint32_t v = (uint32_t)in[i] << 16;
        if (i + 1 < len) v |= (uint32_t)in[i + 1] << 8;
        if (i + 2 < len) v |= in[i + 2];
        out[o++] = T[(v >> 18) & 63];
        out[o++] = T[(v >> 12) & 63];
        out[o++] = (i + 1 < len) ? T[(v >> 6) & 63] : '=';
        out[o++] = (i + 2 < len) ? T[v & 63] : '=';
    }
    out[o] = '\0';
    return o;
}

// Sec-WebSocket-Accept for a client key. out: >= 29 bytes.
inline void acceptKey(const char* clientKey, char out[29]) {
    static const char GUID[] = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    char buf[128];
    size_t kl = strlen(clientKey);
    if (kl > sizeof(buf) - sizeof(GUID)) kl = sizeof(buf) - sizeof(GUID);
    memcpy(buf, clientKey, kl);
    memcpy(buf + kl, GUID, sizeof(GUID) - 1);
    uint8_t dig[20];
    sha1((const uint8_t*)buf, kl + sizeof(GUID) - 1, dig);
    base64(dig, 20, out);
}

// Extracts the Sec-WebSocket-Key header value from a raw HTTP request
// (case-insensitive header name). Returns false if absent/too long.
inline bool parseClientKey(const char* req, char* key, size_t cap) {
    static const char H[] = "sec-websocket-key:";
    const size_t hl = sizeof(H) - 1;
    for (const char* p = req; *p; p++) {
        if (p != req && p[-1] != '\n') continue;  // header names start a line
        size_t i = 0;
        while (i < hl && p[i] && tolower((unsigned char)p[i]) == H[i]) i++;
        if (i != hl) continue;
        const char* v = p + hl;
        while (*v == ' ' || *v == '\t') v++;
        size_t n = 0;
        while (v[n] && v[n] != '\r' && v[n] != '\n' && v[n] != ' ') n++;
        if (n == 0 || n >= cap) return false;
        memcpy(key, v, n);
        key[n] = '\0';
        return true;
    }
    return false;
}

enum Opcode : uint8_t { OP_CONT = 0x0, OP_TEXT = 0x1, OP_BIN = 0x2, OP_CLOSE = 0x8,
                        OP_PING = 0x9, OP_PONG = 0xA };

// Server frame header (FIN set, unmasked). hdr: >= 10 bytes. Returns length.
inline size_t encodeHeader(uint8_t opcode, size_t len, uint8_t* hdr) {
    hdr[0] = 0x80 | (opcode & 0x0F);
    if (len < 126) { hdr[1] = (uint8_t)len; return 2; }
    if (len <= 0xFFFF) { hdr[1] = 126; hdr[2] = len >> 8; hdr[3] = len & 0xFF; return 4; }
    hdr[1] = 127;
    for (int i = 0; i < 8; i++) hdr[2 + i] = (uint8_t)((uint64_t)len >> (8 * (7 - i)));
    return 10;
}

// Whole server frame (header + payload) in one contiguous buffer, so it can be
// handed to the socket in a single non-blocking send.
inline void buildFrame(uint8_t opcode, const char* payload, size_t len, std::string& out) {
    uint8_t hdr[10];
    size_t hl = encodeHeader(opcode, len, hdr);
    out.assign((const char*)hdr, hl);
    if (len) out.append(payload, len);
}

// Incremental decoder for client->server frames.
class Decoder {
public:
    static constexpr size_t MAX_PAYLOAD = 512;
    enum class Ev : uint8_t { None, Frame, Error };

    void reset() { st_ = St::H0; }

    Ev feed(uint8_t b) {
        switch (st_) {
            case St::H0:
                if (!(b & 0x80)) return fail();          // fragmented: unsupported
                if (b & 0x70) return fail();             // RSV bits: no extensions
                op_ = b & 0x0F;
                st_ = St::H1;
                return Ev::None;
            case St::H1: {
                if (!(b & 0x80)) return fail();          // client frames must be masked
                uint8_t l = b & 0x7F;
                need_ = 0;
                if (l < 126) { len_ = l; st_ = St::MASK; need_ = 4; }
                else if (l == 126) { len_ = 0; st_ = St::LEN; need_ = 2; }
                else { len_ = 0; st_ = St::LEN; need_ = 8; }
                return Ev::None;
            }
            case St::LEN:
                len_ = (len_ << 8) | b;
                if (--need_ == 0) {
                    if (len_ > MAX_PAYLOAD) return fail();
                    st_ = St::MASK; need_ = 4;
                }
                return Ev::None;
            case St::MASK:
                mask_[4 - need_] = b;
                if (--need_ == 0) {
                    if (len_ > MAX_PAYLOAD) return fail();
                    got_ = 0;
                    if (len_ == 0) return done();
                    st_ = St::PAYLOAD;
                }
                return Ev::None;
            case St::PAYLOAD:
                buf_[got_] = (char)(b ^ mask_[got_ & 3]);
                if (++got_ == len_) return done();
                return Ev::None;
        }
        return fail();
    }

    uint8_t opcode() const { return op_; }
    char* payload() { return buf_; }        // NUL-terminated
    size_t length() const { return (size_t)len_; }

private:
    enum class St : uint8_t { H0, H1, LEN, MASK, PAYLOAD };
    Ev fail() { st_ = St::H0; return Ev::Error; }
    Ev done() { buf_[len_] = '\0'; st_ = St::H0; return Ev::Frame; }

    St st_ = St::H0;
    uint8_t op_ = 0, need_ = 0, mask_[4] = {0, 0, 0, 0};
    uint64_t len_ = 0;
    size_t got_ = 0;
    char buf_[MAX_PAYLOAD + 1] = {0};
};

}  // namespace ws
}  // namespace fc
