// Minimal JSON writer/parser (flat objects) — no external dependencies.
// Writer builds into a std::string/Arduino String; Parser handles the flat
// request bodies we accept (/param, /cmd, /control) and skips nested values.
#pragma once

#include <string>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include <stdint.h>

namespace fc {
namespace json {

class Writer {
public:
    explicit Writer(std::string& out) : s_(out) { s_ += "{"; }
    ~Writer() { close(); }

    Writer& key(const char* k) {
        if (!first_) s_ += ",";
        first_ = false;
        s_ += "\"";
        s_ += k;
        s_ += "\":";
        return *this;
    }
    Writer& num(const char* k, float v) {
        key(k);
        if (!isfinite(v)) { s_ += "0"; return *this; }
        char buf[32];
        snprintf(buf, sizeof(buf), "%.6g", (double)v);
        s_ += buf;
        return *this;
    }
    Writer& numi(const char* k, int32_t v) {
        key(k);
        char buf[16];
        snprintf(buf, sizeof(buf), "%d", (int)v);
        s_ += buf;
        return *this;
    }
    Writer& boolean(const char* k, bool v) {
        key(k);
        s_ += v ? "true" : "false";
        return *this;
    }
    Writer& str(const char* k, const char* v) {
        key(k);
        s_ += "\"";
        for (const char* p = v ? v : ""; *p; p++) {
            unsigned char c = (unsigned char)*p;
            if (c == '"' || c == '\\') { s_ += '\\'; s_ += (char)c; }
            else if (c == '\n') s_ += "\\n";
            else if (c == '\r') s_ += "\\r";
            else if (c == '\t') s_ += "\\t";
            else if (c < 0x20) { char u[8]; snprintf(u, sizeof(u), "\\u%04x", c); s_ += u; }
            else s_ += (char)c;
        }
        s_ += "\"";
        return *this;
    }
    Writer& beginArr(const char* k) {
        key(k);
        s_ += "[";
        first_ = true;
        inArr_ = true;
        return *this;
    }
    Writer& el(float v) {  // array element
        if (!first_) s_ += ",";
        first_ = false;
        if (!isfinite(v)) { s_ += "0"; return *this; }
        char buf[32];
        snprintf(buf, sizeof(buf), "%.6g", (double)v);
        s_ += buf;
        return *this;
    }
    Writer& endArr() {
        s_ += "]";
        first_ = false;
        inArr_ = false;
        return *this;
    }
    // Object as an array element (no key). beginObj(k) is for object members.
    Writer& elObj() {
        if (!first_) s_ += ",";
        s_ += "{";
        first_ = true;
        depthObj_++;
        return *this;
    }
    Writer& beginObj(const char* k) {
        key(k);
        s_ += "{";
        first_ = true;
        depthObj_++;
        return *this;
    }
    Writer& endObj() {
        s_ += "}";
        first_ = false;
        if (depthObj_ > 0) depthObj_--;
        return *this;
    }
    void close() {
        if (closed_) return;
        s_ += "}";
        closed_ = true;
    }

private:
    std::string& s_;
    bool first_ = true, closed_ = false, inArr_ = false;
    int depthObj_ = 0;
};

// Parsed flat-JSON value (numbers, strings, bools).
struct Val {
    enum class Kind : uint8_t { Missing = 0, Num, Bool, Str };
    Kind kind = Kind::Missing;
    float num = 0;
    bool boolean = false;
    char str[64] = {0};
};

// Parse body (mutated in place), invoking cb for each key/value pair.
// Nested objects/arrays are skipped gracefully. Returns false on hard error.
template <typename Cb>
bool parseFlat(char* body, Cb cb) {
    char* p = body;
    auto skipWs = [&]() {
        while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    };
    skipWs();
    if (*p != '{') return false;
    p++;
    skipWs();
    if (*p == '}') return true;

    while (*p) {
        skipWs();
        if (*p != '"') return false;
        char* key = ++p;
        while (*p && *p != '"') p++;
        if (!*p) return false;
        *p++ = '\0';
        skipWs();
        if (*p != ':') return false;
        p++;
        skipWs();

        Val v;
        if (*p == '"') {
            char* sv = ++p;
            char* w = sv;   // unescape in place (output is never longer than input)
            while (*p && *p != '"') {
                if (*p == '\\' && p[1]) {
                    p++;
                    switch (*p) {
                        case 'n': *w++ = '\n'; p++; break;
                        case 'r': *w++ = '\r'; p++; break;
                        case 't': *w++ = '\t'; p++; break;
                        case 'b': *w++ = '\b'; p++; break;
                        case 'f': *w++ = '\f'; p++; break;
                        case 'u': {
                            unsigned cp = 0;
                            int n = 0;
                            while (n < 4 && p[1 + n] && isxdigit((unsigned char)p[1 + n])) {
                                char h = p[1 + n];
                                cp = cp * 16 + (unsigned)(h <= '9' ? h - '0' : (h | 0x20) - 'a' + 10);
                                n++;
                            }
                            p += 1 + n;
                            if (cp < 0x80) { *w++ = (char)cp; }
                            else if (cp < 0x800) { *w++ = (char)(0xC0 | (cp >> 6)); *w++ = (char)(0x80 | (cp & 0x3F)); }
                            else { *w++ = (char)(0xE0 | (cp >> 12)); *w++ = (char)(0x80 | ((cp >> 6) & 0x3F)); *w++ = (char)(0x80 | (cp & 0x3F)); }
                            break;
                        }
                        default: *w++ = *p++; break;   // \" \\ \/ and unknown: literal
                    }
                } else {
                    *w++ = *p++;
                }
            }
            if (!*p) return false;
            *w = '\0';
            p++;
            v.kind = Val::Kind::Str;
            snprintf(v.str, sizeof(v.str), "%s", sv);
        } else if (*p == 't') {
            v.kind = Val::Kind::Bool;
            v.boolean = true;
            p += 4;
        } else if (*p == 'f') {
            v.kind = Val::Kind::Bool;
            v.boolean = false;
            p += 5;
        } else if (*p == 'n') {
            p += 4;  // null -> Missing
        } else if (*p == '{' || *p == '[') {
            int depth = 0;
            while (*p) {
                if (*p == '{' || *p == '[') depth++;
                else if (*p == '}' || *p == ']') { depth--; if (!depth) { p++; break; } }
                p++;
            }
        } else {
            char* nv = p;
            while (*p && *p != ',' && *p != '}') p++;
            v.kind = Val::Kind::Num;
            v.num = strtof(nv, nullptr);
        }

        cb(key, v);

        skipWs();
        if (*p == ',') { p++; continue; }
        if (*p == '}') return true;
        if (!*p) return true;  // tolerate truncated end
        return false;
    }
    return true;
}

}  // namespace json
}  // namespace fc
