// NVS-backed parameter storage (Arduino core / ESP-IDF Preferences).
// Namespace "nanofc" is an internal flash-storage key, deliberately distinct
// from the stock firmware's namespace so the two never clobber each other.
#include "params.h"
#include <Preferences.h>

namespace fc {

namespace {

class NvsParamBackend : public ParamBackend {
public:
    bool readU32(const char* key, uint32_t& out) override {
        Preferences p;
        if (!p.begin("nanofc", true)) return false;
        bool ok = p.isKey(key);
        if (ok) out = p.getULong(key, 0);
        p.end();
        return ok;
    }

    bool readStr(const char* key, char* out, size_t cap) override {
        Preferences p;
        if (!p.begin("nanofc", true)) return false;
        String s = p.getString(key, "");
        bool ok = s.length() > 0;
        if (ok) snprintf(out, cap, "%s", s.c_str());
        p.end();
        return ok;
    }

    void writeU32(const char* key, uint32_t v) override {
        Preferences p;
        if (p.begin("nanofc", false)) {
            p.putULong(key, v);
            p.end();
        }
    }

    void writeStr(const char* key, const char* v) override {
        Preferences p;
        if (p.begin("nanofc", false)) {
            p.putString(key, v);
            p.end();
        }
    }

    void eraseKey(const char* key) override {
        Preferences p;
        if (p.begin("nanofc", false)) {
            p.remove(key);
            p.end();
        }
    }
};

}  // namespace

ParamBackend& nvsParamBackend() {
    static NvsParamBackend b;
    return b;
}

}  // namespace fc
