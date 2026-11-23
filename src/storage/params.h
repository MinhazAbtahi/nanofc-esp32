// Typed, versioned parameter registry (pure core; backend injectable so host
// tests run against a RAM mock, on-target against NVS).
#pragma once

#include <stdint.h>
#include <stddef.h>

namespace fc {

enum class PType : uint8_t { F32 = 0, U8, I32, STR };
static constexpr size_t STR_MAX = 33;  // incl. NUL

struct Param {
    const char* name;
    PType type;
    void* ptr;
    float mn, mx;
    const char* desc;
};

// Storage backend (pure interface). Keys are the param names (<=15 chars,
// enforced at init). F32 values are persisted as their IEEE-754 bit pattern.
class ParamBackend {
public:
    virtual ~ParamBackend() {}
    virtual bool readU32(const char* key, uint32_t& out) = 0;
    virtual bool readStr(const char* key, char* out, size_t cap) = 0;
    virtual void writeU32(const char* key, uint32_t v) = 0;
    virtual void writeStr(const char* key, const char* v) = 0;
    virtual void eraseKey(const char* key) = 0;
};

class Params {
public:
    static constexpr uint32_t VERSION = 1;
    static constexpr const char* VERSION_KEY = "PARAM_VER";

    static Params& instance();

    // Load all values from the backend; resets to defaults on version mismatch.
    void init(ParamBackend& backend);

    int count() const;
    const Param& at(int i) const;
    const Param* find(const char* name) const;

    bool setF32(const char* name, float v);
    bool setU8(const char* name, uint8_t v);
    bool setI32(const char* name, int32_t v);
    bool setStr(const char* name, const char* v);

    float f32(const char* name) const;
    uint8_t u8(const char* name) const;
    int32_t i32(const char* name) const;
    const char* str(const char* name) const;

    bool dirty() const { return anyDirty_; }
    // Persist dirty values (call periodically from a low-priority task).
    void save();

    // Change counter: bumped on every successful set, reset and load. The
    // flight task compares it against the value it last applied and re-reads
    // its control configuration when it differs, so parameter edits (web
    // sliders, CLI) take effect live without a reboot. Word-sized and only
    // ever compared for inequality, so a cross-task read is safe.
    uint32_t generation() const { return gen_; }

private:
    Params();
    void markDirty(int idx) {
        dirty_[idx] = true;
        anyDirty_ = true;
        bumpGeneration();
    }
    void bumpGeneration() { gen_ = gen_ + 1; }
    void resetAll();
    void saveOne(int idx);

    ParamBackend* backend_ = nullptr;
    bool anyDirty_ = false;
    bool* dirty_;
    volatile uint32_t gen_ = 0;
};

// Registry size (fixed at compile time; params.cpp defines the table).
size_t paramCount();

// NVS-backed backend (params_nvs.cpp, Arduino-only).
ParamBackend& nvsParamBackend();

}  // namespace fc
