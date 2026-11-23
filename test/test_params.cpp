#include "test_harness.h"
#include "../src/storage/params.h"
#include <string>
#include <map>

using namespace fc;

namespace {
// RAM backend mock.
class RamBackend : public ParamBackend {
public:
    bool readU32(const char* key, uint32_t& out) override {
        auto it = u32s.find(key);
        if (it == u32s.end()) return false;
        out = it->second;
        return true;
    }
    bool readStr(const char* key, char* out, size_t cap) override {
        auto it = strs.find(key);
        if (it == strs.end()) return false;
        snprintf(out, cap, "%s", it->second.c_str());
        return true;
    }
    void writeU32(const char* key, uint32_t v) override { u32s[key] = v; }
    void writeStr(const char* key, const char* v) override { strs[key] = v; }
    void eraseKey(const char* key) override { u32s.erase(key); strs.erase(key); }
    std::map<std::string, uint32_t> u32s;
    std::map<std::string, std::string> strs;
};

float getF(const char* n) { return Params::instance().f32(n); }
}  // namespace

void test_params() {
    RamBackend ram;
    Params& p = Params::instance();

    // Fresh storage: defaults load, version written.
    p.init(ram);
    CHECK(p.count() > 40);
    CHECK_NEAR(getF("PID_RP_P"), 0.05f, 1e-6);
    CHECK_NEAR(getF("PID_RP_I"), 0.2f, 1e-6);
    CHECK_NEAR(getF("PID_Y_P"), 0.3f, 1e-6);
    CHECK_NEAR(getF("ACC_WEIGHT"), 0.003f, 1e-9);
    CHECK_NEAR(getF("LEVEL_WEIGHT"), 0.0002f, 1e-9);
    CHECK(ram.u32s.count(Params::VERSION_KEY) == 1);
    // Default AP password is valid for WPA2 (8..63 chars) or the AP won't start.
    CHECK(std::string(p.str("WIFI_PASS")) == "abc12345");
    CHECK(std::string(p.str("WIFI_PASS")).size() >= 8);

    // Set with clamping.
    CHECK(p.setF32("PID_RP_P", 100.0f));
    CHECK_NEAR(getF("PID_RP_P"), 5.0f, 1e-6);  // clamped to max
    CHECK(p.setF32("PID_RP_P", 0.06f));
    CHECK_NEAR(getF("PID_RP_P"), 0.06f, 1e-9);
    CHECK(p.setU8("YAW_REVERSE", 200));
    CHECK(p.u8("YAW_REVERSE") == 1);  // clamped to 0..1
    CHECK(p.setU8("YAW_REVERSE", 0));
    CHECK(p.setI32("PWM_FREQ", 999999));
    CHECK(p.i32("PWM_FREQ") == 40000);
    CHECK(p.setStr("WIFI_SSID", "MyNet"));
    CHECK(std::string(p.str("WIFI_SSID")) == "MyNet");

    // Unknown names.
    CHECK(p.find("NO_SUCH_PARAM") == nullptr);
    CHECK(!p.setF32("NO_SUCH_PARAM", 1));
    CHECK_NEAR(getF("NO_SUCH_PARAM"), 0.0f, 1e-6);

    // Type mismatch is refused.
    CHECK(!p.setF32("WIFI_SSID", 1.0f));
    CHECK(!p.setU8("PID_RP_P", 1));

    // Persist + reload.
    p.setF32("PID_RP_P", 0.07f);
    p.setStr("WIFI_SSID", "Home5G");
    p.save();
    CHECK(!p.dirty());
    RamBackend ram2 = ram;  // "flash" content survives
    p.init(ram2);
    CHECK_NEAR(getF("PID_RP_P"), 0.07f, 1e-9);
    CHECK(std::string(p.str("WIFI_SSID")) == "Home5G");
    CHECK_NEAR(getF("PID_RP_I"), 0.2f, 1e-6);  // untouched default survives

    // Version mismatch resets everything to defaults.
    ram2.u32s[Params::VERSION_KEY] = Params::VERSION + 100;
    p.init(ram2);
    CHECK_NEAR(getF("PID_RP_P"), 0.05f, 1e-9);
    CHECK(std::string(p.str("WIFI_SSID")).empty());

    // Generation counter drives live re-application in the flight task.
    uint32_t g0 = p.generation();
    CHECK(p.setF32("PID_RP_P", 0.08f));
    uint32_t g1 = p.generation();
    CHECK(g1 != g0);                              // successful set bumps
    CHECK(!p.setF32("NO_SUCH_PARAM", 1.0f));
    CHECK(!p.setU8("PID_RP_P", 1));               // type mismatch refused
    CHECK(p.generation() == g1);                  // failed sets do not
    p.save();
    CHECK(p.generation() == g1);                  // persisting is not a change
    RamBackend ram3 = ram2;
    p.init(ram3);
    CHECK(p.generation() != g1);                  // reload counts as a change

    // New safety params: present with safe defaults.
    CHECK_NEAR(getF("ARM_THR_MAX"), 0.05f, 1e-6);
    CHECK_NEAR(getF("I_THR_MIN"), 0.15f, 1e-6);
    CHECK(getF("ARM_THR_MAX") < getF("I_THR_MIN"));  // arm at idle never integrates
    CHECK(p.setF32("ARM_THR_MAX", 1.0f));
    CHECK_NEAR(getF("ARM_THR_MAX"), 0.2f, 1e-6);     // clamped: can't allow arming at high thrust
    // Existing NVS without the new keys keeps defaults (no version bump needed).
    // init() leaves a param's RAM value untouched when its key is absent; on
    // a real boot RAM holds the defaults, so restore that state first.
    CHECK(p.setF32("ARM_THR_MAX", 0.05f));
    RamBackend old = ram3;
    old.u32s.erase("ARM_THR_MAX");
    old.u32s.erase("I_THR_MIN");
    p.init(old);
    CHECK_NEAR(getF("ARM_THR_MAX"), 0.05f, 1e-6);
    CHECK_NEAR(getF("I_THR_MIN"), 0.15f, 1e-6);

    // BATT_CELLS is a U8: it must be read with u8(); f32() on it yields 0,
    // which was the original bug (cell count silently forced to 1).
    const Param* cells = p.find("BATT_CELLS");
    CHECK(cells != nullptr && cells->type == PType::U8);
    CHECK(p.setU8("BATT_CELLS", 3));
    CHECK(p.u8("BATT_CELLS") == 3);
    CHECK_NEAR(getF("BATT_CELLS"), 0.0f, 1e-9);

    // Key length limit is respected by every name (NVS constraint).
    for (int i = 0; i < p.count(); i++) {
        CHECK(std::string(p.at(i).name).size() <= 15);
    }
}
