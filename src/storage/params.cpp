// Parameter table and registry implementation (pure, backend-independent).
#include "params.h"
#include <string.h>
#include <stdio.h>
#include "../estimation/quaternion.h"
#include "../app/config.h"

namespace fc {

namespace {

void copyStr(void* dst, const char* src) {
    char* d = (char*)dst;
    snprintf(d, STR_MAX, "%s", src);
    d[STR_MAX - 1] = '\0';
}

struct Values {
    // Rate PID [compat: 0.05/0.2/0.001, windup 0.3, DLPF 0.2; yaw 0.3/0/0]
    float pidRpP, pidRpI, pidRpD, pidRpWind, pidRpDlpf;
    float pidYP, pidYI, pidYD, pidYWind, pidYDlpf;
    // Attitude P [compat: 6/6/3] and limits [compat: 360/360/300 deg/s, tilt 30]
    float attPR, attPP, attPY;
    float maxRateR, maxRateP, maxRateY;
    float tiltMax;
    // Estimator [compat: 0.003 / 0.0002 / 0.2 / 0.001]
    float accWeight, accWeightFly, levelWeight, rateLpf, gyroBiasLpf;
    float landedAccTh, landedRateTh;
    // Failsafe
    float ctrlLinkMs; uint8_t imuFailN;
    float fsDescS, fsDescFrac;      // link-loss controlled descent
    float notchHz, notchQ;          // gyro notch filter
    float tiltFail;
    // Altitude hold [ours]
    uint8_t altHold; float altKp, altKv, altKi, altVzMax, altConfMin;
    // Battery
    uint8_t battSense; uint8_t battCells; float battLow, battCrit, battDiv, battCal;
    // Wi-Fi [compat: WIFI_TX_POWER]
    float wifiTxPower; uint8_t wifiMode; char wifiSsid[STR_MAX]; char wifiPass[STR_MAX];
    // Control/misc
    uint8_t yawReverse, pwmInvert, mavEnable;
    float thrIdle, armThrMax, iThrMin;
    int32_t pwmFreq; uint8_t pwmRes; int32_t loopRateHz;
    // Calibration (persisted by the calibration routines)
    float calGyrX, calGyrY, calGyrZ; float calAccX, calAccY, calAccZ;
    // Barometer
    int32_t bmpQnh;
};

Values makeDefaults() {
    Values v{};
    // Rate PID [compat: 0.05/0.2/0.001, windup 0.3, DLPF 0.2; yaw 0.3/0/0]
    v.pidRpP = 0.05f; v.pidRpI = 0.2f; v.pidRpD = 0.001f;
    v.pidRpWind = 0.3f; v.pidRpDlpf = 0.2f;
    v.pidYP = 0.3f; v.pidYI = 0; v.pidYD = 0;
    v.pidYWind = 0.3f; v.pidYDlpf = 0.2f;
    // Attitude P [compat: 6/6/3] and limits [compat: 360/360/300 deg/s, tilt 30]
    v.attPR = 6; v.attPP = 6; v.attPY = 3;
    v.maxRateR = 360; v.maxRateP = 360; v.maxRateY = 300;
    v.tiltMax = 30;
    // Estimator [compat: 0.003 / 0.0002 / 0.2 / 0.001]
    v.accWeight = 0.003f; v.accWeightFly = 0.0002f; v.levelWeight = 0.0002f;
    v.rateLpf = 0.2f; v.gyroBiasLpf = 0.001f;
    v.landedAccTh = 0.1f; v.landedRateTh = 15;
    // Failsafe
    v.ctrlLinkMs = 1000; v.imuFailN = 50; v.tiltFail = 85;
    v.fsDescS = 4.0f; v.fsDescFrac = 0.85f;   // [ours] 0 s = disarm immediately on link loss
    v.notchHz = 0; v.notchQ = 3.0f;           // [ours] 0 Hz = notch off
    // Altitude hold [ours]
    v.altHold = 1; v.altKp = 0.8f; v.altKv = 0.35f; v.altKi = 0.12f;
    v.altVzMax = 1.5f; v.altConfMin = 0.4f;
    // Battery
    v.battSense = 0;   // GPIO2 is not wired on the stock board: off until the divider is fitted
    v.battCells = 1; v.battLow = 3.4f; v.battCrit = 3.2f;
    v.battDiv = 2.0f; v.battCal = 1.0f;
    // Wi-Fi [compat: WIFI_TX_POWER]
    v.wifiTxPower = 20; v.wifiMode = 0;
    copyStr(v.wifiSsid, "");
    copyStr(v.wifiPass, config::AP_PASS_DEFAULT);
    // Control/misc
    v.yawReverse = 0; v.pwmInvert = 0; v.mavEnable = 1;
    v.thrIdle = 0.06f;
    v.armThrMax = 0.05f;   // [ours] arming refused above this commanded thrust
    v.iThrMin = 0.15f;     // [ours] rate I-term held at 0 below this thrust
    v.pwmFreq = 38000; v.pwmRes = 10; v.loopRateHz = 500;   // measured: the body takes ~1 ms on the C3 (soft-float + I2C), so 1 kHz saturates it
    v.bmpQnh = 101325;
    return v;
}

Values v_ = makeDefaults();

#define F32(n, f, mn, mx, d) {n, PType::F32, &v_.f, mn, mx, d}
#define U8(n, f, mn, mx, d) {n, PType::U8, &v_.f, mn, mx, d}
#define I32(n, f, mn, mx, d) {n, PType::I32, &v_.f, mn, mx, d}
#define STR(n, f, d) {n, PType::STR, v_.f, 0, 0, d}

Param s_params[] = {
    F32("PID_RP_P", pidRpP, 0.0f, 5.0f, "Rate PID roll+pitch P (per rad/s)"),
    F32("PID_RP_I", pidRpI, 0.0f, 5.0f, "Rate PID roll+pitch I"),
    F32("PID_RP_D", pidRpD, 0.0f, 5.0f, "Rate PID roll+pitch D (on measurement)"),
    F32("PID_RP_WIND", pidRpWind, 0.0f, 5.0f, "Rate PID roll+pitch integrator windup"),
    F32("PID_RP_DLPF", pidRpDlpf, 0.01f, 1.0f, "D-term low-pass alpha"),
    F32("PID_Y_P", pidYP, 0.0f, 5.0f, "Rate PID yaw P"),
    F32("PID_Y_I", pidYI, 0.0f, 5.0f, "Rate PID yaw I"),
    F32("PID_Y_D", pidYD, 0.0f, 5.0f, "Rate PID yaw D"),
    F32("PID_Y_WIND", pidYWind, 0.0f, 5.0f, "Rate PID yaw integrator windup"),
    F32("PID_Y_DLPF", pidYDlpf, 0.01f, 1.0f, "Yaw D-term low-pass alpha"),
    F32("ATT_P_R", attPR, 0.0f, 50.0f, "Attitude P roll"),
    F32("ATT_P_P", attPP, 0.0f, 50.0f, "Attitude P pitch"),
    F32("ATT_P_Y", attPY, 0.0f, 50.0f, "Attitude P yaw (reserved)"),
    F32("MAX_RATE_R", maxRateR, 30.0f, 2000.0f, "Max roll rate deg/s"),
    F32("MAX_RATE_P", maxRateP, 30.0f, 2000.0f, "Max pitch rate deg/s"),
    F32("MAX_RATE_Y", maxRateY, 30.0f, 2000.0f, "Max yaw rate deg/s"),
    F32("TILT_MAX", tiltMax, 5.0f, 85.0f, "STAB tilt target limit deg"),
    F32("ACC_WEIGHT", accWeight, 0.0f, 0.1f, "Accel correction weight (disarmed)"),
    F32("ACC_WEIGHT_FLY", accWeightFly, 0.0f, 0.1f, "Accel correction weight (armed); high values make held tilt run away"),
    F32("LEVEL_WEIGHT", levelWeight, 0.0f, 0.1f, "Level pull weight (landed)"),
    F32("RATE_LPF", rateLpf, 0.01f, 1.0f, "Rates low-pass alpha"),
    F32("GYRO_BIAS_LPF", gyroBiasLpf, 0.00001f, 0.1f, "Gyro bias filter alpha (landed)"),
    F32("LANDED_ACC_TH", landedAccTh, 0.02f, 0.5f, "Landed |acc|-1g tolerance g"),
    F32("LANDED_RATE_TH", landedRateTh, 1.0f, 60.0f, "Landed rate threshold deg/s"),
    F32("CTRL_LINK_MS", ctrlLinkMs, 0.0f, 10000.0f, "Control link loss timeout ms"),
    U8("IMU_FAIL_N", imuFailN, 1, 200, "IMU read failures before disarm"),
    F32("FS_DESC_S", fsDescS, 0.0f, 20.0f, "Link-loss descent ramp s (0 = disarm at once)"),
    F32("FS_DESC_FRAC", fsDescFrac, 0.3f, 1.0f, "Descent start thrust vs last pilot thrust"),
    F32("GYRO_NOTCH_HZ", notchHz, 0.0f, 400.0f, "Gyro notch centre Hz (0 = off)"),
    F32("GYRO_NOTCH_Q", notchQ, 0.5f, 20.0f, "Gyro notch quality (higher = narrower)"),
    F32("TILT_FAIL", tiltFail, 30.0f, 89.0f, "Crash tilt threshold deg"),
    U8("ALT_HOLD", altHold, 0, 1, "Altitude hold feature enabled"),
    F32("ALT_KP", altKp, 0.0f, 5.0f, "Alt hold AGL->vz gain"),
    F32("ALT_KV", altKv, 0.0f, 5.0f, "Alt hold vz->thrust gain"),
    F32("ALT_KI", altKi, 0.0f, 5.0f, "Alt hold vz integrator gain"),
    F32("ALT_VZ_MAX", altVzMax, 0.1f, 5.0f, "Alt hold max climb rate m/s"),
    F32("ALT_CONF_MIN", altConfMin, 0.0f, 1.0f, "Baro confidence gate"),
    U8("BATT_SENSE", battSense, 0, 1, "Battery ADC sensing enabled (needs divider on GPIO2)"),
    U8("BATT_CELLS", battCells, 1, 12, "Battery cells in series"),
    F32("BATT_LOW", battLow, 2.5f, 4.5f, "Low voltage per cell"),
    F32("BATT_CRIT", battCrit, 2.5f, 4.5f, "Critical voltage per cell"),
    F32("BATT_DIV", battDiv, 1.0f, 50.0f, "ADC divider ratio"),
    F32("BATT_CAL", battCal, 0.5f, 2.0f, "Battery voltage calibration factor"),
    F32("WIFI_TX_POWER", wifiTxPower, 2.0f, 20.0f, "Wi-Fi TX power dBm [compat]"),
    U8("WIFI_MODE", wifiMode, 0, 2, "0=AP 1=STA->AP 2=STA only"),
    STR("WIFI_SSID", wifiSsid, "STA network, empty = AP"),
    STR("WIFI_PASS", wifiPass, "Wi-Fi password"),
    U8("YAW_REVERSE", yawReverse, 0, 1, "Flip yaw mixer sign"),
    U8("PWM_INVERT", pwmInvert, 0, 1, "Invert PWM duty polarity"),
    U8("MAV_ENABLE", mavEnable, 0, 1, "MAVLink UDP telemetry"),
    F32("THR_IDLE", thrIdle, 0.0f, 0.3f, "Idle throttle when armed"),
    F32("ARM_THR_MAX", armThrMax, 0.0f, 0.2f, "Max commanded thrust to arm"),
    F32("I_THR_MIN", iThrMin, 0.0f, 0.6f, "Rate I-term off below thrust"),
    I32("PWM_FREQ", pwmFreq, 1000, 40000, "Motor PWM frequency Hz"),
    U8("PWM_RES", pwmRes, 8, 12, "Motor PWM resolution bits [compat: 10]"),
    I32("LOOP_RATE_HZ", loopRateHz, 100, 4000, "Flight loop rate Hz"),
    F32("CAL_GYR_X", calGyrX, -5.0f, 5.0f, "Gyro bias X rad/s"),
    F32("CAL_GYR_Y", calGyrY, -5.0f, 5.0f, "Gyro bias Y rad/s"),
    F32("CAL_GYR_Z", calGyrZ, -5.0f, 5.0f, "Gyro bias Z rad/s"),
    F32("CAL_ACC_X", calAccX, -2.0f, 2.0f, "Accel bias X g"),
    F32("CAL_ACC_Y", calAccY, -2.0f, 2.0f, "Accel bias Y g"),
    F32("CAL_ACC_Z", calAccZ, -2.0f, 2.0f, "Accel bias Z g"),
    I32("BMP_QNH", bmpQnh, 30000, 110000, "Sea-level pressure Pa"),
};

constexpr size_t N_PARAMS = sizeof(s_params) / sizeof(s_params[0]);
bool s_dirty[N_PARAMS] = {};

}  // namespace

Params::Params() {
    dirty_ = s_dirty;
}
size_t paramCount() { return N_PARAMS; }

Params& Params::instance() {
    static Params p;
    return p;
}

int Params::count() const { return (int)N_PARAMS; }
const Param& Params::at(int i) const { return s_params[i]; }

const Param* Params::find(const char* name) const {
    if (!name) return nullptr;
    for (auto& p : s_params) {
        if (strcmp(p.name, name) == 0) return &p;
    }
    return nullptr;
}

// Helpers shared by setters: type-checked value store with clamping.
namespace {
bool storeF32(const Param& p, float v) {
    if (p.type != PType::F32) return false;
    *((float*)p.ptr) = clampf(v, p.mn, p.mx);
    return true;
}
bool storeU8(const Param& p, uint8_t val) {
    if (p.type != PType::U8) return false;
    *((uint8_t*)p.ptr) = (uint8_t)clampf((float)val, p.mn, p.mx);
    return true;
}
bool storeI32(const Param& p, int32_t val) {
    if (p.type != PType::I32) return false;
    *((int32_t*)p.ptr) = (int32_t)clampf((float)val, p.mn, p.mx);
    return true;
}
}  // namespace

void Params::init(ParamBackend& backend) {
    backend_ = &backend;
    uint32_t ver = 0;
    bool ok = backend.readU32(VERSION_KEY, ver) && ver == VERSION;
    if (!ok) {
        resetAll();
        for (int i = 0; i < (int)N_PARAMS; i++) saveOne(i);
        backend.writeU32(VERSION_KEY, VERSION);
        return;
    }
    for (int i = 0; i < (int)N_PARAMS; i++) {
        const Param& p = s_params[i];
        if (p.type == PType::STR) {
            char buf[STR_MAX];
            if (backend.readStr(p.name, buf, STR_MAX)) copyStr(p.ptr, buf);
        } else {
            uint32_t raw;
            if (backend.readU32(p.name, raw)) {
                switch (p.type) {
                    case PType::F32: { float f; memcpy(&f, &raw, 4); storeF32(p, f); break; }
                    case PType::U8: storeU8(p, (uint8_t)raw); break;
                    case PType::I32: { int32_t x; memcpy(&x, &raw, 4); storeI32(p, x); break; }
                    default: break;
                }
            }
        }
    }
    bumpGeneration();
}

bool Params::setF32(const char* name, float v) {
    const Param* p = find(name);
    if (!p || !storeF32(*p, v)) return false;
    markDirty(p - s_params);
    return true;
}
bool Params::setU8(const char* name, uint8_t v) {
    const Param* p = find(name);
    if (!p || !storeU8(*p, v)) return false;
    markDirty(p - s_params);
    return true;
}
bool Params::setI32(const char* name, int32_t v) {
    const Param* p = find(name);
    if (!p || !storeI32(*p, v)) return false;
    markDirty(p - s_params);
    return true;
}
bool Params::setStr(const char* name, const char* v) {
    const Param* p = find(name);
    if (!p || p->type != PType::STR) return false;
    copyStr(p->ptr, v ? v : "");
    markDirty(p - s_params);
    return true;
}

float Params::f32(const char* name) const {
    const Param* p = find(name);
    return (p && p->type == PType::F32) ? *(float*)p->ptr : 0.0f;
}
uint8_t Params::u8(const char* name) const {
    const Param* p = find(name);
    return (p && p->type == PType::U8) ? *(uint8_t*)p->ptr : 0;
}
int32_t Params::i32(const char* name) const {
    const Param* p = find(name);
    return (p && p->type == PType::I32) ? *(int32_t*)p->ptr : 0;
}
const char* Params::str(const char* name) const {
    const Param* p = find(name);
    return (p && p->type == PType::STR) ? (const char*)p->ptr : "";
}

void Params::resetAll() {
    v_ = makeDefaults();
    anyDirty_ = true;
    for (auto& d : s_dirty) d = true;
    bumpGeneration();
}

void Params::saveOne(int idx) {
    const Param& p = s_params[idx];
    switch (p.type) {
        case PType::F32: {
            float f = *(float*)p.ptr;
            uint32_t raw;
            memcpy(&raw, &f, 4);
            backend_->writeU32(p.name, raw);
            break;
        }
        case PType::U8:
            backend_->writeU32(p.name, (uint32_t) * (uint8_t*)p.ptr);
            break;
        case PType::I32: {
            int32_t x = *(int32_t*)p.ptr;
            uint32_t raw;
            memcpy(&raw, &x, 4);
            backend_->writeU32(p.name, raw);
            break;
        }
        case PType::STR:
            backend_->writeStr(p.name, (const char*)p.ptr);
            break;
    }
}

void Params::save() {
    if (!anyDirty_ || !backend_) return;
    for (int i = 0; i < (int)N_PARAMS; i++) {
        if (!s_dirty[i]) continue;
        saveOne(i);
        s_dirty[i] = false;
    }
    backend_->writeU32(VERSION_KEY, VERSION);
    anyDirty_ = false;
}

}  // namespace fc
