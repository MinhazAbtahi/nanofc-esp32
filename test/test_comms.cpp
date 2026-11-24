// Comms-layer integration checks: JSON validity of /params and /telemetry,
// string escaping round-trip, single-writer command routing, WS frame builder,
// and the small pure app helpers.
#include "test_harness.h"
#include <string>
#include <vector>
#include "../src/app/state.h"
#include "../src/comms/telemetry.h"
#include "../src/comms/ws_codec.h"
#include "../src/app/util.h"
#include "../src/estimation/attitude.h"
#include "../src/control/attitude_ctrl.h"

namespace fc {
FlightState g_state;
ControlInput g_ctrl;
QueueHandle_t g_cmdQueue = nullptr;
}  // namespace fc

using namespace fc;

namespace {

// ---- Strict JSON validator (RFC 8259 subset: no duplicate-key checks) ----
struct JsonCheck {
    const char* p;
    bool ws() { while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++; return true; }
    bool lit(const char* s) { size_t n = strlen(s); if (strncmp(p, s, n)) return false; p += n; return true; }
    bool str() {
        if (*p != '"') return false;
        p++;
        while (*p && *p != '"') {
            unsigned char c = (unsigned char)*p;
            if (c < 0x20) return false;
            if (c == '\\') {
                p++;
                if (!strchr("\"\\/bfnrtu", *p) || !*p) return false;
                if (*p == 'u') { for (int i = 1; i <= 4; i++) if (!isxdigit((unsigned char)p[i])) return false; p += 4; }
            }
            p++;
        }
        if (*p != '"') return false;
        p++;
        return true;
    }
    bool num() {
        const char* s = p;
        if (*p == '-') p++;
        if (!isdigit((unsigned char)*p)) return false;
        while (isdigit((unsigned char)*p)) p++;
        if (*p == '.') { p++; if (!isdigit((unsigned char)*p)) return false; while (isdigit((unsigned char)*p)) p++; }
        if (*p == 'e' || *p == 'E') { p++; if (*p == '+' || *p == '-') p++; if (!isdigit((unsigned char)*p)) return false; while (isdigit((unsigned char)*p)) p++; }
        return p != s;
    }
    bool val() {
        ws();
        if (*p == '{') {
            p++; ws();
            if (*p == '}') { p++; return true; }
            for (;;) {
                ws();
                if (!str()) return false;      // keys must be strings: `{"":{` still passes, `[""` + `:` does not
                ws();
                if (*p != ':') return false;
                p++;
                if (!val()) return false;
                ws();
                if (*p == ',') { p++; continue; }
                if (*p == '}') { p++; return true; }
                return false;
            }
        }
        if (*p == '[') {
            p++; ws();
            if (*p == ']') { p++; return true; }
            for (;;) {
                if (!val()) return false;
                ws();
                if (*p == ',') { p++; continue; }
                if (*p == ']') { p++; return true; }
                return false;
            }
        }
        if (*p == '"') return str();
        if (*p == 't') return lit("true");
        if (*p == 'f') return lit("false");
        if (*p == 'n') return lit("null");
        return num();
    }
    static bool valid(const std::string& s) {
        JsonCheck c{s.c_str()};
        if (!c.val()) return false;
        c.ws();
        return *c.p == '\0';
    }
};

int countOf(const std::string& s, const char* needle) {
    int n = 0;
    for (size_t pos = 0; (pos = s.find(needle, pos)) != std::string::npos; pos += strlen(needle)) n++;
    return n;
}

}  // namespace

void test_comms() {
    // ---- Validator self-check (so a passing result means something) ----
    CHECK(JsonCheck::valid("{\"a\":[1,2,{\"b\":true}],\"c\":\"x\\\"y\"}"));
    CHECK(!JsonCheck::valid("{\"params\":[\"\":{\"name\":1}]}"));   // the old /params shape
    CHECK(!JsonCheck::valid("{\"a\":1,}"));
    CHECK(!JsonCheck::valid("{\"a\":\"\n\"}"));

    // ---- /params ----
    std::string out;
    buildParams(out);
    CHECK(JsonCheck::valid(out));
    CHECK(out.find("\"params\":[{\"name\":\"") != std::string::npos);
    CHECK(out.find("[\"\":") == std::string::npos && out.find(",\"\":") == std::string::npos);
    CHECK(countOf(out, "\"name\":\"") == Params::instance().count());

    // ---- /telemetry ----
    out.clear();
    g_state.roll = 3.5f;
    buildTelemetry(out);
    CHECK(JsonCheck::valid(out));
    CHECK(out.find("\"althold\":false") != std::string::npos);
    CHECK(out.find("\"loopBodyUs\"") != std::string::npos);
    CHECK(out.find("\"missedTicks\"") != std::string::npos);
    g_state.voltage = NAN;   // non-finite values must still produce valid JSON
    out.clear();
    buildTelemetry(out);
    CHECK(JsonCheck::valid(out));

    // ---- string escaping round-trip (writer <-> parser) ----
    const char* tricky = "a\"b\\c\nd\te";
    out.clear();
    {
        json::Writer w(out);
        w.str("v", tricky);
    }
    CHECK(JsonCheck::valid(out));
    std::string body = out;
    char buf[128];
    snprintf(buf, sizeof(buf), "%s", body.c_str());
    std::string got;
    CHECK(json::parseFlat(buf, [&](char* k, json::Val& v) {
        if (!strcmp(k, "v")) got = v.str;
    }));
    CHECK(got == tricky);

    char u[] = "{\"v\":\"caf\\u00e9 \\u0041\"}";
    got.clear();
    json::parseFlat(u, [&](char*, json::Val& v) { got = v.str; });
    CHECK(got == "caf\xC3\xA9 A");

    // ---- single-writer routing: comms never touches flight-owned state ----
    g_cmdQueue = xQueueCreate(16, sizeof(Command));
    pilotLock().release(LINK_HTTP);
    g_state.altholdReq = false;
    char m1[] = "{\"althold\":true}";
    LinkReply r = handleLinkMessage(LINK_HTTP, m1, 1000);
    CHECK(r.ok && r.queued);
    Command c{};
    CHECK(xQueueReceive(g_cmdQueue, &c, 0) == pdPASS);
    CHECK(c.type == CmdType::SetAltHold && c.value > 0.5f);
    CHECK(g_state.altholdReq == false);          // only the flight task applies it
    char m2[] = "{\"cmd\":\"althold\"}";
    r = handleLinkMessage(LINK_HTTP, m2, 1010);
    CHECK(xQueueReceive(g_cmdQueue, &c, 0) == pdPASS);
    CHECK(c.type == CmdType::ToggleAltHold);
    char m3[] = "{\"mode\":\"ACRO\",\"thrust\":0.3}";
    handleLinkMessage(LINK_HTTP, m3, 1020);
    CHECK(g_ctrl.thrust > 0.29f && g_ctrl.thrust < 0.31f);
    CHECK(g_ctrl.lastMs == 1020);                // mode change counts as operator input
    CHECK(xQueueReceive(g_cmdQueue, &c, 0) == pdPASS && c.type == CmdType::SetMode);
    pilotLock().release(LINK_HTTP);

    // ---- WebSocket frame builder ----
    std::string f;
    ws::buildFrame(ws::OP_TEXT, "hello", 5, f);
    CHECK(f.size() == 7 && (uint8_t)f[0] == 0x81 && f[1] == 5 && f.substr(2) == "hello");
    std::string big(300, 'x');
    ws::buildFrame(ws::OP_TEXT, big.data(), big.size(), f);
    CHECK(f.size() == 304 && (uint8_t)f[1] == 126 && (uint8_t)f[2] == 0x01 && (uint8_t)f[3] == 0x2C);
    ws::buildFrame(ws::OP_CLOSE, "\x03\xE8", 2, f);
    CHECK(f.size() == 4 && (uint8_t)f[0] == 0x88);

    // ---- wrap-safe time compare (flight task / millis() across the 49-day wrap) ----
    CHECK(timeReached(100, 100));
    CHECK(timeReached(101, 100));
    CHECK(!timeReached(99, 100));
    CHECK(timeReached(5u, 0xFFFFFFF0u) == true);       // target just before wrap, now just after
    CHECK(timeReached(0xFFFFFFF0u, 5u) == false);      // target just after wrap, now just before
    uint32_t t0 = 0xFFFFFF00u;                          // 2 s motor-test window straddling the wrap
    uint32_t endMs = t0 + 2000;
    CHECK(!timeReached(t0 + 1999, endMs));
    CHECK(timeReached(t0 + 2000, endMs));

    // ---- loop-rate scaling of per-step constants ----
    CHECK_NEAR(scaleAlpha(0.2f, 1000, 1000), 0.2, 1e-6);
    CHECK_NEAR(scaleAlpha(0.2f, 1000, 500), 1.0 - 0.8 * 0.8, 1e-5);     // 500 Hz: two steps per ref step
    CHECK_NEAR(scaleAlpha(0.2f, 1000, 2000), 1.0 - sqrt(0.8), 1e-5);
    CHECK(scaleAlpha(0.0f, 1000, 500) == 0.0f && scaleAlpha(1.0f, 1000, 500) == 1.0f);
    // Time constant preserved: after 10 ms of a unit step, both rates agree.
    {
        double a1 = scaleAlpha(0.003f, 1000, 1000), a2 = scaleAlpha(0.003f, 1000, 550);
        double y1 = 1 - pow(1 - a1, 10), y2 = 1 - pow(1 - a2, 5.5);
        CHECK_NEAR(y1, y2, 1e-4);
    }

    // ---- LEDC resolution limit (freq * 2^bits <= 80 MHz) ----
    CHECK(pwmMaxResolution(38000, 10) == 10);
    CHECK(pwmMaxResolution(40000, 12) == 10);
    CHECK(pwmMaxResolution(1000, 12) == 12);
    CHECK(pwmMaxResolution(20000, 12) == 11);   // 20000 << 12 = 81.9 M > 80 M
}

void test_fastmath() {
    // Fast integration step matches the exact one for per-loop rotations.
    const Vec3 vs[] = {{0.001f, 0, 0}, {0.01f, -0.02f, 0.015f}, {0.1f, 0.1f, -0.1f}, {0.19f, 0, 0}};
    for (const Vec3& v : vs) {
        Quat a = quatFromRotVecFast(v), b = quatFromRotVec(v);
        CHECK_NEAR(a.w, b.w, 2e-6);
        CHECK_NEAR(a.x, b.x, 2e-6);
        CHECK_NEAR(a.y, b.y, 2e-6);
        CHECK_NEAR(a.z, b.z, 2e-6);
    }
    Quat big = quatFromRotVecFast(Vec3{1.0f, 0, 0});    // above the series range: exact path
    Quat bigE = quatFromRotVec(Vec3{1.0f, 0, 0});
    CHECK_NEAR(big.w, bigE.w, 1e-7);

    // First-order renormalization pulls a nearly-unit quaternion back.
    Quat q{1.04f * 0.8f, 1.04f * 0.6f, 0, 0};
    quatRenormFast(q);
    CHECK_NEAR(sqrt(q.w * q.w + q.x * q.x), 1.0, 0.005);
    Quat far{3, 0, 0, 0};                                // far off: exact normalize
    quatRenormFast(far);
    CHECK_NEAR(far.w, 1.0, 1e-6);

    // Estimator with the trig-free corrections still converges from a big error.
    AttitudeEstimator e;
    e.configure({});
    e.setAttitude(quatFromEuler(70 * DEG2RAD, -40 * DEG2RAD, 0));
    for (int i = 0; i < 30000; i++) e.step(Vec3{}, Vec3{0, 0, -1}, 0.001f, false);
    float r, p, y;
    e.euler(r, p, y);
    CHECK_NEAR(r * RAD2DEG, 0, 2.0);
    CHECK_NEAR(p * RAD2DEG, 0, 2.0);
    // ...and tracks a steady 90 deg/s roll for a second without drift in |q|.
    e.reset();
    for (int i = 0; i < 1000; i++) e.step(Vec3{90 * DEG2RAD, 0, 0}, Vec3{0, 0, -1}, 0.001f, false);
    CHECK_NEAR(e.quat().w * e.quat().w + e.quat().x * e.quat().x + e.quat().y * e.quat().y +
                   e.quat().z * e.quat().z, 1.0, 1e-4);

    // Angle controller: stepAngles equals the quaternion entry point, and the
    // single-step wrap agrees with wrapPi for the +-(pi + tilt) input range.
    AttitudeCtrl ac;
    ac.configure({1.0f, 1.0f, 1.0f}, 30 * DEG2RAD, Vec3{10, 10, 10});
    Quat q1 = quatFromEuler(0.4f, -0.3f, 1.0f);
    float rr, pp, yy;
    quatToEuler(q1, rr, pp, yy);
    Vec3 a = ac.step(q1, Vec3{0.1f, 0.2f, 0}, 0.5f);
    Vec3 b = ac.stepAngles(rr, pp, Vec3{0.1f, 0.2f, 0}, 0.5f);
    CHECK_NEAR(a.x, b.x, 1e-6);
    CHECK_NEAR(a.y, b.y, 1e-6);
    Vec3 w = ac.stepAngles(3.0f, 0.0f, Vec3{-0.3f, 0, 0}, 0);   // error -3.3 rad wraps to +2.98
    CHECK_NEAR(w.x, wrapPi(-0.3f - 3.0f), 1e-5);
}

#include "../src/drivers/mpu6050_decode.h"
#include "../src/comms/ota_gate.h"

void test_drivers_gates() {
    // ---- MPU6050 decode: byte order, scaling, axis map ----
    uint8_t raw[14] = {0};
    // acc: X = +8192 (1 g), Y = +8192, Z = -8192 ; temp raw 0 ; gyro X = +655, Y = -655, Z = +32767
    raw[0] = 0x20; raw[1] = 0x00;
    raw[2] = 0x20; raw[3] = 0x00;
    raw[4] = 0xE0; raw[5] = 0x00;
    raw[8] = 0x02; raw[9] = 0x8F;      // 655
    raw[10] = 0xFD; raw[11] = 0x71;    // -655
    raw[12] = 0x7F; raw[13] = 0xFF;    // 32767
    Vec3 acc = mpudec::decodeVec(raw, mpudec::ACC_LSB_PER_G);
    CHECK_NEAR(acc.x, 1.0, 1e-6);      // chip X fwd -> body X fwd
    CHECK_NEAR(acc.y, -1.0, 1e-6);     // chip Y left -> body Y right (sign flip)
    CHECK_NEAR(acc.z, 1.0, 1e-6);      // chip Z (-1 g, up is +) -> body Z down (flip)
    Vec3 gyr = mpudec::decodeVec(raw + 8, mpudec::GYRO_LSB_PER_DPS);
    CHECK_NEAR(gyr.x, 10.0, 0.01);     // 655 / 65.5 dps
    CHECK_NEAR(gyr.y, 10.0, 0.01);     // -655 flipped
    CHECK_NEAR(gyr.z, -32767 / 65.5, 0.01);
    CHECK_NEAR(mpudec::decodeTempC(raw + 6), 36.53, 1e-4);
    uint8_t t2[2] = {0xFF, 0x00};      // -256 -> 36.53 - 256/340
    CHECK_NEAR(mpudec::decodeTempC(t2), 36.53 - 256.0 / 340.0, 1e-3);

    // ---- OTA gate ----
    g_state.armed = false;
    for (int i = 0; i < 4; i++) g_state.motors[i] = 0;
    CHECK(otaGateOk());
    g_state.motors[2] = 0.015f;        // a 1-2 % motor test must block an update too
    CHECK(!otaGateOk());
    CHECK(strcmp(otaGateError(), "motors active") == 0);
    g_state.motors[2] = 0;
    g_state.armed = true;
    CHECK(!otaGateOk());
    CHECK(strcmp(otaGateError(), "armed") == 0);
    g_state.armed = false;

    // ---- LandedDetector (sqrt-free form) keeps its thresholds ----
    LandedDetector ld;
    ld.configure({});                   // accTh 0.1 g, exit 0.2 g, rate 15 / 30 deg/s
    ld.reset(false);
    for (int i = 0; i < 1100; i++) ld.step(Vec3{0, 0, -1.09f}, Vec3{}, 0.001f);   // just inside 0.1 g
    CHECK(ld.landed());
    for (int i = 0; i < 300; i++) ld.step(Vec3{0, 0, -1.19f}, Vec3{}, 0.001f);    // inside exit band: stays
    CHECK(ld.landed());
    for (int i = 0; i < 300; i++) ld.step(Vec3{0, 0, -1.25f}, Vec3{}, 0.001f);    // beyond 0.2 g: leaves
    CHECK(!ld.landed());
    ld.reset(false);
    for (int i = 0; i < 1100; i++) ld.step(Vec3{0, 0, -1.0f}, Vec3{16 * DEG2RAD, 0, 0}, 0.001f);  // rate too high
    CHECK(!ld.landed());
    for (int i = 0; i < 1100; i++) ld.step(Vec3{0, 0, -0.91f}, Vec3{14 * DEG2RAD, 0, 0}, 0.001f); // inside low side
    CHECK(ld.landed());
}

// Regression: a shake while "landed" used to drag the learned gyro bias so far
// that rates stayed above the landed threshold forever -> never landed again,
// never re-learned (bias only learns while landed). Reproduced at 500 Hz.
void test_landed_recovery() {
    const float dt = 0.002f;
    AttitudeEstimator e;
    AttitudeEstimator::Weights w;
    w.accWeight = 0.006f; w.levelWeight = 0.0004f; w.rateAlpha = 0.4f; w.biasAlpha = 0.002f;  // 500 Hz-scaled
    e.configure(w);
    Vec3 cal{-0.0478f, 0.0059f, -0.0169f};   // calibrated bias [rad/s]
    e.setBias(cal);
    LandedDetector det;
    det.configure({});
    det.reset(true);
    bool landed = true;
    Vec3 still = cal;                          // a still gyro reads exactly its bias
    Vec3 acc{0, 0, -1};
    auto stepN = [&](Vec3 g, int n) {
        for (int i = 0; i < n; i++) {
            e.step(g, acc, dt, landed);
            landed = det.step(acc, e.rates(), dt);
        }
    };
    stepN(still, 1000);
    CHECK(landed);
    // Hard shake: 150 deg/s about all axes for 0.6 s (the detector needs 0.2 s to notice).
    Vec3 shake{150 * DEG2RAD + cal.x, 150 * DEG2RAD + cal.y, 150 * DEG2RAD + cal.z};
    stepN(shake, 300);
    CHECK(!landed);
    // Back at rest: must become landed again within 3 s on its own.
    stepN(still, 1500);
    CHECK(landed);
    // And the bias must still be close to the calibration.
    CHECK(fabsf(e.bias().x - cal.x) < 0.1f + 1e-4f);
    CHECK(fabsf(e.bias().y - cal.y) < 0.1f + 1e-4f);
    CHECK(fabsf(e.bias().z - cal.z) < 0.1f + 1e-4f);
}
