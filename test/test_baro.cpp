// BMP280 compensation (datasheet vectors) and BaroAltitude freshness.
#include "test_harness.h"
#include <math.h>
#include "../src/drivers/bmp280_comp.h"
#include "../src/estimation/baro_altitude.h"
#include "../src/control/altitude_ctrl.h"

using namespace fc;

namespace {

// Trim set and raw readings from the Bosch BMP280 reference example: 25.08 C,
// 100653.27 Pa.
Bmp280Trim datasheetTrim() {
    Bmp280Trim t;
    t.t1 = 27504; t.t2 = 26435; t.t3 = -1000;
    t.p1 = 36477; t.p2 = -10685; t.p3 = 3024; t.p4 = 2855; t.p5 = 140;
    t.p6 = -7; t.p7 = 15500; t.p8 = -14600; t.p9 = 6000;
    return t;
}

// Datasheet double-precision reference, independent of the float implementation.
bool refCompensate(const Bmp280Trim& t, double adcP, double adcT, double& p, double& tc) {
    double var1 = (adcT / 16384.0 - t.t1 / 1024.0) * t.t2;
    double var2 = (adcT / 131072.0 - t.t1 / 8192.0) * (adcT / 131072.0 - t.t1 / 8192.0) * t.t3;
    double tFine = var1 + var2;
    tc = tFine / 5120.0;
    var1 = tFine / 2.0 - 64000.0;
    var2 = var1 * var1 * t.p6 / 32768.0;
    var2 = var2 + var1 * t.p5 * 2.0;
    var2 = var2 / 4.0 + t.p4 * 65536.0;
    var1 = (t.p3 * var1 * var1 / 524288.0 + t.p2 * var1) / 524288.0;
    var1 = (1.0 + var1 / 32768.0) * t.p1;
    if (var1 == 0.0) return false;
    p = 1048576.0 - adcP;
    p = (p - var2 / 4096.0) * 6250.0 / var1;
    var1 = t.p9 * p * p / 2147483648.0;
    var2 = p * t.p8 / 32768.0;
    p = p + (var1 + var2 + t.p7) / 16.0;
    return true;
}

}  // namespace

void test_baro() {
    // ---- BMP280 compensation ----
    Bmp280Trim t = datasheetTrim();
    float pa = 0, tc = 0;
    CHECK(bmp280Compensate(t, 415148, 519888, pa, tc));
    CHECK_NEAR(tc, 25.08, 0.01);
    CHECK_NEAR(pa, 100653.27, 1.0);

    // The previous driver line, `(1 - var1 / P1) * var1`, on the same data:
    // var1 comes out negative, so read() returned false on every call.
    {
        float tf = 519888.0f / 16384.0f;  // reproduce the old arithmetic from the temperature stage
        float v1 = (519888.0f / 16384.0f - 27504.0f / 1024.0f) * 26435.0f;
        float v2 = 519888.0f / 131072.0f - 27504.0f / 8192.0f;
        v2 = v2 * v2 * -1000.0f;
        float tFine = v1 + v2;
        (void)tf;
        v1 = tFine / 2.0f - 64000.0f;
        v1 = (3024.0f * v1 * v1 / 524288.0f + -10685.0f * v1) / 524288.0f;
        float oldVar1 = (1.0f - v1 / 36477.0f) * v1;
        CHECK(oldVar1 <= 0.0f);   // documents the bug the new formula fixes
    }

    // Float implementation tracks the double reference across the operating range.
    double worst = 0;
    for (uint32_t adcP = 300000; adcP <= 560000; adcP += 20000) {
        for (uint32_t adcT = 480000; adcT <= 560000; adcT += 20000) {
            double rp, rt;
            if (!refCompensate(t, adcP, adcT, rp, rt)) continue;
            float fp, ft;
            bool ok = bmp280Compensate(t, adcP, adcT, fp, ft);
            if (rp > 30000 && rp < 110000) {
                CHECK(ok);
                if (ok) worst = fmax(worst, fabs(fp - rp));
            }
        }
    }
    CHECK(worst < 1.0);   // < 1 Pa ~ 8 cm of altitude

    // Skipped measurement (0x80000) and an unprogrammed trim block are rejected.
    CHECK(!bmp280Compensate(t, 0x80000, 519888, pa, tc));
    CHECK(!bmp280Compensate(t, 415148, 0x80000, pa, tc));
    Bmp280Trim zero;
    CHECK(!bmp280Compensate(zero, 415148, 519888, pa, tc));

    // ---- BaroAltitude ----
    BaroAltitude b;
    b.configure({});
    uint32_t now = 1000;
    for (int i = 0; i < 20; i++) { b.feed(101325.0f, now); b.tick(now); now += 75; }
    uint32_t last = now - 75;
    CHECK(b.ready());
    CHECK(b.confidence() > 0.9f);

    // No new samples: confidence must decay and ready() must drop. (The old
    // code computed the age after overwriting the timestamp, so it never did.)
    b.tick(last + 200);
    float cFresh = b.confidence();
    CHECK(cFresh > 0.9f);                       // still fresh (< freshMs)
    b.tick(last + 600);
    float cAged = b.confidence();
    CHECK(cAged < cFresh && cAged > 0.0f);      // decaying
    CHECK(b.ready());
    b.tick(last + 1000);
    CHECK(!b.ready());
    CHECK(b.confidence() == 0.0f);
    CHECK(b.climbRate() == 0.0f);

    // Altitude hold must release when the baro goes stale.
    {
        BaroAltitude bb;
        bb.configure({});
        AltitudeCtrl ac;
        ac.configure({});
        uint32_t tm = 0;
        for (int i = 0; i < 30; i++) { bb.feed(101325.0f, tm); bb.tick(tm); tm += 75; }
        uint32_t lastFed = tm - 75;
        AltitudeCtrl::Gates g;
        g.armed = true; g.stabMode = true; g.landed = false; g.attValid = true;
        g.agl = 1.0f; g.tilt = 0;
        auto gates = [&](uint32_t at) {
            bb.tick(at);
            g.baroReady = bb.ready(); g.conf = bb.confidence(); g.vz = bb.climbRate();
            return g;
        };
        for (int i = 0; i < 100; i++) ac.update(gates(lastFed + 10), true, 0.5f, 0.01f);
        CHECK(ac.state() == AltitudeCtrl::State::Active);
        for (int i = 0; i < 20; i++) ac.update(gates(lastFed + 1200), true, 0.5f, 0.01f);
        CHECK(ac.state() != AltitudeCtrl::State::Active);   // frozen baro released the hold
    }

    // Sampling resumes after a long gap: filter restarts, confidence rebuilds.
    uint32_t resume = last + 5000;
    b.feed(101325.0f, resume);
    b.tick(resume);
    CHECK(!b.ready());                           // < minSamples again
    CHECK(b.confidence() == 0.0f);
    for (int i = 1; i < 8; i++) { b.feed(101325.0f, resume + 75 * i); b.tick(resume + 75 * i); }
    CHECK(b.ready());
    CHECK(b.confidence() > 0.9f);

    // Falling pressure = climbing: vz positive and about right.
    BaroAltitude c;
    c.configure({});
    uint32_t tm = 0;
    float p = 101325.0f;
    for (int i = 0; i < 60; i++) {
        c.feed(p, tm);
        c.tick(tm);
        tm += 75;
        p -= 12.0f * 0.075f;   // ~1 m/s climb: ~12 Pa per metre * 0.075 m per sample
    }
    CHECK(c.climbRate() > 0.6f && c.climbRate() < 1.4f);
}
