#include "test_harness.h"
#include "../src/control/failsafe.h"
#include "../src/control/arming.h"
#include <string.h>

using namespace fc;

void test_failsafe_arming() {
    FailsafeMonitor fm;
    FailsafeMonitor::Params fp;
    fm.configure(fp);

    // Link loss while armed.
    FailsafeMonitor::Input in;
    in.armed = true;
    in.controlAgeMs = 2000;
    CHECK(fm.update(in, 0.01f) & FailsafeMonitor::LINK);
    CHECK(FailsafeMonitor::disarmFlags(fm.flags()));

    // Link alive -> no flag.
    in.controlAgeMs = 100;
    CHECK(fm.update(in, 0.01f) == 0);

    // IMU failure streak.
    in.imuFailStreak = 50;
    CHECK(fm.update(in, 0.01f) & FailsafeMonitor::IMU);
    in.imuFailStreak = 5;
    CHECK(fm.update(in, 0.01f) == 0);

    // Battery: critical vs low vs unknown.
    in.cellVoltage = 3.1f;
    CHECK(fm.update(in, 0.01f) & FailsafeMonitor::BATT_CRIT);
    in.cellVoltage = 3.35f;
    CHECK(fm.update(in, 0.01f) & FailsafeMonitor::BATT_LOW);
    in.cellVoltage = 4.1f;
    CHECK(fm.update(in, 0.01f) == 0);
    in.cellVoltage = 0.0f;  // not measured -> no fault
    CHECK(fm.update(in, 0.01f) == 0);

    // Sustained tilt while flying flags after 0.3 s.
    in.armed = true;
    in.flying = true;
    in.tilt = 90 * DEG2RAD;
    uint8_t f = 0;
    for (int i = 0; i < 40; i++) f = fm.update(in, 0.01f);  // 0.4 s > tiltTimeS
    CHECK(f & FailsafeMonitor::TILT);
    // Brief tip-over does not flag.
    fm.configure(fp);
    f = fm.update(in, 0.01f);
    CHECK(!(f & FailsafeMonitor::TILT));

    // ---- Arming ----
    Arming am;
    Arming::Preconditions ok;
    ok.landed = true;
    ok.imuOk = true;
    ok.calibrated = true;
    ok.failsafeActive = false;
    ok.throttleLow = true;
    ok.outputsOk = true;
    ok.level = true;
    CHECK(am.requestArm(ok) == Arming::Refusal::None);
    CHECK(am.armed());
    CHECK(Arming::motorTestAllowed(am.armed()) == false);  // motor test blocked when armed

    // Preconditions enforced.
    Arming am2;
    Arming::Preconditions bad = ok;
    bad.landed = false;
    CHECK(am2.requestArm(bad) == Arming::Refusal::NotLanded);
    bad = ok;
    bad.imuOk = false;
    CHECK(am2.requestArm(bad) == Arming::Refusal::ImuFault);
    bad = ok;
    bad.calibrated = false;
    CHECK(am2.requestArm(bad) == Arming::Refusal::NotCalibrated);
    bad = ok;
    bad.failsafeActive = true;
    CHECK(am2.requestArm(bad) == Arming::Refusal::Failsafe);
    bad = ok;
    bad.otaPending = true;  // unconfirmed OTA image locks flight, not the bench
    CHECK(am2.requestArm(bad) == Arming::Refusal::OtaPending);
    CHECK(Arming::motorTestAllowed(false) == true);

    // Throttle must be low to arm (no lurch to a stale/high thrust).
    bad = ok;
    bad.throttleLow = false;
    CHECK(am2.requestArm(bad) == Arming::Refusal::ThrottleHigh);
    CHECK(!am2.armed());
    // Safe default: a caller that never sets throttleLow cannot arm.
    Arming::Preconditions unset = ok;
    unset.throttleLow = Arming::Preconditions{}.throttleLow;
    CHECK(am2.requestArm(unset) == Arming::Refusal::ThrottleHigh);
    // Motor outputs that failed to attach block arming (and default to blocked).
    bad = ok;
    bad.outputsOk = false;
    CHECK(am2.requestArm(bad) == Arming::Refusal::OutputFault);
    CHECK(!am2.armed());
    // Every refusal has a human-readable name (shown on dashboard / CLI).
    for (int r = 0; r <= (int)Arming::Refusal::NotLevel; r++) {
        const char* n = Arming::refusalName((Arming::Refusal)r);
        CHECK(n != nullptr && n[0] != '\0' && strcmp(n, "unknown") != 0);
    }

    // Crash latch: refused until cleared (while disarmed).
    Arming am3;
    am3.latchCrash();
    CHECK(am3.requestArm(ok) == Arming::Refusal::Crash);
    am3.clearCrash();
    CHECK(am3.requestArm(ok) == Arming::Refusal::None);

    // Disarm is unconditional.
    am.requestDisarm();
    CHECK(!am.armed());
    CHECK(Arming::motorTestAllowed(false) == true);
}
