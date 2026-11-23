#include "test_harness.h"
#include "../src/control/pid.h"

using namespace fc;

void test_pid() {
    // P-only: sign and magnitude.
    Pid pid;
    Pid::Config c;
    c.p = 0.5f;
    pid.configure(c);
    CHECK_NEAR(pid.step(10, 0, 0.001f), 5.0f, 1e-6);

    // Integrator accumulation + windup clamp.
    Pid pi;
    c = Pid::Config{};
    c.i = 1.0f;
    c.windup = 0.3f;
    pi.configure(c);
    for (int i = 0; i < 1000; i++) pi.step(1, 0, 0.001f);
    CHECK_NEAR(pi.integrator(), 0.3f, 1e-6);

    // Negative error unwinds.
    for (int i = 0; i < 200; i++) pi.step(-1, 0, 0.001f);
    CHECK(pi.integrator() < 0.2f);

    // D on measurement: ramp in measurement produces negative damping term.
    Pid pd;
    c = Pid::Config{};
    c.d = 0.1f;
    c.dAlpha = 1.0f;
    pd.configure(c);
    float out = 0;
    for (int i = 1; i <= 100; i++) out = pd.step(0, i * 0.01f, 0.001f);
    CHECK_NEAR(out, -0.1f * (10.0f), 0.05f);  // dMeas = 10/s, term = -1.0*0.1... ramp 0.01/1ms = 10/s -> -1.0
    CHECK(out < 0);

    // D-term LPF slows the response but doesn't flip sign.
    Pid pd2;
    c.dAlpha = 0.2f;
    pd2.configure(c);
    float out2 = 0;
    for (int i = 1; i <= 100; i++) out2 = pd2.step(0, i * 0.01f, 0.001f);
    CHECK(out2 < 0);
    CHECK(fabsf(out2) < fabsf(out));

    // Output limit.
    Pid pl;
    c = Pid::Config{};
    c.p = 10;
    c.outLimit = 1;
    pl.configure(c);
    CHECK_NEAR(pl.step(10, 0, 0.001f), 1.0f, 1e-6);

    // Reset.
    pi.reset();
    CHECK_NEAR(pi.integrator(), 0.0f, 1e-6);

    // Integrator gate: inactive -> held at exactly zero, P still works.
    Pid pg;
    c = Pid::Config{};
    c.p = 0.5f;
    c.i = 1.0f;
    c.windup = 0.3f;
    pg.configure(c);
    for (int i = 0; i < 100; i++) pg.step(1, 0, 0.001f);
    CHECK(pg.integrator() > 0.05f);               // was accumulating
    pg.setIntegratorActive(false);
    CHECK_NEAR(pg.integrator(), 0.0f, 1e-9);      // cleared immediately
    float o = 0;
    for (int i = 0; i < 2000; i++) o = pg.step(1, 0, 0.001f);
    CHECK_NEAR(pg.integrator(), 0.0f, 1e-9);      // no wind-up while gated
    CHECK_NEAR(o, 0.5f, 1e-6);                    // pure P output
    pg.setIntegratorActive(true);
    pg.step(1, 0, 0.001f);
    CHECK_NEAR(pg.integrator(), 0.001f, 1e-6);    // resumes from zero
    // Reconfiguring gains (live param change) keeps the gate state.
    pg.setIntegratorActive(false);
    pg.configure(c);
    CHECK(!pg.integratorActive());
}
