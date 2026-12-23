// Suite registry / runner.
#include "test_harness.h"
int g_pass = 0, g_fail = 0;

void test_quaternion();
void test_filters();
void test_pid();
void test_mixer();
void test_attitude();
void test_controllers();
void test_failsafe_arming();
void test_params();
void test_link();
void test_baro();
void test_comms();
void test_fastmath();
void test_drivers_gates();
void test_landed_recovery();
void test_descent_tune();
void test_flight_blockers();

int main() {
    struct { const char* name; void (*fn)(); } suites[] = {
        {"quaternion", test_quaternion}, {"filters", test_filters},
        {"pid", test_pid}, {"mixer", test_mixer}, {"attitude", test_attitude},
        {"controllers", test_controllers}, {"failsafe_arming", test_failsafe_arming},
        {"params", test_params}, {"link", test_link}, {"baro", test_baro},
        {"comms", test_comms}, {"fastmath", test_fastmath},
        {"drivers_gates", test_drivers_gates},
        {"landed_recovery", test_landed_recovery},
        {"descent_tune", test_descent_tune},
        {"flight_blockers", test_flight_blockers}};
    for (auto& s : suites) {
        SUITE(s.name);
        s.fn();
    }
    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
