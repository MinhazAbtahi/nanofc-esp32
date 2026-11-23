// Minimal test harness (no dependencies) used by all suites.
#pragma once

#include <stdio.h>
#include <math.h>

extern int g_pass, g_fail;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
            g_fail++;                                                      \
        } else {                                                           \
            g_pass++;                                                      \
        }                                                                  \
    } while (0)

#define CHECK_NEAR(a, b, eps)                                              \
    do {                                                                   \
        double _a = (double)(a), _b = (double)(b);                         \
        if (fabs(_a - _b) > (eps)) {                                       \
            printf("  FAIL %s:%d: %s = %g, expected %g (eps %g)\n",        \
                   __FILE__, __LINE__, #a, _a, _b, (double)(eps));         \
            g_fail++;                                                      \
        } else {                                                           \
            g_pass++;                                                      \
        }                                                                  \
    } while (0)

#define SUITE(name) printf("[%s]\n", name)
