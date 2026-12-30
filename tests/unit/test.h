/* Tiny unit-test harness: no dependencies, runs under ASan/UBSan. */
#ifndef TEST_H
#define TEST_H
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

extern int g_failures, g_checks;

#define CHECK(cond) do { g_checks++; if (!(cond)) { g_failures++; \
    fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_EQ(a, b) do { long long _a = (long long)(a), _b = (long long)(b); g_checks++; \
    if (_a != _b) { g_failures++; fprintf(stderr, "  FAIL %s:%d: %s == %s (%lld != %lld)\n", \
    __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)
#define CHECK_NEAR(a, b, tol) do { double _a = (a), _b = (b); g_checks++; \
    if (fabs(_a - _b) > (tol)) { g_failures++; fprintf(stderr, "  FAIL %s:%d: %s ~= %s (%g vs %g)\n", \
    __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)

typedef void (*test_fn)(void);
#define TEST(name) void name(void)
#endif
