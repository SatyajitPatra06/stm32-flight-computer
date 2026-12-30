#include <string.h>
#include "test.h"

int g_failures, g_checks;

#define X(name) void name(void);
#include "tests.def"
#undef X

static const struct { const char *name; test_fn fn; } tests[] = {
#define X(name) { #name, name },
#include "tests.def"
#undef X
};

int main(int argc, char **argv)
{
    int run = 0;
    for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
        if (argc > 1 && !strstr(tests[i].name, argv[1])) continue;
        int before = g_failures;
        tests[i].fn();
        printf("%s %s\n", g_failures == before ? "ok  " : "FAIL", tests[i].name);
        run++;
    }
    printf("\n%d tests, %d checks, %d failures\n", run, g_checks, g_failures);
    return g_failures ? 1 : 0;
}
