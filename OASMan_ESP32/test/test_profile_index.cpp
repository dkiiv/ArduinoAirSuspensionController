// Host tests for bounds-safe profile indices.
#include <limits.h>
#include <stdio.h>

#include "../src/components/profile_index.h"

static int g_fail = 0, g_checks = 0;
static void check(int ok, const char *what)
{
    g_checks++;
    if (!ok)
    {
        g_fail++;
        printf("  [FAIL] %s\n", what);
    }
    else
    {
        printf("  [PASS] %s\n", what);
    }
}

int main(void)
{
    printf("profile index bounds\n");
    const int count = 5;
    check(profileIndexValid(0, count) && profileIndexValid(4, count), "0..count-1 valid");
    check(!profileIndexValid(5, count) && !profileIndexValid(200, count) && !profileIndexValid(-1, count),
          "out-of-range indices invalid");
    check(!profileIndexValid((long long)LLONG_MAX, count), "maximum signed value invalid");
    check(profileIndexSanitized(3, count, 2) == 3, "valid index kept");
    check(profileIndexSanitized(5, count, 2) == 2, "5 -> fallback");
    check(profileIndexSanitized(200, count, 2) == 2, "200 -> fallback");
    check(profileIndexSanitized(-1, count, 2) == 2, "-1 -> fallback");
    check(profileIndexSanitized(5, count, 9) == 0, "invalid fallback -> 0");
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
