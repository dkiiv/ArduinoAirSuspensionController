// Host tests for the e-brake wire debounce rule (consecutive LOW engage, first HIGH release).
#include <stdio.h>

#include "../src/components/ebrake_debounce.h"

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
    printf("e-brake debounce\n");

    const int normal = 20;

    // Single LOW does not engage.
    EbrakeDebounceState s = ebrakeDebounceStep(0, true, normal);
    check(s.counter == 1 && !s.on, "single LOW does not engage");
    s = ebrakeDebounceStep(s.counter, false, normal);
    check(s.counter == 0 && !s.on, "HIGH resets partial count");

    // A LOW interrupted by a HIGH never engages.
    s = {0, false};
    for (int i = 0; i < normal - 1; i++)
        s = ebrakeDebounceStep(s.counter, true, normal);
    check(!s.on, "N-1 consecutive LOW does not engage");
    s = ebrakeDebounceStep(s.counter, false, normal);
    check(!s.on && s.counter == 0, "HIGH after N-1 resets to 0");

    // N consecutive LOW engages (normal 20-sample debounce).
    for (int i = 0; i < normal; i++)
        s = ebrakeDebounceStep(s.counter, true, normal);
    check(s.on && s.counter == normal, "20 consecutive LOW engages");

    // Further LOW samples keep it engaged and cap the counter.
    s = ebrakeDebounceStep(s.counter, true, normal);
    check(s.on && s.counter == normal, "extra LOW stays engaged and capped at sample size");

    // First HIGH releases immediately.
    s = ebrakeDebounceStep(s.counter, false, normal);
    check(!s.on && s.counter == 0, "first HIGH releases and clears counter");

    // Double-lock mode uses sample size 2.
    const int doubleLock = 2;
    s = {0, false};
    s = ebrakeDebounceStep(s.counter, true, doubleLock);
    check(s.counter == 1 && !s.on, "double-lock: first LOW does not engage");
    s = ebrakeDebounceStep(s.counter, false, doubleLock);
    check(!s.on && s.counter == 0, "double-lock: HIGH between presses resets");
    s = {0, false};
    s = ebrakeDebounceStep(s.counter, true, doubleLock);
    s = ebrakeDebounceStep(s.counter, true, doubleLock);
    check(s.on && s.counter == 2, "double-lock: 2 consecutive LOW engages");
    s = ebrakeDebounceStep(s.counter, true, doubleLock);
    check(s.on && s.counter == 2, "double-lock: extra LOW stays engaged");
    s = ebrakeDebounceStep(s.counter, false, doubleLock);
    check(!s.on && s.counter == 0, "double-lock: first HIGH releases");

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
