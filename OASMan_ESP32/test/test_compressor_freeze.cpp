// Host tests for the compressor freeze-window helpers (wrap safety + ULONG_MAX sentinel).
#include <stdio.h>
#include <stdint.h>

#include "../src/components/compressor_freeze.h"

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
    printf("compressor freeze helpers\n");

    // Basic deadline behavior.
    check(compressorFreezeActive(1000, 2000), "now before deadline -> frozen");
    check(!compressorFreezeActive(2000, 2000), "now at deadline -> not frozen");
    check(!compressorFreezeActive(2001, 2000), "now after deadline -> not frozen");

    // Wrap across 2^32: deadline 0x100 is in the future when now is 0xFFFFFF00.
    check(compressorFreezeActive(0xFFFFFF00u, 0x00000100u), "deadline across wrap -> frozen");
    check(compressorFreezeActive(0xFFFFFFFFu, 0x00000100u), "just before wrap -> frozen");
    check(!compressorFreezeActive(0x00000100u, 0x00000100u), "at wrapped deadline -> not frozen");
    check(!compressorFreezeActive(0x00000101u, 0x00000100u), "after wrapped deadline -> not frozen");

    // Unset deadline (0) must not look frozen late in the millis() range.
    check(!compressorFreezeActive(0, 0), "unset deadline at 0 -> not frozen");
    check(!compressorFreezeActive(0x80000010u, 0), "unset deadline past 2^31 -> not frozen");

    // Manual-disable sentinel is always frozen, even after wrap.
    check(compressorFreezeActive(0, COMPRESSOR_FREEZE_DISABLED), "sentinel at 0 -> frozen");
    check(compressorFreezeActive(123456u, COMPRESSOR_FREEZE_DISABLED), "sentinel mid-range -> frozen");
    check(compressorFreezeActive(0x80000010u, COMPRESSOR_FREEZE_DISABLED), "sentinel past 2^31 -> frozen");
    check(compressorFreezeActive(0xFFFFFF00u, COMPRESSOR_FREEZE_DISABLED), "sentinel before wrap -> frozen");

    // Extend from unset deadline.
    check(compressorExtendFreeze(1000, 0, 90000) == 91000u, "extend from unset -> now + ms");
    check(compressorExtendFreeze(0x80000010u, 0, 90000) == 0x80000010u + 90000u, "extend from unset past 2^31 -> now + ms");

    // Existing active pause: keep if longer, extend if shorter or expired.
    check(compressorExtendFreeze(1000, 100000, 90000) == 100000u, "existing longer pause kept");
    check(compressorExtendFreeze(1000, 50000, 90000) == 91000u, "existing shorter pause extended");
    check(compressorExtendFreeze(2000, 1000, 90000) == 92000u, "expired pause extended from now");

    // Wrap-safe extension across the 49.7-day rollover.
    check(compressorExtendFreeze(0xFFFFFF00u, 0x00000100u, 90000) == 0xFFFFFF00u + 90000u,
          "extend active pause across wrap");
    check(compressorExtendFreeze(0xFFFFFFF0u, 0, 90000) == 0xFFFFFFF0u + 90000u,
          "extend unset pause across wrap");

    // Manual-disable sentinel can never be clobbered by loop()/pauseForVent extension.
    check(compressorExtendFreeze(1000, COMPRESSOR_FREEZE_DISABLED, 90000) == COMPRESSOR_FREEZE_DISABLED,
          "sentinel not clobbered mid-range");
    check(compressorExtendFreeze(0x80000010u, COMPRESSOR_FREEZE_DISABLED, 90000) == COMPRESSOR_FREEZE_DISABLED,
          "sentinel not clobbered past 2^31");
    check(compressorExtendFreeze(0xFFFFFF00u, COMPRESSOR_FREEZE_DISABLED, 90000) == COMPRESSOR_FREEZE_DISABLED,
          "sentinel not clobbered before wrap");

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
