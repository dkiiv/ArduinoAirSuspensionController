// Host tests for the shared motion interlocks (manual valve opens, preset save, trusted status).
#include <math.h>
#include <stdio.h>

#include "MotionInterlock.h"

static int g_fail = 0, g_checks = 0;
static void check(int ok, const char *what)
{
    g_checks++;
    if (!ok)
    {
        g_fail++;
        printf("  [FAIL] %s\n", what);
    }
}

int main(void)
{
    printf("motion interlock helpers\n");
    const uint8_t P = MOTION_GEAR_P, D = 4;
    const uint32_t stale = MOTION_STATUS_STALE_MS + 1;

    // Fresh moving evidence only. No/stale data never blocks Manual or a preset save.
    check(!motionIsMoving(false, true, D, true, 30.0f), "no fresh data: not moving");
    check(!motionIsMoving(true, true, P, true, 0.0f), "fresh P at rest: not moving");
    check(!motionIsMoving(true, true, P, true, 0.5f), "fresh P at exactly 0.5 mph: not moving");
    check(motionIsMoving(true, true, P, true, 0.51f), "fresh P above 0.5 mph: moving");
    check(motionIsMoving(true, true, D, true, 0.0f), "fresh gear D at rest: moving");
    check(motionIsMoving(true, true, 2, false, 0.0f), "fresh gear R, speed invalid: moving");
    check(!motionIsMoving(true, false, 0, false, 0.0f), "fresh but no valid gear/speed: not moving");
    check(!motionIsMoving(true, true, P, true, NAN), "NaN speed with P: not moving");

    // Age / caution: stale or canCaution is untrusted (NoData).
    check(motionStatusCurrent(true, 0), "fresh age 0 current");
    check(motionStatusCurrent(true, MOTION_STATUS_STALE_MS), "age at budget current");
    check(!motionStatusCurrent(true, stale), "age past budget stale");
    check(!motionStatusCurrent(false, 0), "not fresh is not current");
    check(motionStatusTrusted(true, false, 100), "fresh, caution clear, young: trusted");
    check(!motionStatusTrusted(true, true, 100), "canCaution is not trusted");
    check(!motionStatusTrusted(true, false, stale), "stale age is not trusted");
    check(!motionStatusTrusted(false, false, 0), "not fresh is not trusted");

    // Valve bitset: while moving every manual valve closes (new opens rejected, clears honoured);
    // with no fresh/moving evidence the bitset passes unchanged.
    check(motionAllowedValveBits(0x3u, false) == 0x3u, "no motion block: bitset passes unchanged");
    check(motionAllowedValveBits(0x3u, true) == 0u, "moving: all new open bits rejected");
    check(motionAllowedValveBits(0x1u, true) == 0u, "moving: held valve closes and new opens rejected");
    check(motionAllowedValveBits(0x0u, true) == 0u, "moving: clear all honoured");

    // Save: refused while moving or a stance is active; allowed with no fresh data.
    check(motionSaveAllowed(false, false), "save allowed when parked and no stance");
    check(!motionSaveAllowed(true, false), "save rejected while moving");
    check(!motionSaveAllowed(false, true), "save rejected while a stance is active");
    check(!motionSaveAllowed(true, true), "save rejected while moving + stance");
    check(motionSaveAllowed(motionIsMoving(false, true, D, true, 30.0f), false),
          "no fresh data (gear D in an old snapshot) still allows save");

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
