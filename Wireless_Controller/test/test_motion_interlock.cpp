// Host tests for the shared motion interlocks used by the controller UI (Manual/Drive).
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
    printf("controller motion interlock helpers\n");
    const uint8_t P = MOTION_GEAR_P, D = 4;
    const uint32_t stale = MOTION_STATUS_STALE_MS + 1;

    check(!motionIsMoving(false, true, D, true, 30.0f), "no fresh data: Manual stays usable");
    check(motionIsMoving(true, true, D, true, 0.0f), "fresh gear D at rest: leave Manual");
    check(motionIsMoving(true, true, P, true, 0.6f), "fresh speed above 0.5 mph: leave Manual");
    check(!motionIsMoving(true, true, P, true, 0.1f), "fresh Park at rest: Manual allowed");

    check(motionStatusTrusted(true, false, 100), "fresh, no caution, young status trusted");
    check(!motionStatusTrusted(true, true, 100), "canCaution treated as NoData");
    check(!motionStatusTrusted(true, false, stale), "stale ageMs treated as NoData");
    check(!motionStatusTrusted(false, false, 0), "legacy/no status block treated as NoData");
    check(motionStatusCurrent(true, 100) && !motionStatusCurrent(true, stale),
          "motion lock uses age budget, not canCaution");

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
