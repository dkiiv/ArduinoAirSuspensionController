// Host tests for the height-mode valve response guard (header-only, no Arduino needed).
#include <math.h>
#include <stdio.h>

#include "../src/components/valve_guard.h"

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
    printf("height valve response guard\n");
    HeightValveGuard g;

    check(!g.check(1000, 50.0f), "unarmed guard never faults");

    // Fill: expected to rise.
    g.arm(1000, 50.0f, +1);
    check(!g.check(1000 + HEIGHT_VALVE_GUARD_MS - 1, 50.0f), "no fault before the response window elapses");
    check(g.check(1000 + HEIGHT_VALVE_GUARD_MS, 50.0f), "no change after window -> fault");
    check(g.progress(50.0f) == 0.0f && g.elapsedMs(1000 + HEIGHT_VALVE_GUARD_MS) == HEIGHT_VALVE_GUARD_MS,
          "progress/elapsed helpers");

    g.arm(2000, 50.0f, +1);
    check(!g.check(2000 + HEIGHT_VALVE_GUARD_MS, 50.0f + HEIGHT_VALVE_GUARD_MIN_DELTA + 0.01f),
          "fill moved up >= min delta -> healthy");

    g.arm(3000, 50.0f, +1);
    check(g.check(3000 + HEIGHT_VALVE_GUARD_MS, 49.0f), "fill moved the wrong way -> fault");

    g.arm(4000, 50.0f, +1);
    check(g.check(4000 + HEIGHT_VALVE_GUARD_MS, 50.0f + HEIGHT_VALVE_GUARD_MIN_DELTA * 0.5f),
          "fill moved too little (noise) -> fault");

    // Vent: expected to fall.
    g.arm(5000, 60.0f, -1);
    check(!g.check(5000 + HEIGHT_VALVE_GUARD_MS, 60.0f - HEIGHT_VALVE_GUARD_MIN_DELTA - 0.01f),
          "vent moved down >= min delta -> healthy");
    g.arm(6000, 60.0f, -1);
    check(g.check(6000 + HEIGHT_VALVE_GUARD_MS, 61.0f), "vent rose (wrong way) -> fault");
    g.arm(7000, 60.0f, -1);
    check(g.check(7000 + HEIGHT_VALVE_GUARD_MS, 60.0f), "vent no change -> fault");

    // Reset disarms.
    g.arm(8000, 50.0f, -1);
    g.reset();
    check(!g.armed && !g.check(9000, 60.0f), "reset disarms the guard");

    // 32-bit millis wrap is handled by unsigned subtraction.
    g.arm(0xFFFFFF00u, 50.0f, +1);
    check(!g.check(0xFFFFFF00u + HEIGHT_VALVE_GUARD_MS - 1, 50.0f), "wrap: no fault before window");
    check(g.check(0xFFFFFF00u + HEIGHT_VALVE_GUARD_MS, 50.0f), "wrap: fault after window");

    // Fine phase: accumulated valve-open time across short bursts in the same direction.
    g.arm(10000, 50.0f, -1);
    g.noteOpenMs(200);
    check(!g.checkOpenTime(50.0f), "fine: accumulated open time below guard window -> no fault");
    g.noteOpenMs(300);
    check(g.checkOpenTime(50.0f), "fine: no progress after accumulated guard window -> fault");
    g.arm(11000, 50.0f, -1);
    g.noteOpenMs(600);
    check(!g.checkOpenTime(49.5f), "fine: vent moved down >= min delta -> healthy");
    g.arm(12000, 50.0f, +1);
    g.noteOpenMs(600);
    check(g.checkOpenTime(49.5f), "fine: fill moved the wrong way -> fault");
    g.reset();
    check(g.accumulatedOpenMs == 0 && !g.armed, "reset clears accumulated open time");

    // Classification: no-flow vs pressure-proven flow vs wrong direction.
    HeightGuardVerdict v = classifyHeightGuard(0.0f, 0.0f);
    check(!v.sensorFault && !v.wrongDirection && !v.airFlowed, "no height change + no pressure change = no flow");
    v = classifyHeightGuard(0.0f, HEIGHT_VALVE_GUARD_MIN_PRESSURE_DELTA + 0.1f);
    check(v.sensorFault && v.airFlowed, "pressure-proven flow with no height response = sensor fault");
    v = classifyHeightGuard(-1.0f, 0.0f);
    check(v.sensorFault && v.wrongDirection, "wrong-direction height = sensor fault");
    v = classifyHeightGuard(0.5f, 0.0f);
    check(!v.sensorFault, "healthy height progress = no fault");

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
