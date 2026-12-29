// Host tests for the manifold stance rules (pure header, no Arduino).
#include <math.h>
#include <stdio.h>

#include "../src/components/stance_logic.h"
#include "../src/stance.h"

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

static const uint8_t P = 1, R = 2, N = 3, D = 4;

int main()
{
    // Engage rules
    check(stanceCanEngage(STANCE_AIR_OUT, P, 0.0f), "air out: P at 0 mph");
    check(!stanceCanEngage(STANCE_AIR_OUT, P, 0.5f), "air out: refused in P at 0.5 mph");
    check(!stanceCanEngage(STANCE_AIR_OUT, D, 0.0f), "air out: refused in D");
    check(!stanceCanEngage(STANCE_AIR_OUT, N, 0.0f), "air out: refused in N");

    check(stanceCanEngage(STANCE_CHEETAH, D, 0.0f), "cheetah: D at 0 mph");
    check(stanceCanEngage(STANCE_CHEETAH, D, 0.49f), "cheetah: D at 0.49 mph");
    check(!stanceCanEngage(STANCE_CHEETAH, D, 0.5f), "cheetah: refused in D at 0.5 mph");
    check(!stanceCanEngage(STANCE_CHEETAH, P, 0.0f), "cheetah: refused in P");
    check(!stanceCanEngage(STANCE_CHEETAH, R, 0.0f), "cheetah: refused in R");
    check(!stanceCanEngage(STANCE_CHEETAH, N, 0.0f), "cheetah: refused in N");

    check(stanceCanEngage(STANCE_AXLE_LIFT, D, 0.6f), "axle lift: D at 0.6 mph");
    check(stanceCanEngage(STANCE_AXLE_LIFT, D, 45.0f), "axle lift: D at 45 mph");
    check(!stanceCanEngage(STANCE_AXLE_LIFT, D, 0.0f), "axle lift: refused at a standstill");
    check(!stanceCanEngage(STANCE_AXLE_LIFT, D, 45.01f), "axle lift: refused over 45 mph");
    check(!stanceCanEngage(STANCE_AXLE_LIFT, N, 20.0f), "axle lift: refused in N");
    check(!stanceCanEngage(STANCE_AXLE_LIFT, R, 2.0f), "axle lift: refused in R");
    check(!stanceCanEngage(STANCE_AIR_OUT, P, NAN), "NaN speed refused");
    check(!stanceCanEngage(STANCE_AIR_OUT, P, -1.0f), "negative speed refused");
    check(!stanceCanEngage(4, D, 10.0f), "unknown stance refused");
    check(!stanceCanEngage(STANCE_NONE, D, 10.0f), "none refused");

    // End rules
    check(!stanceMustEnd(STANCE_AIR_OUT, P, 0.0f), "air out holds in P at rest");
    check(stanceMustEnd(STANCE_AIR_OUT, D, 0.0f), "air out ends leaving Park");
    check(stanceMustEnd(STANCE_AIR_OUT, P, 0.5f), "air out ends if P reads rolling");

    check(!stanceMustEnd(STANCE_CHEETAH, D, 4.9f), "cheetah holds under 5 mph");
    check(stanceMustEnd(STANCE_CHEETAH, D, 5.0f), "cheetah ends at 5 mph");
    check(stanceMustEnd(STANCE_CHEETAH, N, 0.0f), "cheetah ends in N");
    check(stanceMustEnd(STANCE_CHEETAH, P, 0.0f), "cheetah ends in P");

    check(!stanceMustEnd(STANCE_AXLE_LIFT, D, 45.0f), "axle lift holds at 45 mph");
    check(stanceMustEnd(STANCE_AXLE_LIFT, D, 45.01f), "axle lift ends over 45 mph");
    check(stanceMustEnd(STANCE_AXLE_LIFT, N, 10.0f), "axle lift ends in N");
    check(stanceMustEnd(STANCE_NONE, P, 0.0f), "none always ends");

    // Explicit preset loads (AirupQuick / height key / RF) end an active stance; the internal
    // profile-0 air-out command leaves it alone.
    check(stanceAfterPresetLoad(STANCE_AIR_OUT, false) == STANCE_NONE, "AirupQuick clears air out stance");
    check(stanceAfterPresetLoad(STANCE_CHEETAH, false) == STANCE_NONE, "AirupQuick clears cheetah stance");
    check(stanceAfterPresetLoad(STANCE_AXLE_LIFT, false) == STANCE_NONE, "AirupQuick clears axle lift stance");
    check(stanceAfterPresetLoad(STANCE_AIR_OUT, true) == STANCE_AIR_OUT, "internal air out keeps stance");
    check(stanceAfterPresetLoad(STANCE_NONE, false) == STANCE_NONE, "no stance stays none on preset load");

    // Stance presets: Low/Medium/High are profiles 1/2/3; profile 0 is the internal air-out path
    // and profile 4 is spare, so stances never read or return to 0/4.
    check(STANCE_PRESET_LOW == 1 && STANCE_PRESET_MED == 2 && STANCE_PRESET_HIGH == 3,
          "stance presets: Low=1 Medium=2 High=3");
    check(STANCE_PRESET_LOW != 0 && STANCE_PRESET_MED != 0 && STANCE_PRESET_HIGH != 0,
          "stance presets never use profile 0 (internal air out)");
    check(STANCE_PRESET_LOW != 4 && STANCE_PRESET_MED != 4 && STANCE_PRESET_HIGH != 4,
          "stance presets never use profile 4 (spare)");
    check(STANCE_PRESET_LOW < STANCE_PRESET_MED && STANCE_PRESET_MED < STANCE_PRESET_HIGH,
          "stance presets ordered Low < Medium < High");

    // Levels -> height %. Mock presets: low 35, medium 50, high 66.
    check(fabsf(stanceLevelToHeight(-1.0f, 35, 50, 66) - 0.0f) < 0.01f, "-1 -> 0 %");
    check(fabsf(stanceLevelToHeight(-2.0f, 35, 50, 66) - 0.0f) < 0.01f, "below -1 -> 0 %, never negative");
    check(fabsf(stanceLevelToHeight(0.0f, 35, 50, 66) - 35.0f) < 0.01f, "0 -> low");
    check(fabsf(stanceLevelToHeight(0.25f, 35, 50, 66) - 38.75f) < 0.01f, "0.25 -> 38.75 (cheetah nose)");
    check(fabsf(stanceLevelToHeight(1.0f, 35, 50, 66) - 50.0f) < 0.01f, "1 -> medium");
    check(fabsf(stanceLevelToHeight(1.5f, 35, 50, 66) - 58.0f) < 0.01f, "1.5 -> 58 (cheetah tail, axle lift)");
    check(fabsf(stanceLevelToHeight(2.0f, 35, 50, 66) - 66.0f) < 0.01f, "2 -> high");
    check(fabsf(stanceLevelToHeight(2.5f, 35, 50, 66) - 66.0f) < 0.01f, "above 2 -> high");

    // Off decisions (no live CAN needed): active stance clears, already-off is true,
    // a different active stance is left alone (off returns false).
    check(stanceOffAllowed(STANCE_AIR_OUT, STANCE_AIR_OUT) && stanceOffNext(STANCE_AIR_OUT, STANCE_AIR_OUT) == STANCE_NONE,
          "off: active stance clears to none");
    check(stanceOffAllowed(STANCE_NONE, STANCE_CHEETAH), "off: already none is allowed");
    check(!stanceOffAllowed(STANCE_CHEETAH, STANCE_AIR_OUT), "off: different active stance refused");
    check(stanceOffNext(STANCE_CHEETAH, STANCE_AIR_OUT) == STANCE_CHEETAH, "off: different stance unchanged");
    check(stanceOffAllowed(STANCE_AXLE_LIFT, STANCE_AXLE_LIFT), "off: axle lift clears");

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
