// Host tests for the drive screen's Low/Medium/High preset mapping (pure header).
#include <stdio.h>

#include "../src/drive/preset_map.h"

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

int main()
{
    printf("drive preset mapping\n");
    // Low, Medium, High are profiles 1, 2, 3 (0-based); profile 0 is the manifold's internal air-out
    // path and profile 4 is spare, so neither is ever a key target.
    check(drive::kPresetLow == 1 && drive::kPresetMed == 2 && drive::kPresetHigh == 3,
          "Low=1 Medium=2 High=3");
    check(drive::kKeyPreset[drive::KEY_HIGH] == 3, "top key (High) loads profile 3");
    check(drive::kKeyPreset[drive::KEY_MED] == 2, "middle key (Medium) loads profile 2");
    check(drive::kKeyPreset[drive::KEY_LOW] == 1, "bottom key (Low) loads profile 1");
    check(drive::presetIsKey(1) && drive::presetIsKey(2) && drive::presetIsKey(3), "keys accept 1..3");
    check(!drive::presetIsKey(0), "profile 0 (air out) is never a UI key target");
    check(!drive::presetIsKey(4), "profile 4 (spare) is never a UI key target");
    check(!drive::presetIsKey(-1) && !drive::presetIsKey(5), "out-of-range profiles are refused");
    for (int i = 0; i < 3; i++)
    {
        const int p = drive::kKeyPreset[i];
        if (p < 1 || p > 3)
        {
            check(0, "every key maps to 1..3");
            break;
        }
    }
    check((drive::kPresetLow != drive::kPresetMed) && (drive::kPresetMed != drive::kPresetHigh) &&
              (drive::kPresetLow != drive::kPresetHigh),
          "Low, Medium and High use distinct profiles");
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
