// Regression tests for the 6f97a495 DualCAN audit fixes (P1-1, P2-1..P2-4).
// Build & run: ./run_audit6f_tests.sh (config profiles are synthesized in TMPDIR).
#define _POSIX_C_SOURCE 200809L
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "CanBridgeProtocol.h"
#include "car_profile.h"
#include "dbc_parser.h"
#include "signal_decode.h"
#include "vehicle_state.h"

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

static const char kBaseDbc[] =
    "VERSION \"\"\nNS_ :\nBS_:\nBU_: ECU\n"
    "BO_ 600 GearMapMsg: 8 ECU\n"
    " SG_ Spd : 0|16@1+ (0.01,0) [0|300] \"\" ECU\n"
    " SG_ Gear : 16|4@1+ (1,0) [0|15] \"\" ECU\n";
#define BASE_CFG "speed=Spd,0\nspeed_unit=ms\ngear=Gear,0\n"

// All strictness cases share kBaseDbc and differ only in profile.cfg lines.
static bool load_cfg(const char *cfg, car_profile_t *p, char *err, size_t errlen)
{
    static int seq;
    char dir[256], path[512], cfg_path[512];
    const char *tmp = getenv("TMPDIR");
    snprintf(dir, sizeof(dir), "%s/audit6f_%ld_%d", tmp && *tmp ? tmp : "/tmp", (long)getpid(), ++seq);
    if (mkdir(dir, 0700) != 0)
        return false;
    snprintf(path, sizeof(path), "%s/gearmap.dbc", dir);
    FILE *f = fopen(path, "w");
    if (!f)
    {
        rmdir(dir);
        return false;
    }
    fputs(kBaseDbc, f);
    fclose(f);
    snprintf(cfg_path, sizeof(cfg_path), "%s/profile.cfg", dir);
    f = fopen(cfg_path, "w");
    if (!f)
    {
        remove(path);
        rmdir(dir);
        return false;
    }
    fprintf(f, "dbc=gearmap.dbc\n%s\n", cfg);
    fclose(f);
    bool ok = car_profile_load(p, dir, err, errlen);
    remove(path);
    remove(cfg_path);
    rmdir(dir);
    return ok;
}

static void expect_bad(const char *cfg, const char *needle, const char *what)
{
    car_profile_t p;
    char err[192] = "";
    check(!load_cfg(cfg, &p, err, sizeof(err)) && strstr(err, needle) != NULL, what);
}

static void test_lowercase_sna(void)
{
    printf("P1-1 lowercase/mixed-case SNA\n");
    char err[192];
    car_profile_t p;
    check(car_profile_load(&p, "fixtures/lowsna", err, sizeof(err)), "loads lowsna fixture");
    if (!p.valid)
    {
        printf("    err: %s\n", err);
        return;
    }
    check(p.defs[CP_SPEED].sna_raw == 254, "speed 254 \"sna\" marks SNA (first SNA wins over 255 \"SNA\")");
    check(p.defs[CP_GEAR].sna_raw == 7, "gear 7 \"Sna\" marks SNA");
    check(p.gear_count == 4 && car_profile_gear(&p, 1) == CAN_GEAR_P && car_profile_gear(&p, 4) == CAN_GEAR_D,
          "gear P/R/N/D still derive alongside mixed-case SNA");
    uint8_t d[8] = {0};
    double v;
    d[0] = 254;
    check(!signal_decode(&p.defs[CP_SPEED], d, 8, &v), "speed raw 254 (\"sna\") rejected as SNA");
    d[0] = 100;
    check(signal_decode(&p.defs[CP_SPEED], d, 8, &v) && fabs(v - 1.0) <= 1e-9, "speed raw 100 decodes normally");
    memset(d, 0, sizeof(d));
    d[2] = 7;
    check(!signal_decode(&p.defs[CP_GEAR], d, 8, &v), "gear raw 7 (\"Sna\") rejected as SNA");
}

static void test_val18(void)
{
    printf("P2-1 VAL_ cap: 18 entries, P at entry 17\n");
    char err[192];
    const char *wanted[1] = {"Val18Gear"};
    dbc_signal_t sig;
    check(dbc_lookup_signals("fixtures/val18/val18.dbc", wanted, 1, &sig, err, sizeof(err)) == 1 &&
              sig.val_count == 18,
          "DBC retains all 18 VAL_ pairs (cap raised above 16)");
    car_profile_t p;
    check(car_profile_load(&p, "fixtures/val18", err, sizeof(err)), "loads val18 fixture");
    if (!p.valid)
    {
        printf("    err: %s\n", err);
        return;
    }
    check(p.gear_count == 4, "gear_count 4 from 18-entry VAL_ table");
    check(car_profile_gear_raw(&p, 16) == CAN_GEAR_P && car_profile_gear_raw(&p, 17) == CAN_GEAR_R &&
              car_profile_gear_raw(&p, 14) == CAN_GEAR_N && car_profile_gear_raw(&p, 15) == CAN_GEAR_D,
          "P (entry 17, raw 16) and R (entry 18, raw 17) derive past old cap 16");
}

static void test_gearmap_strictness(void)
{
    printf("P2-2 gear_map strictness\n");
    expect_bad(BASE_CFG "gear_map=1:P,2:R,3:N,4:D,5:P,6:R,7:N,8:D,9:P", "bad gear_map",
               "gear_map 9 entries rejected (> CP_MAX_GEAR 8), not truncated");
    expect_bad(BASE_CFG "gear_map=1:P,1:R,3:N,4:D", "bad gear_map", "gear_map duplicate raw 1 rejected");
    expect_bad(BASE_CFG "gear_map=1:PX,2:R,3:N,4:D", "bad gear_map", "gear_map 1:PX rejected (first-character-only)");
    expect_bad(BASE_CFG "gear_map=1:PARKX,2:R,3:N,4:D", "bad gear_map", "gear_map 1:PARKX rejected (trailing junk)");
    char err[192];
    car_profile_t p;
    check(load_cfg(BASE_CFG "gear_map=1:PARK,2:REVERSE,3:NEUTRAL,4:DRIVE", &p, err, sizeof(err)) && p.valid &&
              p.gear_count == 4 && car_profile_gear(&p, 1) == CAN_GEAR_P && car_profile_gear(&p, 2) == CAN_GEAR_R &&
              car_profile_gear(&p, 3) == CAN_GEAR_N && car_profile_gear(&p, 4) == CAN_GEAR_D,
          "gear_map full words PARK/REVERSE/NEUTRAL/DRIVE still accepted");
}

static void test_numeric_config_strictness(void)
{
    printf("P2-3/P2-4 steering *_ok and numeric config strictness\n");
    expect_bad(BASE_CFG "steering_validity_ok=010", "bad steering_validity_ok",
               "steering_validity_ok=010 rejected (base-10, not octal 8)");
    expect_bad(BASE_CFG "steering_status_ok=1x", "bad steering_status_ok",
               "steering_status_ok=1x rejected (trailing junk)");
    expect_bad(BASE_CFG "bitrate_kbps=500x", "bitrate_kbps", "bitrate_kbps=500x rejected (trailing junk)");
    expect_bad(BASE_CFG "wheelbase_m=2.875junk", "bad wheelbase_m", "wheelbase_m=2.875junk rejected (trailing junk)");
    expect_bad(BASE_CFG "steer_ratio=12.0junk", "bad steer_ratio", "steer_ratio=12.0junk rejected (trailing junk)");
    expect_bad(BASE_CFG "bridge_key=0x123Z", "bad bridge_key", "bridge_key=0x123Z rejected (trailing junk)");
    char err[192];
    car_profile_t p;
    check(load_cfg(BASE_CFG "gear_map=1:P,2:R,3:N,4:D\nbridge_key=305419896", &p, err, sizeof(err)) && p.valid &&
              p.bridge_key == 0x12345678u,
          "bridge_key decimal 305419896 accepted as 0x12345678");
}

int main(void)
{
    test_lowercase_sna();
    test_val18();
    test_gearmap_strictness();
    test_numeric_config_strictness();
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
