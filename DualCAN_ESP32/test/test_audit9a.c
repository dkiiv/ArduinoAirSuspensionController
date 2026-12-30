// Regression tests for DualCAN audit fixes P2-13, P2-14, P2-30.
// Build & run: ./run_audit9a_tests.sh (fixtures are synthesized in TMPDIR).
#define _POSIX_C_SOURCE 200809L
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "car_profile.h"

static int g_fail, g_checks;

static void check(int ok, const char *what)
{
    g_checks++;
    if (!ok)
    {
        g_fail++;
        printf("  [FAIL] %s\n", what);
    }
}

static bool put(const char *path, const char *text)
{
    FILE *f = fopen(path, "w");
    if (!f)
        return false;
    fputs(text, f);
    fclose(f);
    return true;
}

static bool load_case(const char *dbc, const char *extra, car_profile_t *p, char *err, size_t errlen)
{
    static int seq;
    char dir[256], dbc_path[512], cfg_path[512], cfg[512];
    const char *tmp = getenv("TMPDIR");
    snprintf(dir, sizeof(dir), "%s/audit9a_%ld_%d", tmp && *tmp ? tmp : "/tmp", (long)getpid(), ++seq);
    if (mkdir(dir, 0700) != 0)
        return false;
    snprintf(dbc_path, sizeof(dbc_path), "%s/x.dbc", dir);
    snprintf(cfg_path, sizeof(cfg_path), "%s/profile.cfg", dir);
    snprintf(cfg, sizeof(cfg), "dbc=x.dbc\n%s", extra);
    bool ok = put(dbc_path, dbc) && put(cfg_path, cfg) && car_profile_load(p, dir, err, errlen);
    remove(dbc_path);
    remove(cfg_path);
    rmdir(dir);
    return ok;
}

static void make_gear_dbc(char *buf, size_t n, int mapped)
{
    static const char *const names[4] = {"P", "R", "N", "D"};
    int off = snprintf(buf, n,
                       "VERSION \"\"\nNS_ :\nBS_:\nBU_: ECU\nBO_ 601 T: 8 ECU\n"
                       " SG_ Spd : 0|16@1+ (0.01,0) [0|300] \"\" ECU\n"
                       " SG_ Gear : 16|4@1+ (1,0) [0|15] \"\" ECU\nVAL_ 601 Gear");
    for (int i = 1; i <= mapped; i++)
        off += snprintf(buf + off, n - (size_t)off, " %d \"%s\"", i, names[(i - 1) % 4]);
    snprintf(buf + off, n - (size_t)off, " 0 \"INVALID\" 13 \"SNA\" ;\n");
}

int main(void)
{
    char dbc[1024], err[192] = "";
    car_profile_t p;
    make_gear_dbc(dbc, sizeof(dbc), 4);
    check(!load_case(dbc, "speed=Spd,0\nspeed_unit=ms\nspeed_units=mph\n", &p, err, sizeof(err)) &&
              strstr(err, "unknown key") != NULL && strstr(err, "speed_units") != NULL,
          "unknown key is an error naming the key");
    check(!load_case(dbc, "speed=Spd,0\nspeed_unit mph\n", &p, err, sizeof(err)) && strstr(err, "without '='") != NULL,
          "a line without '=' is an error");
    err[0] = '\0';
    check(load_case(dbc, "\n# comment=value\n  # comment\nspeed=Spd,0\nspeed_unit=ms # inline\n\n", &p, err,
                    sizeof(err)) &&
              p.valid,
          "comments and blank lines still load");
    err[0] = '\0';
    make_gear_dbc(dbc, sizeof(dbc), 8);
    check(load_case(dbc, "speed=Spd,0\nspeed_unit=ms\ngear=Gear,0\n", &p, err, sizeof(err)) && p.valid &&
              p.gear_count == 8,
          "8 mapped VAL_ gears load");
    err[0] = '\0';
    make_gear_dbc(dbc, sizeof(dbc), 9);
    check(!load_case(dbc, "speed=Spd,0\nspeed_unit=ms\ngear=Gear,0\n", &p, err, sizeof(err)) &&
              strstr(err, "gear_map=") != NULL,
          "9 mapped VAL_ gears fail naming gear_map=");
    err[0] = '\0';
    check(car_profile_load(&p, "../dbc", err, sizeof(err)) && p.valid, "shipped profile still loads");
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
