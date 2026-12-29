#include "car_profile.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "dbc_parser.h"

typedef struct
{
    bool set;
    char name[DBC_NAME_MAX];
    int bus;
} sig_cfg_t;

static char *trim(char *s)
{
    while (*s && isspace((unsigned char)*s))
        s++;
    char *e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1]))
        *--e = '\0';
    return s;
}

static bool parse_sig(const char *val, sig_cfg_t *out)
{
    memset(out, 0, sizeof(*out));
    char buf[128];
    strncpy(buf, val, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    char *comma = strchr(buf, ',');
    int bus = -1;
    if (comma)
    {
        *comma = '\0';
        char *b = trim(comma + 1);
        if (strcmp(b, "0") == 0)
            bus = 0;
        else if (strcmp(b, "1") == 0)
            bus = 1;
        else if (strcasecmp(b, "any") == 0 || strcmp(b, "-1") == 0)
            bus = -1;
        else
            return false;
    }
    char *n = trim(buf);
    if (!*n || strlen(n) >= DBC_NAME_MAX)
        return false;
    strncpy(out->name, n, DBC_NAME_MAX - 1);
    out->bus = bus;
    out->set = true;
    return true;
}

static void upper_str(char *s)
{
    for (; *s; s++)
        *s = (char)toupper((unsigned char)*s);
}

// Whole-token decimal integer: digits only (no sign, no hex/octal prefix, no trailing junk).
// A leading zero on a multi-digit token is rejected, mirroring gear_map's octal trap.
static bool parse_u32_decimal(const char *s, uint32_t *out)
{
    if (!s || !*s || *s == '-' || *s == '+')
        return false;
    if (s[0] == '0' && s[1] != '\0')
        return false;
    for (const char *c = s; *c; c++)
        if (!isdigit((unsigned char)*c))
            return false;
    errno = 0;
    char *end = NULL;
    unsigned long long v = strtoull(s, &end, 10);
    if (!end || *end != '\0' || errno == ERANGE || v > 0xFFFFFFFFULL)
        return false;
    *out = (uint32_t)v;
    return true;
}

// Whole-token decimal float: optional sign, digits with optional fraction (or .digits),
// optional exponent. Rejects hex floats, inf/nan and trailing junk that atof() would accept.
static bool parse_double_whole(const char *s, double *out)
{
    if (!s || !*s)
        return false;
    const char *c = s;
    if (*c == '+' || *c == '-')
        c++;
    bool digits = false;
    while (isdigit((unsigned char)*c)) { c++; digits = true; }
    if (*c == '.')
    {
        c++;
        while (isdigit((unsigned char)*c)) { c++; digits = true; }
    }
    if (!digits)
        return false;
    if (*c == 'e' || *c == 'E')
    {
        c++;
        if (*c == '+' || *c == '-')
            c++;
        bool edigits = false;
        while (isdigit((unsigned char)*c)) { c++; edigits = true; }
        if (!edigits)
            return false;
    }
    if (*c != '\0')
        return false;
    errno = 0;
    char *end = NULL;
    double v = strtod(s, &end);
    if (!end || *end != '\0' || errno == ERANGE || !isfinite(v))
        return false;
    *out = v;
    return true;
}

// bridge_key: 0x/0X hex digits or plain decimal digits, whole token only, <= UINT32_MAX.
// Preserves the shipped hex form (0x12345678, 0x00000000); rejects 0x123Z and octal traps.
static bool parse_bridge_key(const char *s, uint32_t *out)
{
    if (!s || !*s || *s == '-' || *s == '+')
        return false;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
    {
        if (!s[2])
            return false;
        for (const char *c = s + 2; *c; c++)
            if (!isxdigit((unsigned char)*c))
                return false;
        errno = 0;
        char *end = NULL;
        unsigned long long v = strtoull(s, &end, 16);
        if (!end || *end != '\0' || errno == ERANGE || v > 0xFFFFFFFFULL)
            return false;
        *out = (uint32_t)v;
        return true;
    }
    return parse_u32_decimal(s, out);
}

// gear_map letter: exactly one letter or the full word (case-insensitive). Trailing junk
// such as "PX" or "PARKX" is rejected instead of matching on the first character only.
static uint8_t gear_code_from_map_token(const char *g)
{
    if (!g || !*g)
        return 0;
    if (strcasecmp(g, "P") == 0 || strcasecmp(g, "PARK") == 0)
        return CAN_GEAR_P;
    if (strcasecmp(g, "R") == 0 || strcasecmp(g, "REVERSE") == 0)
        return CAN_GEAR_R;
    if (strcasecmp(g, "N") == 0 || strcasecmp(g, "NEUTRAL") == 0)
        return CAN_GEAR_N;
    if (strcasecmp(g, "D") == 0 || strcasecmp(g, "DRIVE") == 0)
        return CAN_GEAR_D;
    return 0;
}

// P/R/N/D from a DBC value text such as "DI_GEAR_P" or plain "P"; 0 when it is not a gear position.
static uint8_t gear_code_from_text(const char *text)
{
    if (strlen(text) >= DBC_VAL_TEXT_MAX - 1)
        return 0; // possibly truncated: never guess a gear from it
    char u[DBC_VAL_TEXT_MAX];
    strncpy(u, text, sizeof(u) - 1);
    u[sizeof(u) - 1] = '\0';
    upper_str(u);
    if (strstr(u, "SNA") || strstr(u, "INVALID") || strstr(u, "UNKNOWN"))
        return 0;
    const size_t n = strlen(u);
    if (n == 0)
        return 0;
    char last = (n == 1) ? u[0] : 0; // only a single letter or the explicit words/suffixes below
    if (strcmp(u, "PARK") == 0 || (n >= 2 && strcmp(u + n - 2, "_P") == 0))
        last = 'P';
    else if (strcmp(u, "REVERSE") == 0 || (n >= 2 && strcmp(u + n - 2, "_R") == 0))
        last = 'R';
    else if (strcmp(u, "NEUTRAL") == 0 || (n >= 2 && strcmp(u + n - 2, "_N") == 0))
        last = 'N';
    else if (strcmp(u, "DRIVE") == 0 || (n >= 2 && strcmp(u + n - 2, "_D") == 0))
        last = 'D';
    switch (last)
    {
    case 'P':
        return CAN_GEAR_P;
    case 'R':
        return CAN_GEAR_R;
    case 'N':
        return CAN_GEAR_N;
    case 'D':
        return CAN_GEAR_D;
    default:
        return 0;
    }
}

static bool parse_gear_map(const char *val, car_profile_t *p)
{
    char buf[128];
    strncpy(buf, val, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    for (char *tok = strtok(buf, ","); tok; tok = strtok(NULL, ","))
    {
        char *colon = strchr(tok, ':');
        if (!colon)
            return false;
        *colon = '\0';
        char *r = trim(tok);
        char *g = trim(colon + 1);
        char *end = NULL;
        errno = 0;
        // Base 10 only, whole token only: base 0 would read "08" as 0 (octal) and
        // silently truncate "1x" to 1; strtoull would also wrap a leading '-'.
        // A leading zero on a multi-digit token is rejected for the same reason.
        if (!*r || *r == '-' || (r[0] == '0' && r[1] != '\0'))
            return false;
        unsigned long long raw = strtoull(r, &end, 10);
        if (end == r || !end || *end != '\0' || errno == ERANGE || !g || !*g)
            return false;
        uint8_t code = gear_code_from_map_token(g);
        if (code == 0)
            return false;
        // Reject >CP_MAX_GEAR entries and duplicate raw values explicitly instead of
        // silently truncating / keeping the first occurrence.
        if (p->gear_count >= CP_MAX_GEAR)
            return false;
        for (int i = 0; i < p->gear_count; i++)
            if (p->gear_raw[i] == (uint64_t)raw)
                return false;
        p->gear_raw[p->gear_count] = (uint64_t)raw;
        p->gear_code[p->gear_count] = code;
        p->gear_count++;
    }
    return p->gear_count > 0;
}

bool car_profile_load(car_profile_t *p, const char *dir, char *err, size_t errlen)
{
    memset(p, 0, sizeof(*p));
    for (int i = 0; i < CP_SIG_COUNT; i++)
        p->defs[i].msg_id = 0xFFFFFFFFu;
    p->idx_speed = p->idx_gear = p->idx_steer = p->idx_steer_validity = p->idx_steer_status = -1;
    p->bitrate_kbps = 500;
    p->speed_to_ms = 1.0f / 3.6f;
    p->bridge_key = CAN_BRIDGE_AUTH_KEY;
    p->steer_validity_ok = 1;
    p->steer_status_ok = 0;

    char path[256];
    snprintf(path, sizeof(path), "%s/profile.cfg", dir);
    FILE *f = fopen(path, "r");
    if (!f)
    {
        if (err && errlen)
            snprintf(err, errlen, "cannot open %s", path);
        return false;
    }

    sig_cfg_t speed = {0}, gear = {0}, steer = {0}, sval = {0}, sstat = {0};
    char speed_unit[8] = "kph";
    char gear_map[128] = "";
    bool have_gear_map = false;
    char line[512];
    while (fgets(line, sizeof(line), f))
    {
        if (!strchr(line, '\n') && !feof(f))
        {
            int c; // drop the rest of an over-long line so it is never parsed as a new line
            while ((c = fgetc(f)) != EOF && c != '\n')
                ;
            if (line[0] != '#')
            {
                if (err && errlen)
                    snprintf(err, errlen, "profile.cfg line too long");
                fclose(f);
                return false;
            }
        }
        char *hash = strchr(line, '#');
        if (hash)
            *hash = '\0';
        char *eq = strchr(line, '=');
        if (!eq)
            continue;
        *eq = '\0';
        char *k = trim(line);
        char *v = trim(eq + 1);
        if (!*k || !*v)
            continue;
        if (strcmp(k, "dbc") == 0)
        {
            strncpy(p->dbc_file, v, CP_STR_LEN - 1);
        }
        else if (strcmp(k, "bitrate_kbps") == 0)
        {
            uint32_t b = 0;
            if (!parse_u32_decimal(v, &b) || (b != 125 && b != 250 && b != 500 && b != 1000))
            {
                if (err && errlen)
                    snprintf(err, errlen, "bitrate_kbps must be 125, 250, 500 or 1000");
                fclose(f);
                return false;
            }
            p->bitrate_kbps = b;
        }
        else if (strcmp(k, "speed") == 0)
        {
            if (!parse_sig(v, &speed))
            {
                if (err && errlen)
                    snprintf(err, errlen, "bad speed= line");
                fclose(f);
                return false;
            }
        }
        else if (strcmp(k, "gear") == 0)
        {
            if (!parse_sig(v, &gear))
            {
                if (err && errlen)
                    snprintf(err, errlen, "bad gear= line");
                fclose(f);
                return false;
            }
        }
        else if (strcmp(k, "steering") == 0)
        {
            if (!parse_sig(v, &steer))
            {
                if (err && errlen)
                    snprintf(err, errlen, "bad steering= line");
                fclose(f);
                return false;
            }
        }
        else if (strcmp(k, "steering_validity") == 0)
        {
            if (!parse_sig(v, &sval))
            {
                if (err && errlen)
                    snprintf(err, errlen, "bad steering_validity= line");
                fclose(f);
                return false;
            }
        }
        else if (strcmp(k, "steering_status") == 0)
        {
            if (!parse_sig(v, &sstat))
            {
                if (err && errlen)
                    snprintf(err, errlen, "bad steering_status= line");
                fclose(f);
                return false;
            }
        }
        else if (strcmp(k, "speed_unit") == 0)
        {
            strncpy(speed_unit, v, sizeof(speed_unit) - 1);
        }
        else if (strcmp(k, "gear_map") == 0)
        {
            strncpy(gear_map, v, sizeof(gear_map) - 1);
            have_gear_map = true;
        }
        else if (strcmp(k, "steering_validity_ok") == 0 || strcmp(k, "steering_status_ok") == 0)
        {
            // Base 10, whole token only (mirrors gear_map): base 0 read "010" as 8.
            uint32_t n = 0;
            if (!parse_u32_decimal(v, &n))
            {
                if (err && errlen)
                    snprintf(err, errlen, "bad %s= line", k);
                fclose(f);
                return false;
            }
            if (k[9] == 'v') p->steer_validity_ok = n; else p->steer_status_ok = n;
        }
        else if (strcmp(k, "wheelbase_m") == 0)
        {
            double d = 0;
            if (!parse_double_whole(v, &d))
            {
                if (err && errlen)
                    snprintf(err, errlen, "bad wheelbase_m= line");
                fclose(f);
                return false;
            }
            p->wheelbase_m = (float)d;
        }
        else if (strcmp(k, "steer_ratio") == 0)
        {
            double d = 0;
            if (!parse_double_whole(v, &d))
            {
                if (err && errlen)
                    snprintf(err, errlen, "bad steer_ratio= line");
                fclose(f);
                return false;
            }
            p->steer_ratio = (float)d;
        }
        else if (strcmp(k, "bridge_key") == 0)
        {
            uint32_t key = 0;
            if (!parse_bridge_key(v, &key))
            {
                if (err && errlen)
                    snprintf(err, errlen, "bad bridge_key= line");
                fclose(f);
                return false;
            }
            p->bridge_key = key;
        }
        else if (strcmp(k, "ble_name") == 0)
        {
            strncpy(p->ble_name, v, sizeof(p->ble_name) - 1);
            p->ble_name[sizeof(p->ble_name) - 1] = '\0';
        }
    }
    fclose(f);

    if (!p->dbc_file[0] || !speed.set)
    {
        if (err && errlen)
            snprintf(err, errlen, "profile.cfg needs dbc= and speed=");
        return false;
    }
    if (strcasecmp(speed_unit, "kph") == 0)
        p->speed_to_ms = 1.0f / 3.6f;
    else if (strcasecmp(speed_unit, "mph") == 0)
        p->speed_to_ms = 0.44704f;
    else if (strcasecmp(speed_unit, "ms") == 0)
        p->speed_to_ms = 1.0f;
    else
    {
        if (err && errlen)
            snprintf(err, errlen, "speed_unit must be kph, mph or ms");
        return false;
    }
    if (have_gear_map && gear.set)
    {
        if (!parse_gear_map(gear_map, p))
        {
            if (err && errlen)
                snprintf(err, errlen, "bad gear_map (use e.g. 1:P,2:R,3:N,4:D)");
            return false;
        }
    }

    // Resolve the configured signals in the DBC.
    const char *wanted[CP_SIG_COUNT];
    int slot[CP_SIG_COUNT];
    int nw = 0;
    if (speed.set)
        wanted[nw] = speed.name, slot[nw++] = CP_SPEED;
    if (gear.set)
        wanted[nw] = gear.name, slot[nw++] = CP_GEAR;
    if (steer.set)
        wanted[nw] = steer.name, slot[nw++] = CP_STEER;
    if (sval.set)
        wanted[nw] = sval.name, slot[nw++] = CP_STEER_VALIDITY;
    if (sstat.set)
        wanted[nw] = sstat.name, slot[nw++] = CP_STEER_STATUS;

    snprintf(path, sizeof(path), "%s/%s", dir, p->dbc_file);
    dbc_signal_t found[CP_SIG_COUNT];
    memset(found, 0, sizeof(found));
    int nf = dbc_lookup_signals(path, wanted, nw, found, err, errlen);
    if (nf < 0)
        return false;
    for (int i = 0; i < nw; i++)
    {
        if (!found[i].found)
        {
            if (err && errlen)
                snprintf(err, errlen, "signal %s not found in %s", wanted[i], p->dbc_file);
            return false;
        }
    }

    // Build the per-role signal definitions.
    for (int i = 0; i < nw; i++)
    {
        const int s = slot[i];
        const dbc_signal_t *fs = &found[i];
        signal_def_t *d = &p->defs[s];
        strncpy(p->names[s], fs->name, DBC_NAME_MAX - 1);
        d->name = p->names[s];
        d->bus = (s == CP_SPEED) ? speed.bus : (s == CP_GEAR) ? gear.bus : (s == CP_STEER) ? steer.bus : (s == CP_STEER_VALIDITY) ? sval.bus : sstat.bus;
        d->msg_id = fs->msg_id;
        d->msg_dlc = fs->dlc;
        d->start_bit = fs->start_bit;
        d->bit_len = fs->bit_len;
        d->big_endian = fs->big_endian;
        d->is_signed = fs->is_signed;
        d->scale = fs->scale;
        d->offset = fs->offset;
        d->sna_raw = fs->sna_raw; // SIGNAL_NO_SNA if the DBC had none

        if (s == CP_SPEED)
        {
            // Small negative values (standstill noise / reverse) are clamped to 0 in vehicle_state.c;
            // upper bound from the DBC range when sane.
            d->min_phys = -2.0;
            d->max_phys = (fs->dbc_max > 10.0 && fs->dbc_max < 1000.0) ? fs->dbc_max : 300.0;
        }
        else if (s == CP_STEER)
        {
            d->min_phys = fs->dbc_min < fs->dbc_max ? fs->dbc_min : -820.0;
            d->max_phys = fs->dbc_min < fs->dbc_max ? fs->dbc_max : 820.0;
        }
        else
        {
            d->min_phys = fs->dbc_min < fs->dbc_max ? fs->dbc_min : 0.0;
            d->max_phys = fs->dbc_min < fs->dbc_max ? fs->dbc_max : 0.0; // [0|0] = no range check
        }
    }

    p->idx_speed = CP_SPEED;
    p->idx_gear = gear.set ? CP_GEAR : -1;
    p->idx_steer = steer.set ? CP_STEER : -1;
    p->has_steer_validity = sval.set;
    p->has_steer_status = sstat.set;
    p->idx_steer_validity = sval.set ? CP_STEER_VALIDITY : -1;
    p->idx_steer_status = sstat.set ? CP_STEER_STATUS : -1;

    // Gear table: explicit gear_map wins, else derive it from the DBC VAL_ texts.
    if (gear.set && p->gear_count == 0)
    {
        const dbc_signal_t *fg = NULL;
        for (int i = 0; i < nw; i++)
            if (slot[i] == CP_GEAR)
                fg = &found[i];
        if (fg)
        {
            for (int i = 0; i < fg->val_count && p->gear_count < CP_MAX_GEAR; i++)
            {
                uint8_t code = gear_code_from_text(fg->val_text[i]);
                if (code == 0)
                    continue;
                p->gear_raw[p->gear_count] = fg->val_raw[i];
                p->gear_code[p->gear_count] = code;
                p->gear_count++;
            }
        }
        if (p->gear_count == 0)
        {
            if (err && errlen)
                snprintf(err, errlen, "no gear mapping for %s (DBC has no P/R/N/D VAL_ table; add gear_map=)",
                         gear.name);
            return false;
        }
    }

    p->valid = true;
    if (err && errlen)
        err[0] = '\0';
    return true;
}

uint8_t car_profile_gear_raw(const car_profile_t *p, uint64_t raw)
{
    if (!p || !p->valid)
        return 0;
    for (int i = 0; i < p->gear_count; i++)
    {
        if (p->gear_raw[i] == raw)
            return p->gear_code[i];
    }
    return 0;
}

uint8_t car_profile_gear(const car_profile_t *p, double decoded_gear)
{
    if (!p || !p->valid)
        return 0;
    // Convenience path for callers that only have the physical value: invert scale/offset back to
    // the raw selector value. The bridge's report path uses car_profile_gear_raw() directly.
    const signal_def_t *d = &p->defs[CP_GEAR];
    if (d->msg_id == 0xFFFFFFFFu)
        return 0;
    const double raw_d = d->scale != 0.0 ? (decoded_gear - d->offset) / d->scale : decoded_gear;
    return car_profile_gear_raw(p, (uint64_t)llround(raw_d));
}
