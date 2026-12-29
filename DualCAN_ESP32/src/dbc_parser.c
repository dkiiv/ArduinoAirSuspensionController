#include "dbc_parser.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int find_wanted(const char *name, const char *const *names, int n)
{
    for (int i = 0; i < n; i++)
    {
        if (names[i] && strcmp(names[i], name) == 0)
            return i;
    }
    return -1;
}

// Parse the value pairs of a VAL_ line (after the signal name):  1 "DI_GEAR_P" 0 "INVALID" ;
// Returns 0 on success, -1 when the signal's VAL_ table exceeds DBC_VAL_MAX (explicit error
// instead of silently dropping entries past the cap).
static int parse_val_pairs(char *p, dbc_signal_t *sig)
{
    while (*p)
    {
        while (*p && isspace((unsigned char)*p))
            p++;
        if (!*p || *p == ';')
            break;
        char *end = NULL;
        long long v = strtoll(p, &end, 10);
        if (end == p)
            break;
        p = end;
        while (*p && isspace((unsigned char)*p))
            p++;
        if (*p != '"')
            break;
        p++;
        char *q = strchr(p, '"');
        if (!q)
            break;
        const char *text_start = p;
        size_t len = (size_t)(q - p);
        if (len >= DBC_VAL_TEXT_MAX)
            len = DBC_VAL_TEXT_MAX - 1;
        char text[DBC_VAL_TEXT_MAX];
        memcpy(text, p, len);
        text[len] = '\0';
        p = q + 1;

        // DBC VAL_ raw values can be negative (e.g. -1 "SNA" on a signed signal). Normalise to the
        // signal's raw bit width so it compares against extracted (unsigned) raw values.
        uint64_t raw;
        if (v < 0 && sig->bit_len > 0 && sig->bit_len < 64)
            raw = (uint64_t)v & ((1ULL << sig->bit_len) - 1ULL);
        else
            raw = (uint64_t)v;

        { // search the untruncated text, case-insensitively: "sna"/"Sna" mark SNA just like "SNA"
            bool sna = false;
            for (const char *z = text_start; z + 3 <= q; z++)
                if (toupper((unsigned char)z[0]) == 'S' && toupper((unsigned char)z[1]) == 'N' &&
                    toupper((unsigned char)z[2]) == 'A') { sna = true; break; }
            // First SNA wins: a signal with two SNA texts must keep rejecting the
            // first raw value, not silently drop it for the later one.
            if (sna && sig->sna_raw == SIGNAL_NO_SNA)
                sig->sna_raw = raw;
        }
        if (sig->val_count >= DBC_VAL_MAX)
            return -1; // caller reports the cap; never silently truncate the VAL_ table
        sig->val_raw[sig->val_count] = raw;
        strncpy(sig->val_text[sig->val_count], text, DBC_VAL_TEXT_MAX - 1);
        sig->val_text[sig->val_count][DBC_VAL_TEXT_MAX - 1] = '\0';
        sig->val_count++;
    }
    return 0;
}

int dbc_lookup_signals(const char *path, const char *const *names, int n, dbc_signal_t *out, char *err,
                       size_t errlen)
{
    if (err && errlen)
        err[0] = '\0';
    if (n < 0 || n > 16)
    {
        if (err && errlen)
            snprintf(err, errlen, "bad signal count");
        return -1;
    }
    FILE *f = fopen(path, "r");
    if (!f)
    {
        if (err && errlen)
            snprintf(err, errlen, "cannot open %s", path);
        return -1;
    }

    memset(out, 0, sizeof(*out) * (size_t)n);
    for (int i = 0; i < n; i++)
        out[i].sna_raw = SIGNAL_NO_SNA;

    char line[1024];

    // Two passes: pass 0 collects BO_/SG_ definitions, pass 1 rewinds and applies VAL_ tables after
    // every wanted signal is known (a valid DBC may put VAL_ lines before the SG_ definitions).
    for (int pass = 0; pass < 2; pass++)
    {
        if (pass == 1)
        {
            rewind(f);
            clearerr(f);
        }
        uint32_t cur_msg_id = 0;
        uint8_t cur_dlc = 0;
        bool in_msg = false;
        while (fgets(line, sizeof(line), f))
        {
            bool cut = !strchr(line, '\n') && !feof(f);
            if (cut)
            {
                int c;
                while ((c = fgetc(f)) != EOF && c != '\n')
                    ;
            }
            if (pass == 0)
            {
                // DBC keywords start in column 0 (SG_ lines are indented)
                if (strncmp(line, "BO_", 3) == 0 && isspace((unsigned char)line[3]))
                {
                    unsigned id = 0, dlc = 0;
                    char mname[96] = {0};
                    if (sscanf(line, "BO_ %u %95[^:]: %u", &id, mname, &dlc) == 3)
                    {
                        if (id > 0x7FFu || dlc > 8)
                        {
                            in_msg = false; // extended-id or malformed message: ignore its signals
                        }
                        else
                        {
                            cur_msg_id = id;
                            cur_dlc = (uint8_t)dlc;
                            in_msg = true;
                        }
                    }
                    else
                    {
                        in_msg = false;
                    }
                }
                else if (strncmp(line, " SG_ ", 5) == 0 || strncmp(line, "SG_ ", 4) == 0)
                {
                    if (!in_msg)
                        continue;
                    const char *sp = strstr(line, "SG_ ");
                    char name[DBC_NAME_MAX] = {0};
                    unsigned start = 0, len = 0;
                    char order = '1', sign = '+';
                    double scale = 1, offset = 0, mn = 0, mx = 0;
                    // Reject multiplexed signals: the token after the name is m<N> or M, not ':'
                    char rest[256] = {0};
                    int got = sscanf(sp, "SG_ %63s : %u|%u@%c%c (%lf,%lf) [%lf|%lf] %255s", name, &start, &len,
                                     &order, &sign, &scale, &offset, &mn, &mx, rest);
                    if (got < 9)
                        continue;
                    if (len == 0 || len > 32 || start > 63)
                        continue;
                    const bool be = (order == '0');
                    if (!(order == '0' || order == '1') || !(sign == '-' || sign == '+'))
                        continue;
                    if (!be && start + len > (unsigned)cur_dlc * 8)
                        continue; // Intel signal does not fit in the declared DLC (linear bit range)
                    if (be)
                    {
                        // Motorola sawtooth: start is the MSB and the walk may leave the linear 64-bit
                        // bound (e.g. 55|16@0 occupies bytes 6-7). Validate every walked bit fits the DLC.
                        unsigned bp = start;
                        bool fits = true;
                        for (unsigned i = 0; i < len; i++)
                        {
                            if (bp >= (unsigned)cur_dlc * 8)
                            {
                                fits = false;
                                break;
                            }
                            if ((bp & 7u) == 0)
                                bp += 15;
                            else
                                bp -= 1;
                        }
                        if (!fits)
                            continue; // Motorola signal does not fit in the declared DLC
                    }
                    int idx = find_wanted(name, names, n);
                    if (idx < 0)
                        continue;
                    dbc_signal_t *sig = &out[idx];
                    if (sig->found)
                        continue; // first matching definition wins
                    sig->found = true;
                    strncpy(sig->name, name, DBC_NAME_MAX - 1);
                    sig->msg_id = cur_msg_id;
                    sig->dlc = cur_dlc;
                    sig->start_bit = (uint8_t)start;
                    sig->bit_len = (uint8_t)len;
                    sig->big_endian = (order == '0') ? 1 : 0;
                    sig->is_signed = (sign == '-') ? 1 : 0;
                    sig->scale = scale;
                    sig->offset = offset;
                    sig->dbc_min = mn;
                    sig->dbc_max = mx;
                }
                // All other lines (VERSION, NS_, CM_, BA_, VAL_, ...) are ignored in pass 0.
                continue;
            }

            if (strncmp(line, "VAL_ ", 5) == 0)
            {
                char *p = line + 5;
                char *end = NULL;
                unsigned long id = strtoul(p, &end, 10);
                if (end == p)
                    continue;
                p = end;
                while (*p && isspace((unsigned char)*p))
                    p++;
                char name[DBC_NAME_MAX] = {0};
                size_t k = 0;
                while (*p && !isspace((unsigned char)*p) && k + 1 < sizeof(name))
                    name[k++] = *p++;
                name[k] = '\0';
                for (int i = 0; i < n; i++)
                {
                    if (out[i].found && out[i].msg_id == (uint32_t)id && strcmp(out[i].name, name) == 0)
                    {
                        if (cut)
                        {
                            if (err && errlen)
                                snprintf(err, errlen, "VAL_ line too long for %s", name);
                            fclose(f);
                            return -1;
                        }
                        if (parse_val_pairs(p, &out[i]) != 0)
                        {
                            if (err && errlen)
                                snprintf(err, errlen, "VAL_ table for %s exceeds DBC_VAL_MAX (%d) entries", name,
                                         DBC_VAL_MAX);
                            fclose(f);
                            return -1;
                        }
                        break;
                    }
                }
            }
        }
    }
    fclose(f);

    int found = 0;
    for (int i = 0; i < n; i++)
        found += out[i].found ? 1 : 0;
    return found;
}
