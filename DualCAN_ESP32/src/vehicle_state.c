#include "vehicle_state.h"

#include <math.h>
#include <string.h>

void vehicle_state_init(vehicle_state_t *s, const signal_def_t *defs, int n_defs, int idx_speed, int idx_gear,
                        int idx_steer, int idx_steer_validity, int idx_steer_status)
{
    memset(s, 0, sizeof(*s));
    s->defs = defs;
    s->n_defs = n_defs > VS_MAX_SIGNALS ? VS_MAX_SIGNALS : n_defs;
    s->idx_speed = idx_speed;
    s->idx_gear = idx_gear;
    s->idx_steer = idx_steer;
    s->idx_steer_validity = idx_steer_validity;
    s->idx_steer_status = idx_steer_status;
}

void vehicle_state_on_frame(vehicle_state_t *s, int bus, uint32_t id, const uint8_t *data, uint8_t dlc,
                            uint32_t now_ms)
{
    if (!s || !data || bus < 0 || bus > 1 || dlc > 8 || id > 0x7FFu)
        return;
    s->last_frame_ms[bus] = now_ms;
    s->frames[bus]++;
    for (int i = 0; i < s->n_defs; i++)
    {
        const signal_def_t *d = &s->defs[i];
        if (d->msg_id != id || (d->bus >= 0 && d->bus != bus))
            continue;
        double v;
        if (!signal_decode(d, data, dlc, &v))
            continue;
        s->have[i] = true;
        s->value[i] = v;
        s->at_ms[i] = now_ms;
        s->decoded[i]++;
    }
}

static bool fresh(const vehicle_state_t *s, int idx, uint32_t now_ms, double *v)
{
    if (idx < 0 || idx >= s->n_defs || !s->have[idx])
        return false;
    if ((uint32_t)(now_ms - s->at_ms[idx]) > VS_SIGNAL_STALE_MS)
        return false;
    if (v)
        *v = s->value[idx];
    return true;
}

void vehicle_state_build_report(const vehicle_state_t *s, uint32_t now_ms, can_bridge_report_t *out)
{
    memset(out, 0, sizeof(*out));
    out->version = CAN_REPORT_VERSION;
    out->seq = now_ms;
    out->uptime_ms = now_ms;

    const bool b0 = s->last_frame_ms[0] != 0 && (uint32_t)(now_ms - s->last_frame_ms[0]) <= VS_BUS_ALIVE_MS;
    const bool b1 = s->last_frame_ms[1] != 0 && (uint32_t)(now_ms - s->last_frame_ms[1]) <= VS_BUS_ALIVE_MS;
    const bool awake =
        (s->last_frame_ms[0] != 0 && (uint32_t)(now_ms - s->last_frame_ms[0]) <= VS_AWAKE_MS) ||
        (s->last_frame_ms[1] != 0 && (uint32_t)(now_ms - s->last_frame_ms[1]) <= VS_AWAKE_MS);
    if (b0)
        out->flags |= CAN_REPORT_FLAG_BUS0_ALIVE;
    if (b1)
        out->flags |= CAN_REPORT_FLAG_BUS1_ALIVE;
    if (awake)
        out->flags |= CAN_REPORT_FLAG_AWAKE;

    double v;
    if (fresh(s, s->idx_speed, now_ms, &v) && v >= 0.0 && v <= 300.0)
    {
        out->flags |= CAN_REPORT_FLAG_SPEED_VALID;
        const double ms10 = (v / 3.6) * 100.0; // km/h -> 0.01 m/s
        out->speed_ms10 = (uint16_t)lround(ms10 > 65535.0 ? 65535.0 : ms10);
    }

    if (fresh(s, s->idx_gear, now_ms, &v))
    {
        const long g = lround(v);
        if (g >= CAN_GEAR_P && g <= CAN_GEAR_D)
        {
            out->flags |= CAN_REPORT_FLAG_GEAR_VALID;
            out->gear = (uint8_t)g;
        }
    }

    double sv, vv, st;
    if (fresh(s, s->idx_steer, now_ms, &sv) && fresh(s, s->idx_steer_validity, now_ms, &vv) &&
        fresh(s, s->idx_steer_status, now_ms, &st) && lround(vv) == 1 && lround(st) == 0)
    {
        out->flags |= CAN_REPORT_FLAG_STEER_VALID;
        const double deg10 = sv * 10.0;
        out->steer_deg10 = (int16_t)lround(fmax(-32768.0, fmin(32767.0, deg10)));
    }
}
