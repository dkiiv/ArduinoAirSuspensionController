#include "vehicle_state.h"

#include <math.h>
#include <string.h>

#define PI_D 3.14159265358979323846

void vehicle_state_init(vehicle_state_t *s, const car_profile_t *prof)
{
    memset(s, 0, sizeof(*s));
    s->prof = prof;
}

void vehicle_state_on_frame(vehicle_state_t *s, int bus, uint32_t id, const uint8_t *data, uint8_t dlc,
                            uint32_t now_ms)
{
    if (!s || !data || bus < 0 || bus > 1 || dlc > 8 || id > 0x7FFu)
        return;
    s->last_frame_ms[bus] = now_ms;
    s->frames[bus]++;
    const car_profile_t *p = s->prof;
    if (!p || !p->valid)
        return;
    for (int i = 0; i < CP_SIG_COUNT; i++)
    {
        const signal_def_t *d = &p->defs[i];
        if (d->msg_id == 0xFFFFFFFFu || d->msg_id != id || (d->bus >= 0 && d->bus != bus))
            continue;
        double v;
        uint64_t raw = 0;
        if (dlc < d->msg_dlc)
        {
            // A frame shorter than the DBC message DLC is a truncated message even when the signal's
            // own bits happen to fit; invalidate it now rather than decode a partial frame.
            s->have[i] = false;
            continue;
        }
        if (!signal_decode_ex(d, data, dlc, &v, &raw))
        {
            // This frame is for the message carrying the signal, but the signal itself is SNA,
            // out of range or truncated: invalidate it now rather than keep the previous sample.
            s->have[i] = false;
            continue;
        }
        s->have[i] = true;
        s->value[i] = v;
        s->raw[i] = raw;
        s->at_ms[i] = now_ms;
        s->decoded[i]++;
    }
}

static bool fresh(const vehicle_state_t *s, int idx, uint32_t now_ms, double *v)
{
    if (idx < 0 || idx >= CP_SIG_COUNT || !s->have[idx])
        return false;
    if ((uint32_t)(now_ms - s->at_ms[idx]) > VS_SIGNAL_STALE_MS)
        return false;
    if (v)
        *v = s->value[idx];
    return true;
}

static uint16_t age_clamp(uint32_t age)
{
    return age > 65000u ? 65000u : (uint16_t)age;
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

    const car_profile_t *p = s->prof;
    if (!p || !p->valid)
        return;

    uint32_t maxAge = 0;

    bool have_speed = false, have_steer = false;
    double speed_ms = 0.0, steer_deg = 0.0;

    double v;
    if (fresh(s, p->idx_speed, now_ms, &v) && v * (double)p->speed_to_ms >= -0.14)
    {
        const double ms = fmax(0.0, v * (double)p->speed_to_ms); // small negative noise / reverse -> 0
        if (ms >= 0.0 && ms <= 150.0)
        {
            out->flags |= CAN_REPORT_FLAG_SPEED_VALID;
            const double ms10 = ms * 100.0;
            out->speed_ms10 = (uint16_t)lround(ms10 > 65535.0 ? 65535.0 : ms10);
            have_speed = true;
            speed_ms = ms;
            const uint32_t a = now_ms - s->at_ms[p->idx_speed];
            if (a > maxAge)
                maxAge = a;
        }
    }

    if (fresh(s, p->idx_gear, now_ms, &v))
    {
        const uint8_t g = car_profile_gear_raw(p, s->raw[p->idx_gear]);
        if (g != 0)
        {
            out->flags |= CAN_REPORT_FLAG_GEAR_VALID;
            out->gear = g;
            const uint32_t a = now_ms - s->at_ms[p->idx_gear];
            if (a > maxAge)
                maxAge = a;
        }
    }

    if (fresh(s, p->idx_steer, now_ms, &v))
    {
        bool ok = true;
        double gate;
        if (p->has_steer_validity)
            ok = ok && fresh(s, p->idx_steer_validity, now_ms, &gate) &&
                 lround(gate) == (long)p->steer_validity_ok;
        if (ok && p->has_steer_status)
            ok = ok && fresh(s, p->idx_steer_status, now_ms, &gate) && lround(gate) == (long)p->steer_status_ok;
        if (ok)
        {
            out->flags |= CAN_REPORT_FLAG_STEER_VALID;
            const double deg10 = v * 10.0;
            out->steer_deg10 = (int16_t)lround(fmax(-32768.0, fmin(32767.0, deg10)));
            have_steer = true;
            steer_deg = v;
            const uint32_t a = now_ms - s->at_ms[p->idx_steer];
            if (a > maxAge)
                maxAge = a;
            if (p->has_steer_validity)
            {
                const uint32_t av = now_ms - s->at_ms[p->idx_steer_validity];
                if (av > maxAge)
                    maxAge = av;
            }
            if (p->has_steer_status)
            {
                const uint32_t as = now_ms - s->at_ms[p->idx_steer_status];
                if (as > maxAge)
                    maxAge = as;
            }
        }
    }

    // Lateral acceleration from the kinematic bicycle model: a = v^2 * tan(road wheel angle) / wheelbase,
    // road wheel angle = steering wheel angle / steer ratio. Advisory/expected value, not a tire model.
    if (have_speed && have_steer && p->wheelbase_m > 0.1f && p->steer_ratio > 0.5f)
    {
        const double road_deg = steer_deg / (double)p->steer_ratio;
        const double a = speed_ms * speed_ms * tan(road_deg * PI_D / 180.0) / (double)p->wheelbase_m;
        if (isfinite(a))
        {
            out->flags |= CAN_REPORT_FLAG_LAT_ACCEL_VALID;
            const double a100 = fmax(-32767.0, fmin(32767.0, a * 100.0));
            out->lat_accel_ms2 = (int16_t)lround(a100);
        }
    }

    out->sample_age_ms = age_clamp(maxAge);
}
