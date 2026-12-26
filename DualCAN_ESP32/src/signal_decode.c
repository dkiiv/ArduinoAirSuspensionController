#include "signal_decode.h"

#include <math.h>
#include <stddef.h>

static inline bool bit_at(const uint8_t *data, int bitpos)
{
    return (data[bitpos >> 3] >> (bitpos & 7)) & 1u;
}

bool signal_bit_extract(const uint8_t *data, uint8_t dlc, uint8_t start_bit, uint8_t bit_len, bool big_endian,
                        uint64_t *raw_out)
{
    if (!data || !raw_out || bit_len == 0 || bit_len > 32 || dlc > 8)
        return false;

    uint64_t result = 0;
    if (!big_endian)
    {
        if ((int)start_bit + (int)bit_len > (int)dlc * 8)
            return false;
        for (int i = 0; i < bit_len; i++)
        {
            if (bit_at(data, start_bit + i))
                result |= 1ULL << i;
        }
    }
    else
    {
        // DBC Motorola: start_bit is the MSB. Walk toward the LSB, jumping from bit 0 of a byte to
        // bit 7 of the next byte (the sawtooth order of big-endian bytes).
        int bp = start_bit;
        for (int i = 0; i < bit_len; i++)
        {
            if (bp < 0 || bp >= (int)dlc * 8)
                return false;
            result = (result << 1) | (bit_at(data, bp) ? 1u : 0u);
            if ((bp & 7) == 0)
                bp += 15;
            else
                bp -= 1;
        }
    }
    *raw_out = result;
    return true;
}

double signal_raw_to_phys(const signal_def_t *def, uint64_t raw)
{
    double v;
    if (def->is_signed && def->bit_len > 0 && def->bit_len < 64)
    {
        const uint64_t sign = 1ULL << (def->bit_len - 1);
        if (raw & sign)
            v = (double)(int64_t)(raw | ~((sign << 1) - 1ULL));
        else
            v = (double)raw;
    }
    else
    {
        v = (double)raw;
    }
    return v * def->scale + def->offset;
}

bool signal_decode_ex(const signal_def_t *def, const uint8_t *data, uint8_t dlc, double *phys_out,
                      uint64_t *raw_out)
{
    uint64_t raw;
    if (!def || !phys_out)
        return false;
    if (!signal_bit_extract(data, dlc, def->start_bit, def->bit_len, def->big_endian != 0, &raw))
        return false;
    if (def->sna_raw != SIGNAL_NO_SNA && raw == def->sna_raw)
        return false;
    const double v = signal_raw_to_phys(def, raw);
    if (!isfinite(v))
        return false;
    if (def->min_phys < def->max_phys && (v < def->min_phys - 1e-9 || v > def->max_phys + 1e-9))
        return false;
    *phys_out = v;
    if (raw_out)
        *raw_out = raw;
    return true;
}

bool signal_decode(const signal_def_t *def, const uint8_t *data, uint8_t dlc, double *phys_out)
{
    return signal_decode_ex(def, data, dlc, phys_out, NULL);
}
