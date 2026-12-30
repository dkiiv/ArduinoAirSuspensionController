#pragma once
#include <stdint.h>

// Wrap-safe compressor freeze window (millis() wraps at 2^32); 0xFFFFFFFF is the
// manual-disable sentinel: always frozen, never shortened or overwritten by a pause.
static const uint32_t COMPRESSOR_FREEZE_DISABLED = 0xFFFFFFFFUL;

static inline bool compressorFreezeActive(uint32_t now, uint32_t pauseUntil)
{
    if (pauseUntil == COMPRESSOR_FREEZE_DISABLED)
        return true;
    if (pauseUntil == 0)
        return false; // unset deadline must not look future past 2^31
    return (int32_t)(pauseUntil - now) > 0;
}

static inline uint32_t compressorExtendFreeze(uint32_t now, uint32_t pauseUntil, uint32_t ms)
{
    if (pauseUntil == COMPRESSOR_FREEZE_DISABLED)
        return pauseUntil;
    if (pauseUntil != 0 && (int32_t)(pauseUntil - now) >= (int32_t)ms)
        return pauseUntil;
    return now + ms;
}
