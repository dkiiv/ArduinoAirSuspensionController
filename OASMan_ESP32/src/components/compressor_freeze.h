#pragma once
#include <stdint.h>

// Wrap-safe compressor freeze-window helpers (millis() is a 32-bit unsigned counter on ESP32).
// pauseUntil == COMPRESSOR_FREEZE_DISABLED (ULONG_MAX on ESP32) is the manual-disable sentinel:
// it is always frozen and can never be shortened or overwritten by a timed pause.
static const uint32_t COMPRESSOR_FREEZE_DISABLED = 0xFFFFFFFFUL;

static inline bool compressorFreezeActive(uint32_t now, uint32_t pauseUntil)
{
    if (pauseUntil == COMPRESSOR_FREEZE_DISABLED)
        return true; // manual disable stays frozen regardless of millis() wrap
    if (pauseUntil == 0)
        return false; // no deadline set
    return (int32_t)(pauseUntil - now) > 0; // wrap-safe signed deadline comparison
}

static inline uint32_t compressorExtendFreeze(uint32_t now, uint32_t pauseUntil, uint32_t ms)
{
    if (pauseUntil == COMPRESSOR_FREEZE_DISABLED)
        return pauseUntil; // manual disable sentinel: never replace with a finite pause
    if (pauseUntil != 0 && (int32_t)(pauseUntil - now) >= (int32_t)ms)
        return pauseUntil; // existing pause is already at least as long
    return now + ms;
}
