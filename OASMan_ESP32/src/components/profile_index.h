#pragma once

// Bounds-safe profile index helpers (pure, host-testable). Profile arrays are fixed
// MAX_PROFILE_COUNT entries; baseProfile can arrive from BLE or corrupt NVS.
#include <stdbool.h>

static inline bool profileIndexValid(long long idx, int count)
{
    return idx >= 0 && idx < count;
}

static inline int profileIndexSanitized(long long idx, int count, int fallback)
{
    if (profileIndexValid(idx, count))
        return (int)idx;
    if (profileIndexValid(fallback, count))
        return fallback;
    return 0;
}
