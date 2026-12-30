#pragma once

// Shared motion interlocks for the controller UI and the manifold (pure, host-testable).
// A vehicle is "moving" only when FRESH CAN evidence says so: gear known and not Park, or a
// valid speed above 0.5 mph. Missing/stale data is never treated as moving, so Manual control
// remains the CAN-failure fallback (do not gate manual valves on missing/false speed data).
#include <stdint.h>

static constexpr uint8_t MOTION_GEAR_P = 1;
static constexpr float MOTION_MOVE_MPH = 0.5f;
static constexpr uint32_t MOTION_STATUS_STALE_MS = 1000u;

static inline bool motionIsMoving(bool fresh, bool gearValid, uint8_t gear, bool speedValid, float speedMph)
{
    if (!fresh)
        return false;
    if (gearValid && gear != MOTION_GEAR_P)
        return true;
    if (speedValid && speedMph > MOTION_MOVE_MPH)
        return true;
    return false;
}

// Fresh enough to trust for a motion interlock (sample age within the manifold's stale budget).
static inline bool motionStatusCurrent(bool fresh, uint32_t ageMs)
{
    return fresh && ageMs <= MOTION_STATUS_STALE_MS;
}

// Fresh, young and not CAN-cautioned: safe to offer an automatic stance button.
static inline bool motionStatusTrusted(bool fresh, bool canCaution, uint32_t ageMs)
{
    return motionStatusCurrent(fresh, ageMs) && !canCaution;
}

// When FRESH motion evidence blocks manual valves, every manual valve is closed and new OPEN
// bits are rejected (clears are inherently honoured: the result is 0). With no fresh/moving
// evidence the requested bitset is untouched, so a desk / CAN-less web controller works.
static inline uint32_t motionAllowedValveBits(uint32_t requested, bool blockOpens)
{
    return blockOpens ? 0u : requested;
}

// Saving the current heights to a preset is refused while moving or while a stance is active;
// with no fresh data both inputs are false, so apps without CAN keep working.
static inline bool motionSaveAllowed(bool freshMoving, bool stanceActive)
{
    return !freshMoving && !stanceActive;
}
