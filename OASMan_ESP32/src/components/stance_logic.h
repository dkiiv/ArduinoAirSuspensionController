#pragma once

// Stance rules (pure, host-testable): the three special postures the touchscreen can ask the
// manifold for. Stance ids match the stance byte in VehicleStatus.h (args[24]).
//   1 Air out   Park, at rest. Vents every corner to 0 %.
//   2 Cheetah   Drive, at a standstill. Nose to level 0.25, tail to level 1.5. Holds until 5 mph.
//   3 Axle lift Drive, rolling up to 45 mph. Nose to level 1.5 (never lower than the preset), tail stays.
// Levels: -1 Air out, 0 Low, 1 Medium, 2 High; the saved presets supply the heights.
#include <stdint.h>

enum StanceId : uint8_t
{
    STANCE_NONE = 0,
    STANCE_AIR_OUT = 1,
    STANCE_CHEETAH = 2,
    STANCE_AXLE_LIFT = 3,
};

static constexpr uint8_t STANCE_GEAR_P = 1;
static constexpr uint8_t STANCE_GEAR_D = 4;
static constexpr float STANCE_STOP_MPH = 0.5f;    // P at or above this is contradictory
static constexpr float STANCE_ROLL_MPH = 0.5f;    // Drive: below this = standstill (Cheetah), at or above = rolling (lift)
static constexpr float STANCE_CHEETAH_END_MPH = 5.0f;
static constexpr float STANCE_LIFT_END_MPH = 45.0f;
static constexpr float STANCE_MAX_MPH = 250.0f;

static inline bool stanceIdKnown(uint8_t s) { return s <= STANCE_AXLE_LIFT; }

static inline float stanceMphFromMs(float speedMs) { return speedMs * 2.2369363f; }

static inline bool stanceSpeedPlausible(float mph) { return mph == mph && mph >= 0.0f && mph <= STANCE_MAX_MPH; }

// May this stance be switched on with the car in this gear and at this speed?
static inline bool stanceCanEngage(uint8_t stance, uint8_t gear, float mph)
{
    if (!stanceSpeedPlausible(mph))
        return false;
    switch (stance)
    {
    case STANCE_AIR_OUT:
        return gear == STANCE_GEAR_P && mph < STANCE_STOP_MPH;
    case STANCE_CHEETAH:
        return gear == STANCE_GEAR_D && mph < STANCE_ROLL_MPH;
    case STANCE_AXLE_LIFT:
        return gear == STANCE_GEAR_D && mph > 0.0f && mph <= STANCE_LIFT_END_MPH;
    default:
        return false;
    }
}

// Must the stance switch itself off at this gear and speed?
//   Air out ends when the car leaves Park (or is rolling in P, which contradicts Park).
//   Cheetah ends at 5 mph or when Drive is left; the car then returns to the chosen preset.
//   Axle lift ends over 45 mph or when Drive is left.
static inline bool stanceMustEnd(uint8_t stance, uint8_t gear, float mph)
{
    switch (stance)
    {
    case STANCE_AIR_OUT:
        return gear != STANCE_GEAR_P || mph >= STANCE_STOP_MPH;
    case STANCE_CHEETAH:
        return gear != STANCE_GEAR_D || mph >= STANCE_CHEETAH_END_MPH;
    case STANCE_AXLE_LIFT:
        return gear != STANCE_GEAR_D || mph > STANCE_LIFT_END_MPH;
    default:
        return true;
    }
}

// Switching a stance off needs no live CAN evidence: it must work during caution and when the
// requested stance is not the active one. Only the active stance itself (or an already-off state)
// may be switched off; a different active stance is left alone.
static inline bool stanceOffAllowed(uint8_t current, uint8_t requested)
{
    return current == requested || current == STANCE_NONE;
}
static inline uint8_t stanceOffNext(uint8_t current, uint8_t requested)
{
    return current == requested ? (uint8_t)STANCE_NONE : current;
}

// An explicit preset load (AirupQuick / height key / RF preset) supersedes an active stance.
// The internal profile-0 air-out command (shutdown / e-brake) is not a preset selection and
// must leave an active stance alone.
static inline uint8_t stanceAfterPresetLoad(uint8_t current, bool internalAirOut)
{
    return internalAirOut ? current : (uint8_t)STANCE_NONE;
}

// Height (%) for a level: -1 -> 0, 0 -> low, 1 -> medium, 2 -> high, interpolated between presets.
// Between -1 and 0 it scales from 0 to low. Above 2 it stays at high. Never negative.
static inline float stanceLevelToHeight(float level, float low, float med, float high)
{
    if (level <= -1.0f)
        return 0.0f;
    if (level <= 0.0f)
        return (level + 1.0f) * low;
    if (level <= 1.0f)
        return low + level * (med - low);
    if (level <= 2.0f)
        return med + (level - 1.0f) * (high - med);
    return high;
}
