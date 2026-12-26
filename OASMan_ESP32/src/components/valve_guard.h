#pragma once

// Height-sensor valve response guard (pure, host-testable).
//
// While a height-mode valve is held open, the sensor must move in the commanded direction by at
// least MIN_DELTA within TIMEOUT. If it does not (no change, or movement the wrong way), the wheel
// routine treats the height reading as untrustworthy: it closes the valve, latches a sensor fault
// (which blocks automatic height goals until the reading changes plausibly again), and for a vent
// opens the opposite (air-up) valve for roughly the same duration to undo the bad movement.
//
// Tunables live in ESP32_SHARED_LIBS/src/user_defines.h; the defaults below let the guard be
// compiled and tested standalone.

#include <stdint.h>

#ifndef HEIGHT_VALVE_GUARD_MS
#define HEIGHT_VALVE_GUARD_MS 500u
#endif
#ifndef HEIGHT_VALVE_GUARD_MIN_DELTA
#define HEIGHT_VALVE_GUARD_MIN_DELTA 0.15f
#endif
#ifndef HEIGHT_VALVE_GUARD_MIN_PRESSURE_DELTA
#define HEIGHT_VALVE_GUARD_MIN_PRESSURE_DELTA 1.0f
#endif

struct HeightGuardVerdict
{
    bool wrongDirection; // height moved opposite the commanded direction
    bool airFlowed;      // bag pressure moved >= min delta in the expected direction
    bool sensorFault;    // wrongDirection || airFlowed; no/no-flow -> false
};

static inline HeightGuardVerdict classifyHeightGuard(float hProgress, float pProgress)
{
    HeightGuardVerdict v;
    v.wrongDirection = hProgress < -(float)HEIGHT_VALVE_GUARD_MIN_DELTA;
    v.airFlowed = pProgress >= (float)HEIGHT_VALVE_GUARD_MIN_PRESSURE_DELTA;
    v.sensorFault = v.wrongDirection || v.airFlowed;
    return v;
}

struct HeightValveGuard
{
    bool armed = false;
    uint32_t startMs = 0;
    float startValue = 0.0f;
    int8_t direction = 0; // +1 = expected to rise (FLOW_UP), -1 = expected to fall (FLOW_DOWN)
    uint32_t accumulatedOpenMs = 0; // fine phase: sum of valve-open burst durations for this direction

    void reset()
    {
        armed = false;
        startMs = 0;
        startValue = 0.0f;
        direction = 0;
        accumulatedOpenMs = 0;
    }

    void arm(uint32_t nowMs, float value, int dir)
    {
        armed = true;
        startMs = nowMs;
        startValue = value;
        direction = (dir >= 0) ? 1 : -1;
        accumulatedOpenMs = 0;
    }

    uint32_t elapsedMs(uint32_t nowMs) const
    {
        return (uint32_t)(nowMs - startMs);
    }

    float progress(float value) const
    {
        return (value - startValue) * (float)direction;
    }

    void noteOpenMs(uint32_t ms)
    {
        if (armed)
            accumulatedOpenMs += ms;
    }

    // True once the response window has elapsed (wall-clock for a continuously-held valve, or
    // accumulated open time across short fine bursts) without enough progress in the expected
    // direction.
    bool check(uint32_t nowMs, float value) const
    {
        if (!armed)
            return false;
        if (HEIGHT_VALVE_GUARD_MS == 0u)
            return false;
        if (elapsedMs(nowMs) < (uint32_t)HEIGHT_VALVE_GUARD_MS)
            return false;
        return progress(value) < (float)HEIGHT_VALVE_GUARD_MIN_DELTA;
    }

    bool checkOpenTime(float value) const
    {
        if (!armed || HEIGHT_VALVE_GUARD_MS == 0u)
            return false;
        if (accumulatedOpenMs < (uint32_t)HEIGHT_VALVE_GUARD_MS)
            return false;
        return progress(value) < (float)HEIGHT_VALVE_GUARD_MIN_DELTA;
    }
};
