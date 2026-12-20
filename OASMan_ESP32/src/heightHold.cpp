#include "heightHold.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "airSuspensionUtil.h"
#include "manifoldSaveData.h"
#include "vehicleSignals.h"
#include "components/wheel.h"

static HeightHoldLogic s_logic;
static uint8_t s_lastState = 0xFF;
static bool s_lastLeak[HH_CORNERS] = {false, false, false, false};

static const char *hhWheelName(int i)
{
    static const char *names[HH_CORNERS] = {"FRONT_PASSENGER", "REAR_PASSENGER", "FRONT_DRIVER", "REAR_DRIVER"};
    return names[(i >= 0 && i < HH_CORNERS) ? i : 0];
}

static const char *hhReasonName(uint8_t r)
{
    switch (r)
    {
    case HH_REASON_HOLD:
        return "hold-low";
    case HH_REASON_LOAD:
        return "load";
    case HH_REASON_LEAK:
        return "leak";
    case HH_REASON_MIN_RIDE:
        return "min-ride";
    case HH_REASON_HIGH:
        return "hold-high";
    case HH_REASON_PRESET:
        return "preset";
    default:
        return "?";
    }
}

bool heightHoldEnabled()
{
    return getheightSensorMode() && getmaintainPressure() && !getsafetyMode();
}

void heightHoldSetup()
{
    s_logic.reset();
    memset(s_lastLeak, 0, sizeof(s_lastLeak));
    s_lastState = 0xFF;
}

bool heightHoldAdjustPresetGoals(int goals[4])
{
    if (!heightHoldEnabled() || !isVehicleInUse())
        return false;
    float f[HH_CORNERS];
    for (int i = 0; i < HH_CORNERS; i++)
        f[i] = (float)goals[i];
    const bool adjusted = s_logic.adjustTargetsForPresetLoad(f);
    if (adjusted)
    {
        for (int i = 0; i < HH_CORNERS; i++)
            goals[i] = (int)lroundf(f[i]);
    }
    return adjusted;
}

void heightHoldLoop()
{
    HeightHoldInputs in;
    memset(&in, 0, sizeof(in));
    in.enabled = heightHoldEnabled();
    in.inUse = isVehicleInUse();
    VehicleSignals v;
    if (vehicleSignalsGet(v))
    {
        in.speedValid = v.speedValid;
        in.speedMs = v.speedMs;
    }
    in.anyActive = isAnyWheelActive();
    in.heightMax = getHeightSensorMax();
    in.canCaution = vehicleSignalsCanCaution();
    const ProfileRaw preset = readProfile(getActiveProfileIndex());
    for (int i = 0; i < HH_CORNERS; i++)
    {
        Wheel *w = getWheel(i);
        in.height[i] = w ? w->getLevelValue() : 0.0f;
        in.pressure[i] = w ? w->getPressureValue() : 0.0f;
        in.minRide[i] = getheightCalMinRide(i);
        in.targetPreset[i] = (float)preset.pressure[i];
    }
    in.nowMs = millis();

    HeightHoldOutputs out;
    s_logic.update(in, out);

    // Log leak/sag notes and state changes (never spam per tick).
    for (int i = 0; i < HH_CORNERS; i++)
    {
        if (out.leakEvent[i])
        {
            Serial.printf("HEIGHTHOLD: leak/sag noted on %s h=%.1f p=%.1f (%s)\n", hhWheelName(i), in.height[i],
                          in.pressure[i], in.inUse ? "vehicle ON" : "vehicle OFF - no air added");
        }
        if (s_lastLeak[i] && !out.leakNoted[i] && in.enabled)
            Serial.printf("HEIGHTHOLD: leak cleared on %s\n", hhWheelName(i));
        s_lastLeak[i] = out.leakNoted[i];
    }
    if (out.state != s_lastState)
    {
        const char *st = out.state == HH_DRIVING ? "DRIVING"
                         : out.state == HH_CAUTION ? "CAUTION (CAN lost: no auto vent, min-ride lift only)"
                         : out.state == HH_PARKED  ? "PARKED"
                                                   : "OFF";
        Serial.printf("HEIGHTHOLD: %s (vehicle %s, twist=%.1f%s)\n", st, in.inUse ? "ON" : "OFF",
                      s_logic.twist(), s_logic.twistValid() ? "" : " (none)");
        s_lastState = out.state;
    }

    if (!in.enabled)
        return;

    for (int i = 0; i < HH_CORNERS; i++)
    {
        if (!out.want[i])
            continue;
        Wheel *w = getWheel(i);
        if (!w)
            continue;
        if (w->initPressureGoal(out.goal[i]))
        {
            Serial.printf("HEIGHTHOLD: %s -> %d%% (%s, h=%.1f)\n", hhWheelName(i), out.goal[i],
                          hhReasonName(out.reason[i]), in.height[i]);
        }
    }
}
