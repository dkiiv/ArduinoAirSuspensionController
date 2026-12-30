#include "heightHold.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "airSuspensionUtil.h"
#include "manifoldSaveData.h"
#include "vehicleSignals.h"
#include "stance.h"
#include "components/wheel.h"

static HeightHoldLogic s_logic;
static SemaphoreHandle_t s_hhMutex = nullptr;
static uint8_t s_lastState = 0xFF;
static bool s_lastLeak[HH_CORNERS] = {false, false, false, false};

static void hhLock()
{
    if (s_hhMutex)
        xSemaphoreTake(s_hhMutex, portMAX_DELAY);
}

static void hhUnlock()
{
    if (s_hhMutex)
        xSemaphoreGive(s_hhMutex);
}

// Visit each non-null wheel in corner order (0..HH_CORNERS-1). All cancel fan-outs
// below go through this so null-wheel skipping and ordering stay identical.
template <typename Fn>
static void hhForEachWheel(Fn &&fn)
{
    for (int i = 0; i < HH_CORNERS; i++)
    {
        Wheel *w = getWheel(i);
        if (w)
            fn(w);
    }
}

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
#if ENABLE_CAN_BRIDGE
    return getheightSensorMode() && getmaintainPressure() && !getsafetyMode();
#else
    return false; // CAN bridge/height-hold feature is optional and runtime-disabled
#endif
}

void heightHoldSetup()
{
    if (!s_hhMutex)
        s_hhMutex = xSemaphoreCreateMutex();
    hhLock();
    s_logic.reset();
    hhUnlock();
    memset(s_lastLeak, 0, sizeof(s_lastLeak));
    s_lastState = 0xFF;
}

void heightHoldCancelAutoGoals(bool keepProtective, bool keepAirUpOnly, bool keepRiseOnStart)
{
    hhForEachWheel([&](Wheel *w) { w->cancelAutoGoalIfActive(keepProtective, keepAirUpOnly, keepRiseOnStart); });
}

void heightHoldCancelHeightHoldGoals()
{
    hhForEachWheel([](Wheel *w) { w->cancelHeightHoldGoals(); });
}

void heightHoldCancelAllGoals()
{
    hhForEachWheel([](Wheel *w) { w->cancelAllGoals(); });
}

void heightHoldOnDriveStateChange(bool nowDriving)
{
    hhForEachWheel([&](Wheel *w)
                   {
                       w->cancelAutoGoalIfActive(true); // cancels HeightHold/Maintain/Sensorless/Rise; keeps Protective
                       if (nowDriving)
                           w->cancelTwistAdjustedGoalIfActive();
                   });
}

bool heightHoldAdjustPresetGoals(int goals[4])
{
    if (!heightHoldEnabled() || !isVehicleInUse())
        return false;
    float f[HH_CORNERS];
    for (int i = 0; i < HH_CORNERS; i++)
        f[i] = (float)goals[i];
    hhLock();
    // The stance may have ended just before this call (an explicit preset load calls
    // stanceEndForPresetLoad() then immediately heightHoldAdjustPresetGoals()); update() only
    // refreshes ignoreTwist_ at its 200 ms tick, so sync it from the live stance here.
    s_logic.setIgnoreTwist(stanceGet() != STANCE_NONE);
    const bool adjusted = s_logic.adjustTargetsForPresetLoad(f);
    hhUnlock();
    if (adjusted)
    {
        for (int i = 0; i < HH_CORNERS; i++)
            goals[i] = (int)lroundf(f[i]);
    }
    return adjusted;
}

void heightHoldLoop()
{
    stanceLoop(); // first: end a stance that no longer applies on fresh CAN data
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
    const uint8_t stance = stanceGet();
    float stanceTgt[HH_CORNERS];
    const bool onStance = stanceTargets(stanceTgt);
    for (int i = 0; i < HH_CORNERS; i++)
    {
        Wheel *w = getWheel(i);
        in.height[i] = w ? w->getLevelValue() : 0.0f;
        in.pressure[i] = w ? w->getPressureValue() : 0.0f;
        // Air out is the one case allowed below the calibrated min-ride floor; normal hold and the
        // other stances keep it. The stance ends as soon as the car leaves Park.
        in.minRide[i] = (stance == STANCE_AIR_OUT) ? 0.0f : getheightCalMinRide(i);
        in.targetPreset[i] = onStance ? stanceTgt[i] : (float)preset.pressure[i];
    }
    in.ignoreTwist = stance != STANCE_NONE; // stance targets are absolute, not the spot's twist + preset
    in.nowMs = millis();

    HeightHoldOutputs out;
    hhLock();
    s_logic.update(in, out);
    const float twist = s_logic.twist();
    const bool twistValid = s_logic.twistValid();
    const bool nowDriving = s_logic.driving();
    hhUnlock();

    // Control disabled (maintain-pressure off, safety mode, height mode off): cancel height-hold's
    // automatic work so a correction cannot continue after control is disabled.
    if (!in.enabled)
        heightHoldCancelHeightHoldGoals();
    // Legacy automatic features: cancel their in-flight goal when the feature is switched off or
    // safety mode is enabled.
    if (!getmaintainPressure() || getsafetyMode())
        hhForEachWheel([](Wheel *w) { w->cancelMaintainGoal(); });
    if (!getsensorlessLeveling() || getsafetyMode())
        hhForEachWheel([](Wheel *w) { w->cancelSensorlessGoal(); });
    if (getsafetyMode())
        heightHoldCancelAutoGoals(false); // safety mode: no automatic actuation at all

    // Parked<->driving transition: revalidate active/pending goals (cancel twist-adjusted parked
    // work when driving starts; cancel automatic hold work in both directions so targets rebuild).
    static bool s_wasDriving = false;
    if (in.enabled && nowDriving != s_wasDriving)
        heightHoldOnDriveStateChange(nowDriving);
    s_wasDriving = in.enabled ? nowDriving : false;

    // Automatic goal cancellation policy:
    //  - vehicle OFF: cancel every automatic goal (including protective min-ride fills).
    //  - height hold CAUTION: cancel automatic hold/legacy goals but KEEP a running protective
    //    min-ride air-up fill (never cancelled merely because CAUTION persists).
    //  - pressure mode (height hold disabled): cancel legacy automatic goals on CAN caution.
    if (!in.inUse)
        heightHoldCancelAutoGoals(false);
    else if (in.enabled && out.state == HH_CAUTION)
        heightHoldCancelAutoGoals(true, true); // keep protective + air-up-only (no vent) fills
    else if (!in.enabled && vehicleSignalsCanCaution())
        heightHoldCancelAutoGoals(false, true); // keep air-up-only fills (e.g. Maintain), cancel vent-capable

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
                         : out.state == HH_CAUTION ? "CAUTION (no speed/CAN evidence: fill-only, no auto vent)"
                         : out.state == HH_PARKED  ? "PARKED"
                                                   : "OFF";
        Serial.printf("HEIGHTHOLD: %s (vehicle %s, twist=%.1f%s)\n", st, in.inUse ? "ON" : "OFF",
                      twist, twistValid ? "" : " (none)");
        s_lastState = out.state;
    }

    // The stance may have changed after the snapshot above (e.g. an explicit preset load ended it):
    // the cancellation policy has run, but this tick's targets are stale so issue no goals.
    if (stanceGet() != stance)
        return;

    if (!in.enabled)
        return;

    // This tick's targets came from profile 0: switch to the ride preset and skip this tick.
    if (nowDriving && getActiveProfileIndex() == 0)
    {
        switchActiveProfileOffAirOut();
        return;
    }

    for (int i = 0; i < HH_CORNERS; i++)
    {
        if (!out.want[i])
            continue;
        Wheel *w = getWheel(i);
        if (!w)
            continue;
        // Min-ride fills are protective automatic air-up goals (kept through CAUTION, cancelled OFF);
        // every other height-hold request is an ordinary cancellable automatic goal.
        const bool started = (out.reason[i] == HH_REASON_MIN_RIDE)
                                 ? w->initPressureGoalProtected(out.goal[i])
                                 : w->initPressureGoalAuto(out.goal[i], out.onlyAirUp[i]);
        if (started)
        {
            Serial.printf("HEIGHTHOLD: %s -> %d%% (%s%s, h=%.1f)\n", hhWheelName(i), out.goal[i],
                          hhReasonName(out.reason[i]), out.onlyAirUp[i] ? ", air-up only" : "", in.height[i]);
        }
    }
}
