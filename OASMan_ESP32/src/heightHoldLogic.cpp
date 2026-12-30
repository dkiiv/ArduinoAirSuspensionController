#include "heightHoldLogic.h"

#include <math.h>
#include <string.h>

// Sign of each corner's twist offset: (0,3) = FRONT_PASSENGER/REAR_DRIVER diagonal (+), (1,2) = (-).
static inline float twistSign(int i) { return (i == 0 || i == 3) ? 1.0f : -1.0f; }

float HeightHoldLogic::clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float HeightHoldLogic::cornerTarget(int i) const
{
    float t = preset_[i];
    if (!driving_ && twistValid_ && !ignoreTwist_)
        t += twistSign(i) * twistW_;
    float hi = heightMax_ > 0.0f ? heightMax_ : 100.0f;
    float lo = floor_[i] > hi ? hi : floor_[i]; // min-ride floor can exceed an uncalibrated max
    return clampf(t, lo, hi); // never target below the min-ride floor (0 when uncalibrated)
}

void HeightHoldLogic::reset()
{
    memset(this, 0, sizeof(*this));
}

void HeightHoldLogic::resetRuntimeKeepPreset()
{
    const bool keepPreset = havePreset_;
    const float savedPreset[HH_CORNERS] = {preset_[0], preset_[1], preset_[2], preset_[3]};
    memset(this, 0, sizeof(*this));
    havePreset_ = keepPreset;
    for (int i = 0; i < HH_CORNERS; i++)
        preset_[i] = savedPreset[i];
}

int HeightHoldLogic::safeMinRideGoal(const HeightHoldInputs &in, int i, float base) const
{
    float g = base;
    if (in.minRide[i] > 0.0f)
    {
        const float floorG = in.minRide[i] + HH_MIN_RIDE_MARGIN;
        if (g < floorG)
            g = floorG;
    }
    // Never ask for an air-down from the min-ride path: the goal is at least above the current height.
    if (g < in.height[i] + 0.5f)
        g = in.height[i] + 0.5f;
    float hi = in.heightMax > 0.0f ? in.heightMax : 100.0f;
    if (g > hi)
        g = hi;
    return (int)ceilf(g);
}

bool HeightHoldLogic::emitMinRideGoals(const HeightHoldInputs &in, HeightHoldOutputs &out,
                                       bool minRideDone[HH_CORNERS]) const
{
    bool any = false;
    for (int i = 0; i < HH_CORNERS; i++)
    {
        if (in.minRide[i] > 0.0f && in.height[i] < in.minRide[i] - HH_MIN_RIDE_MARGIN)
        {
            out.want[i] = true;
            out.onlyAirUp[i] = true;
            out.goal[i] = safeMinRideGoal(in, i, cornerTarget(i));
            out.reason[i] = HH_REASON_MIN_RIDE;
            minRideDone[i] = true;
            any = true;
        }
    }
    return any;
}

bool HeightHoldLogic::adjustTargetsForPresetLoad(float goals[HH_CORNERS]) const
{
    if (driving_ || !twistValid_ || ignoreTwist_)
        return false;
    float hi = heightMax_ > 0.0f ? heightMax_ : 100.0f;
    for (int i = 0; i < HH_CORNERS; i++)
    {
        float lo = floor_[i] > hi ? hi : floor_[i];
        goals[i] = clampf(goals[i] + twistSign(i) * twistW_, lo, hi);
    }
    return true;
}

void HeightHoldLogic::update(const HeightHoldInputs &in, HeightHoldOutputs &out)
{
    memset(&out, 0, sizeof(out));
    out.state = HH_OFF;
    heightMax_ = in.heightMax > 0.0f ? in.heightMax : 100.0f;
    ignoreTwist_ = in.ignoreTwist;

    // Track the active preset even when the controller is disabled, so enabling it later does not
    // look like a preset change.
    bool presetDiffers = false;
    for (int i = 0; i < HH_CORNERS; i++)
        if (fabsf(preset_[i] - in.targetPreset[i]) > 0.05f)
            presetDiffers = true;
    if (!havePreset_ || presetDiffers)
    {
        const bool first = !havePreset_;
        for (int i = 0; i < HH_CORNERS; i++)
            preset_[i] = in.targetPreset[i];
        havePreset_ = true;
        if (!first && in.enabled)
        {
            presetPending_ = true;
            haveRef_ = false;
            stable_ = false;
            stableSince_ = 0;
        }
    }

    for (int i = 0; i < HH_CORNERS; i++)
    {
        out.leakNoted[i] = leak_[i];
        out.goal[i] = (int)lroundf(cornerTarget(i));
    }

    if (!in.enabled)
    {
        // Complete runtime reset on disable (no stale preset bypass / cooldown / filter state can
        // survive a re-enable); preset tracking is kept so target changes are still detected.
        resetRuntimeKeepPreset();
        for (int i = 0; i < HH_CORNERS; i++)
        {
            leak_[i] = false;
            out.leakNoted[i] = false;
        }
        lastEnabled_ = false;
        lastCaution_ = false;
        return;
    }
    if (!lastEnabled_)
    {
        resetRuntimeKeepPreset();
        for (int i = 0; i < HH_CORNERS; i++)
            preset_[i] = in.targetPreset[i];
        havePreset_ = true;
        lastEnabled_ = true;
    }
    for (int i = 0; i < HH_CORNERS; i++)
        floor_[i] = in.minRide[i] > 0.0f ? in.minRide[i] + HH_MIN_RIDE_MARGIN : 0.0f;

    // ---- height filter (shorter tau while parked, longer while driving to ignore pitch/roll) ----
    uint32_t dt = hfAt_ ? (in.nowMs - hfAt_) : 200u;
    if (dt > 2000u)
        dt = 2000u;
    if (!hfValid_)
    {
        for (int i = 0; i < HH_CORNERS; i++)
            hf_[i] = in.height[i];
        hfValid_ = true;
    }
    else if (dt > 0)
    {
        const float tau = driving_ ? HH_DRIVE_FILTER_TAU_MS : HH_PARK_FILTER_TAU_MS;
        float a = 1.0f - expf(-(float)dt / tau);
        if (a < 0.0f)
            a = 0.0f;
        if (a > 1.0f)
            a = 1.0f;
        for (int i = 0; i < HH_CORNERS; i++)
            hf_[i] += a * (in.height[i] - hf_[i]);
    }
    hfAt_ = in.nowMs;

    // ---- side of caution while in use: no trustworthy speed/CAN evidence (bridge-less, bridge ---- 
    // lost/stale, or speed invalid). Never vent and never adopt twist on untrusted data; automatic
    // FILL-ONLY leveling toward the target is allowed (height hold can work bridgeless as long as it
    // never airs out), plus the immediate min-ride floor.
    const bool inCaution = in.inUse && (in.canCaution || !in.speedValid);
    if (inCaution)
    {
        if (!lastCaution_)
            hfValid_ = false;
        lastCaution_ = true;
        out.state = HH_CAUTION;
        offRefValid_ = false; // next OFF must take a fresh leak baseline
        // Without speed/CAN evidence a twist accepted at another spot is not trustworthy: drop it and
        // re-measure after the link returns (no stale diagonal vented on flat ground).
        twistValid_ = false;
        twistW_ = 0.0f;
        needAdoptTwist_ = true;
        for (int i = 0; i < HH_CORNERS; i++)
            out.leakNoted[i] = leak_[i];
        stable_ = false;
        stableSince_ = 0;
        haveRef_ = false; // references are not trustworthy across a CAN gap
        stopSince_ = 0;   // require a fresh continuous <0.2 m/s stop after speed/CAN evidence returns
        stopping_ = false;
        if (needAdoptTwist_)
            adoptSince_ = in.nowMs; // don't adopt twist while speed/CAN evidence is missing
        if (in.anyActive)
        {
            lastActiveAt_ = in.nowMs;
            everActive_ = true;
        }
        // Safety floor is evaluated BEFORE activity/grace returns: a corner crossing min ride while
        // any wheel/goal is active still gets an immediate air-up-only request (the wheel preempts
        // conflicting automatic goals for a Protective fill).
        bool minRideDone[HH_CORNERS] = {false};
        const bool anyCautionFill = emitMinRideGoals(in, out, minRideDone);
        if (anyCautionFill)
        {
            stable_ = false;
            stableSince_ = 0;
            // Do not return: if the min-ride fill is blocked (sensor fault, active user goal, low
            // tank) the other below-target corners must still be able to fill air-up only.
        }
        // Fill-only leveling: below-target corners may be aired up toward the flat preset (twist is
        // cleared on entering CAUTION); above-target corners are never vented on untrusted speed/CAN
        // state. Respect activity/grace/cooldown like the normal paths.
        if (in.anyActive)
            return;
        if (everActive_ && in.nowMs - lastActiveAt_ < HH_ACTIVE_GRACE_MS)
            return;
        const bool presetBypass = presetPending_;
        const uint32_t cooldown = presetBypass ? 0u : HH_COOLDOWN_MS;
        if (everAction_ && in.nowMs - lastActionAt_ < cooldown)
            return;
        bool any = false;
        for (int i = 0; i < HH_CORNERS; i++)
        {
            if (minRideDone[i])
                continue; // preserve the urgent min-ride output/reason
            const float tgt = cornerTarget(i);
            const float err = in.height[i] - tgt;
            if (err < -HH_DEADBAND_CAUTION)
            {
                out.want[i] = true;
                out.onlyAirUp[i] = true;
                out.goal[i] = (int)lroundf(tgt);
                out.reason[i] = presetBypass ? HH_REASON_PRESET : HH_REASON_HOLD;
                any = true;
            }
            // err > deadband: no vent in caution (speed/CAN evidence is untrusted)
        }
        if (any)
        {
            lastActionAt_ = in.nowMs;
            everAction_ = true;
            presetPending_ = false;
        }
        else if (presetBypass && !anyCautionFill)
        {
            presetPending_ = false;
        }
        return;
    }
    lastCaution_ = false;

    // ---- vehicle OFF: observe only. No valve/compressor requests. ----
    if (!in.inUse)
    {
        out.state = HH_OFF;
        // Drop any previously accepted ground twist: the car may be moved/jacked/air-out while off
        // and the spot must be re-measured at the next wake (only parked-with-evidence adopts twist).
        twistValid_ = false;
        twistW_ = 0.0f;
        driving_ = false;
        needAdoptTwist_ = false;
        if (in.anyActive)
        {
            // A goal started before the vehicle went off is still running: don't snapshot or judge
            // heights until all valves are closed (a mid-fill reading is not a leak).
            offRefValid_ = false;
            wasInUse_ = false;
            return;
        }
        if (!offRefValid_)
        {
            for (int i = 0; i < HH_CORNERS; i++)
            {
                offH_[i] = in.height[i];
                offP_[i] = in.pressure[i];
                offPrevH_[i] = in.height[i];
            }
            offRefValid_ = true;
            offStableSince_ = in.nowMs;
        }
        for (int i = 0; i < HH_CORNERS; i++)
        {
            const bool dropped = in.height[i] < offH_[i] - HH_LEAK_DROP;
            const bool pressureNotUp = in.pressure[i] <= offP_[i] + HH_LEAK_PRESSURE_MARGIN;
            const bool belowMinRide = in.minRide[i] > 0.0f && in.height[i] < in.minRide[i] - 0.2f;
            // A load while off raises pressure as the corner drops -> not a leak; still no action.
            if ((dropped && pressureNotUp) || belowMinRide)
            {
                if (!leak_[i])
                {
                    leak_[i] = true;
                    out.leakEvent[i] = true;
                }
            }
            out.leakNoted[i] = leak_[i];
        }
        // Refresh the OFF baseline after a stable load (pressure rose above the old baseline) so a
        // subsequent leak is still detected. A slow leak has no pressure rise and never rebases.
        bool offStable = true;
        for (int i = 0; i < HH_CORNERS; i++)
            if (fabsf(in.height[i] - offPrevH_[i]) > HH_OFF_REBASE_STABLE)
                offStable = false;
        bool loadPressure = false;
        for (int i = 0; i < HH_CORNERS; i++)
        {
            if (in.pressure[i] > offP_[i] + HH_LOAD_PRESSURE_RISE)
                loadPressure = true;
            offPrevH_[i] = in.height[i];
        }
        if (!offStable)
            offStableSince_ = in.nowMs;
        else if (loadPressure && in.nowMs - offStableSince_ >= HH_OFF_REBASE_MS)
        {
            for (int i = 0; i < HH_CORNERS; i++)
            {
                offH_[i] = in.height[i];
                offP_[i] = in.pressure[i];
            }
            offStableSince_ = in.nowMs;
        }
        wasInUse_ = false;
        return;
    }

    // ---- vehicle ON ----
    bool wakeBypass = false;
    if (!wasInUse_)
    {
        wasInUse_ = true;
        wakeBypass = true;
        offRefValid_ = false;
        stable_ = false;
        stableSince_ = 0;
        if (!driving_)
        {
            // First time we see the car in use while parked (boot / after an off period): measure the
            // ground twist after a short settle (the OFF branch drops any stale twist).
            needAdoptTwist_ = true;
            adoptSince_ = in.nowMs;
        }
    }

    // ---- driving vs parked (speedValid is guaranteed true here; caution handled the rest) ----
    if (in.speedValid)
    {
        if (in.speedMs > HH_SPEED_DRIVE_MS)
        {
            if (!driving_)
            {
                driving_ = true;
                driveSince_ = in.nowMs;
                stopping_ = false;
                twistValid_ = false;
                twistW_ = 0.0f;
                needAdoptTwist_ = false;
                haveRef_ = false;
                stable_ = false;
                stableSince_ = 0;
            }
            stopSince_ = 0;
            stopping_ = false;
        }
        else if (in.speedMs < HH_SPEED_STOP_MS)
        {
            if (driving_)
            {
                stopping_ = true; // pause driving corrections while coming to a stop
                if (!stopSince_)
                    stopSince_ = in.nowMs;
                if (in.nowMs - stopSince_ >= HH_STOP_SETTLE_MS)
                {
                    driving_ = false;
                    stopping_ = false;
                    stopSince_ = 0;
                    needAdoptTwist_ = true;
                    adoptSince_ = in.nowMs;
                    haveRef_ = false;
                    stable_ = false;
                    stableSince_ = 0;
                }
            }
        }
        else
        {
            // Speed is in the 0.2..0.5 m/s hysteresis band (not stopped, not driving): the stop
            // timer needs a continuous < 0.2 m/s window, so clear it instead of letting old stops add up.
            // While still driving, the car is coming to a stop, so pause corrections through the band too.
            if (driving_)
                stopping_ = true;
            stopSince_ = 0;
        }
    }

    // ---- min-ride floor BEFORE any activity/grace returns: always urgent, raw reading, no filter or
    // cooldown, AIR UP ONLY. A corner crossing the floor while another wheel/goal is active still
    // emits a Protective request immediately.
    bool minRideDone[HH_CORNERS] = {false};
    const bool minRideWant = emitMinRideGoals(in, out, minRideDone);
    if (minRideWant)
    {
        out.state = driving_ ? HH_DRIVING : HH_PARKED;
        stable_ = false;
        stableSince_ = 0;
        if (needAdoptTwist_)
            adoptSince_ = in.nowMs;
        // Do not return: if the min-ride fill is blocked (sensor fault, active user goal, low tank)
        // the other below-target corners must still be able to correct. Activity/grace/cooldown
        // below are still respected, and min-ride outputs are never overwritten.
    }

    // Any valve or goal routine running (manual move, preset load, our previous batch): wait.
    if (in.anyActive)
    {
        out.state = driving_ ? HH_DRIVING : HH_PARKED;
        lastActiveAt_ = in.nowMs;
        everActive_ = true;
        stable_ = false;
        stableSince_ = 0;
        if (needAdoptTwist_)
            adoptSince_ = in.nowMs;
        return;
    }
    if (everActive_ && in.nowMs - lastActiveAt_ < HH_ACTIVE_GRACE_MS)
    {
        out.state = driving_ ? HH_DRIVING : HH_PARKED;
        stable_ = false;
        stableSince_ = 0;
        if (needAdoptTwist_)
            adoptSince_ = in.nowMs;
        return;
    }

    // A stance sets absolute targets: don't measure or consume the parked twist; hold any pending
    // adoption's settle timer so it re-settles after the stance ends.
    if (in.ignoreTwist)
        adoptSince_ = in.nowMs;

    // ---- parked: adopt ground twist once after stopping / waking ----
    if (!driving_ && needAdoptTwist_ && !in.ignoreTwist)
    {
        out.state = HH_PARKED;
        if (minRideWant)
        {
            // Lift any below-min-ride corner first (already emitted above), then re-adopt the twist
            // after the fill settles. Do not lose twist adoption just because a corner was low; fall
            // through so other below-target corners are not starved while the lift is blocked.
            needAdoptTwist_ = true;
            adoptSince_ = in.nowMs;
            stable_ = false;
            stableSince_ = 0;
        }
        else
        {
            if (in.nowMs - adoptSince_ < HH_ADOPT_SETTLE_MS)
                return;
            // Only adopt ground twist when the car is actually stopped (< stop speed), not while creeping
            // in the 0.2..0.5 m/s band that is still classified as parked/hold.
            if (in.speedMs >= HH_SPEED_STOP_MS)
            {
                adoptSince_ = in.nowMs;
                return;
            }
            // Measure the diagonal (pure twist) height pattern vs the preset plane. Clear any previous
            // twist first so a flat/rejected measurement cannot leave an old diagonal active.
            twistValid_ = false;
            twistW_ = 0.0f;
            float e[HH_CORNERS];
            for (int i = 0; i < HH_CORNERS; i++)
                e[i] = in.height[i] - preset_[i];
            const float eTw = (e[0] + e[3] - e[1] - e[2]) / 4.0f;
            const float plane = (e[0] + e[1] + e[2] + e[3]) / 4.0f;
            float residMax = 0.0f;
            for (int i = 0; i < HH_CORNERS; i++)
            {
                const float r = fabsf(e[i] - plane - twistSign(i) * eTw);
                if (r > residMax)
                    residMax = r;
            }
            // Accept as ground twist only when the pattern is strongly diagonal once plane is removed.
            // Stricter thresholds keep a single-corner drop (leak) or axle drop (load) correctable.
            if (fabsf(eTw) > HH_TWIST_MIN_ABS && residMax <= HH_TWIST_RESID_MAX)
            {
                twistW_ = eTw;
                twistValid_ = true;
            }
            needAdoptTwist_ = false;
            stable_ = false;
            stableSince_ = 0;
            haveRef_ = false;
            return;
        }
    }

    out.state = driving_ ? HH_DRIVING : HH_PARKED;

    // ---- derive targets and errors ----
    float tgt[HH_CORNERS], err[HH_CORNERS];
    const float *hs = driving_ ? hf_ : in.height;
    for (int i = 0; i < HH_CORNERS; i++)
    {
        tgt[i] = cornerTarget(i);
        err[i] = hs[i] - tgt[i];
    }

    const bool presetBypass = presetPending_;
    const uint32_t cooldown = presetBypass || wakeBypass ? 0u : HH_COOLDOWN_MS;
    if (everAction_ && in.nowMs - lastActionAt_ < cooldown)
        return;

    // ---- driving: hold the preset plane on filtered heights ----
    if (driving_)
    {
        if (!presetBypass && in.nowMs - driveSince_ < HH_DRIVE_SETTLE_MS)
            return;
        if (!presetBypass && stopping_)
            return; // coming to a stop: wait for parked + twist measurement instead of holding
        const float db = presetBypass ? HH_DEADBAND_PRESET : HH_DEADBAND_DRIVE;
        bool any = false;
        for (int i = 0; i < HH_CORNERS; i++)
        {
            if (minRideDone[i])
                continue; // preserve the urgent min-ride output/reason
            if (err[i] < -db)
            {
                out.want[i] = true;
                out.onlyAirUp[i] = ((int)lroundf(tgt[i]) > (int)lroundf(hs[i]));
                out.goal[i] = (int)lroundf(tgt[i]);
                out.reason[i] = presetBypass ? HH_REASON_PRESET : HH_REASON_HOLD;
                any = true;
            }
            else if (err[i] > db)
            {
                out.want[i] = true;
                out.onlyAirUp[i] = false;
                out.goal[i] = (int)lroundf(tgt[i]);
                out.reason[i] = presetBypass ? HH_REASON_PRESET : HH_REASON_HIGH;
                any = true;
            }
        }
        if (any)
        {
            lastActionAt_ = in.nowMs;
            everAction_ = true;
            presetPending_ = false;
            stable_ = false;
            stableSince_ = 0;
        }
        else if (presetBypass)
        {
            presetPending_ = false;
        }
        return;
    }

    // ---- parked: hold preset + accepted twist, detect load / leak ----
    // New diagonal changes while parked are NOT adopted as twist (twist is only measured at arrival /
    // wake with a strict pure-diagonal test); they are handled below as load (pressure up -> fill) or
    // leak/sag (pressure not rising -> note + fill).
    const float db = presetBypass ? HH_DEADBAND_PRESET : HH_DEADBAND_PARKED;
    // While a below-min-ride lift is pending before twist adoption, do not vent high corners against
    // the flat preset (the twist is not known yet); below-target fills are still allowed.
    const bool twistPending = !driving_ && needAdoptTwist_ && !in.ignoreTwist;
    bool any = false;
    for (int i = 0; i < HH_CORNERS; i++)
    {
        if (minRideDone[i])
            continue; // preserve the urgent min-ride output/reason
        if (err[i] < -db)
        {
            bool isLeak = false, isLoad = false;
            if (haveRef_)
            {
                isLoad = in.pressure[i] > refP_[i] + HH_LOAD_PRESSURE_RISE;
                isLeak = !isLoad && in.pressure[i] <= refP_[i] + HH_LEAK_PRESSURE_MARGIN;
            }
            if (isLeak && !leak_[i])
            {
                leak_[i] = true;
                out.leakEvent[i] = true;
            }
            out.leakNoted[i] = leak_[i];
            out.want[i] = true;
            out.onlyAirUp[i] = true;
            out.goal[i] = (int)lroundf(tgt[i]);
            out.reason[i] = presetBypass ? HH_REASON_PRESET : (isLeak ? HH_REASON_LEAK : (isLoad ? HH_REASON_LOAD : HH_REASON_HOLD));
            any = true;
        }
        else if (err[i] > db && !twistPending)
        {
            // Height is the control variable: above target (thermal expansion, unload, anything)
            // always vent back to target. Pressure rising without a height change is ignored.
            out.want[i] = true;
            out.onlyAirUp[i] = false;
            out.goal[i] = (int)lroundf(tgt[i]);
            out.reason[i] = presetBypass ? HH_REASON_PRESET : HH_REASON_HIGH;
            any = true;
        }
    }

    if (any)
    {
        lastActionAt_ = in.nowMs;
        everAction_ = true;
        presetPending_ = false;
        stable_ = false;
        stableSince_ = 0;
        return;
    }

    // ---- no action needed: re-baseline references once settled near target ----
    bool nearTarget = !minRideWant;
    for (int i = 0; i < HH_CORNERS; i++)
        if (fabsf(err[i]) > db)
            nearTarget = false;
    if (nearTarget)
    {
        presetPending_ = false;
        if (!stable_)
        {
            stable_ = true;
            stableSince_ = in.nowMs;
        }
        else if (in.nowMs - stableSince_ >= HH_STABLE_MS)
        {
            for (int i = 0; i < HH_CORNERS; i++)
            {
                refP_[i] = in.pressure[i];
                leak_[i] = false;
                out.leakNoted[i] = false;
            }
            haveRef_ = true;
        }
    }
    else
    {
        stable_ = false;
        stableSince_ = 0;
    }
}
