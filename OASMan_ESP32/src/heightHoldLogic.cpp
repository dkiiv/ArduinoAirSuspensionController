#include "heightHoldLogic.h"

#include <math.h>
#include <string.h>

// Sign of each corner's twist offset: (0,3) = FRONT_PASSENGER/REAR_DRIVER diagonal (+), (1,2) = (-).
static inline float twistSign(int i) { return (i == 0 || i == 3) ? 1.0f : -1.0f; }

float HeightHoldLogic::clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float HeightHoldLogic::cornerTarget(int i) const
{
    float t = preset_[i];
    if (!driving_ && twistValid_)
        t += twistSign(i) * twistW_;
    float hi = heightMax_ > 0.0f ? heightMax_ : 100.0f;
    return clampf(t, 0.0f, hi);
}

void HeightHoldLogic::reset()
{
    const bool keepPreset = havePreset_;
    const float savedPreset[HH_CORNERS] = {preset_[0], preset_[1], preset_[2], preset_[3]};
    memset(this, 0, sizeof(*this));
    havePreset_ = keepPreset;
    for (int i = 0; i < HH_CORNERS; i++)
        preset_[i] = savedPreset[i];
}

bool HeightHoldLogic::adjustTargetsForPresetLoad(float goals[HH_CORNERS]) const
{
    if (driving_ || !twistValid_)
        return false;
    float hi = heightMax_ > 0.0f ? heightMax_ : 100.0f;
    for (int i = 0; i < HH_CORNERS; i++)
        goals[i] = clampf(goals[i] + twistSign(i) * twistW_, 0.0f, hi);
    return true;
}

void HeightHoldLogic::update(const HeightHoldInputs &in, HeightHoldOutputs &out)
{
    memset(&out, 0, sizeof(out));
    out.state = HH_OFF;
    heightMax_ = in.heightMax > 0.0f ? in.heightMax : 100.0f;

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
        // Keep no runtime state; leak flags are reported but reset when the feature is off.
        for (int i = 0; i < HH_CORNERS; i++)
        {
            leak_[i] = false;
            out.leakNoted[i] = false;
        }
        driving_ = false;
        wasInUse_ = false;
        justWoke_ = false;
        twistValid_ = false;
        twistW_ = 0.0f;
        needAdoptTwist_ = false;
        haveRef_ = false;
        offRefValid_ = false;
        stable_ = false;
        stableSince_ = 0;
        everActive_ = false;
        return;
    }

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

    // ---- CAN bridge lost / stale while the car is in use: side of caution ----
    // The bridge was providing speed/gear and that data is gone (or CAN is awake but speed is
    // invalid). Never vent / never assume it is safe to air down: freeze automatic leveling and only
    // keep the hard min-ride floor (air up). Twist is not re-measured on untrusted data.
    if (in.canCaution && in.inUse)
    {
        out.state = HH_CAUTION;
        for (int i = 0; i < HH_CORNERS; i++)
            out.leakNoted[i] = leak_[i];
        if (in.anyActive)
        {
            lastActiveAt_ = in.nowMs;
            everActive_ = true;
            return;
        }
        if (everActive_ && in.nowMs - lastActiveAt_ < HH_ACTIVE_GRACE_MS)
            return;
        bool anyCautionFill = false;
        for (int i = 0; i < HH_CORNERS; i++)
        {
            if (in.minRide[i] > 0.0f && in.height[i] < in.minRide[i] - HH_MIN_RIDE_MARGIN)
            {
                out.want[i] = true;
                out.goal[i] = (int)lroundf(cornerTarget(i));
                out.reason[i] = HH_REASON_MIN_RIDE;
                anyCautionFill = true;
            }
        }
        if (anyCautionFill)
        {
            lastActionAt_ = in.nowMs;
            everAction_ = true;
        }
        stable_ = false;
        stableSince_ = 0;
        haveRef_ = false; // references are not trustworthy across a CAN gap
        return;
    }

    // ---- driving vs parked (CAN speed when available; otherwise stay parked) ----
    if (in.speedValid)
    {
        if (in.speedMs > HH_SPEED_DRIVE_MS)
        {
            if (!driving_)
            {
                driving_ = true;
                driveSince_ = in.nowMs;
                twistValid_ = false;
                twistW_ = 0.0f;
                needAdoptTwist_ = false;
                haveRef_ = false;
                stable_ = false;
                stableSince_ = 0;
            }
            stopSince_ = 0;
        }
        else if (in.speedMs < HH_SPEED_STOP_MS)
        {
            if (driving_)
            {
                if (!stopSince_)
                    stopSince_ = in.nowMs;
                if (in.nowMs - stopSince_ >= HH_STOP_SETTLE_MS)
                {
                    driving_ = false;
                    stopSince_ = 0;
                    needAdoptTwist_ = true;
                    adoptSince_ = in.nowMs;
                    haveRef_ = false;
                    stable_ = false;
                    stableSince_ = 0;
                }
            }
        }
    }
    else if (driving_)
    {
        if (!stopSince_)
            stopSince_ = in.nowMs;
        if (in.nowMs - stopSince_ >= HH_SPEED_LOSS_MS)
        {
            driving_ = false;
            stopSince_ = 0;
            needAdoptTwist_ = true;
            adoptSince_ = in.nowMs;
            haveRef_ = false;
            stable_ = false;
            stableSince_ = 0;
        }
    }

    // ---- vehicle OFF: observe only. No valve/compressor requests. ----
    if (!in.inUse)
    {
        out.state = HH_OFF;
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
            }
            offRefValid_ = true;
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
        wasInUse_ = false;
        justWoke_ = false;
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
        if (!driving_ && !twistValid_)
        {
            // First time we see the car in use while parked (boot / after an off period): measure the
            // ground twist after a short settle unless a previous stop already measured it.
            needAdoptTwist_ = true;
            adoptSince_ = in.nowMs;
        }
    }

    // Any valve or goal routine running (manual move, preset load, our previous batch): wait.
    if (in.anyActive)
    {
        out.state = driving_ ? HH_DRIVING : HH_PARKED;
        lastActiveAt_ = in.nowMs;
        everActive_ = true;
        stable_ = false;
        stableSince_ = 0;
        return;
    }
    if (everActive_ && in.nowMs - lastActiveAt_ < HH_ACTIVE_GRACE_MS)
    {
        out.state = driving_ ? HH_DRIVING : HH_PARKED;
        stable_ = false;
        stableSince_ = 0;
        return;
    }

    // ---- parked: adopt ground twist once after stopping / waking ----
    if (!driving_ && needAdoptTwist_)
    {
        out.state = HH_PARKED;
        bool belowMinRide = false;
        for (int i = 0; i < HH_CORNERS; i++)
            if (in.minRide[i] > 0.0f && in.height[i] < in.minRide[i] - HH_MIN_RIDE_MARGIN)
                belowMinRide = true;
        if (!belowMinRide && in.nowMs - adoptSince_ < HH_ADOPT_SETTLE_MS)
            return;
        if (belowMinRide)
        {
            // Lift a corner below min ride immediately; skip twist adoption for this tick.
            needAdoptTwist_ = false;
        }
        else
        {
            // Measure the diagonal (pure twist) height pattern vs the preset plane.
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
            // Accept it as ground twist only if the pattern is predominantly diagonal once the plane
            // offset is removed; a single corner drop (leak) or one-axle drop (load) has a large
            // residual and stays a correctable error. Any plane offset is still corrected afterwards.
            if (fabsf(eTw) > 1.0f && residMax <= HH_TWIST_ACCEPT)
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

    // ---- min-ride floor (in use): always urgent, raw reading, no filter/cooldown ----
    bool minRideWant = false;
    for (int i = 0; i < HH_CORNERS; i++)
    {
        if (in.minRide[i] > 0.0f && in.height[i] < in.minRide[i] - HH_MIN_RIDE_MARGIN)
        {
            tgt[i] = cornerTarget(i);
            out.want[i] = true;
            out.goal[i] = (int)lroundf(tgt[i]);
            out.reason[i] = HH_REASON_MIN_RIDE;
            minRideWant = true;
        }
    }
    if (minRideWant)
    {
        lastActionAt_ = in.nowMs;
        everAction_ = true;
        stable_ = false;
        stableSince_ = 0;
        return;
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
        if (!presetBypass && stopSince_ != 0)
            return; // coming to a stop: wait for parked + twist measurement instead of holding
        const float db = presetBypass ? HH_DEADBAND_PRESET : HH_DEADBAND_DRIVE;
        bool any = false;
        for (int i = 0; i < HH_CORNERS; i++)
        {
            if (err[i] < -db)
            {
                out.want[i] = true;
                out.goal[i] = (int)lroundf(tgt[i]);
                out.reason[i] = presetBypass ? HH_REASON_PRESET : HH_REASON_HOLD;
                any = true;
            }
            else if (err[i] > db)
            {
                out.want[i] = true;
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
            // target reached after a preset change
            presetPending_ = false;
        }
        return;
    }

    // ---- parked: hold preset + accepted twist, detect load / leak ----
    // Reject a pure-twist change that appears while parked (ground changed, not load/leak): accept it
    // as terrain instead of leveling it out. Only when there is no baseline reference yet, or the
    // pattern is purely diagonal and pressures do not indicate a load.
    {
        const float eTw = (err[0] + err[3] - err[1] - err[2]) / 4.0f;
        const float plane = (err[0] + err[1] + err[2] + err[3]) / 4.0f;
        float residMax = 0.0f;
        for (int i = 0; i < HH_CORNERS; i++)
        {
            const float r = fabsf(err[i] - plane - twistSign(i) * eTw);
            if (r > residMax)
                residMax = r;
        }
        bool loadLike = false;
        for (int i = 0; i < HH_CORNERS; i++)
            if (err[i] < -HH_DEADBAND_PARKED && haveRef_ && in.pressure[i] > refP_[i] + HH_LOAD_PRESSURE_RISE)
                loadLike = true;
        if (!haveRef_ && fabsf(eTw) > HH_TWIST_ACCEPT && residMax <= HH_TWIST_ACCEPT && !loadLike)
        {
            twistValid_ = true;
            twistW_ += eTw;
            for (int i = 0; i < HH_CORNERS; i++)
            {
                tgt[i] = cornerTarget(i);
                err[i] = in.height[i] - tgt[i];
            }
        }
    }

    const float db = presetBypass ? HH_DEADBAND_PRESET : HH_DEADBAND_PARKED;
    bool any = false;
    for (int i = 0; i < HH_CORNERS; i++)
    {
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
            out.goal[i] = (int)lroundf(tgt[i]);
            out.reason[i] = presetBypass ? HH_REASON_PRESET : (isLeak ? HH_REASON_LEAK : (isLoad ? HH_REASON_LOAD : HH_REASON_HOLD));
            any = true;
        }
        else if (err[i] > db)
        {
            // Height is the control variable: above target (thermal expansion, unload, anything)
            // always vent back to target. Pressure rising without a height change is ignored.
            out.want[i] = true;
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
    bool nearTarget = true;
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
