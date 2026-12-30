#include "stance.h"

#include <atomic>

#include "airSuspensionUtil.h"
#include "heightHold.h"
#include "manifoldSaveData.h"
#include "vehicleSignals.h"

static std::atomic<uint8_t> s_stance{STANCE_NONE};

// Fresh CAN speed/gear evidence, the same standard the height-hold controller uses.
static bool liveVehicle(uint8_t &gear, float &mph)
{
    if (vehicleSignalsCanCaution())
        return false;
    VehicleSignals v;
    if (!vehicleSignalsGet(v) || !v.speedValid || !v.gearValid)
        return false;
    gear = v.gear;
    mph = stanceMphFromMs(v.speedMs);
    return true;
}

void stanceSetup()
{
    s_stance.store(STANCE_NONE);
}

uint8_t stanceGet()
{
    return s_stance.load();
}

bool stanceRequest(uint8_t stance, bool on)
{
    if (!stanceIdKnown(stance))
        return false;
    if (!on)
    {
        // Off needs no live CAN evidence (works during caution) and no height-hold state: only
        // the active stance itself, or an already-off state, may be switched off.
        const uint8_t cur = s_stance.load();
        if (!stanceOffAllowed(cur, stance))
            return false;
        if (cur == stance)
        {
            s_stance.store(stanceOffNext(cur, stance));
            Serial.printf("STANCE: %u off by command\n", (unsigned)stance);
        }
        return true; // switching off something already off is fine
    }
    // Stances are a height-sensor feature: the hold controller is what carries them.
    if (!heightHoldEnabled())
        return false;
    uint8_t gear = 0;
    float mph = 0.0f;
    if (!liveVehicle(gear, mph))
        return false;
    const uint8_t cur = s_stance.load();
    if (cur != STANCE_NONE)
        return false; // one stance at a time
    if (!stanceCanEngage(stance, gear, mph))
    {
        Serial.printf("STANCE: refused %u at gear %u %.1f mph\n", (unsigned)stance, (unsigned)gear, (double)mph);
        return false;
    }
    s_stance.store(stance);
    Serial.printf("STANCE: %u on at gear %u %.1f mph\n", (unsigned)stance, (unsigned)gear, (double)mph);
    return true;
}

void stanceLoop()
{
    const uint8_t cur = s_stance.load();
    if (cur == STANCE_NONE)
        return;
    if (!heightHoldEnabled())
    {
        s_stance.store(STANCE_NONE);
        return;
    }
    uint8_t gear = 0;
    float mph = 0.0f;
    if (!liveVehicle(gear, mph))
    {
        // Lost speed/gear evidence: side of caution. End the stance; height hold drops to fill-only.
        s_stance.store(STANCE_NONE);
        Serial.println("STANCE: off, no fresh CAN evidence");
        return;
    }
    if (stanceMustEnd(cur, gear, mph))
    {
        s_stance.store(STANCE_NONE);
        Serial.printf("STANCE: %u ended at gear %u %.1f mph\n", (unsigned)cur, (unsigned)gear, (double)mph);
    }
}

void stanceEndForPresetLoad(bool internalAirOut)
{
    const uint8_t cur = s_stance.load();
    const uint8_t next = stanceAfterPresetLoad(cur, internalAirOut);
    if (next != cur)
    {
        s_stance.store(next);
        Serial.println("STANCE: ended by explicit preset load");
    }
}

bool stanceTargets(float out[4])
{
    const uint8_t cur = s_stance.load();
    if (cur == STANCE_NONE || !getheightSensorMode())
        return false;
    const ProfileRaw lo = readProfile(STANCE_PRESET_LOW);
    const ProfileRaw me = readProfile(STANCE_PRESET_MED);
    const ProfileRaw hi = readProfile(STANCE_PRESET_HIGH);
    const ProfileRaw ac = readProfile(getActiveProfileIndex());
    const float maxH = getHeightSensorMax();
    for (int i = 0; i < 4; i++)
    {
        const float low = (float)lo.pressure[i], med = (float)me.pressure[i], high = (float)hi.pressure[i];
        const bool front = (i == WHEEL_FRONT_PASSENGER || i == WHEEL_FRONT_DRIVER);
        float t = (float)ac.pressure[i];
        if (cur == STANCE_AIR_OUT)
            t = 0.0f;
        else if (cur == STANCE_CHEETAH)
            t = front ? stanceLevelToHeight(0.25f, low, med, high) : stanceLevelToHeight(1.5f, low, med, high);
        else if (cur == STANCE_AXLE_LIFT && front)
        {
            const float lift = stanceLevelToHeight(1.5f, low, med, high);
            if (lift > t)
                t = lift; // never lower the nose
        }
        out[i] = t < 0.0f ? 0.0f : (t > maxH ? maxH : t);
    }
    return true;
}
