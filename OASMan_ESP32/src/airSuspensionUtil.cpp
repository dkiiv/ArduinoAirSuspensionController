#include "airSuspensionUtil.h"
#include "manifoldSaveData.h"
#include "vehicleSignals.h"
#include <math.h>
#include <atomic>
#include <mutex>
#include "heightHold.h"
#include "stance.h"
#include "components/in_use_logic.h"
#include "components/profile_index.h"
#include "components/ebrake_debounce.h"
#pragma region variables

static void loadProfileAirOut(); // internal air-out command (defined near loadProfileAirUp)

InputType *pressureInputs[5];
Manifold *manifold;
Compressor *compressor;
AuxillaryOutput *auxillaryOutput;
RfReceiver *rfReceiver;
Wheel *wheel[4];

Adafruit_ADS1115 ADS1115A;
Adafruit_ADS1115 ADS1115B;
Adafruit_ADS1115 ADS1115C;
Adafruit_ADS1115 ADS1115D;
bool ADS1115C_exists;
bool ADS1115D_exists;

Manifold *getManifold()
{
    return manifold;
}
Compressor *getCompressor()
{
    return compressor;
}
AuxillaryOutput *getAuxillaryOutput()
{
    return auxillaryOutput;
}
RfReceiver *getRfReceiver()
{
    return rfReceiver;
}
// InputType *manifoldSafetyWire;

Wheel *getWheel(int i)
{
    return wheel[i];
}

#pragma endregion

#pragma region initialization

void initializeADS()
{
    if (!ADS1115A.begin(ADS_A_ADDRESS))
    {
        Serial.println(F("Failed to initialize ADS A (pressure sensors)"));
#if ADS_MOCK_BYPASS == false
        ESP.restart();
#endif
    }

    if (!ADS1115B.begin(ADS_B_ADDRESS))
    {
        Serial.println(F("Failed to initialize ADS B (height sensors)"));
#if ADS_MOCK_BYPASS == false
        ESP.restart();
#endif
    }

    if (!ADS1115C.begin(ADS_C_ADDRESS))
    {
        ADS1115C_exists = false;
        Serial.println(F("Failed to initialize ADS C (rf receiver)"));
    } else {
        ADS1115C_exists = true;
    }

    if (!ADS1115D.begin(ADS_D_ADDRESS))
    {
        ADS1115D_exists = false;
        Serial.println(F("Failed to initialize ADS D (tank & other)"));
    } else {
        ADS1115D_exists = true;
    }

    // Fast conversions (~1.16 ms vs the ~7.8 ms default 128 SPS) so the closed-loop pressure controller
    // can read bag+tank every tick even with all 4 corners moving. Slightly noisier raw values, which the
    // offset fit + control deadband absorb. ; was: RATE_ADS1115_128SPS (library default)
    ADS1115A.setDataRate(RATE_ADS1115_860SPS);
    ADS1115B.setDataRate(RATE_ADS1115_860SPS);
    ADS1115C.setDataRate(RATE_ADS1115_860SPS);
    ADS1115D.setDataRate(RATE_ADS1115_860SPS);
}

void setupManifold()
{
    initializeADS();

#if SIX_VALVE_MANIFOLD == false

    manifold = new Manifold(
        solenoidFrontPassengerInPin,
        solenoidFrontPassengerOutPin,
        solenoidRearPassengerInPin,
        solenoidRearPassengerOutPin,
        solenoidFrontDriverInPin,
        solenoidFrontDriverOutPin,
        solenoidRearDriverInPin,
        solenoidRearDriverOutPin);

#else

    manifold = new Manifold(
        m6_solenoidFrontPassengerPin,
        m6_solenoidRearPassengerPin,
        m6_solenoidFrontDriverPin,
        m6_solenoidRearDriverPin,
        m6_solenoidChamberTankPin,
        m6_solenoidChamberExhaustPin);

#endif
}

#pragma endregion

#pragma region ebrake

#if EBRAKE_WIRE_FUNCTIONALITY

const int ebrakeSampleSize = AIR_OUT_ON_SHUTOFF_DOUBLE_LOCK_MODE == true ? 2 : 20; // when normal ebrake on, use long sample of 20 samples (2 seconds). When doing double lock mode, only take 2 samples (100ms per sample) to make it a bit more snappy on time
int ebrakeCounter = 0;
bool ebrakeOn = false;

InputType *ebrakeWire;
void ebrakeWireSetup()
{
    ebrakeWire = ebrakeInput;
}

void ebrakeWireLoop()
{
    // when e brake is not engaged, the 3.3v through the 10k resistor goes to the esp32. That means we get a high reading when ebrake is off. When ebrake is on, we get a low reading
    bool previousReading = ebrakeOn;
    // Engage after ebrakeSampleSize consecutive LOW samples; release on the first HIGH.
    // Do not use sampleReading() here: its boolean average treats a single LOW in the window as true.
    EbrakeDebounceState ebrakeState =
        ebrakeDebounceStep(ebrakeCounter, ebrakeWire->digitalRead() == LOW, ebrakeSampleSize);
    ebrakeCounter = ebrakeState.counter;
    ebrakeOn = ebrakeState.on;

#if ENABLE_AIR_OUT_ON_SHUTOFF
#if AIR_OUT_ON_SHUTOFF_DOUBLE_LOCK_MODE

    if (!isVehicleOn())
    {
        static long lastOnTime = millis();
        if (ebrakeOn) // important to use ebrakeOn instead of isEBrakeOn() because isEBrakeOn() will always return false when AIR_OUT_ON_SHUTOFF_DOUBLE_LOCK_MODE is enabled
        {
            long currentReadTime = millis();
            if (previousReading == false)
            {
                if (currentReadTime - lastOnTime < AIR_OUT_ON_SHUTOFF_DOUBLE_LOCK_MODE_TIME)
                {
                    // pressed twice within timeframe
                    // check air out on shutoff enabled
                    if (getairOutOnShutoff())
                    {
                        loadProfileAirOut(); // packet 0 should be the lowest setting!
                    }
                }
            }
            lastOnTime = currentReadTime;
        }
    }
#endif
#endif
}

bool isEBrakeOn()
{
    #if AIR_OUT_ON_SHUTOFF_DOUBLE_LOCK_MODE
    return false;
    #endif
    return ebrakeOn;
}

#else

void ebrakeWireSetup()
{
}
void ebrakeWireLoop()
{
}
bool isEBrakeOn()
{
    return false;
}

#endif

#pragma endregion

#pragma region speed_detection

// TODO: Implement GPS functionality
bool gps_exists = false;
int getVehicleSpeed() {
    return 0;
}
bool isGPSCurrentlyAccurate() { // this will error on the side of caution, so we can always be sure our gps readings are accurate/safe
    return true;
}

// This function should not be used as a trigger on it's own, it should only be used as a check upon user interaction.
// 'dontTrustEBrakeAlone' will make it so it skips the ebrake check by ittself, because in a stricter moder we may not want to trust only the ebrake
// 'requireBothAccAndEbrake' will make it so it requires both the accessory wire and the ebrake to be on to return true. GPS will still return true on it's own tho if it is working. 
bool isVehicleParked(bool dontTrustEBrakeAlone, bool requireBothAccAndEbrake_or_GPS) {

    if (requireBothAccAndEbrake_or_GPS) {
        dontTrustEBrakeAlone = true; // we are pairing both the acc and ebrake together, so skip the single ebrake check.
    }
        
    // pretty simple, if gps is working and we are moving less than 3mph, we will assume we are parked. This is highly reliable since we have essentially 100% accuracy knowing if the gps is working or not.
    if (gps_exists && isGPSCurrentlyAccurate()) {
        if (getVehicleSpeed() < 4) {
            return true; // vehicle is parked if less than 5mph
        } else {
            return false; // vehicle is moving more than 5mph, so it is not parked.
        }
    }

    // don't trust e-brake if we are in strict mode
    if (dontTrustEBrakeAlone == false) {
        // ebrake is slightly less of a reliable source of whether or not the vehicle is parked because it is highly likely a user may try to bypass it, so we put it after the gps check.
        if (isEBrakeOn()) { //I consider this safe because for isEBrakeOn to return true, it must have been on for at least 2 seconds. 
            return true; // if the ebrake is on, we can assume the vehicle is parked
        }
        if (!isEBrakeOn()) {
            // ebrake being disengaged doesn't necessarily mean the vehicle is driving or parked, it could be either, so don't return anything here.
        }
    }

    #if ACCESSORY_WIRE_FUNCTIONALITY
    // We can assume that if the vehicle is off, it is parked, and if it is on, it is not parked.
    return isVehicleOn() == false && (requireBothAccAndEbrake_or_GPS == true ? isEBrakeOn() : true);
    #endif

    // We don't know basically anything, so return false. This is for v2 firmwares because they don't have acc.
    return false;

}

#pragma endregion

// "Parked" for RF / sensorless: once a CAN bridge has been seen, only live CAN proves it.
bool isParkedForRemote()
{
#if ENABLE_CAN_BRIDGE
    if (vehicleSignalsBridgeEverSeen())
    {
        VehicleSignals v;
        return vehicleSignalsGet(v) && v.awake && v.gearValid && v.gear == CAN_GEAR_P && v.speedValid &&
               v.speedMs <= 0.2f;
    }
#endif
    return isVehicleParked();
}

#pragma region wheel_functions

bool isAnyWheelActive()
{
    for (int i = 0; i < 4; i++)
    {
        if (getWheel(i)->isActive())
        {
            return true;
        }
    }
    return false;
}

// function renamed to 'bag stretch'
// Returns true if the wheel accepted the goal OR was already at the requested value (no motion
// needed). Returns false when the wheel refused it (target out of range, height-sensor fault, an
// automatic routine is running, or pressure mode cannot fill because the tank is lower than the bag).
static bool initPressureGoalWithStretch(byte wheelNum, int goal, bool autoSource, bool twistAdjusted)
{
    Wheel *w = getWheel(wheelNum);
    if (twistAdjusted)
    {
        // Parked twist-adjusted explicit preset: tagged so a parked->driving transition cancels it
        // and the flat driving target can take over.
        return w->initPressureGoalTwisted(goal);
    }
    int belowP = getAirUpBagStretchTriggerBelowPressure();
    int unroll = getAirUpBagStretchPressure();
    // the functionality of this feature was changed a bit from the original idea. I've kind of deemed the original idea of 'going past the pressure' kind of useless on it's own, as it's just going to make almost every time you go to a preset be inaccurate.
    // instead what this function will do is check if the current pressure is below the AirUpBagStretchTriggerBelowPressure, which by default is 40psi, and if it is, it will go to the AirUpBagStretchPressure pressure + goal first in order to stretch the bag out.
    if (!autoSource && // automatic goals (rise-on-start) are single-stage and cancellable
        !getheightSensorMode() && // don't do this feature if height sensor mode is enabled
        unroll > 0 && // unroll being 0 is functionally disabled
        //goal < unroll && // only run if the goal pressure is below stretch pressure, otherwise no need to stretch if it's already going past it // UPDATE: unroll is now just an addition to goal, so this check is unnecessary
        goal > w->getSelectedInputValue() && // only run if we are airing up
        w->getSelectedInputValue() < belowP) // only run if the current pressure is below the AirUpBagStretchTriggerBelowPressure
    {
        return w->initPressureGoal(goal + unroll, true, [w, goal]()
                                   { w->initPressureGoal(goal); }); //this could technically be initPressureGoalWithStretch (recursive) but with a chance of an infinite loop, so we will go straight to initPressureGoal for now unless we want to add more functionality and failsafe checks to initPressureGoalWithStretch in the future
    }
    else if (autoSource)
    {
        return w->initPressureGoalRise(goal);
    }
    return w->initPressureGoal(goal);
}

std::atomic<uint8_t> activeProfileIndex{0};
std::atomic<bool> activeProfileCommanded{false};
// Deferred rise-on-start request state (kept early so explicit user commands can cancel it).
static std::atomic<bool> s_riseOnStartPending{false};
static uint32_t s_riseSinceMs = 0;
static std::atomic<uint32_t> s_userPresetEpoch{0};
static uint8_t s_riseIssued = 0; // wheels already given their rise goal
static uint8_t s_riseTries = 0;  // eligible attempts left after a partial issue
// Serializes explicit vs rise-on-start preset loads across BLE/RF/controller/main tasks so an
// explicit user preset can never be overwritten by a concurrent rise-on-start activeProfile store.
static std::mutex s_presetLoadMx;
byte getActiveProfileIndex()
{
    // Before any preset command, height hold targets the configured base profile rather than
    // implicitly assuming profile 0 (which the user may have customized). Sanitize the fallback:
    // baseProfile can be set by a BLE client or a corrupt NVS entry, and readProfile() indexes
    // the fixed profile[] array with it.
    const long long raw = activeProfileCommanded.load() ? (long long)activeProfileIndex.load() : (long long)getbaseProfile();
    return (byte)profileIndexSanitized(raw, MAX_PROFILE_COUNT, RIDE_HEIGHT_PRESET_NUMBER);
}

// Height hold calls this on the parked->driving transition: profile 0 (air out) is only a one-off
// command and must not remain the hold target while driving (or after stopping at a light). The
// index-0 check is repeated under the preset lock so a preset the user just chose is not overwritten.
void switchActiveProfileOffAirOut()
{
    std::lock_guard<std::mutex> lk(s_presetLoadMx);
    if (getActiveProfileIndex() == 0)
    {
        activeProfileIndex.store((uint8_t)RIDE_HEIGHT_PRESET_NUMBER);
        activeProfileCommanded.store(true);
    }
}

static bool loadProfileAirUpInternal(int profileIndex, bool autoSource, bool airOut = false)
{
    std::lock_guard<std::mutex> lk(s_presetLoadMx);
    if (!profileIndexValid(profileIndex, MAX_PROFILE_COUNT))
    {
        return false;
    }
    if (autoSource)
    {
        // Checked under the lock: a user load that cleared pending before us wins in either order.
        if (!s_riseOnStartPending.load())
            return false;
        // Never preempt Protective / User goals; only touch wheels that have not had their rise goal yet,
        // so a wheel that refuses (e.g. latched sensor fault) cannot make the retry fight height hold/twist.
        bool busy = false;
        for (int i = 0; i < 4; i++)
        {
            if (s_riseIssued & (1u << i))
                continue;
            if (heightHoldEnabled())
                getWheel(i)->cancelAutoGoalIfActive(true, false, true);
            busy |= getWheel(i)->isActive();
        }
        if (busy)
            return false;
    }
    // Air-out (shutdown / e-brake double-lock) loads the lowest profile as a one-off command; it
    // must NOT become the active height-hold ride preset (profile 0 is the air-out preset). Only an
    // explicit preset selection updates the active profile.
    if (!airOut)
    {
        // Publish the index before the "commanded" flag: a reader that sees commanded=true is then
        // guaranteed to observe the new index (seq_cst stores).
        activeProfileIndex.store((uint8_t)profileIndex);
        activeProfileCommanded.store(true);
        // An explicit preset load supersedes any active stance; height hold would otherwise keep
        // applying the stance targets. The internal profile-0 air-out command keeps it.
        stanceEndForPresetLoad(false);
    }
    // load profile then air up
    ProfileRaw p = readProfile(profileIndex);
    int goals[4] = {p.pressure[WHEEL_FRONT_PASSENGER], p.pressure[WHEEL_REAR_PASSENGER],
                    p.pressure[WHEEL_FRONT_DRIVER], p.pressure[WHEEL_REAR_DRIVER]};
    // Height-sensor mode with the height-hold controller: a preset change while parked on a twisted
    // spot keeps the accepted ground twist (preset + twist per corner) instead of leveling it away.
    // Air-out goals are absolute zeros/levels, never twist-adjusted; rise-on-start goals are the
    // flat preset (no twist offsets).
    bool twistAdjusted = false;
    if (getheightSensorMode() && heightHoldEnabled())
    {
        if (!autoSource)
            heightHoldCancelAutoGoals(false); // user preset / air-out preempts automatic work
        if (!airOut && !autoSource)
            twistAdjusted = heightHoldAdjustPresetGoals(goals);
    }
    if (autoSource)
    {
        for (int i = 0; i < 4; i++)
            if (!(s_riseIssued & (1u << i)) && initPressureGoalWithStretch(i, goals[i], true, false))
                s_riseIssued |= (uint8_t)(1u << i);
        return s_riseIssued == 0x0F;
    }
    bool allIssued = true;
    for (int i = 0; i < 4; i++)
        allIssued &= initPressureGoalWithStretch(i, goals[i], autoSource, twistAdjusted);
    return allIssued;
}

void loadProfileAirUp(int profileIndex)
{
    // Explicit user preset supersedes any pending cold-boot rise-on-start request. Only a valid
    // index counts as an intervention (a malformed packet must not cancel pending rise).
    if (profileIndexValid(profileIndex, MAX_PROFILE_COUNT))
    {
        s_userPresetEpoch.fetch_add(1);
        s_riseOnStartPending.store(false);
    }
    (void)loadProfileAirUpInternal(profileIndex, false, false);
}

bool loadProfileAirUpAuto(int profileIndex)
{
    return loadProfileAirUpInternal(profileIndex, true, false);
}

// Internal air-out command (airOutWithSafetyCheck / e-brake double-lock): use profile 0's goals but
// do not record it as the active ride profile and do not apply parked twist offsets.
static void loadProfileAirOut()
{
    s_userPresetEpoch.fetch_add(1);
    s_riseOnStartPending.store(false); // user air-out/ebrake supersedes a pending rise-on-start
    (void)loadProfileAirUpInternal(0, false, true);
}

void airOutWithSafetyCheck()
{
#if ENABLE_AIR_OUT_ON_SHUTOFF
#if !AIR_OUT_ON_SHUTOFF_DOUBLE_LOCK_MODE
    // regarding the second parameter, true means we require both the accessory wire and the ebrake to be on to return true. This function already executes within the acc being off, but we need that double check of the ebrake also being enabled. If we didn't have the hard ebrake check then this would always return true because the acc is off, but we want to be extremely strict here and verify that both the car is off and the ebrake is pulled. (GPS will still return true on it's own tho if it is enabled)
    if (isVehicleParked(true, true))
    {
        if (getairOutOnShutoff())
        {
            loadProfileAirOut(); // packet 0 should be the lowest setting!
        }
    }
#endif
#endif
}

#pragma endregion

#pragma region accessory_wire

bool vehicleOn = true; // want this to be true to begin so it sets the current time first thing so it knows it was on and doesn't run the off routine first.
// True only after the first debounced vehicle-on sample has been collected; prevents automatic
// actuation (compressor / maintain) during the boot window before the ACC state is known.
bool vehicleOnInitialized = false;
unsigned long lastTimeLive = 0;
bool isVehicleOn()
{
#if ENABLE_CAN_BRIDGE
    return vehicleOn && vehicleOnInitialized;
#else
    return vehicleOn;
#endif
}

// Vehicle ON for automatic air-up / hold / compressor decisions (stricter than isVehicleOn()):
// the phone app is connected (CAN-bridge client role excluded from the count), or with a CAN bridge
// the car is not in Park / is moving, or on accessory-wire builds the ACC wire is on.
// A parked, awake car with nobody in it and no phone app is NOT "in use".
bool isVehicleInUse()
{
    InUseInputs in = {};
    in.motionUnresolved = vehicleSignalsMotionUnresolved();
    VehicleSignals v;
    in.haveBridge = vehicleSignalsBridgeConnected() && vehicleSignalsGet(v);
    if (in.haveBridge)
    {
        in.bridgeAwake = v.awake;
        in.bridgeGearValid = v.gearValid;
        in.bridgeGear = v.gear;
        in.bridgeSpeedValid = v.speedValid;
        in.bridgeSpeedMs = v.speedMs;
    }
    in.bleClientCount = getBLEConnectedClientCount();
#if BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON
    in.btOnlyBoard = true;
    in.accBoard = false;
    in.accWireOn = false;
#elif ACCESSORY_WIRE_FUNCTIONALITY
    in.btOnlyBoard = false;
    in.accBoard = true;
    in.accWireOn = isVehicleOn();
#else
    in.btOnlyBoard = false;
    in.accBoard = false;
    in.accWireOn = false;
#endif
    return computeVehicleInUse(in);
}

bool isKeepAliveTimerExpired()
{
    // Wrap-safe elapsed-time comparison; the minutes->ms product is uint32_t (same meaning as before).
    const uint32_t durationMs = getsystemShutoffTimeM() * 60u * 1000u;
    return (uint32_t)(millis() - lastTimeLive) > durationMs;
}

bool isKeepAliveTimeReadyForShutdownRoutine()
{
    return (uint32_t)(millis() - lastTimeLive) > (uint32_t)AIR_OUT_AFTER_SHUTDOWN_MS; // 5 seconds before choosing it is actually shut down... sure why not
}

// in the future we can call this from bluetooth functions to keep the device alive longer if actively using bluetooth while the vehicle is off
void notifyKeepAlive()
{
    lastTimeLive = millis();
}

bool forceShutoff = false;

#ifdef ACCESSORY_WIRE_FUNCTIONALITY

InputType *accessoryWire;
InputType *outputKeepESPAlive;
static int s_accSampleCount = 0;
void accessoryWireSetup()
{
    accessoryWire = accessoryInput;
    outputKeepESPAlive = outputKeepAlivePin;
    outputKeepESPAlive->digitalWrite(LOW);
    lastTimeLive = millis();
    vehicleOnInitialized = false;
    s_accSampleCount = 0;
}
const int accessoryWireSampleSize = 5;
bool vehicleOnHistory[accessoryWireSampleSize];
int vehicleOnCounter = 0;
bool hasJustShutoff = true;
void accessoryWireLoop()
{
    bool previousVehicleOn = vehicleOn;
#if BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON
#if ENABLE_CAN_BRIDGE
    // Bridge connected: the car's own CAN state (awake / sleep) is the vehicle-on signal. No bridge
    // (bench / phone-only builds): legacy behaviour, an authenticated BLE phone/UI client = vehicle on.
    {
        bool vehicleOnSource;
        if (vehicleSignalsBridgeConnected() && !vehicleSignalsCanCaution())
            vehicleOnSource = vehicleSignalsAwake();
        else if (vehicleSignalsBridgeSeenRecently(60000))
            vehicleOnSource = true; // link lost/stale: side of caution for 60 s after the last FRESH report
        else
            vehicleOnSource = getBLEConnectedClientCount() > 0;
        sampleReading(vehicleOn, vehicleOnSource, vehicleOnHistory, vehicleOnCounter, accessoryWireSampleSize);
    }
#else
    sampleReading(vehicleOn, getBLEConnectedClientCount() > 0, vehicleOnHistory, vehicleOnCounter, accessoryWireSampleSize);
#endif
#else
    sampleReading(vehicleOn, accessoryWire->digitalRead() == HIGH, vehicleOnHistory, vehicleOnCounter, accessoryWireSampleSize);
    #endif
    if (++s_accSampleCount >= accessoryWireSampleSize)
    vehicleOnInitialized = true;
    if (isVehicleOn())
    {
        if (previousVehicleOn == false) {
            getAuxillaryOutput()->setDoStartupEvent(true);
        }
        // accessory wire is supplying 12v (car on)
        notifyKeepAlive();
        hasJustShutoff = false;
    }
    else
    {
        // vehicle is off... first check if 5 seconds have passed
        if (isKeepAliveTimeReadyForShutdownRoutine())
        {
            // one time check that it just happened for the first time
            if (hasJustShutoff == false)
            {
                hasJustShutoff = true;
                // actually check if air out code is enabled and do as asked
                airOutWithSafetyCheck();
                getAuxillaryOutput()->setDoShutdownEvent(true);
            }
        }
    }
#if BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON
    // vehicle on/off is driven by bluetooth connectivity, so keep the accessory output latched high
    outputKeepESPAlive->digitalWrite(HIGH);
#else
    if (isKeepAliveTimerExpired() || forceShutoff)
    {
        Serial.println("Shutting down");
        outputKeepESPAlive->digitalWrite(LOW); // acc wire has been off for some time, shut down system
        delay(500);
    }
    else
    {
        outputKeepESPAlive->digitalWrite(HIGH);
    }
#endif
    forceShutoff = false;
}

#else
void accessoryWireSetup()
{
    vehicleOn = true;
    vehicleOnInitialized = true;
}
void accessoryWireLoop()
{
    vehicleOn = true;
    vehicleOnInitialized = true;
}
#endif

#pragma endregion

#pragma region rise_on_start
// Cold-boot "rise on start" is deferred: wait for a stable, healthy vehicle-in-use (and no CAN
// caution) before loading the preset, so it can never air down while the vehicle is off.
// (s_riseOnStartPending / s_riseSinceMs are defined above so explicit user loads can cancel them.)

void requestRiseOnStart()
{
    s_riseIssued = 0;
    s_riseTries = 0;
    s_riseOnStartPending.store(true);
    s_riseSinceMs = 0;
}

void riseOnStartLoop()
{
#if ENABLE_CAN_BRIDGE
    if (!s_riseOnStartPending.load())
        return;
    const uint32_t now = millis();
    // Deferred automatic preset: requires stable vehicle-in-use, no CAN caution, AND fresh valid
    // speed evidence from the bridge (never load a bidirectional preset on untrusted/missing data).
    // Without a bridge this stays pending (riseOnStart requires the CAN bridge).
    VehicleSignals v = {};
    const bool healthySpeed = vehicleSignalsGet(v) && v.speedValid && !vehicleSignalsCanCaution();
    if (getsafetyMode() || !isVehicleInUse() || !healthySpeed)
    {
        s_riseSinceMs = 0;
        return;
    }
    if (!s_riseSinceMs)
        s_riseSinceMs = now ? now : 1;
    if (now - s_riseSinceMs >= 1500)
    {
        const uint32_t epoch = s_userPresetEpoch.load();
        if (loadProfileAirUpAuto(RIDE_HEIGHT_PRESET_NUMBER))
            s_riseOnStartPending.store(false);
        else if (s_userPresetEpoch.load() != epoch)
            s_riseOnStartPending.store(false); // explicit user preset intervened: user wins
        else if (++s_riseTries >= 40)
            s_riseOnStartPending.store(false); // ~60 s of eligible attempts: give up, leave height hold in charge
        else
            s_riseSinceMs = now ? now : 1; // delayed/refused by a wheel: keep pending and retry
    }
#endif
}
#pragma endregion

void downAllBags(int time)
{
    manifold->get(SOLENOID_INDEX::FRONT_PASSENGER_OUT)->open();
    manifold->get(SOLENOID_INDEX::REAR_PASSENGER_OUT)->open();
    manifold->get(SOLENOID_INDEX::FRONT_DRIVER_OUT)->open();
    manifold->get(SOLENOID_INDEX::REAR_DRIVER_OUT)->open();
    delay(time);
    manifold->get(SOLENOID_INDEX::FRONT_PASSENGER_OUT)->close();
    manifold->get(SOLENOID_INDEX::REAR_PASSENGER_OUT)->close();
    manifold->get(SOLENOID_INDEX::FRONT_DRIVER_OUT)->close();
    manifold->get(SOLENOID_INDEX::REAR_DRIVER_OUT)->close();
}

void upAllBags(int time)
{
    manifold->get(SOLENOID_INDEX::FRONT_PASSENGER_IN)->open();
    manifold->get(SOLENOID_INDEX::REAR_PASSENGER_IN)->open();
    manifold->get(SOLENOID_INDEX::FRONT_DRIVER_IN)->open();
    manifold->get(SOLENOID_INDEX::REAR_DRIVER_IN)->open();
    delay(time);
    manifold->get(SOLENOID_INDEX::FRONT_PASSENGER_IN)->close();
    manifold->get(SOLENOID_INDEX::REAR_PASSENGER_IN)->close();
    manifold->get(SOLENOID_INDEX::FRONT_DRIVER_IN)->close();
    manifold->get(SOLENOID_INDEX::REAR_DRIVER_IN)->close();
}

double averageBags()
{
    getWheel(WHEEL_FRONT_PASSENGER)->readInputs();
    getWheel(WHEEL_REAR_PASSENGER)->readInputs();
    getWheel(WHEEL_FRONT_DRIVER)->readInputs();
    getWheel(WHEEL_REAR_DRIVER)->readInputs();
    return (double)(getWheel(WHEEL_FRONT_PASSENGER)->getSelectedInputValue() + getWheel(WHEEL_REAR_PASSENGER)->getSelectedInputValue() + getWheel(WHEEL_FRONT_DRIVER)->getSelectedInputValue() + getWheel(WHEEL_REAR_DRIVER)->getSelectedInputValue()) / 4.0;
}

#pragma region pressure sensor learn

namespace PressureSensorCalibration
{

    void getPinPressures(float pressures[5])
    {
        for (int i = 0; i < 5; i++)
        {
            pressures[i] = readPinPressure(pressureInputs[i], false);
        }
    }

    bool isAnyBagMaxxed(float pressures[5])
    {
        for (int i = 0; i < 5; i++)
        {
            if (pressures[i] > 100)
                return true;
        }
        return false;
    }

    int getHighestPressureIndex(float pressures[5])
    {
        int highestIndex = 0;
        float highestNum = pressures[0];
        for (int i = 1; i < 5; i++)
        {
            if (pressures[i] > highestNum)
            {
                highestIndex = i;
                highestNum = pressures[i];
            }
        }
        return highestIndex;
    }

    int getHighestChangedPressureIndex(float previousPressures[5])
    {
        float changedPressures[5];
        getPinPressures(changedPressures);
        for (int i = 0; i < 5; i++)
        {
            changedPressures[i] = changedPressures[i] - previousPressures[i];
        }
        return getHighestPressureIndex(changedPressures);
    }

    void doBagPressureCheck(int &saveTo, Solenoid *solenoid)
    {
        float startPressures[5];
        getPinPressures(startPressures);
        solenoid->open();
        delay(2 * 1000); // 2 seconds probably fine
        solenoid->open();
        delay(500); // wait for pressures to stabilize
        saveTo = getHighestChangedPressureIndex(startPressures);
    }

    void learnPressureSensorsRoutine()
    {
        // Assume pressure sensor value is correct. ie default 232.
        int IDX_FRONT_PASSENGER;
        int IDX_REAR_PASSENGER;
        int IDX_FRONT_DRIVER;
        int IDX_REAR_DRIVER;
        int IDX_TANK;

        // STEP 1: Air out all bags
        downAllBags(20 * 1000);

        delay(500); // wait for pressures to stabilize

        float pressures[5];
        getPinPressures(pressures);

        // STEP 2: Fill up tank with compressor until we get 100 as our reading or for 30 seconds
        // first check if we already have one pressure that is full (aka tank is already full)
        if (!isAnyBagMaxxed(pressures))
        {
            compressor->getOverrideSolenoid()->open();
            unsigned long startTime = millis();
            while (millis() < startTime + 30 * 1000)
            {
                getPinPressures(pressures);
                // check tank pressure just in case it's already full
                if (isAnyBagMaxxed(pressures))
                {
                    // turn off compressor if any are over 100
                    compressor->getOverrideSolenoid()->close();
                }
                delay(5);
            }
            compressor->getOverrideSolenoid()->close();
        }

        // STEP 3: Tank sensor is the sensor with the highest pressure
        IDX_TANK = getHighestPressureIndex(pressures);

        // STEP 4: Do routine for each bag
        // TODO: Finish this and then implement the controller side/bluetooth
        delay(500);
        doBagPressureCheck(IDX_FRONT_PASSENGER, manifold->get(SOLENOID_INDEX::FRONT_PASSENGER_IN));
        doBagPressureCheck(IDX_FRONT_DRIVER, manifold->get(SOLENOID_INDEX::FRONT_DRIVER_IN)); // this used to be the 3rd one but i changed it to the second because generally we want to air up the front first to avoid cracking a splitter
        doBagPressureCheck(IDX_REAR_PASSENGER, manifold->get(SOLENOID_INDEX::REAR_PASSENGER_IN));
        doBagPressureCheck(IDX_REAR_DRIVER, manifold->get(SOLENOID_INDEX::REAR_DRIVER_IN));

        setpressureInputTank(IDX_TANK);
        setpressureInputFrontPassenger(IDX_FRONT_PASSENGER);
        setpressureInputRearPassenger(IDX_REAR_PASSENGER);
        setpressureInputFrontDriver(IDX_FRONT_DRIVER);
        setpressureInputRearDriver(IDX_REAR_DRIVER);

        delay(500);
        ESP.restart(); // reboot this bih
    }
}

#pragma endregion

#pragma region LED_functions

CRGB leds[LED_NUM];
void setupLEDs()
{
    // Initialize FastLED
    FastLED.addLeds<LED_TYPE, LED_PIN, LED_COLOR_ORDER>(leds, LED_NUM);
    FastLED.setBrightness(50);  // Set brightness (0-255)
    
    // Set all LEDs to red
    fill_solid(leds, LED_NUM, CRGB::DarkCyan);
    FastLED.show();
}

#pragma endregion