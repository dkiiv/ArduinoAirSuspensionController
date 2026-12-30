#ifndef wheel_h
#define wheel_h

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <atomic>
#include <mutex>
#include <functional>
#include <user_defines.h>
#include "input_type.h"
#include "solenoid.h"
#include "compressor.h"
#include "manifoldSaveData.h"
#include "../aiPressureUtil.h" // getPredictedBagPressure / recordLearnSample

class Manifold; // from manifold.h, forward reference

class Wheel
{
private:
    InputType *pressurePin;
    InputType *levelSensorPin;
    byte thisWheelNum;

    byte pressureGoal;
    unsigned long routineStartTime;

    float pressureValue = 0.0f;
    float levelValue = 0.0f;

    int s_AirIn;
    int s_AirOut;

    // Sensorless levelling per-corner runtime state (see Wheel::heightsensorlessLevelling())
    float slLastSample = 0;             // pressure-stability window reference reading
    unsigned long slParkedSince = 0;    // when continuous parked state began (0 = not parked)
    unsigned long slLastInstabilityDetectedTimeMS = 0;    // when current pressure-stable window began (0 = none)
    unsigned long slLastCorrection = 0; // last correction time (for cooldown)
    int8_t slSameDirCount = 0;          // signed run-length of same-direction corrections
    // Baseline capture (see Wheel::sensorlessCaptureBaseline())
    unsigned long slValvesClosedSince = 0; // when all valves last became closed (0 = a valve is open)
    bool slBaselineCaptured = false;       // captured the baseline once for the current valve-close event
    byte directlySetPressure = 0; // This is the 'real' pressure that is read after any valve movement. This is our 'expected' pressure in a sense. This is tracked by the sensorlessCaptureBaseline and is only usable when slBaselineCaptured is true.

    void goalRoutine();
    // Fine precision phase: short valve bursts to the exact pressure. True = landed on goal.
    bool achieveFineGoal();
    // Block until the reading holds within `band` for SETTLE_STABLE_MS, then return it (valves closed).
    double waitForStableReading(int band);
    // Open `valve` for `ms`, then close it. Used by the fine phase.
    void openValveForMs(Solenoid *valve, uint32_t ms);
    // Undo a bad vent (height-mode guard): open the air-up solenoid for roughly openMs (capped 1 s).
    void undoVentWithAirUp(uint32_t openMs);
    // Log an offset sample from a manual valve move (watched by valve state each Wheel::loop tick).
    void captureManualOffsetSample();
    bool manualValveWasOpen = false;
    bool manualUp = false;                // direction of the tracked manual move (picks the settle time)
    uint32_t manualSettleUntil = 0;       // while non-zero: valve closed, waiting to read the settled bag
    uint8_t manualFlowBag = 0, manualFlowTank = 0;
    SOLENOID_AI_INDEX manualAiIndex = AI_MODEL_UNDEFINED;
    void maintainPressure();
    void heightsensorlessLevelling();
    void pressureCaptureBaseline();
    void nullifySensorlessBaseline();
    void markInstability(float current);

    bool onlyAirUp = false;
    std::function<void()> onPressureGoalComplete;
    // Height-mode valve response guard state (see components/valve_guard.h). A latched fault blocks
    // automatic height goals until the height reading changes plausibly (>= clear delta) or height
    // mode is turned off; explicit User goals are still accepted.
    std::atomic<bool> heightSensorFault{false};
    float heightSensorFaultValue = 0.0f;
    bool heightGuardTripped = false; // this goal's coarse/fine guard tripped: stop recheck rounds too
    bool heightSensorFaultActive() const { return heightSensorFault.load(); }
    void setHeightSensorFault(float reading);
    void updateHeightSensorFault();
    // Goal arbitration: an automatic (height-hold) goal never overwrites a running goal; an explicit
    // user goal queues behind it and cancels the active routine. Auto goals can be cancelled on
    // OFF / CAN caution.
    // Goal provenance: explicit user commands are preserved through OFF/CAUTION and may preempt a
    // running routine; every automatic source is cancellable. Protective = automatic min-ride air-up
    // fill that must be allowed to finish while CAUTION persists (but is cancelled OFF).
    enum class GoalSource : uint8_t
    {
        User = 0,
        HeightHold = 1,
        Protective = 2, // min-ride air-up: survives CAUTION, cancelled OFF
        Maintain = 3,   // legacy maintain-pressure auto-fill
        Sensorless = 4, // legacy sensorless-leveling auto goal
        RiseOnStart = 5, // deferred rise-on-start auto preset
    };
    std::atomic<uint8_t> goalSource{(uint8_t)GoalSource::User};
    std::atomic<bool> cancelGoalRequested{false};
    std::recursive_mutex goalMx; // serializes goal command / pending / arm state across tasks
    bool twistAdjusted = false; // User goal carried parked ground-twist offsets
    bool pendingGoalValid = false;
    int pendingGoal = 0;
    bool pendingOnlyAirUp = false;
    uint8_t pendingSource = (uint8_t)GoalSource::User;
    bool pendingTwistAdjusted = false;
    std::function<void()> pendingOnComplete;
    bool initPressureGoalInternal(int newPressure, bool onlyAirUp, std::function<void()> onComplete, GoalSource source,
                                  bool twist = false);
    void armGoalInternal(int newGoal, bool onlyAirUp, std::function<void()> onComplete, GoalSource source,
                         bool twist = false);
    void trackPressureStability();
    bool isPressureStable();

    float readLevelSensorNormalized();
    bool haveValvesBeenClosedForSomeTime(uint32_t additionalTimeMS = 0);

public:
    Wheel();
    Wheel(int solenoidInPin, int solenoidOutPin, InputType *pressurePin, InputType *levelSensorPin, byte thisWheelNum);
    bool initPressureGoal(int newPressure, std::function<void()> onComplete = nullptr);
    bool initPressureGoal(int newPressure, bool onlyAirUp, std::function<void()> onComplete = nullptr);
    // Automatic height-hold goal: refused if a goal routine is already running, cancellable.
    bool initPressureGoalAuto(int newPressure, bool onlyAirUp);
    // Automatic protective air-up (min-ride floor): survives CAUTION, cancelled OFF. Preempts a
    // running non-protective automatic routine; never preempts an explicit User goal.
    bool initPressureGoalProtected(int newPressure);
    // Specific automatic sources (cancellation/transition policy).
    bool initPressureGoalMaintain(int newPressure);
    bool initPressureGoalSensorless(int newPressure);
    bool initPressureGoalRise(int newPressure);
    // Explicit User preset goal carrying parked ground-twist offsets (revalidated when driving starts).
    bool initPressureGoalTwisted(int newPressure);
    // Cancel automatic goals (User goals untouched). keepProtective=true keeps running/pending
    // Protective fills (CAUTION); keepAirUpOnly=true additionally keeps automatic fills that can
    // only add air (onlyAirUp, e.g. bridgeless CAUTION fill-only leveling). Pending automatic
    // goals not kept are discarded.
    void cancelAutoGoalIfActive(bool keepProtective = false, bool keepAirUpOnly = false,
                                bool keepRiseOnStart = false);
    // Cancel height-hold-owned goals (HeightHold + Protective) active/pending, e.g. control disabled.
    void cancelHeightHoldGoals();
    // Cancel an in-flight legacy automatic goal when its feature is disabled.
    void cancelMaintainGoal();
    void cancelSensorlessGoal();
    // Cancel active/pending twist-adjusted User goals (parked->driving transition).
    void cancelTwistAdjustedGoalIfActive();
    // Cancel every active/pending goal including User (sensor-mode unit change).
    void cancelAllGoals();
    void loop();
    void readInputs();
    float readLevelSensorRaw();
    float getSelectedInputValue();
    float getPressureValue() const { return this->pressureValue; }
    float getLevelValue() const { return this->levelValue; }
    bool isActive();
    Solenoid *getInSolenoid();
    Solenoid *getOutSolenoid();
    InputType *getPressurePin();
};

float readPinPressure(InputType *pin, bool heightMode);

void setupWheelLockSem();

extern Manifold *getManifold(); // defined in airSuspensionUtil.h
extern bool isVehicleOn();      // defined in airSuspensionUtil.h
extern bool isVehicleInUse();   // defined in airSuspensionUtil.h
extern bool vehicleSignalsCanCaution(); // defined in vehicleSignals.h
#endif
