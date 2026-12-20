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

    float pressureValue;
    float levelValue;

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
    // Goal arbitration: an automatic (height-hold) goal never overwrites a running goal; an explicit
    // user goal queues behind it and cancels the active routine. Auto goals can be cancelled on
    // OFF / CAN caution.
    // Goal provenance: explicit user commands are preserved through OFF/CAUTION and may preempt a
    // running routine; every automatic source is cancellable. Protective = automatic min-ride air-up
    // fill that must be allowed to finish while CAUTION persists (but is cancelled OFF).
    enum class GoalSource : uint8_t
    {
        User = 0,
        Auto = 1,
        Protective = 2,
    };
    std::atomic<uint8_t> goalSource{(uint8_t)GoalSource::User};
    std::atomic<bool> cancelGoalRequested{false};
    std::mutex goalMx; // serializes goal command / pending / arm state across tasks
    bool pendingGoalValid = false;
    int pendingGoal = 0;
    bool pendingOnlyAirUp = false;
    uint8_t pendingSource = (uint8_t)GoalSource::User;
    std::function<void()> pendingOnComplete;
    bool initPressureGoalInternal(int newPressure, bool onlyAirUp, std::function<void()> onComplete, GoalSource source);
    void armGoalInternal(int newGoal, bool onlyAirUp, std::function<void()> onComplete, GoalSource source);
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
    // Automatic protective air-up (min-ride floor): survives CAUTION, cancelled OFF.
    bool initPressureGoalProtected(int newPressure);
    // Cancel automatic goals (User goals untouched). keepProtective=true keeps a running/pending
    // Protective goal (CAUTION); false cancels it too (OFF). Pending automatic goals are discarded.
    void cancelAutoGoalIfActive(bool keepProtective = false);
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
