#include "wheel.h"
#include "manifold.h"
#include "valve_guard.h"
#ifndef HEIGHT_VALVE_GUARD_LIFT_MS
#define HEIGHT_VALVE_GUARD_LIFT_MS 3000u // fill starting at/below max(minRide,10%) may take this long to lift off
#endif

#define NUM_WHEEL_THREADS 4
std::atomic<bool> flagStartPressureGoalRoutine[NUM_WHEEL_THREADS];

extern bool isVehicleParked(bool dontTrustEBrakeAlone = false, bool requireBothAccAndEbrake_or_GPS = false); // defined in airSuspensionUtil.cpp
extern bool isParkedForRemote(); // defined in airSuspensionUtil.cpp
extern bool isAnyWheelActive();            // defined in airSuspensionUtil.cpp

int getMinValveOpenPSI()
{
    return 0;
}

Wheel::Wheel() {}

Wheel::Wheel(int solenoidInPin, int solenoidOutPin, InputType *pressurePin, InputType *levelSensorPin, byte thisWheelNum)
{
    this->pressurePin = pressurePin;
    this->levelSensorPin = levelSensorPin;
    this->thisWheelNum = thisWheelNum;
    this->s_AirIn = solenoidInPin;
    this->s_AirOut = solenoidOutPin;
    this->pressureValue = 0;
    this->levelValue = 0;
    this->pressureGoal = 0;
    this->routineStartTime = 0;
    // this->flagStartPressureGoalRoutine = false;
    flagStartPressureGoalRoutine[thisWheelNum] = false;
}

Solenoid *Wheel::getInSolenoid()
{
    return getManifold()->get(this->s_AirIn);
}

Solenoid *Wheel::getOutSolenoid()
{
    return getManifold()->get(this->s_AirOut);
}

InputType *Wheel::getPressurePin()
{
    return this->pressurePin;
}

float analogToRange(int nativeAnalogValue)
{
    float floored = float(nativeAnalogValue) - pressureZeroAnalogValue;  // chop off the 0 value
    float totalRange = pressureMaxAnalogValue - pressureZeroAnalogValue; // get the total analog voltage difference between min and max
    float normalized = floored / totalRange;                             // 0 to 1 where 0 is 0psi and 1 is max psi
    return normalized;
}

float analogToPressure(int nativeAnalogValue)
{
    return analogToRange(nativeAnalogValue) * getpressureSensorMax(); // multiply out 0 to 1 by our max psi
}

float analogToHeightPercentage(int nativeAnalogValue)
{
    return analogToRange(nativeAnalogValue) * getHeightSensorMax(); // multiply out 0 to 1 by 100 to get a percentage
}

// Testing function, convert pressure value back to analog value, exact reverse of analogToPressure
float pressureToAnalog(float psi)
{
    float totalRange = pressureMaxAnalogValue - pressureZeroAnalogValue; // get the total analog voltage difference between min and max
    return (psi / getpressureSensorMax()) * totalRange + pressureZeroAnalogValue;
}

float readPinPressure(InputType *pin, bool heightMode)
{
    if (heightMode == false)
    {
        return analogToPressure(pin->analogRead());
    }
    else
    {
        return analogToHeightPercentage(pin->analogRead());
    }
}

// Raw (pre-normalization, pre-invert) height sensor reading, used to capture calibration points
float Wheel::readLevelSensorRaw()
{
    return readPinPressure(this->levelSensorPin, true);
}

// Normalize a raw 0-100 height reading into 0-100 between the per-wheel calibrated
// min/max points. Defaults (min=0, max=100) make this an identity mapping.
float Wheel::readLevelSensorNormalized()
{
    float calMin = getheightCalMin(this->thisWheelNum);
    float calMax = getheightCalMax(this->thisWheelNum);

    float reading = this->readLevelSensorRaw(); // always 0 to 100

    bool inverted = calMin > calMax;

    if (inverted) {
        float tmp = calMin;
        calMin = calMax;
        calMax = tmp;
    }

    float range = calMax - calMin;
    
    if (fabsf(range) < 0.001f)
    {
        return reading; // degenerate calibration, skip normalization
    }
    float normalized = ((reading - calMin) / range) * getHeightSensorMax();
    if (normalized < 0.0f)
    {
        normalized = 0.0f;
    }
    if (normalized > getHeightSensorMax())
    {
        normalized = getHeightSensorMax();
    }
    if (inverted) {
        normalized = getHeightSensorMax() - normalized;
    }
    return normalized;
}

void Wheel::readInputs()
{
    this->pressureValue = readPinPressure(this->pressurePin, false);
    if (getheightSensorMode())
    {
        this->levelValue = readLevelSensorNormalized();
    }
}

float Wheel::getSelectedInputValue()
{
    float value = getheightSensorMode() ? this->levelValue : this->pressureValue;
    if (value < 0)
    {
        return 0;
    }
    else
    {
        return value;
    }
}

bool Wheel::isActive()
{
    return getInSolenoid()->isOpen() || getOutSolenoid()->isOpen() || flagStartPressureGoalRoutine[thisWheelNum].load();
}

bool Wheel::initPressureGoal(int newPressure, bool onlyAirUp, std::function<void()> onComplete)
{
    return this->initPressureGoalInternal(newPressure, onlyAirUp, std::move(onComplete), GoalSource::User, false);
}

bool Wheel::initPressureGoal(int newPressure, std::function<void()> onComplete)
{
    return this->initPressureGoalInternal(newPressure, false, std::move(onComplete), GoalSource::User, false);
}

bool Wheel::initPressureGoalAuto(int newPressure, bool onlyAirUp)
{
    return this->initPressureGoalInternal(newPressure, onlyAirUp, nullptr, GoalSource::HeightHold, false);
}

bool Wheel::initPressureGoalProtected(int newPressure)
{
    return this->initPressureGoalInternal(newPressure, true, nullptr, GoalSource::Protective, false);
}

bool Wheel::initPressureGoalMaintain(int newPressure)
{
    return this->initPressureGoalInternal(newPressure, true, nullptr, GoalSource::Maintain, false);
}

bool Wheel::initPressureGoalSensorless(int newPressure)
{
    return this->initPressureGoalInternal(newPressure, false, nullptr, GoalSource::Sensorless, false);
}

bool Wheel::initPressureGoalRise(int newPressure)
{
    return this->initPressureGoalInternal(newPressure, false, nullptr, GoalSource::RiseOnStart, false);
}

bool Wheel::initPressureGoalTwisted(int newPressure)
{
    return this->initPressureGoalInternal(newPressure, false, nullptr, GoalSource::User, true);
}

void Wheel::cancelAutoGoalIfActive(bool keepProtective, bool keepAirUpOnly, bool keepRiseOnStart)
{
    std::lock_guard<std::recursive_mutex> lk(goalMx);
    if (flagStartPressureGoalRoutine[thisWheelNum].load() && this->goalSource.load() != (uint8_t)GoalSource::User)
    {
        const uint8_t src = this->goalSource.load();
        const bool keep = (keepProtective && src == (uint8_t)GoalSource::Protective) ||
                          (keepAirUpOnly && this->onlyAirUp) ||
                          (keepRiseOnStart && src == (uint8_t)GoalSource::RiseOnStart);
        if (!keep)
            this->cancelGoalRequested.store(true);
    }
    if (this->pendingGoalValid && this->pendingSource != (uint8_t)GoalSource::User)
    {
        const bool keep = (keepProtective && this->pendingSource == (uint8_t)GoalSource::Protective) ||
                          (keepAirUpOnly && this->pendingOnlyAirUp) ||
                          (keepRiseOnStart && this->pendingSource == (uint8_t)GoalSource::RiseOnStart);
        if (!keep)
            this->pendingGoalValid = false;
    }
}

void Wheel::cancelHeightHoldGoals()
{
    std::lock_guard<std::recursive_mutex> lk(goalMx);
    if (flagStartPressureGoalRoutine[thisWheelNum].load())
    {
        const uint8_t src = this->goalSource.load();
        if (src == (uint8_t)GoalSource::HeightHold || src == (uint8_t)GoalSource::Protective)
            this->cancelGoalRequested.store(true);
    }
    if (this->pendingGoalValid &&
        (this->pendingSource == (uint8_t)GoalSource::HeightHold ||
         this->pendingSource == (uint8_t)GoalSource::Protective))
        this->pendingGoalValid = false;
}

void Wheel::cancelMaintainGoal()
{
    std::lock_guard<std::recursive_mutex> lk(goalMx);
    if (flagStartPressureGoalRoutine[thisWheelNum].load() &&
        this->goalSource.load() == (uint8_t)GoalSource::Maintain)
        this->cancelGoalRequested.store(true);
    if (this->pendingGoalValid && this->pendingSource == (uint8_t)GoalSource::Maintain)
        this->pendingGoalValid = false;
}

void Wheel::cancelSensorlessGoal()
{
    std::lock_guard<std::recursive_mutex> lk(goalMx);
    if (flagStartPressureGoalRoutine[thisWheelNum].load() &&
        this->goalSource.load() == (uint8_t)GoalSource::Sensorless)
        this->cancelGoalRequested.store(true);
    if (this->pendingGoalValid && this->pendingSource == (uint8_t)GoalSource::Sensorless)
        this->pendingGoalValid = false;
}

void Wheel::cancelTwistAdjustedGoalIfActive()
{
    std::lock_guard<std::recursive_mutex> lk(goalMx);
    if (flagStartPressureGoalRoutine[thisWheelNum].load() && this->goalSource.load() == (uint8_t)GoalSource::User &&
        this->twistAdjusted)
        this->cancelGoalRequested.store(true);
    if (this->pendingGoalValid && this->pendingSource == (uint8_t)GoalSource::User && this->pendingTwistAdjusted)
        this->pendingGoalValid = false;
}

void Wheel::cancelAllGoals()
{
    std::lock_guard<std::recursive_mutex> lk(goalMx);
    if (flagStartPressureGoalRoutine[thisWheelNum].load())
        this->cancelGoalRequested.store(true);
    this->pendingGoalValid = false;
}

// Cross-call blind open-time budget (fine phase) and sustained-latch-clear timer, per wheel.
struct BlindBudget { float anchor, anchorPsi, last; int8_t dir; uint32_t ms; };
static BlindBudget s_blind[4];
static uint32_t s_clearSince[4];

void Wheel::armGoalInternal(int newGoal, bool onlyAirUp, std::function<void()> onComplete, GoalSource source,
                            bool twist)
{
    if (newGoal < 0)
        return; // narrowed to byte below; never wrap a negative goal
    this->pressureGoal = (byte)newGoal;
    this->routineStartTime = millis();
    this->onlyAirUp = onlyAirUp;
    this->onPressureGoalComplete = std::move(onComplete);
    this->goalSource.store((uint8_t)source);
    this->twistAdjusted = twist;
    this->cancelGoalRequested.store(false);
    this->heightGuardTripped = false;
    s_blind[thisWheelNum] = BlindBudget{}; // fresh budget per goal routine (no carry across goals)
    flagStartPressureGoalRoutine[thisWheelNum] = true;
}

void Wheel::setHeightSensorFault(float reading)
{
    this->heightSensorFaultValue = reading;
    s_clearSince[thisWheelNum] = 0; // new latch starts a fresh 2 s clear timer
    this->heightSensorFault.store(true);
}

void Wheel::updateHeightSensorFault()
{
    if (!this->heightSensorFault.load())
        return;
    if (!getheightSensorMode())
    {
        this->heightSensorFault.store(false);
        this->heightSensorFaultValue = 0.0f;
        s_clearSince[thisWheelNum] = 0;
        return;
    }
    // Clear only when the sensor reading itself has changed plausibly (>= clear delta) while no
    // routine is running. A genuinely stuck sensor keeps the fault latched; automatic height goals
    // stay blocked while explicit user goals remain allowed.
    // The 1 % change must persist for 2 s while idle: the undo pulse or sensor noise must not clear it.
    uint32_t &since = s_clearSince[thisWheelNum];
    if (this->isActive() ||
        fabsf(this->levelValue - this->heightSensorFaultValue) < (float)HEIGHT_SENSOR_FAULT_CLEAR_DELTA)
        since = 0;
    else if (since == 0)
        since = millis();
    if (since != 0 && millis() - since >= 2000u)
    {
        since = 0;
        Serial.printf("Wheel %u: height sensor fault cleared (reading %.1f -> %.1f)\n",
                      (unsigned)this->thisWheelNum, this->heightSensorFaultValue, this->levelValue);
        this->heightSensorFault.store(false);
        this->heightSensorFaultValue = 0.0f;
    }
}

bool Wheel::initPressureGoalInternal(int newPressure, bool onlyAirUp, std::function<void()> onComplete,
                                     GoalSource source, bool twist)
{
    std::lock_guard<std::recursive_mutex> lk(goalMx);
    // Goals are narrowed to a byte in armGoalInternal: reject negatives before any narrowing.
    if (newPressure < 0)
        return false;
#if ENABLE_CAN_BRIDGE
    // Height-mode valve-response guard tripped: block automatic height goals until the sensor
    // reading changes plausibly. Explicit User commands are still executed.
    if (getheightSensorMode() && this->heightSensorFault.load() && source != GoalSource::User)
        return false;
#endif
    // A User command supersedes whatever is running or queued, even if it needs no move or is refused.
    const bool userOverRunning = source == GoalSource::User && flagStartPressureGoalRoutine[thisWheelNum].load();
    if (userOverRunning)
    {
        this->pendingGoalValid = false;
        this->cancelGoalRequested.store(true);
    }
    if (newPressure > (getheightSensorMode() ? getHeightSensorMax() * 1.03f : getbagMaxPressure()))
    {
        // hardcode not to go above set psi
        return false;
    }
    int pressureDif = newPressure - this->getSelectedInputValue(); // negative if airing out, positive if airing up
    if (abs(pressureDif) > getMinValveOpenPSI() || userOverRunning)
    {
        // okay we need to set the values, but only if we are airing out or if the tank has more pressure than what is currently in the bags
        bool tankIsLowerThanBag = false;
        // Also in height mode: with the tank below the bag an open inlet drains the bag backwards.
        if (getCompressor()->getTankPressure() <
            (getheightSensorMode() ? this->pressureValue : this->getSelectedInputValue()))
        {
            tankIsLowerThanBag = true;
        }
        if (pressureDif < 0 || !tankIsLowerThanBag)
        {
            if (flagStartPressureGoalRoutine[thisWheelNum].load())
            {
                const uint8_t cur = this->goalSource.load();
                if (source == GoalSource::User)
                {
                    // Explicit user goal: cancel the running routine (closes valves) and queue this goal
                    // to start as soon as the routine exits.
                    this->pendingGoal = newPressure;
                    this->pendingOnlyAirUp = onlyAirUp;
                    this->pendingSource = (uint8_t)GoalSource::User;
                    this->pendingTwistAdjusted = twist;
                    this->pendingOnComplete = std::move(onComplete);
                    this->pendingGoalValid = true;
                    this->cancelGoalRequested.store(true);
                    return true;
                }
                if (source == GoalSource::Protective)
                {
                    if (cur == (uint8_t)GoalSource::Protective)
                        return false; // already filling protectively
                    if (cur == (uint8_t)GoalSource::User)
                        return false; // never preempt an explicit user command; no-op
                    if (this->pendingGoalValid && this->pendingSource == (uint8_t)GoalSource::User)
                        return false; // never clobber an explicit user goal already queued behind the routine
                    // Preempt a conflicting automatic routine with the protective fill: cancel it
                    // (valves close) and queue this protective goal for immediately after exit.
                    this->pendingGoal = newPressure;
                    this->pendingOnlyAirUp = true;
                    this->pendingSource = (uint8_t)GoalSource::Protective;
                    this->pendingTwistAdjusted = false;
                    this->pendingOnComplete = nullptr;
                    this->pendingGoalValid = true;
                    this->cancelGoalRequested.store(true);
                    return true;
                }
                if (source == GoalSource::RiseOnStart)
                    return false; // routine still running: caller retries; never preempt Protective/User
                return true; // automatic: already a goal routine running, request is a no-op (not a failure)
            }
            this->pendingGoalValid = false;
            this->armGoalInternal(newPressure, onlyAirUp, std::move(onComplete), source, twist);
            return true;
        }
    }
    // Rise-on-start counts "already at the requested value" as success so the deferred request can
    // complete; other callers keep the upstream false (= no goal needed/failed) semantics.
    if (source == GoalSource::RiseOnStart && abs(pressureDif) <= getMinValveOpenPSI())
        return true;
    return false;
}

// height sensor: AA-ROT-120 https://www.aliexpress.us/item/3256807527882480.html https://www.amazon.com/Height-Sensor-Suspension-Leveling-AA-ROT-120/dp/B08DJ3HX1B https://www.aliexpress.us/item/3256806751644782.html
// Output voltage UA:0.5-4.5

int wheelLoopBittset = 0;

static SemaphoreHandle_t wheelLockSem;
void setupWheelLockSem()
{
    wheelLockSem = xSemaphoreCreateMutex();
}

void wheelThreadLock()
{
    while (xSemaphoreTake(wheelLockSem, 1) != pdTRUE)
    {
        delay(1);
    }
}

void wheelThreadUnlock()
{
    xSemaphoreGive(wheelLockSem);
}

static int goalSyncClubSize = 0;
static int goalSyncWaiting = 0;
static int goalSyncGeneration = 0;

// Barrier wait cap (backstop only). INVARIANT: a wheel only ever waits at the barrier with its valve
// CLOSED, so waiting is always harmless; the cap just exceeds the slowest single fill (~5000ms).
// Full rationale: docs/goal-sync-barrier.md.
#ifndef GOAL_SYNC_BARRIER_TIMEOUT_MS
#define GOAL_SYNC_BARRIER_TIMEOUT_MS 6000 // was: split 6000 (pressure) / 100 (height)
#endif

static void goalSyncJoin()
{
    wheelThreadLock();
    goalSyncClubSize++;
    wheelThreadUnlock();
}

static void goalSyncLeave()
{
    wheelThreadLock();
    if (goalSyncClubSize > 0)
    {
        goalSyncClubSize--;
    }
    if (goalSyncWaiting > 0 && (goalSyncClubSize == 0 || goalSyncWaiting >= goalSyncClubSize))
    {
        goalSyncWaiting = 0;
        goalSyncGeneration++;
    }
    wheelThreadUnlock();
}

static void goalSyncBarrier(unsigned long timeoutMs, const std::atomic<bool> &cancel)
{
    if (cancel.load())
        return; // a cancelled goal never waits: goalSyncLeave() releases its peers
    wheelThreadLock();
    const int gen = goalSyncGeneration;
    goalSyncWaiting++;
    if (goalSyncClubSize > 0 && goalSyncWaiting >= goalSyncClubSize)
    {
        goalSyncWaiting = 0;
        goalSyncGeneration++;
        wheelThreadUnlock();
        return;
    }
    wheelThreadUnlock();

    const unsigned long startMs = millis();
    for (;;)
    {
        wheelThreadLock();
        bool done = (goalSyncGeneration != gen);
        if (!done && goalSyncClubSize > 0 && goalSyncWaiting >= goalSyncClubSize)
        {
            goalSyncWaiting = 0;
            goalSyncGeneration++;
            done = true;
        }
        if (!done && goalSyncClubSize == 0)
        {
            goalSyncWaiting = 0;
            goalSyncGeneration++;
            done = true;
        }
        if (!done && cancel.load())
        {
            goalSyncWaiting--; // withdraw our arrival
            wheelThreadUnlock();
            return;
        }
        if (!done && (millis() - startMs) >= timeoutMs)
        {
            goalSyncWaiting = 0;
            goalSyncGeneration++;
            done = true;
        }
        wheelThreadUnlock();
        if (done)
        {
            return;
        }
        delay(1);
    }
}

static const int8_t FLOW_NONE = 0;
static const int8_t FLOW_UP = 1;
static const int8_t FLOW_DOWN = -1;

// Per-mode tuning: pressure works in psi, level in height %. Everything else in the loop is shared.
struct ModeTuning
{
    int deadband;
    int settleBand;
    int fineThreshold;
    double fineMsPerUnit;
    double fineMinMs;
    double fineMaxMs;
};

static ModeTuning getModeTuning(bool heightMode)
{
    if (heightMode)
    {
        return {LEVEL_DEADBAND_PERCENTAGE, SETTLE_STABLE_BAND_LEVEL, FINE_PULSE_THRESHOLD_LEVEL,
                FINE_PULSE_MS_PER_LEVEL, FINE_PULSE_MIN_MS_LEVEL, FINE_PULSE_MAX_MS_LEVEL};
    }
    return {PRESSURE_DEADBAND_PSI, SETTLE_STABLE_BAND_PSI, FINE_PULSE_THRESHOLD_PSI,
            FINE_PULSE_MS_PER_PSI, FINE_PULSE_MIN_MS, FINE_PULSE_MAX_MS};
}

// Block until the selected input reading holds within `band` for SETTLE_STABLE_MS (SETTLE_MAX_WAIT_MS
// backstop); returns the final reading. Valve(s) must already be closed -- this IS the true settled value.
double Wheel::waitForStableReading(int band)
{
    const uint32_t start = millis();
    this->readInputs();
    double reference = this->getSelectedInputValue();
    uint32_t stableSince = millis();
    for (;;)
    {
        delay(1);
        this->readInputs();
        double v = this->getSelectedInputValue();
        if (this->cancelGoalRequested.load())
        {
            return v; // goal cancelled (OFF / caution / replaced by user goal): stop settling
        }
        if (fabs(v - reference) > (double)band)
        {
            reference = v; // still moving -> restart the stability window
            stableSince = millis();
        }
        if (millis() - stableSince >= SETTLE_STABLE_MS)
        {
            return v; // held steady long enough -> settled
        }
        if (millis() - start >= SETTLE_MAX_WAIT_MS)
        {
            return v; // backstop: never block on a settle forever
        }
    }
}

// Open `valve` for `ms`, then close it. Used by the fine phase.
void Wheel::openValveForMs(Solenoid *valve, uint32_t ms)
{
    valve->open();
    delay(ms);
    valve->close();
}

// Height-mode guard: undo a bad vent by refilling for roughly the time air was let out (capped 1 s).
// Filling is the safe undo direction; a bad fill is never undone with a vent.
void Wheel::undoVentWithAirUp(uint32_t openMs)
{
    Solenoid *undo = getInSolenoid();
    getOutSolenoid()->close();
    bool canUndo = true;
#if SIX_VALVE_MANIFOLD == true
    canUndo = getManifold()->canOpenDirectionSixValveThreadSafe(undo);
#endif
    if (!canUndo)
        return;
    this->readInputs();
    if (this->cancelGoalRequested.load() || !isVehicleInUse() ||
        getCompressor()->readTankPressureNow() <= this->pressureValue)
    {
#if SIX_VALVE_MANIFOLD == true
        undo->releaseChamberPreMark(); // pre-marked above but never opened
#endif
        return; // opening the inlet would drain the bag further / OFF / cancelled
    }
    uint32_t undoMs = openMs > 1000u ? 1000u : openMs;
    undo->open();
    uint32_t remaining = undoMs;
    while (remaining > 0)
    {
        if (this->cancelGoalRequested.load() || !isVehicleInUse())
            break; // OFF/cancel: close the valve promptly instead of finishing the pulse
        uint32_t step = remaining > 10u ? 10u : remaining;
        delay(step);
        remaining -= step;
    }
    undo->close();
    this->waitForStableReading(SETTLE_STABLE_BAND_LEVEL);
    this->readInputs();
    if (this->heightSensorFault.load())
        this->heightSensorFaultValue = this->getSelectedInputValue(); // the undo's own motion must not clear the latch
}

// Precision (fine) phase: hone in on the EXACT goal with short valve bursts read off the accurate
// valve-closed reading. Bursts start sized to the error and shrink by FINE_PULSE_OVERSHOOT_SHRINK each time
// the reading crosses the goal (anti-oscillation). No thread sync (bursts are quick and local). Runs in both
// modes -- only the tuning differs. Exit conditions + full design: AI_TRAINING.md.
bool Wheel::achieveFineGoal()
{
    const ModeTuning modeTune = getModeTuning(getheightSensorMode());
    int8_t prevDir = FLOW_NONE;
    double burstMs = 0.0;
    bool sized = false;
    int stallCount = 0;
    int lastErr = 0;
#if ENABLE_CAN_BRIDGE
    HeightValveGuard guard;
    int8_t guardDir = FLOW_NONE;
    float guardStartPressure = 0.0f;
    const float floorPct = fmaxf((float)getheightCalMinRide(thisWheelNum), 10.0f);
#endif

    for (;;)
    {
        if (this->cancelGoalRequested.load())
        {
            return false; // cancelled
        }
        if ((uint32_t)(millis() - this->routineStartTime) > ROUTINE_TIMEOUT_MS)
        {
            return false;
        }

        double trueVal = this->waitForStableReading(modeTune.settleBand);
        if (this->cancelGoalRequested.load())
        {
            return false;
        }
#if ENABLE_CAN_BRIDGE
        // Height-mode response guard across accumulated fine bursts in the same direction: if the
        // sensor has not moved in the commanded direction after >= guard window of actual valve-open
        // time, stop (same sensor-fault vs no-flow distinction and vent-undo rules as the coarse loop).
        // Same lift-off grace / bump-stop / low-tank exemptions as the coarse loop.
        const bool liftingOffFine = guard.armed && guard.direction > 0 && guard.startValue <= floorPct &&
                                    guard.accumulatedOpenMs < HEIGHT_VALVE_GUARD_LIFT_MS &&
                                    guard.progress((float)trueVal) > -(float)HEIGHT_VALVE_GUARD_MIN_DELTA;
        if (getheightSensorMode() && guard.armed && guard.checkOpenTime((float)trueVal) && !liftingOffFine)
        {
            HeightGuardVerdict verdict = classifyHeightGuard(
                guard.progress((float)trueVal),
                (this->pressureValue - guardStartPressure) * (float)guard.direction);
            if (guard.direction < 0 && !verdict.wrongDirection && guard.startValue <= floorPct)
                verdict.sensorFault = false; // already on the bump stops
            if (guard.direction > 0 && getCompressor()->readTankPressureNow() <= guardStartPressure)
                verdict.sensorFault = false; // tank cannot fill this bag
            const bool sensorFault = verdict.sensorFault;
            Serial.printf("Wheel %u: height sensor no/wrong response to fine %s after %lu open ms "
                          "(h %.1f -> %.1f, p %.1f -> %.1f) -> stop%s\n",
                          (unsigned)this->thisWheelNum, (guard.direction > 0) ? "fill" : "vent",
                          (unsigned long)guard.accumulatedOpenMs, guard.startValue, (double)trueVal,
                          (double)guardStartPressure, (double)this->pressureValue,
                          sensorFault ? " (sensor fault latched)" : " (no flow)");
            if (sensorFault)
            {
                this->setHeightSensorFault((float)trueVal);
                if (guard.direction < 0)
                    this->undoVentWithAirUp(guard.accumulatedOpenMs);
            }
            this->heightGuardTripped = true; // stop remaining FINAL_RECHECK rounds for this goal
            return false;
        }
#endif
        int err = this->pressureGoal - (int)lround(trueVal);
        if (abs(err) <= modeTune.deadband)
        {
            return true; // landed on goal (deadband 0 -> exact value)
        }

        int8_t dir = (err > 0) ? FLOW_UP : FLOW_DOWN;
        if (dir == FLOW_DOWN && this->onlyAirUp)
        {
            return true; // maintain-pressure never vents; accept where we are
        }

        // Stuck detector: the true reading isn't moving between bursts (tank/bag exhausted) -> give up rather
        // than pulse to the routine timeout. Reset whenever it does move (normal convergence / crossings).
#if ENABLE_CAN_BRIDGE
        const bool liftGrace = getheightSensorMode() && guard.armed && guard.direction > 0 &&
                               guard.startValue <= floorPct &&
                               guard.accumulatedOpenMs < HEIGHT_VALVE_GUARD_LIFT_MS &&
                               guard.progress((float)trueVal) >= -(float)HEIGHT_VALVE_GUARD_MIN_DELTA;
#else
        const bool liftGrace = false;
#endif
        if (sized && err == lastErr && !liftGrace)
        {
            if (++stallCount >= FINE_PULSE_MAX_TRIES)
            {
#if ENABLE_CAN_BRIDGE
                // Fine-pulse stall in height mode: the guard may not have reached its 500 ms open-time
                // window because bursts are short (<=150 ms) and this guard is per call. Classify the
                // stall with the same pressure-proven-flow / wrong-direction rules and stop the
                // routine's recheck rounds too.
                if (getheightSensorMode() && guard.armed)
                {
                    // Stall below/above the guard window only stops; latching comes from the blind budget below.
                    this->heightGuardTripped = true;
                }
#endif
                return false;
            }
        }
        else
        {
            stallCount = 0;
        }
        lastErr = err;

        if (!sized)
        {
            burstMs = (double)abs(err) * modeTune.fineMsPerUnit; // start proportional to the remaining error
            if (burstMs < modeTune.fineMinMs) burstMs = modeTune.fineMinMs;
            if (burstMs > modeTune.fineMaxMs) burstMs = modeTune.fineMaxMs;
            sized = true;
        }
        else if (dir != prevDir)
        {
            burstMs *= FINE_PULSE_OVERSHOOT_SHRINK; // crossed the goal -> damp the oscillation
            if (burstMs < 1.0)
            {
                return false; // can't resolve any finer than this
            }
        }
        prevDir = dir;

#if ENABLE_CAN_BRIDGE
        if (getheightSensorMode() && HEIGHT_VALVE_GUARD_MS > 0 && dir != guardDir)
        {
            guardStartPressure = this->pressureValue;
            guard.arm((uint32_t)millis(), (float)trueVal, dir);
            guardDir = dir;
        }
#endif
        Solenoid *valve = (dir == FLOW_UP) ? getInSolenoid() : getOutSolenoid();
        (dir == FLOW_UP ? getOutSolenoid() : getInSolenoid())->close();
        bool canOpen = true;
#if SIX_VALVE_MANIFOLD == true
#if ENABLE_CAN_BRIDGE
        if (dir == FLOW_DOWN)
            getCompressor()->pauseForVent(600); // let exhaust open: pause compressor/tank hold
#endif
        canOpen = getManifold()->canOpenDirectionSixValveThreadSafe(valve);
#endif
        if (this->cancelGoalRequested.load())
        {
#if SIX_VALVE_MANIFOLD == true
            if (canOpen)
                valve->releaseChamberPreMark();
#endif
            return false;
        }
#if ENABLE_CAN_BRIDGE
        if (canOpen && getheightSensorMode() && HEIGHT_VALVE_GUARD_MS > 0)
        {
            // Per-wheel budget kept across calls: short fine bursts never reach the guard window on their own.
            BlindBudget &b = s_blind[thisWheelNum];
            const float prog = ((float)trueVal - b.anchor) * dir;
            if (b.dir != dir || fabsf((float)trueVal - b.last) >= 2.0f ||
                prog >= (float)HEIGHT_VALVE_GUARD_MIN_DELTA)
                b = {(float)trueVal, this->pressureValue, (float)trueVal, dir, 0};
            b.last = (float)trueVal;
            const bool blindLiftingOff = dir == FLOW_UP && b.anchor <= floorPct &&
                                         b.ms < HEIGHT_VALVE_GUARD_LIFT_MS;
            if (b.ms >= (uint32_t)HEIGHT_VALVE_GUARD_MS && !blindLiftingOff)
            {
                const uint32_t ms = b.ms;
                HeightGuardVerdict vd = classifyHeightGuard(((float)trueVal - b.anchor) * dir,
                                                            (this->pressureValue - b.anchorPsi) * dir);
                if (dir == FLOW_UP && getCompressor()->readTankPressureNow() <= b.anchorPsi)
                    vd.sensorFault = false; // tank cannot fill this bag
                if (dir == FLOW_DOWN && !vd.wrongDirection && b.anchor <= floorPct)
                    vd.sensorFault = false; // already on the bump stops
                b.dir = FLOW_NONE;
                Serial.printf("Wheel %u: blind fine budget used -> stop%s\n", (unsigned)thisWheelNum,
                              vd.sensorFault ? " (sensor fault latched)" : " (no flow)");
                if (vd.sensorFault)
                {
                    this->setHeightSensorFault((float)trueVal);
#if SIX_VALVE_MANIFOLD == true
                    // Release the pre-mark before the undo pulse re-marks the opposite direction;
                    // holding this reference would keep the chamber valve pinned during undo settle.
                    valve->releaseChamberPreMark(); // pre-marked by canOpen, never opened
#endif
                    if (dir == FLOW_DOWN)
                        this->undoVentWithAirUp(ms);
                }
                this->heightGuardTripped = true;
#if SIX_VALVE_MANIFOLD == true
                if (!vd.sensorFault)
                    valve->releaseChamberPreMark(); // pre-marked by canOpen, never opened
#endif
                return false;
            }
            b.ms += (uint32_t)burstMs;
        }
#endif
        if (canOpen)
        {
            this->openValveForMs(valve, (uint32_t)burstMs);
#if ENABLE_CAN_BRIDGE
            if (getheightSensorMode() && guardDir == dir)
                guard.noteOpenMs((uint32_t)burstMs);
#endif
        }
        else
        {
            delay(1); // couldn't open (six-valve contention) -> yield and retry
        }
    }
}

// Coarse closed-loop control shared by pressure and level mode: commit a direction from the true
// (valve-closed) reading, hold the valve open while the learned model recovers the true value from the
// live reading, close at goal, settle, and re-decide (bidirectional). Near goal it hands off to
// achieveFineGoal for the exact landing. Both modes learn and predict through the same 4 models -- the
// stored samples just hold height % instead of psi while in level mode. Full design: AI_TRAINING.md.
void Wheel::goalRoutine() {
    if (flagStartPressureGoalRoutine[thisWheelNum].load())
    {
        delay(100); // wait for all threads to sync on first call

        int8_t dir = FLOW_NONE;                // committed coarse move direction
        Solenoid *valve = nullptr;
        SOLENOID_AI_INDEX aiIndex = AI_MODEL_UNDEFINED;
        bool valveWasOpened = false;
        bool cancelled = false;
        uint8_t sampleRawBag = 0, sampleRawTank = 0; // flowing readings captured at close
#if ENABLE_CAN_BRIDGE
        HeightValveGuard guard;
        float valveStartPressure = 0.0f;
        float lastMoveValue = 0.0f;
        uint32_t lastMoveMs = 0;
#endif

        goalSyncJoin();

        for (;;)
        {
            if (this->cancelGoalRequested.load())
            {
                cancelled = true;
                break;
            }
            const bool heightMode = getheightSensorMode();
            const ModeTuning modeTune = getModeTuning(heightMode);

            // 10 second timeout in case the tank doesn't have enough air, a sensor is stuck, etc.
            if ((uint32_t)(millis() - this->routineStartTime) > ROUTINE_TIMEOUT_MS)
            {
                break;
            }

            this->readInputs();

#if ENABLE_CAN_BRIDGE
            // Height-mode sensor plausibility guard: a valve that has been open for the guard window
            // with no movement in the commanded direction (no change OR wrong direction) means the
            // height reading cannot be trusted. Stop, latch a sensor fault, and undo a bad vent with
            // an equal air-up pulse (never vent to undo a fill).
            const float floorPct = fmaxf((float)getheightCalMinRide(this->thisWheelNum), 10.0f);
            const bool liftingOff = dir == FLOW_UP && guard.startValue <= floorPct &&
                                    guard.elapsedMs((uint32_t)millis()) < HEIGHT_VALVE_GUARD_LIFT_MS &&
                                    guard.progress((float)this->getSelectedInputValue()) > -(float)HEIGHT_VALVE_GUARD_MIN_DELTA;
            if (heightMode && valveWasOpened && !liftingOff &&
                guard.check((uint32_t)millis(), (float)this->getSelectedInputValue()))
            {
                const uint32_t openMs = guard.elapsedMs((uint32_t)millis());
                const float atFault = (float)this->getSelectedInputValue();
                // Sensor fault only when the reading moved the wrong way, or when bag pressure shows air
                // actually flowed (>= min pressure delta in the expected direction) while height did not
                // respond. No height change AND no pressure change = no flow (empty tank / stuck valve):
                // stop this goal but don't latch a sensor fault, so a later retry/min-ride can still work.
                HeightGuardVerdict verdict = classifyHeightGuard(
                    guard.progress(atFault), (this->pressureValue - valveStartPressure) * (float)dir);
                if (dir == FLOW_DOWN && !verdict.wrongDirection && guard.startValue <= floorPct)
                    verdict.sensorFault = false; // already on the bump stops
                if (dir == FLOW_UP && getCompressor()->readTankPressureNow() <= valveStartPressure)
                    verdict.sensorFault = false; // tank cannot fill this bag
                const bool sensorFault = verdict.sensorFault;
                valve->close();
                if (sensorFault)
                    this->setHeightSensorFault(atFault);
                Serial.printf("Wheel %u: height sensor no/wrong response to %s after %lu ms "
                              "(h %.1f -> %.1f, p %.1f -> %.1f) -> stop%s\n",
                              (unsigned)this->thisWheelNum, (dir == FLOW_UP) ? "fill" : "vent",
                              (unsigned long)openMs, guard.startValue, atFault, valveStartPressure,
                              (double)this->pressureValue, sensorFault ? " (sensor fault latched)" : " (no flow)");
                if (dir == FLOW_DOWN && sensorFault)
                    this->undoVentWithAirUp(openMs);
                valveWasOpened = false;
                guard.reset();
                cancelled = true;
                this->heightGuardTripped = true;
                break;
            }
#endif

#if ENABLE_CAN_BRIDGE
            if (heightMode && valveWasOpened && guard.armed)
            {
                // Moved, then stopped responding (sensor freeze / end of travel): close and stop, no latch/undo.
                const float v = (float)this->getSelectedInputValue();
                if ((v - lastMoveValue) * dir >= (float)HEIGHT_VALVE_GUARD_MIN_DELTA)
                {
                    lastMoveValue = v;
                    lastMoveMs = millis();
                }
                else if ((dir == FLOW_DOWN ||
                          guard.progress(lastMoveValue) >= (float)HEIGHT_SENSOR_FAULT_CLEAR_DELTA ||
                          guard.elapsedMs((uint32_t)millis()) >= HEIGHT_VALVE_GUARD_LIFT_MS) &&
                         millis() - lastMoveMs >= (uint32_t)HEIGHT_VALVE_GUARD_MS)
                {
                    valve->close();
                    Serial.printf("Wheel %u: height stopped responding -> stop\n", (unsigned)this->thisWheelNum);
                    this->heightGuardTripped = true;
                    break;
                }
            }
#endif

            if (dir == FLOW_NONE)
            {
                // Valve is closed here, so the reading is the TRUE value. Decide: finish, hand off to the
                // fine precision phase, or commit a coarse fill/dump direction.
                int rawDif = this->pressureGoal - (int)lround(this->getSelectedInputValue());
                if (abs(rawDif) <= modeTune.deadband)
                {
                    break; // at goal
                }
                // Near goal the live-reading prediction can't land precisely, so hand off to the fine
                // burst routine, which works only off accurate valve-closed readings.
                if (abs(rawDif) <= modeTune.fineThreshold)
                {
                    this->achieveFineGoal();
                    break;
                }
                if (rawDif > 0)
                {
                    dir = FLOW_UP;
                }
                else if (!this->onlyAirUp)
                {
                    dir = FLOW_DOWN;
                }
                else
                {
                    break;
                }
                valve = (dir == FLOW_UP) ? getInSolenoid() : getOutSolenoid();
                (dir == FLOW_UP ? getOutSolenoid() : getInSolenoid())->close();
                aiIndex = valve->getAIIndex();
            }

            // Coarse drive: hold the valve open and recover the true value from the live reading; stop when
            // it reaches goal.
            double raw = this->getSelectedInputValue();
            double rawTank = getCompressor()->readTankPressureNow();
            double actual = getPredictedBagPressure(aiIndex, raw, rawTank);

            bool reached = (dir == FLOW_UP) ? (actual >= this->pressureGoal - modeTune.deadband)
                                            : (actual <= this->pressureGoal + modeTune.deadband);
            // In-loop safety ceiling (pressure mode only): never fill past the bag max.
            // TODO: Have this bag pressure check for height mode too. Future improvement.
            bool overCeiling = !heightMode && (dir == FLOW_UP) && (actual >= (double)getbagMaxPressure());

            if (reached || overCeiling)
            {
                valve->close();
#if ENABLE_CAN_BRIDGE
                guard.reset();
#endif
                // remember the flowing readings for the offset sample logged after the settle
                sampleRawBag = (uint8_t)lround(raw);
                sampleRawTank = (uint8_t)lround(rawTank);
                if (overCeiling)
                {
                    break; // safety: stop now, no settle/verify
                }
                // Rendezvous with the valve GUARANTEED closed (INVARIANT: never wait at the barrier with a
                // valve open). A corner that reaches goal early blocks here -- valve closed, harmless -- until
                // every other active corner has also closed; corners still flowing haven't reached this line.
                goalSyncBarrier(GOAL_SYNC_BARRIER_TIMEOUT_MS, this->cancelGoalRequested);

                // Settle to a stable true reading, log the offset sample, then re-decide (bidirectional:
                // continue, reverse, or -- next iteration -- hand off to the fine phase).
                double settled = this->waitForStableReading(modeTune.settleBand);
                if (valveWasOpened && !this->cancelGoalRequested.load()) // cancelled = settle cut short
                {
                    recordLearnSample(aiIndex, sampleRawBag, (uint8_t)lround(settled), sampleRawTank);
                }
                valveWasOpened = false;
                dir = FLOW_NONE;
            }
            else
            {
                bool canOpen = true;
#if SIX_VALVE_MANIFOLD == true
#if ENABLE_CAN_BRIDGE
                if (dir == FLOW_DOWN)
                    getCompressor()->pauseForVent(600); // let exhaust open: pause compressor/tank hold
#endif
                canOpen = getManifold()->canOpenDirectionSixValveThreadSafe(valve);
#endif
                if (canOpen)
                {
#if ENABLE_CAN_BRIDGE
                    if (heightMode && HEIGHT_VALVE_GUARD_MS > 0 && !valveWasOpened)
                    {
                        valveStartPressure = this->pressureValue;
                        guard.arm((uint32_t)millis(), (float)this->getSelectedInputValue(), dir);
                        lastMoveValue = (float)this->getSelectedInputValue();
                        lastMoveMs = millis();
                    }
#endif
                    valve->open();
                    valveWasOpened = true;
                }
            }

            // Always yield the CPU each tick (the flow-based loop has no other built-in delay).
            delay(1);
        }

        // Close both valves before the exit rendezvous so this thread never waits at the
        // barrier with a valve open (the routine-timeout break above can fire mid-fill).
        getInSolenoid()->close();
        getOutSolenoid()->close();

        // Rendezvous: every active corner has finished the main routine and closed its valves -> all idle.
        goalSyncBarrier(GOAL_SYNC_BARRIER_TIMEOUT_MS, this->cancelGoalRequested);

        // Final cross-corner re-check: a sibling finishing later can nudge an already-done corner (through
        // the shared manifold in pressure mode, through the chassis in level mode), so with everyone idle,
        // re-read and re-correct for FINAL_RECHECK_ROUNDS synchronized rounds (a barrier per round keeps the
        // reads clean). See AI_TRAINING.md. Skipped when this goal was cancelled.
        const ModeTuning modeTune = getModeTuning(getheightSensorMode());
        for (int rc = 0; rc < FINAL_RECHECK_ROUNDS && !cancelled && !cancelGoalRequested.load() &&
                        !this->heightGuardTripped; rc++)
        {
            double trueVal = this->waitForStableReading(modeTune.settleBand);
            if (cancelGoalRequested.load())
                break;
            if (abs(this->pressureGoal - (int)lround(trueVal)) > modeTune.deadband)
            {
                this->achieveFineGoal();
            }
            getInSolenoid()->close();
            getOutSolenoid()->close();
            goalSyncBarrier(GOAL_SYNC_BARRIER_TIMEOUT_MS, this->cancelGoalRequested); // re-sync (all idle) before the next round's read
        }

        // goalRoutine blocks this thread, so reset sensorless baseline / instability manually.
        nullifySensorlessBaseline();
        markInstability(this->getSelectedInputValue());

        goalSyncLeave();

        bool runCb = false;
        std::function<void()> cbToRun;
        {
            std::lock_guard<std::recursive_mutex> lk(goalMx);
            flagStartPressureGoalRoutine[thisWheelNum] = false;
            const bool wasCancelled = cancelled || cancelGoalRequested.load() || this->heightGuardTripped;
            if (!wasCancelled && this->onPressureGoalComplete)
            {
                cbToRun = std::move(this->onPressureGoalComplete);
                this->onPressureGoalComplete = nullptr;
                runCb = true;
            }
            else
            {
                this->onPressureGoalComplete = nullptr;
            }
            if (this->pendingGoalValid)
            {
                const int g = this->pendingGoal;
                const bool oa = this->pendingOnlyAirUp;
                const uint8_t src = this->pendingSource;
                const bool twist = this->pendingTwistAdjusted;
                // Never launch a queued automatic goal after a cancellation, except a Protective fill
                // that was explicitly queued to preempt an automatic routine (its pending entry is
                // discarded on OFF by cancelAutoGoalIfActive(false)).
                const bool faultBlocksAuto =
                    ENABLE_CAN_BRIDGE && getheightSensorMode() && this->heightSensorFault.load() &&
                    src != (uint8_t)GoalSource::User;
                if (!faultBlocksAuto &&
                    (!wasCancelled || src == (uint8_t)GoalSource::User || src == (uint8_t)GoalSource::Protective))
                {
                    auto cb = std::move(this->pendingOnComplete);
                    this->pendingGoalValid = false;
                    this->armGoalInternal(g, oa, std::move(cb), (GoalSource)src, twist);
                }
                else
                {
                    this->pendingGoalValid = false;
                }
            }
            // Under the (recursive) lock so a newer command cannot be overwritten by this follow-up.
            if (runCb && cbToRun)
                cbToRun();
        }
    }
}

void Wheel::maintainPressure() {
#if ENABLE_CAN_BRIDGE
    // Automatic air-up only while the vehicle is in use (phone app connected, gear not P / speed > 0
    // via the CAN bridge, or the accessory wire on ACC builds). Never while parked unattended.
    if (!isVehicleInUse())
    {
        return;
    }
    // Automatic legacy maintain-pressure also pauses on CAN caution (untrusted/stale bridge data).
    if (vehicleSignalsCanCaution())
    {
        return;
    }
    // Height-sensor mode automatic leveling/leak/load handling lives in the height-hold controller
    // (src/heightHold.cpp); this legacy routine only handles pressure mode.
    if (getheightSensorMode())
    {
        return;
    }
#else
    #if BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON 
    if (!isVehicleOn())
    {
        return;
    }
    #endif
#endif

    // Maintain Pressure code
    if (getmaintainPressure())
    {
        if (this->slBaselineCaptured) 
        {
            // if we are in pressure mode, we don't care about stable values. we only want to go up to prevent a leaky bag. If we are in height sensor mode though, we care about stability as this is more meant as a weight levelling function not a leak detector.
            if (!getheightSensorMode() || isPressureStable()) {
                if (this->directlySetPressure > (getheightSensorMode() ? MAINTAIN_PRESSURE_MIN_ACTIVATION_LEVEL : MAINTAIN_PRESSURE_MIN_ACTIVATION_PSI))
                {
                    float dif = this->directlySetPressure - this->getSelectedInputValue();
                    if (getheightSensorMode()) {
                        dif = fabs(dif);
                    }
                    if (dif >= (getheightSensorMode() ? MAINTAIN_PRESSURE_THRESHOLD_LEVEL : MAINTAIN_PRESSURE_THRESHOLD_PSI))
                    {
#if ENABLE_CAN_BRIDGE
                        bool success = this->initPressureGoalMaintain(this->directlySetPressure); // automatic air-up only; cancellable
#else
                        bool success = this->initPressureGoal(this->directlySetPressure, !getheightSensorMode()); // try to go back to the desired pressure
#endif
                        if (!success) {
                            Serial.println("Maintain pressure auto-disabled: failed to init pressure goal");
                            setmaintainPressure(false);
                            requestSendConfigBT(); // because we setsensorlessLeveling, ask BLE task to re-broadcast config so UIs reflect OFF
                        }
                    }
                }
            }
        } else {
            // TODO: This whole else statement could be removed if we removed isPressureStable() from pressureCaptureBaseline() but i am not sure if that would be ok to do
            // bag potentially too leaky to settle and grab a baselinem need specifial logic to sync to last preset instead of the baseline since we can't grab one
            if (!getheightSensorMode() && haveValvesBeenClosedForSomeTime(10000)) {
                // We are in pressure mode and we haven't captured a baseline and valves have been closed for 10 seconds longer than the time required to capture a baseline, lets do a more aggressive check for leaks solely based off the last loaded preset (ie the old way to do this)
                int pressureDif = this->pressureGoal - this->getSelectedInputValue();
                if (pressureDif >= MAINTAIN_PRESSURE_THRESHOLD_PSI) {
#if ENABLE_CAN_BRIDGE
                    bool success = initPressureGoalMaintain(this->pressureGoal);
#else
                    bool success = initPressureGoal(this->pressureGoal, true);
#endif
                    if (!success) {
                        Serial.println("Maintain pressure auto-disabled (no baseline): failed to init pressure goal");
                        setmaintainPressure(false);
                        requestSendConfigBT(); // because we setsensorlessLeveling, ask BLE task to re-broadcast config so UIs reflect OFF
                    }
                }
            }
        }
    }
}

void Wheel::markInstability(float current) {
    this->slLastInstabilityDetectedTimeMS = millis();
    this->slLastSample = current;
}

void Wheel::heightsensorlessLevelling() {
    // Sensorless levelling code
    // Holds ride HEIGHT without height sensors by inferring weight change from a sustained, stable
    // per-corner pressure change while parked. When a corner's settled pressure deviates from its
    // user-commanded baseline (directlySetPressure) by more than a threshold, command a correction
    // newTarget = 2*current - start (adding air also raises pressure, hence the 2x). Only height
    // is restored; we then re-baseline to the new commanded target. Tunables in user_defines.h.
    // NOTE: height-sensor mode already levels directly, so this only applies in pressure mode.
    if (getsensorlessLeveling() && !getheightSensorMode())
    {
#if ENABLE_CAN_BRIDGE
        // Never run automatic sensorless leveling while the vehicle is OFF (no valve activity OFF),
        // even if the e-brake / parking heuristic would call it parked.
        if (!isVehicleInUse())
        {
            this->slParkedSince = millis();
            return;
        }
        // CAN bridge lost/stale: never assume the car is parked on untrusted data (this routine can
        // air out). Hold off until the bridge data is healthy again.
        if (vehicleSignalsCanCaution())
        {
            this->slParkedSince = millis();
            return;
        }
#endif
        float current = this->getSelectedInputValue();

        // Two independent gates must BOTH be satisfied before acting:
        //  1. Non-moving: parked (e-brake/GPS/Accessory wire -
        //     continuously for SENSORLESS_LEVEL_PARKED_DWELL_MS.
        //  2. Pressure stable: the reading has stayed within the band for SENSORLESS_LEVEL_PRESSURE_STABLE_MS.
        // Pressure is only readable with valves closed and no fill routine running.
        if (!isParkedForRemote())
        {
            this->slParkedSince = millis(); // not parked -> set time since last park to current time 
            return;
        }

        bool parkedLongEnough = ((millis() - this->slParkedSince) >= SENSORLESS_LEVEL_PARKED_DWELL_MS); // 1. make sure we are parked for 10 seconds

        // Non-moving long enough AND pressure settled long enough AND past cooldown -> evaluate.
        if (parkedLongEnough && 
            isPressureStable() && // we want to check stability here too, because we only want to execute height levelling if the car is stable.
            this->slBaselineCaptured) // 4. make sure we have captured a baseline that we like
        {
            int start = this->directlySetPressure;
            int delta = (int)current - start;
            // don't run if out pressure is below 10psi. 
            if (start > 10 && abs(delta) >= SENSORLESS_LEVEL_THRESHOLD_PSI)
            {
                // newTarget = 2*current - start, with the step clamped to bound 2x noise amplification
                int step = constrain(2 * delta, -SENSORLESS_LEVEL_MAX_STEP_PSI, SENSORLESS_LEVEL_MAX_STEP_PSI);
                int newTarget = constrain(start + step, 0, (int)getbagMaxPressure());

                // Fault-latch: repeated same-direction corrections look like a slow leak or thermal
                // drift (not real weight changes). Auto-disable to prevent ratcheting to the ceiling.
                int dir = (delta > 0) ? 1 : -1;
                if (this->slSameDirCount != 0 && ((this->slSameDirCount > 0) == (dir > 0)))
                    this->slSameDirCount += dir;
                else
                    this->slSameDirCount = dir;

                if (abs(this->slSameDirCount) >= SENSORLESS_LEVEL_FAULT_LIMIT)
                {
                    setsensorlessLeveling(false);
                    requestSendConfigBT(); // because we setsensorlessLeveling, ask BLE task to re-broadcast config so UIs reflect OFF
                    this->slSameDirCount = 0; // reset this corner; feature is now globally off (other corners keep their own run-length)
                    Serial.println("Sensorless levelling auto-disabled: repeated same-direction corrections (leak/drift suspected)");
                }
                else
                {
                    this->slLastCorrection = millis();
#if ENABLE_CAN_BRIDGE
                    bool success = this->initPressureGoalSensorless(newTarget); // automatic (cancellable), raises OR lowers per sign of delta
#else
                    bool success = this->initPressureGoal(newTarget); // raises OR lowers (air-out) per sign of delta.
#endif
                    if (!success) {
                        setsensorlessLeveling(false);
                        requestSendConfigBT(); // because we setsensorlessLeveling, ask BLE task to re-broadcast config so UIs reflect OFF
                        Serial.println("Sensorless levelling auto-disabled: failed to init pressure goal");
                    }
                }
            }
        }
    }
}

bool Wheel::isPressureStable() {
    return ((millis() - this->slLastInstabilityDetectedTimeMS) >= SENSORLESS_LEVEL_PRESSURE_STABLE_MS);
}

void Wheel::nullifySensorlessBaseline() {
    this->slValvesClosedSince = millis();
    this->slBaselineCaptured = false;
}

void Wheel::trackPressureStability() {
    float current = this->getSelectedInputValue();
    if (fabs(current - this->slLastSample) > (getheightSensorMode() ? SENSORLESS_LEVEL_STABILITY_BAND_LEVEL : SENSORLESS_LEVEL_STABILITY_BAND_PSI))
    {
        markInstability(current);
    }
}

bool Wheel::haveValvesBeenClosedForSomeTime(uint32_t additionalTimeMS) {
    return ((millis() - this->slValvesClosedSince) >= (SENSORLESS_LEVEL_BASELINE_SETTLE_MS + additionalTimeMS));
}

void Wheel::pressureCaptureBaseline()
{
    // grab the baseline value 2 seconds after all valves have closed. We gate on stability because we don't want to accidentally store a baseline from an unstable reading.
    // we specifically use isAnyWheelActive() because we want to be extra strict about pressures changing in any wheel.
    if (isAnyWheelActive())
    {
        nullifySensorlessBaseline(); // a valve is open somewhere -> pressure is in flux, arm a fresh settle window
        markInstability(this->getSelectedInputValue()); // immediately update instability too to nullify it... this should technically be in trackPressureStability BUUUT it saves us 1 call to isAnyWheelActive so i will keep it in here
    }
    else
    {
        if (!this->slBaselineCaptured && isPressureStable() && haveValvesBeenClosedForSomeTime())
        {
            if (getheightSensorMode() && getheightCalMinRide(this->thisWheelNum) > this->getSelectedInputValue()) {
                // we are in height sensor mode and the current height is less than the minimum ride height. We don't want to capture a baseline in this case because it will cause the car to try to stabalize below a ride height
                return;
            }
            this->directlySetPressure = (byte)this->getSelectedInputValue();
            this->slBaselineCaptured = true;
        }
    }
}

void Wheel::loop()
{
    this->readInputs();
    this->updateHeightSensorFault();
    this->goalRoutine();
    this->trackPressureStability();
    this->pressureCaptureBaseline();
    this->maintainPressure();
    this->heightsensorlessLevelling();
    this->captureManualOffsetSample();
}

// Log an offset sample from a MANUAL valve move (BLE valveControlBittset / gamepad): cache the flowing
// readings while the valve is open, then log the settled reading after it closes. Feeds whichever mode is
// active; skipped while a goal routine runs (it collects its own). See AI_TRAINING.md.
void Wheel::captureManualOffsetSample()
{
    if (flagStartPressureGoalRoutine[thisWheelNum].load())
    {
        manualValveWasOpen = false;
        manualSettleUntil = 0;
        return;
    }

    bool upOpen = getInSolenoid()->isOpen();
    bool downOpen = getOutSolenoid()->isOpen();

    if (upOpen || downOpen)
    {
        bool up = upOpen; // if somehow both are open, treat as fill
        this->readInputs();
        manualFlowBag = (uint8_t)lround(this->getSelectedInputValue());
        manualFlowTank = (uint8_t)lround(getCompressor()->readTankPressureNow());
        manualAiIndex = up ? getInSolenoid()->getAIIndex() : getOutSolenoid()->getAIIndex();
        manualUp = up;
        manualValveWasOpen = true;
        manualSettleUntil = 0; // a (re)opened valve cancels any pending settle read
    }
    else if (manualValveWasOpen)
    {
        // Valve just closed: wait for the bag to settle (air-out settles slower) before the settled read.
        manualValveWasOpen = false;
        manualSettleUntil = millis() + (manualUp ? OFFSET_SAMPLE_SETTLE_MS : OFFSET_SAMPLE_SETTLE_DOWN_MS);
    }
    else if (manualSettleUntil != 0 && millis() >= manualSettleUntil)
    {
        // Settled: the flow-induced offset is gone, so the current reading is the settled truth.
        this->readInputs();
        uint8_t settledBag = (uint8_t)lround(this->getSelectedInputValue());
        recordLearnSample(manualAiIndex, manualFlowBag, settledBag, manualFlowTank);
        manualSettleUntil = 0;
    }
}