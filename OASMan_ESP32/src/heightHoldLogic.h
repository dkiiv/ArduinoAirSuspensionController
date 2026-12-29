#pragma once

// Height-hold logic for height-sensor cars (pure C++, host-testable -- no Arduino/ESP-IDF deps).
//
// Owns automatic leveling while the manifold is in height-sensor mode with "maintain pressure" on:
//   * holds the active preset height (and applies preset changes) while parked AND while driving
//   * accepts ground twist (diagonal cross-wheel compression, e.g. a slanted driveway spot) instead
//     of fighting it: the twist is measured when the car comes to rest / wakes up and added to the
//     per-corner targets; only the plane height is held
//   * detects loading (height down + bag pressure up) and fills back to target
//   * detects leaks (height down while pressure does not rise); while the vehicle is OFF the leak
//     is only noted -- no valve/compressor activity; when the vehicle is ON it is corrected at once
//   * hard min-ride floor while in use: a corner below its calibrated min ride is filled to target
//     without waiting for filters/cooldowns
//   * missing speed/CAN evidence (bridge-less or bridge lost): FILL ONLY leveling (never auto vent),
//     no twist adoption; min-ride floor still applies
//   * vehicle OFF (not in use): never requests any valve action
//
// Corner order matches the manifold's WHEEL_* indices:
//   0 = WHEEL_FRONT_PASSENGER, 1 = WHEEL_REAR_PASSENGER, 2 = WHEEL_FRONT_DRIVER, 3 = WHEEL_REAR_DRIVER
// Twist diagonal pairs: (0,3) vs (1,2).

#include <stdint.h>

#define HH_CORNERS 4

enum HhState : uint8_t
{
    HH_OFF = 0,
    HH_PARKED = 1,
    HH_DRIVING = 2,
    HH_CAUTION = 3, // no speed/CAN evidence: fill-only leveling (never auto vent), min-ride lift
};

enum HhReason : uint8_t
{
    HH_REASON_NONE = 0,
    HH_REASON_HOLD = 1,
    HH_REASON_LOAD = 2,
    HH_REASON_LEAK = 3,
    HH_REASON_MIN_RIDE = 4,
    HH_REASON_HIGH = 5,
    HH_REASON_PRESET = 6,
};

// Tunables (height sensor units are 0..100 % via getHeightSensorMax()).
static constexpr float HH_DEADBAND_PARKED = 2.5f;    // % height error ignored while parked
static constexpr float HH_DEADBAND_DRIVE = 4.0f;     // % filtered height error ignored while driving
static constexpr float HH_DEADBAND_CAUTION = 4.0f;   // % height error ignored without speed/CAN evidence (fill only)
static constexpr float HH_DEADBAND_PRESET = 2.0f;    // % deadband right after a user preset change
static constexpr float HH_TWIST_MIN_ABS = 2.0f;      // % minimum |twist| to accept a spot twist
static constexpr float HH_TWIST_RESID_MAX = 1.5f;    // % max residual (after plane+twist) to accept a twist
static constexpr float HH_LOAD_PRESSURE_RISE = 1.2f; // psi rise vs reference that marks a load
static constexpr float HH_LEAK_PRESSURE_MARGIN = 1.0f; // psi "not rising" margin for leak detection
static constexpr float HH_LEAK_DROP = 4.0f;          // % height drop while off that marks a leak/sag
static constexpr float HH_MIN_RIDE_MARGIN = 1.0f;    // % below calibrated min ride = urgent fill
static constexpr float HH_OFF_REBASE_STABLE = 0.4f;  // % height change/stability band for OFF rebase
static constexpr uint32_t HH_OFF_REBASE_MS = 4000;   // stable load baseline refresh while off
static constexpr uint32_t HH_STOP_SETTLE_MS = 2500;  // speed < stop for this long = parked
static constexpr uint32_t HH_ADOPT_SETTLE_MS = 1500; // wait after parking/wake before measuring twist
static constexpr uint32_t HH_STABLE_MS = 1500;       // near target this long = re-baseline references
static constexpr uint32_t HH_COOLDOWN_MS = 2500;     // min time between automatic correction batches
static constexpr uint32_t HH_ACTIVE_GRACE_MS = 1200; // wait after any valve/goal activity ends
static constexpr uint32_t HH_DRIVE_SETTLE_MS = 8000; // no hold corrections this soon after starting to drive
static constexpr float HH_DRIVE_FILTER_TAU_MS = 3000.0f;
static constexpr float HH_PARK_FILTER_TAU_MS = 400.0f;
static constexpr float HH_SPEED_DRIVE_MS = 0.5f;     // ~1.8 km/h
static constexpr float HH_SPEED_STOP_MS = 0.2f;      // ~0.7 km/h

struct HeightHoldInputs
{
    bool enabled;   // height-sensor mode && maintain enabled && !safetyMode
    bool inUse;     // vehicle ON: phone app connected OR gear != P OR speed > 0 (or ACC wire builds)
    bool speedValid; // CAN bridge speed fresh
    float speedMs;
    bool canCaution; // CAN bridge seen before but data is lost/stale/incomplete -> side of caution
    bool ignoreTwist = false; // a stance is setting absolute targets: do not add the parked ground twist
    bool anyActive; // any wheel valve open or goal routine running (incl. a batch this controller started)
    float height[HH_CORNERS];       // height sensor %, calibrated
    float pressure[HH_CORNERS];     // bag pressure psi
    float minRide[HH_CORNERS];      // calibrated min-ride height % (<= 0 = not calibrated)
    float targetPreset[HH_CORNERS]; // active profile preset heights %
    float heightMax;                // getHeightSensorMax()
    uint32_t nowMs;
};

struct HeightHoldOutputs
{
    uint8_t state; // HhState
    bool want[HH_CORNERS];
    bool onlyAirUp[HH_CORNERS]; // true = goal may only add air (never vent); always true for min-ride fills
    int goal[HH_CORNERS]; // target height % for initPressureGoal
    uint8_t reason[HH_CORNERS]; // HhReason
    bool leakNoted[HH_CORNERS]; // sticky leak/sag flag (cleared once refilled and settled)
    bool leakEvent[HH_CORNERS]; // one-tick pulse when a leak/sag is first noted
};

class HeightHoldLogic
{
public:
    void reset();

    // Evaluate one tick (call ~4-5 Hz). Does not touch hardware: fills out with per-wheel goals.
    void update(const HeightHoldInputs &in, HeightHoldOutputs &out);

    // loadProfileAirUp(): while parked on an accepted twist spot, add the twist offsets to the preset
    // goals so an explicit preset change doesn't level the twist away. Returns true if adjusted.
    bool adjustTargetsForPresetLoad(float goals[HH_CORNERS]) const;

    // Sync the cached ignoreTwist_ flag with the current stance state before an out-of-band call
    // (e.g. loadProfileAirUp) evaluates adjustTargetsForPresetLoad; update() only refreshes it at
    // the height-hold tick rate.
    void setIgnoreTwist(bool ignore) { ignoreTwist_ = ignore; }

    float twist() const { return twistW_; }
    bool twistValid() const { return twistValid_; }
    bool driving() const { return driving_; }

private:
    float cornerTarget(int i) const;
    static float clampf(float v, float lo, float hi);
    void resetRuntimeKeepPreset();
    int safeMinRideGoal(const HeightHoldInputs &in, int i, float base) const;
    bool emitMinRideGoals(const HeightHoldInputs &in, HeightHoldOutputs &out, bool minRideDone[HH_CORNERS]) const;

    // preset tracking
    bool ignoreTwist_ = false;
    bool havePreset_ = false;
    float preset_[HH_CORNERS] = {0, 0, 0, 0};
    bool presetPending_ = false;

    // ground twist (parked): targets_i = preset_i + sign_i * twistW_
    float twistW_ = 0.0f;
    bool twistValid_ = false;
    bool needAdoptTwist_ = false;
    uint32_t adoptSince_ = 0;

    // driving / in-use tracking
    bool driving_ = false;
    uint32_t driveSince_ = 0;
    uint32_t stopSince_ = 0;
    bool stopping_ = false; // dipped below stop speed while driving; pause hold until >0.5 or parked
    bool wasInUse_ = false;

    // filtered heights
    float hf_[HH_CORNERS] = {0, 0, 0, 0};
    bool hfValid_ = false;
    uint32_t hfAt_ = 0;

    // pressure/height reference captured when settled at target
    float refP_[HH_CORNERS] = {0, 0, 0, 0};
    bool haveRef_ = false;

    // off-state snapshot + sticky leak flags
    float offH_[HH_CORNERS] = {0, 0, 0, 0};
    float offP_[HH_CORNERS] = {0, 0, 0, 0};
    float offPrevH_[HH_CORNERS] = {0, 0, 0, 0};
    bool offRefValid_ = false;
    uint32_t offStableSince_ = 0;
    bool leak_[HH_CORNERS] = {false, false, false, false};
    bool lastCaution_ = false;

    // timing
    uint32_t stableSince_ = 0;
    bool stable_ = false;
    uint32_t lastActionAt_ = 0;
    bool everAction_ = false;
    uint32_t lastActiveAt_ = 0;
    bool everActive_ = false;
    float heightMax_ = 100.0f;
    bool lastEnabled_ = false;
    float floor_[HH_CORNERS] = {0, 0, 0, 0}; // min ride + margin while calibrated (0 = no floor)
};
