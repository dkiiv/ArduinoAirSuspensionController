# Height hold (height-sensor automatic leveling)

New controller added on top of `main` alongside the CAN bridge: `src/heightHoldLogic.*` (pure C++,
host-tested) and `src/heightHold.*` (manifold glue + `task_heightHold`, 5 Hz). It replaces the simple
per-wheel `Wheel::maintainPressure()` behaviour for height-sensor cars.

**Feature flag:** everything in this document (height hold, CAN-bridge-aware gating, deferred
`riseOnStart`) is runtime-enabled only when `ENABLE_CAN_BRIDGE` is `1` in
`ESP32_SHARED_LIBS/src/user_defines.h`. `0` is the intended upstream-PR default (`origin/main` has no such
define until this lands) and leaves `heightHold.cpp`, `heightHoldLogic.cpp` and `stance.cpp` still
compiled and linked, but `heightHoldEnabled()` returns false, the height-hold task is not created, and
bridge role/auth, bridge-aware vehicle-on/in-use gating (helpers remain compiled but are not called) and
deferred `riseOnStart` are runtime-disabled, restoring legacy `Wheel::maintainPressure()` / sensorless /
immediate `riseOnStart` paths (shared fixes in the branch — REST write-length validation,
BLE advertisement refresh/truncation, auth-reply secret scrubbing, profile-storage read/write mutex,
profile-index read/save bounds, non-air-out active-profile split, Wheel goal arbitration/cancellation
infrastructure — remain active). This Tesla
branch ships with `ENABLE_CAN_BRIDGE 1`.

**Enabled when:** `ENABLE_CAN_BRIDGE` is `1` **and** `heightSensorMode` is on **and** `maintainPressure` is
on **and** `safetyMode` is off. With `maintainPressure` off the height-hold controller does nothing (manual
presets only), but the shared vehicle-in-use compressor gate and deferred `riseOnStart` still apply.
Pressure mode is not completely untouched: legacy `maintainPressure()` (fill-only) is gated by
`isVehicleInUse()`, and sensorless leveling (`heightsensorlessLevelling()`) is paused while OFF or in
CAN caution (it can fill and vent). With `ENABLE_CAN_BRIDGE 0`, the bridge/height-hold feature gates below
are disabled (shared fixes remain active). The height-mode valve response guard is part of the same
feature flag.

## What existed before on main

- `Wheel::maintainPressure()` per wheel: in height mode it re-filled when the selected height was 5 %
  below the preset baseline (fill only, no vent, no twist handling, no load/leak distinction).
- `Wheel::heightsensorlessLevelling()`: pressure-mode only (inferred weight change, no height sensors).
- `loadProfileAirUp()`: per-wheel goal to the profile preset (height % in height mode), applied on
  any preset button / phone app "air up quick".

There was no height-sensor leveling routine with twist acceptance, leak detection or load detection.

## Vehicle ON / OFF gate (`isVehicleInUse()`)

`isVehicleOn()` drives power/lifecycle as before (CAN awake via bridge / BLE client / ACC wire), with the
new `vehicleOnInitialized` boot gate (false until the first debounced ACC/vehicle-on sample; documented
below). Automatic air-up, height holding and the compressor use the stricter **`isVehicleInUse()`**:

- **ON** = phone app connected (`getBLEConnectedClientCount() > 0`; the CAN-bridge client role is
  excluded from that count) **OR** CAN bridge reports gear != P **OR** CAN bridge reports speed > 0.2 m/s
  **OR** (accessory-wire builds) the ACC wire is on. Once the motion-unresolved latch is clear, a fresh
  bridge report with `awake=0` (car asleep) overrides all of these and makes the vehicle OFF even with a
  connected phone app or ACC on (see CAUTION below).
- A parked, awake car with nobody in it and no phone app is **OFF** for automatic air movement.
- **OFF: no valve and no compressor activity from the controller/compressor**, even below min ride. The
  leak is only noted (serial log + sticky flag) and is lifted immediately when the vehicle turns ON.
  Caveats: an explicit user goal already running continues to completion, and a height-guard vent-undo
  air-up pulse in progress is aborted and its valve closed within one 10 ms step when OFF is detected.
  Explicit user commands still work (a connected phone app normally counts as ON, except a fresh
  `awake=0` report once the motion latch is clear; `airOutOnShutoff` still calls
  `loadProfileAirOut()` when off and does **not** make profile 0 the active height-hold preset).

## Behaviour

### OFF (not in use)
- Observes only, after any in-flight goal has finished (no snapshot mid-fill). Any automatic
  (height-hold) goal still running when the vehicle goes OFF is cancelled immediately (valves close,
  no final recheck/vent rounds); explicit user commands continue to completion. A guard vent-undo
  air-up pulse checks OFF/cancel between 10 ms steps and closes promptly instead of finishing the
  pulse (it also releases any six-valve chamber pre-mark if the valve never opened).
- Snapshots heights/pressures on going OFF; if a corner drops > `HH_LEAK_DROP` (4 %) while its pressure
  does not rise (> +1.0 psi), or drops below its calibrated min ride, the leak/sag is **noted**
  (`HEIGHTHOLD: leak/sag noted on <corner>`). A load while off (height down **and** pressure up) is not
  a leak and is still not aired. After a load stabilizes (heights stable for 4 s with pressure above the
  old baseline) the OFF baseline is refreshed, so a leak that follows the load is still detected.
- RF preset buttons are also gated OFF (`isVehicleInUse()`), since RF is not part of the ON definition.
  `airOutOnShutoff` remains the one intentional opt-in OFF air-down (it calls `loadProfileAirOut()` in the
  shutdown routine and requires its enable setting + e-brake/GPS conditions).

### CAUTION (no trustworthy speed/CAN evidence: bridge-less, bridge lost/stale, or speed invalid)
`vehicleSignalsCanCaution()` becomes true once a bridge has been seen and any of these hold: the BLE link
is disconnected, the last CANREPORT is older than 1 s, the report sequence stopped advancing, the report's
oldest source sample makes the end-to-end age exceed 1 s, CAN is awake while the speed signal is invalid,
or the car was last seen driving / not in P and later reports no CAN awake (total CAN loss is not proof
of a parked car; only a fresh awake parked report clears the latch). CAUTION is also entered whenever
`speedValid` is false — including cars with no CAN bridge at all (height hold is allowed to work bridgeless
**fill-only**). While in use, the controller then operates on the side of caution:

- **Never vents** — it does not assume the car is parked/moving and never airs down on untrusted/missing
  data. Any automatic (height-hold or legacy) goal already in flight is cancelled
  (`heightHoldCancelAutoGoals(true, true)` — keeps only protective and air-up-only fills): the wheel
  routine stops, closes its valves and does not run the final recheck/vent rounds. **Exception:** a
  protective min-ride air-up fill (`GoalSource::Protective`, `onlyAirUp`) is explicitly kept running
  through CAUTION so the floor lift completes; it is cancelled on OFF. Explicit user commands are not
  cancelled.
- **Fill-only leveling is allowed** — below-target corners are filled air-up only
  (`onlyAirUp=true`, deadband `HH_DEADBAND_CAUTION` 4 %, same cooldown/grace as normal paths) toward the
  flat preset (twist is cleared on entering CAUTION); above-target corners do nothing (no vent). A min-ride
  fill that is blocked (sensor fault / active user goal / low tank) does not starve other below-target
  corners: other corners still fill air-up only once activity/grace/cooldown allow. This is what lets
  height hold work without the CAN bridge: the bridge is the car-status "eyes" for *venting* decisions,
  not for raising a low corner.
- **No twist adoption; stale twist dropped** — entering CAUTION clears any accepted ground twist, so a car driven elsewhere during a link loss is not held/vented against the old diagonal; the twist is re-measured after the link returns and the car is confirmed stopped. The next OFF baseline is also re-taken.
- **Hard min-ride floor** still lifts immediately (air up only), goal clamped to at least
  `minRide + 1 %` and at least current height + 0.5 %, so it can never command a descent; the wheel
  receives `onlyAirUp = true` + `GoalSource::Protective`. Min-ride is evaluated before activity/grace
  returns so a floor crossing is requested immediately even while another wheel is active.
- Pressure/moving references are dropped (`haveRef_ = false`); the state resumes normal PARKED/DRIVING
  logic automatically when a fresh, valid CAN report returns.
- Serial: `HEIGHTHOLD: CAUTION (no speed/CAN evidence: fill-only, no auto vent)`.

Caution is entered when `inUse` and either `vehicleSignalsCanCaution()` is true or **speed is not valid**
(even if no bridge has been seen yet, e.g. a Tesla with a dead bridge and a connected phone, or an
ACC-only build without a bridge). Missing speed is never treated as "parked" (never vent). If the bridge
last reported driving / not in P and then the link drops or CAN goes all-zero, the motion latch keeps the
vehicle **in use** (no phone/ACC needed) so height hold stays in CAUTION with fill-only/min-ride protection
instead of selecting OFF. The latch clears on a fresh awake parked report (speed ≤0.2 m/s, gear P), or
when a fresh report with `awake=0` arrives at least `CAN_BRIDGE_MOTION_SLEEP_CLEAR_MS` (30 s) after the
last awake report (the car has shut down / gone to sleep). Once the motion-unresolved latch is clear, a
fresh bridge report with `awake=0` also makes `isVehicleInUse()` false even with a connected phone app or
ACC wire, so height hold reaches OFF with no automatic valve activity (explicit user goals still work). A
bridge disconnect does not clear the latch (link loss stays conservative).

CAN freshness rules behind this (see `docs/can-bridge.md`): bridge-side per-signal 700 ms staleness, 10 Hz
CANREPORT with an advancing seq, manifold rejects reports older than 1 s or with a frozen seq, and only
accepts CANREPORT from the authenticated bridge-role client. On bridge loss:
`accessoryWireLoop()` does not treat the car as "off" for 60 s (`vehicleSignalsBridgeSeenRecently`) so no
shutdown/air-out-on-shutoff is triggered by a dropped link, and pressure-mode `heightsensorlessLevelling()`
is paused while caution is active.

### PARKED (vehicle ON, valid speed signal present and not moving)
- **Twist acceptance (uneven ground):** after a stop (2.5 s at < 0.2 m/s) or on first wake, the
  diagonal height pattern is measured after a 1.5 s settle:
  `twist = ((h_FP + h_RD) - (h_RP + h_FD)) / 4` and accepted when `|twist| > 2.0 %` and the residual
  after removing the plane and twist is ≤ 1.5 % (stricter than the original 1.0 % / 2.5 % pair so a
  single-corner 4–5 % drop is not swallowed as terrain). Each corner's target becomes `preset ± twist`
  (FP/RD `+twist`, RP/FD `-twist`), so a slanted driveway spot is held as-is: only the plane height is
  controlled. A single-corner drop (leak) or axle drop (load) has a large residual and is corrected.
  Twist is only measured at arrival/wake (or after a stop); a later diagonal change while parked is
  handled as load/leak/high, not re-adopted. If a corner is below min ride when a twisted stop is first
  measured, it is lifted air-up-only first and twist adoption is retried after the fill settles (never
  dropped, so the spot is not later leveled flat).
- **Holding:** per-corner error vs `preset ± twist`; beyond 2.5 % the corner gets a goal to the target
  (fill/vent via the normal `Wheel::initPressureGoal` goal routine). Targets are clamped to the min-ride
  floor, so a preset below min ride is held at min ride + 1 % while height hold (maintain pressure) is on
  instead of being vented and re-lifted forever.
- **Load detection:** height below target with bag pressure up > 1.2 psi vs the settled reference →
  classified `load`, filled back to target (e.g. passengers/trunk while stopped).
- **Leak detection:** height below target while pressure does not rise (≤ +1.0 psi vs reference) →
  classified `leak`, noted (`HEIGHTHOLD: leak/sag noted ...`), and filled back to target while ON.
- **Min-ride hard floor:** any corner below its calibrated min ride − 1 % is filled immediately (raw
  reading, no filter/cooldown), while ON. The goal is `max(preset ± twist, minRide + 1 %, height + 0.5 %)`
  and is marked `onlyAirUp` + `GoalSource::Protective`, so the min-ride path can never vent and the fill
  survives CAUTION (it is cancelled OFF).
- Above target: height is the control variable — any corner above target by more than the deadband
  is vented back to target, whether the excess height came from thermal expansion, unloading or
  anything else. Pressure rising without a height change causes no vent and no fill. Vents (and fills) in
  height mode are protected by the **height valve response guard** below.
- **Height valve response guard:** while a height-mode valve is held open, the measured height must move
  in the commanded direction by at least `HEIGHT_VALVE_GUARD_MIN_DELTA` within `HEIGHT_VALVE_GUARD_MS`
  (500 ms default). If it does not (no change OR wrong-direction change), the routine closes the valve and
  stops. It latches a per-wheel **height sensor fault** only when the reading moved the wrong way or when
  bag pressure shows air actually flowed (`HEIGHT_VALVE_GUARD_MIN_PRESSURE_DELTA` in the expected direction)
  while height did not respond — no height change AND no pressure change is treated as no flow (empty tank /
  stuck valve), so a later retry/min-ride can still work. On a sensor fault during a **vent only**, the
  opposite (air-up) valve is opened for the same duration (capped 1 s) to undo the bad movement; filling is
  never "undone" by venting. While the fault is latched, automatic height goals for that wheel are refused
  (`initPressureGoalAuto` / `Protective` / `Maintain` / `Sensorless` / `RiseOnStart` return false); explicit
  **User** goals are still executed. Height mode checks the tank against the bag before any fill (a tank
  below bag pressure would drain the bag backwards and falsely latch). A fill starting at or below
  max(min ride, 10 %) may take up to `HEIGHT_VALVE_GUARD_LIFT_MS` (3000 ms) to lift off without being
  classed as a fault — this lift-off grace applies to the coarse guard, the fine open-time guard and the
  fine-stall/blind-budget paths. The coarse guard measures elapsed wall-clock time while the valve is
  continuously open (the guard is re-armed for each new open episode); the fine open-time guard and
  blind budget accumulate actual valve-open time across separate bursts. A reading that moves and then freezes closes the valve and stops the routine without a latch
  or undo; a vent that started resting on the stops is not latched. The latch clears automatically when
  height mode is turned off or the normalized height reading (`levelValue` / `getSelectedInputValue()`
  in height mode) changes by >= `HEIGHT_SENSOR_FAULT_CLEAR_DELTA` (1 %)
  for 2 s while the wheel is idle (the undo pulse itself cannot clear it), and the undo is skipped when
  the tank is at or below bag pressure. Serial:
  `Wheel N: height sensor no/wrong response to vent after 500 ms (h 60.0 -> 60.0, p 80.0 -> 76.0) -> stop (sensor fault latched)`.
  (A no-flow result would show unchanged pressure with `(no flow)` and no latch.)
  This guard covers both the coarse drive loop and the fine-pulse phase. Fine bursts are short, so each
  wheel also keeps a cross-call blind open-time budget: once 500 ms of fine open time in one direction has
  not produced `HEIGHT_VALVE_GUARD_MIN_DELTA` (0.15 %) of progress, the routine stops and latches (and
  undoes a vent) only if pressure proves flow; otherwise it stops with no latch. The budget resets on
  `HEIGHT_VALVE_GUARD_MIN_DELTA` (0.15 %) progress, direction change or a >= 2 % jump, and starts fresh
  for each goal routine (no carry across goals). A lift-off fill starting at or below max(min ride,
  10 %) gets the same `HEIGHT_VALVE_GUARD_LIFT_MS` of accumulated valve-open time as grace in the blind
  budget and fine-stall detector; a vent starting on the bump stops or a fill with the tank at/below bag
  pressure is not latched. A fine stall below the budget only stops the routine without latching or
  undoing. `HEIGHT_VALVE_GUARD_MS=0` disables the guard latch/undo/trip paths (coarse guard, fine
  open-time guard, blind budget and `heightGuardTripped`), but the upstream fine stall detector still
  returns false after `FINE_PULSE_MAX_TRIES` (8) unchanged reads — it is not disabled by the guard
  switch.
  A trip in either phase also ends the routine's final cross-corner recheck rounds
  (`heightGuardTripped`) so the same routine cannot re-enter the fine phase and vent again.
  Manual direct valve control (BLE valve characteristic / gamepad) is an explicit path and is not
  sensor-guarded or arbitrated by this controller; height hold waits while any valve is open.
- **Preset change while parked on a twist:** `loadProfileAirUp()` calls
  `heightHoldAdjustPresetGoals()` so the explicit goals go to `preset ± twist` (preserves the twist).
- **Settling/cooldown:** waits for all wheels idle + 1.2 s grace; 2.5 s cooldown between automatic
  batches; after 1.5 s within deadband the pressure references are re-baselined and a resolved leak
  flag is cleared.

### DRIVING (vehicle ON and CAN speed > 0.5 m/s)
- **Holds the preset plane automatically** on 3 s filtered heights; deadband 4 %. Fill or vent to
  preset when the filtered error exceeds it. No twist offsets while driving (flat road target).
- **Preset changes apply while driving** immediately (bypasses the 8 s drive settle window and the
  cooldown; goals = new preset; the explicit `loadProfileAirUp` goals also run).
- First 8 s after starting to drive are not corrected (pull-away / leaving a twist spot).
- Coming to a stop: no corrections while stopping, including while speed is in the 0.2–0.5 m/s
  hysteresis band (entering the band directly from >0.5 m/s also sets the stop-pause; the pause
  persists until parked or speed rises above 0.5 m/s, and the stop timer resets so only a continuous
  <0.2 m/s window parks); after 2.5 s continuously below 0.2 m/s the controller parks and
  re-measures twist. If the CAN speed signal is lost while driving, the controller enters CAUTION
  (fill-only, never auto vent) rather than guessing "parked".

### Preset changes
`loadProfileAirUp(profileIndex)` records the active profile index (`getActiveProfileIndex()`) and
still issues the per-wheel goals. In height mode with the controller active, parked goals get the
accepted twist added; driving goals stay flat. The controller detects the new target preset by itself,
re-baselines and holds it (including retrying a corner that failed to reach it, e.g. empty tank).
Internal air-out (`airOutWithSafetyCheck()` / e-brake double-lock) calls `loadProfileAirOut()`: it loads
profile 0's goals for the air-out command but **does not** record profile 0 as the active ride profile
and does not apply twist offsets, so the next height-hold session targets the last real preset (or the
configured base profile), not air-out.

## Logs (serial)

```
HEIGHTHOLD: PARKED (vehicle ON, twist=0.0 (none))
HEIGHTHOLD: leak/sag noted on REAR_DRIVER h=43.0 p=80.0 (vehicle OFF - no air added)
HEIGHTHOLD: REAR_PASSENGER -> 50% (load, h=44.0)
HEIGHTHOLD: DRIVING (vehicle ON, twist=0.0 (none))
HEIGHTHOLD: FRONT_DRIVER -> 70% (preset, h=50.0)
Wheel 0: height sensor no/wrong response to vent after 500 ms (h 60.0 -> 60.0, p 80.0 -> 76.0) -> stop (sensor fault latched)
```

## Tunables (`src/heightHoldLogic.h`)

| Constant | Value | Meaning |
|---|---|---|
| `HH_DEADBAND_PARKED` | 2.5 % | height error ignored while parked |
| `HH_DEADBAND_DRIVE` | 4.0 % | filtered height error ignored while driving |
| `HH_DEADBAND_CAUTION` | 4.0 % | height error ignored without speed/CAN evidence (fill-only) |
| `HH_DEADBAND_PRESET` | 2.0 % | deadband after a preset change |
| `HH_TWIST_MIN_ABS` | 2.0 % | minimum diagonal magnitude accepted as spot twist |
| `HH_TWIST_RESID_MAX` | 1.5 % | max residual after plane+twist to accept a twist |
| `HH_LOAD_PRESSURE_RISE` | 1.2 psi | pressure rise vs reference = load |
| `HH_LEAK_PRESSURE_MARGIN` | 1.0 psi | "pressure not rising" margin for leak |
| `HH_LEAK_DROP` | 4.0 % | height drop while off that marks a leak/sag |
| `HH_MIN_RIDE_MARGIN` | 1.0 % | below calibrated min ride = urgent fill (air-up only) |
| `HH_OFF_REBASE_STABLE` / `HH_OFF_REBASE_MS` | 0.4 % / 4000 ms | refresh OFF baseline after a stable load |
| `HH_STOP_SETTLE_MS` | 2500 ms | below stop speed this long = parked |
| `HH_ADOPT_SETTLE_MS` | 1500 ms | wait before measuring twist |
| `HH_STABLE_MS` | 1500 ms | near target this long = re-baseline refs |
| `HH_COOLDOWN_MS` | 2500 ms | min time between automatic batches |
| `HH_ACTIVE_GRACE_MS` | 1200 ms | wait after any wheel activity |
| `HH_DRIVE_SETTLE_MS` | 8000 ms | no hold corrections right after starting to drive |
| `HH_DRIVE_FILTER_TAU_MS` | 3000 ms | height filter while driving |
| `HH_PARK_FILTER_TAU_MS` | 400 ms | height filter while parked |

Valve response guard tunables live in `ESP32_SHARED_LIBS/src/user_defines.h`:

| Constant | Value | Meaning |
|---|---|---|
| `HEIGHT_VALVE_GUARD_MS` | 500 ms | height-mode valve open time before a no/wrong-movement response is judged; 0 disables the guard latch/undo/trip paths (coarse, fine open-time, blind budget) but the fine stall detector still stops after 8 unchanged reads |
| `HEIGHT_VALVE_GUARD_MIN_DELTA` | 0.15 % | minimum height movement in the commanded direction within the guard window |
| `HEIGHT_VALVE_GUARD_MIN_PRESSURE_DELTA` | 1.0 psi | expected-direction bag pressure movement that proves air flowed despite no height response (latches sensor fault) |
| `HEIGHT_SENSOR_FAULT_CLEAR_DELTA` | 1.0 % | normalized height change (held 2 s while idle) that clears a latched sensor fault |
| `HEIGHT_VALVE_GUARD_LIFT_MS` | 3000 ms | max lift-off accumulated valve-open time for a fill starting at/below max(min ride, 10 %) |

## Integration points

- `Wheel` goal provenance (`GoalSource::User / HeightHold / Protective / Maintain / Sensorless / RiseOnStart`):
  an automatic caller never preempts an explicit User goal; while a routine is already running, ordinary
  automatic sources return a no-op `true` and RiseOnStart returns false so its caller retries (the one
  automatic preemption is a Protective min-ride fill preempting a non-protective automatic goal). OFF
  cancels all automatic goals including protective fills; CAUTION cancels automatic hold/legacy goals
  that could vent but keeps running/pending protective min-ride fills and automatic fills that are air-up
  only (`onlyAirUp`, including bridgeless fill-only leveling); pending automatic goals not kept are
  discarded. A min-ride Protective fill preempts a conflicting non-protective automatic goal (cancels it,
  closes valves, then starts the air-up-only fill). Explicit user goals cancel any running routine (even if
  the new target equals the current reading) and queue behind it; a cancelled routine skips the exit
  barrier so queued goals start at once.
- Transitions: disabling height hold (maintain-pressure off / safety mode / mode off) cancels height-hold
  goals; disabling maintain-pressure/sensorless cancels their in-flight automatic goals; safety mode cancels
  all automatic goals. Changing `heightSensorMode` cancels ALL active/pending goals (including User) before
  the PSI↔height % unit switch. On parked→driving, active/pending twist-adjusted User preset goals and
  automatic hold goals are cancelled (flat driving targets rebuild); on driving→parked automatic hold
  goals are cancelled so twist adoption/reissue can run. Min-ride is evaluated before any activity/grace
  return so a floor crossing is requested immediately even while another wheel is active.
- `isVehicleInUse()`: phone app connected, or bridge gear≠P / speed > 0.2 m/s (fresh awake bridge report),
  or ACC wire (accessory-wire builds), or the motion-unresolved latch; once that latch is clear, a fresh
  bridge report with `awake=0` returns false (car asleep) even with phone/ACC. BT-only and no-ACC (v2)
  builds do not get an always-true wire fallback.
- `loadProfileAirUp()`: cancels an automatic hold goal, records the active profile (before any preset
  command height hold targets the configured **base profile**, not implicitly profile 0), and applies
  the accepted twist to height-mode goals. `loadProfileAirUpAuto()` is the cancellable automatic variant.
  Internal air-out uses `loadProfileAirOut()` and does not record profile 0 as the active profile.
- Cold-boot `riseOnStart` (only when `ENABLE_CAN_BRIDGE 1`) is deferred (`requestRiseOnStart()` /
  `riseOnStartLoop()`): it loads the preset automatically (`loadProfileAirUpAuto`) only after 1.5 s of
  stable vehicle-in-use with **fresh valid bridge speed evidence** and no CAN caution, so it cannot air
  down while OFF or on missing/untrusted data and **requires the CAN bridge**. It never preempts a
  Protective min-ride fill or explicit User goal: it cancels non-protective height-hold automatic work,
  waits while any wheel routine is active, and keeps the request pending/retries every 1.5 s until every
  wheel's goal is issued or already at target; a wheel that already accepted is never re-issued, and the
  retry only cancels height-hold work on wheels not yet issued (so a refusing wheel cannot make the retry
  fight twist). After 40 eligible attempts (~60 s) it gives up and leaves height hold in charge. The
  pending flag is re-checked under the preset lock, so a concurrent user preset always wins. Any valid
  explicit user preset/air-out load clears the pending rise-on-start request (a
  malformed preset index is ignored). With
  `ENABLE_CAN_BRIDGE 0` it loads the preset immediately at boot like upstream `main`.
- `Wheel::heightsensorlessLevelling()`: returns early when OFF (`!isVehicleInUse()`) as well as during
  caution.
- `Compressor`: automatic compressor requires `isVehicleOn() && isVehicleInUse()`; `isVehicleOn()` is
  false until the first debounced ACC/vehicle-on sample (no boot-window compressor start). Six-valve
  builds pause the compressor before an exhaust move (only when `ENABLE_CAN_BRIDGE 1`; flag 0 uses the
  legacy path).
- `RF presets`: gated on `isVehicleInUse()` (no RF actuation while OFF). Once a CAN bridge has been
  seen, RF and pressure-mode sensorless also require live CAN parked evidence (awake, valid gear P, valid
  speed <= 0.2 m/s) instead of the e-brake/vehicle-off heuristic; e-brake engage needs a continuous 2 s LOW run
  (20 samples) only outside double-lock mode — in double-lock mode it is 2 samples (200 ms) —
  and releases on the first HIGH.
- `task_heightHold` (`tasks.cpp`): calls `heightHoldLoop()` every 200 ms; `s_logic` is mutex-protected
  (`heightHoldSetup()` creates the mutex before tasks start).

## Bench verification

- `OASMan_ESP32/test/run_tests.sh` (plain g++, no PlatformIO): **110/110** height-hold checks over 27
  scenarios, **22/22** valve-guard checks, **30/30** `vehicleSignals` checks, **12/12** in-use
  decision checks, **8/8** profile-index bounds checks, **28/28** vehicle-status block checks,
  **53/53** stance-rule checks, **25/25** motion-interlock checks, **17/17** auth-throttle checks and **55/55** web-controller
  compat checks:
  flat hold; load detection -> fill; load while OFF; leak while OFF; twist parking; twist + plane low;
  preset while driving; preset while parked on twist; stance end/preset-load ignoreTwist sync; driving hold; min-ride floor; above-target venting;
  activity/cooldown; CAN loss caution; min-ride safe air-up-only goals (low preset/twist/caution);
  no-speed-is-caution (fill-only bridgeless, never vent); twist edge cases (single-corner drop rejected,
  below-min re-adopts twist); OFF load-then-leak; disable/re-enable cleanup; min-ride during activity
  (normal + caution); min-ride blocked does not starve other below-target corners (normal + caution,
  activity/grace respected); floor clamp when the min-ride floor exceeds height max; disabled; valve
  guard timing/direction/fine accumulated-open-time/undo-fault rules/32-bit wrap; 30/30 vehicleSignals
  checks (motion-latch set/clear, sleep clear, disconnect keeps latch, frozen/older/wrapped seq,
  older-seq-within-1s snapshot immunity, sample-age budget, reconnect seq reset, caution rules) via a
  small host Arduino stub; 12/12 in-use decision checks (bridgeless phone, bridge gear/speed, ACC wire,
  motion latch, awake=0 asleep overriding phone/ACC); 28/28 vehicle-status block checks; 53/53
  stance-rule checks; 25/25 motion-interlock checks (fresh moving/save/stance/valve-bit gates); 17/17 auth-throttle checks; 55/55
  web-controller compat checks (status/config/preset/auth round-trips, auth-reply secret scrubbing);
  twist reset across OFF→ON and no adoption while creeping 0.2–0.5 m/s; stop-timer and stop-pause
  hysteresis.
- `OASMan_ESP32`: `manifold_v4_dev` and `manifold_v4_release` build with the controller included (use
  `ENABLE_CAN_BRIDGE 1`; `0` disables the bridge/height-hold paths and uses the legacy control paths).

## Open / limits

- Not yet field-tested in the car; thresholds are deliberately conservative and live in one header.
- Height hold works without a bridge **fill-only** (CAUTION: fill below target, never auto vent); speed
  evidence from the CAN bridge is required for automatic venting, twist adoption, driving hold, and
  `riseOnStart`.
- Coarse and fine guards both cover start-up lag (lift-off window); coarse also covers move-then-freeze,
  and fine pulses use the per-wheel cross-call blind budget described above.
- Twist is measured only at arrival/wake or after a stop; a diagonal change while already parked is
  treated as load/leak/high, not re-adopted as new terrain.
- Pressure is used qualitatively only (rise vs not rising), no calibrated force model.
- Goal cancellation is cooperative: it takes effect at the wheel routine's next loop/settle check
  (bounded by the fine-move burst, well under a second), not by hardware-interrupting a valve pulse.
