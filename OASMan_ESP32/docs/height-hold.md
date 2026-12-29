# Height hold (height-sensor automatic leveling)

Height-sensor automatic leveling: `src/heightHoldLogic.*` (pure C++, host-tested) plus
`src/heightHold.*` (manifold glue, `task_heightHold` at 5 Hz), replacing the simple per-wheel
`Wheel::maintainPressure()` behaviour for height-sensor cars.

**Feature flag:** runtime-enabled only when `ENABLE_CAN_BRIDGE` is `1` in
`ESP32_SHARED_LIBS/src/user_defines.h`. With `0` (the upstream-PR default; `origin/main` has no
such define yet), the height-hold/stance code still compiles but `heightHoldEnabled()` returns
false, the task is not created, and bridge-aware gating and deferred `riseOnStart` are disabled,
restoring legacy `Wheel::maintainPressure()` / sensorless / immediate `riseOnStart` paths. This
branch ships with `ENABLE_CAN_BRIDGE 1`.

**Enabled when:** `ENABLE_CAN_BRIDGE` is `1` **and** `heightSensorMode` **and** `maintainPressure`
**and** not `safetyMode`. With `maintainPressure` off the controller does nothing (manual presets
only), but the `isVehicleInUse()` compressor gate and deferred `riseOnStart` still apply. Pressure
mode is not untouched: legacy `maintainPressure()` and sensorless leveling are gated/paused by
`isVehicleInUse()` / CAN caution below.

## What existed before on main

- `Wheel::maintainPressure()` per wheel: in height mode it re-filled when the selected height was 5 %
  below the preset baseline (fill only, no vent, no twist handling, no load/leak distinction).
- `Wheel::heightsensorlessLevelling()`: pressure-mode only (inferred weight change, no height sensors).
- `loadProfileAirUp()`: per-wheel goal to the profile preset (height % in height mode), applied on
  any preset button / phone app "air up quick".

There was no height-sensor leveling routine with twist acceptance, leak detection or load detection.

## Vehicle ON / OFF gate (`isVehicleInUse()`)

`isVehicleOn()` drives power/lifecycle as before (CAN awake via bridge / BLE client / ACC wire),
gated by `vehicleOnInitialized` (false until the first debounced ACC/vehicle-on sample). Automatic
air-up, height holding and the compressor use the stricter **`isVehicleInUse()`**:

- **ON** = phone app connected (`getBLEConnectedClientCount() > 0`; the CAN-bridge client role is
  excluded) **OR** bridge gear != P **OR** bridge speed > 0.2 m/s **OR** (accessory-wire builds)
  the ACC wire is on. Once the motion-unresolved latch is clear, a fresh bridge report with
  `awake=0` overrides all of these (see CAUTION).
- A parked, awake car with nobody in it and no phone app is **OFF** for automatic air movement.
- **OFF: no valve/compressor activity from the controller/compressor**, even below min ride.
  Leaks are only noted (serial log + sticky flag) and lifted immediately on ON. Caveats: an explicit
  user goal already running continues, and a height-guard vent-undo pulse is aborted/closed within
  one 10 ms step when OFF is detected. Explicit commands still work (a phone app normally counts
  as ON, except a fresh `awake=0` report once the latch is clear); `airOutOnShutoff` still calls
  `loadProfileAirOut()` when off and does **not** make profile 0 the active height-hold preset.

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
or the motion latch is set (last seen driving / not in P) and reports now show no CAN awake. CAUTION is
also entered when `inUse` and speed is not valid, even with no bridge seen yet. Missing speed is never
treated as "parked". The motion latch keeps the vehicle **in use** (no phone/ACC needed) through a link
drop, so height hold stays in CAUTION instead of selecting OFF; it clears on a fresh awake parked report
(speed ≤0.2 m/s, gear P) or when a fresh `awake=0` report arrives at least
`CAN_BRIDGE_MOTION_SLEEP_CLEAR_MS` (30 s) after the last awake report. A disconnect does not clear it.
Once clear, a fresh `awake=0` report also makes `isVehicleInUse()` false even with a phone app / ACC on.
While in use, CAUTION operates on the side of caution:

- **Never vents.** Automatic (height-hold or legacy) goals in flight are cancelled
  (`heightHoldCancelAutoGoals(true, true)` — keeps only protective and air-up-only fills), closing
  valves without final recheck/vent rounds. A protective min-ride fill (`GoalSource::Protective`,
  `onlyAirUp`) is kept through CAUTION and cancelled on OFF; explicit user commands are not cancelled.
- **Fill-only leveling** toward the flat preset (twist cleared on entry and re-measured after the
  link returns on a confirmed stop; deadband
  `HH_DEADBAND_CAUTION` 4 %, same cooldown/grace): below-target corners fill air-up only,
  above-target corners do nothing. A blocked min-ride fill does not starve other below-target
  corners once activity/grace/cooldown allow. The bridge is the "eyes" for *venting*, not for
  raising a low corner — hence bridgeless fill-only operation.
- **Hard min-ride floor** still lifts immediately (air-up only), goal clamped to at least
  `minRide + 1 %` and current height + 0.5 %, via `onlyAirUp` + `GoalSource::Protective`, evaluated
  before activity/grace returns.
- Pressure/moving references are dropped; normal PARKED/DRIVING logic resumes on a fresh, valid
  CAN report. Serial: `HEIGHTHOLD: CAUTION (no speed/CAN evidence: fill-only, no auto vent)`.

Freshness behind this (see `docs/can-bridge.md`): bridge-side per-signal 700 ms staleness, 10 Hz
CANREPORT with an advancing seq, manifold rejects reports older than 1 s or with a frozen seq, and
only accepts CANREPORT from the authenticated bridge-role client. On bridge loss,
`accessoryWireLoop()` does not treat the car as "off" for 60 s
(`vehicleSignalsBridgeSeenRecently`), and pressure-mode `heightsensorlessLevelling()` is paused.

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
- **Height valve response guard:** while a height-mode valve is held open, height must move in the
  commanded direction by at least `HEIGHT_VALVE_GUARD_MIN_DELTA` within `HEIGHT_VALVE_GUARD_MS`
  (500 ms). Otherwise the routine closes the valve and stops. It latches a per-wheel **height sensor
  fault** only on wrong-direction movement, or when bag pressure shows air flowed
  (`HEIGHT_VALVE_GUARD_MIN_PRESSURE_DELTA`, expected direction) with no height response; no height
  *and* no pressure change is no-flow (empty tank / stuck valve) and does not latch. On a vent-only
  fault, the opposite (air-up) valve runs for the same duration (capped 1 s) to undo; fills are never
  undone by venting, and the undo is skipped when the tank is at/below bag pressure. While latched,
  automatic height goals (`Auto`/`Protective`/`Maintain`/`Sensorless`/`RiseOnStart`) are refused;
  **User** goals still run. Height mode checks tank vs bag before any fill. The latch clears when
  height mode is off, or the normalized height changes by >= `HEIGHT_SENSOR_FAULT_CLEAR_DELTA` (1 %)
  for 2 s while idle (the undo pulse itself cannot clear it). A fill starting at/below
  max(min ride, 10 %) gets `HEIGHT_VALVE_GUARD_LIFT_MS` (3000 ms) lift-off grace in the coarse, fine
  open-time, fine-stall and blind-budget paths; the coarse guard measures wall-clock time per open
  episode, the fine guards accumulate actual valve-open time across bursts. A reading that moves then
  freezes, a vent starting on the stops, or a fill with tank at/below bag stops without a latch/undo.
  Fine bursts also use a cross-call blind budget: 500 ms of fine open time without
  `HEIGHT_VALVE_GUARD_MIN_DELTA` progress stops the routine (latch/undo only if pressure proves
  flow); it resets on that progress, direction change or a >= 2 % jump, and starts fresh per goal.
  A trip ends the routine's final recheck rounds (`heightGuardTripped`). `HEIGHT_VALVE_GUARD_MS=0`
  disables the guard latch/undo/trip paths, but the fine stall detector still returns false after
  `FINE_PULSE_MAX_TRIES` (8) unchanged reads. Manual direct valve control (BLE/gamepad) is explicit,
  unguarded, and height hold waits while any valve is open. Serial:
  `Wheel N: height sensor no/wrong response to vent after 500 ms (h 60.0 -> 60.0, p 80.0 -> 76.0) -> stop (sensor fault latched)`
  (no-flow shows unchanged pressure with `(no flow)` and no latch).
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

- `Wheel` goal provenance (`GoalSource::User / HeightHold / Protective / Maintain / Sensorless /
  RiseOnStart`): automatic callers never preempt a User goal; while a routine runs, ordinary
  automatic sources return a no-op `true` and RiseOnStart returns false to retry. The one automatic
  preemption is a Protective min-ride fill over a non-protective automatic goal. OFF cancels all
  automatic goals including protective fills; CAUTION keeps protective and air-up-only fills and
  discards other pending automatic goals. User goals cancel any running routine (even at target)
  and queue behind it; a cancelled routine skips its exit barrier.
- Transitions: disabling height hold (maintain off / safety / mode off) cancels height-hold goals;
  disabling maintain/sensorless cancels theirs; safety mode cancels all automatic goals. Changing
  `heightSensorMode` cancels **all** goals (including User) before the PSI↔height % switch.
  Parked→driving cancels twist-adjusted User preset and automatic hold goals; driving→parked cancels
  automatic hold goals so twist can be re-adopted. Min-ride is evaluated before activity/grace
  returns.
- `isVehicleInUse()`: as defined above (phone, bridge gear/speed, ACC, motion latch; fresh
  `awake=0` with latch clear = OFF). BT-only / no-ACC (v2) builds have no always-true wire fallback.
- `loadProfileAirUp()`: records the active profile (before any preset, the configured **base
  profile**, not profile 0), cancels automatic hold work, and applies accepted twist in height
  mode. `loadProfileAirUpAuto()` is the automatic variant. Internal air-out uses
  `loadProfileAirOut()` and does not record profile 0.
- Cold-boot `riseOnStart` (only `ENABLE_CAN_BRIDGE 1`; with `0`, immediate at boot): deferred until
  1.5 s of stable in-use with fresh valid bridge speed evidence and no CAN caution — it requires the
  bridge. It never preempts Protective/User goals, waits while a wheel is active, never re-issues a
  wheel already accepted, and gives up after 40 eligible attempts (~60 s). Pending is re-checked
  under the preset lock, so a concurrent valid user preset/air-out (malformed indices ignored)
  always wins.
- `Wheel::heightsensorlessLevelling()`: returns early when OFF or in caution.
- `Compressor`: automatic compressor requires `isVehicleOn() && isVehicleInUse()`; `isVehicleOn()`
  is false until the first debounced sample. Six-valve builds pause before an exhaust move (flag 1
  only; flag 0 legacy).
- `RF presets`: gated on `isVehicleInUse()`. Once a bridge has been seen, RF and sensorless also
  require live CAN parked evidence (awake, valid gear P, valid speed ≤0.2 m/s) instead of the
  e-brake heuristic. The e-brake debounce (HEAD, `components/ebrake_debounce.h`) counts
  consecutive LOW samples: `ebrakeOn` engages only after `ebrakeSampleSize` consecutive LOW reads
  (20 samples outside double-lock, 2 in `AIR_OUT_ON_SHUTOFF_DOUBLE_LOCK_MODE`) and releases on the
  first HIGH, which resets the count to 0. A single LOW never engages; it is not the stock
  `sampleReading()` unanimous-batch averaging rule.
- `task_heightHold` (`tasks.cpp`): `heightHoldLoop()` every 200 ms; `s_logic` mutex-protected
  (`heightHoldSetup()` creates it before tasks start).

## Bench verification

- `OASMan_ESP32/test/run_tests.sh` (plain g++, no PlatformIO): **110/110** height-hold checks over 27
  scenarios, **22/22** valve-guard checks, **30/30** `vehicleSignals` checks, **12/12** in-use
  decision checks, **8/8** profile-index bounds checks, **28/28** vehicle-status block checks,
  **53/53** stance-rule checks, **25/25** motion-interlock checks, **17/17** auth-throttle checks and **55/55** web-controller
  compat checks (existing `run_tests.sh` is frozen); new e-brake debounce and compressor
  freeze-window sentinel/wrap checks run from `test/run_new_tests.sh`:
  flat hold; load detection -> fill; load while OFF; leak while OFF; twist parking; twist + plane low;
  preset while driving; preset while parked on twist; stance end/preset-load ignoreTwist sync; driving hold; min-ride floor; above-target venting;
  activity/cooldown; CAN loss caution; min-ride safe air-up-only goals (low preset/twist/caution);
  no-speed-is-caution (fill-only bridgeless, never vent); twist edge cases (single-corner drop rejected,
  below-min re-adopts twist); OFF load-then-leak; disable/re-enable cleanup; min-ride during activity
  (normal + caution); min-ride blocked does not starve other below-target corners (normal + caution,
  activity/grace respected); floor clamp when the min-ride floor exceeds height max; disabled; valve
  guard timing/direction/fine accumulated-open-time/undo-fault rules/32-bit wrap. The
  `vehicleSignals` checks cover motion-latch set/clear, sleep clear, disconnect keeps latch,
  frozen/older/wrapped seq, older-seq-within-1s snapshot immunity, sample-age budget, reconnect seq
  reset and caution rules (host Arduino stub); in-use checks cover bridgeless phone, bridge
  gear/speed, ACC wire, motion latch and `awake=0` overriding phone/ACC; motion-interlock checks
  cover fresh moving/save/stance/valve-bit gates; web-controller checks cover
  status/config/preset/auth round-trips and auth-reply secret scrubbing; plus twist reset across
  OFF→ON, no adoption while creeping 0.2–0.5 m/s, and stop-timer / stop-pause hysteresis.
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
