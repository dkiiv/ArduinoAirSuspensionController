# Height hold (height-sensor automatic leveling)

New controller added on top of `main` alongside the CAN bridge: `src/heightHoldLogic.*` (pure C++,
host-tested) and `src/heightHold.*` (manifold glue + `task_heightHold`, 5 Hz). It replaces the simple
per-wheel `Wheel::maintainPressure()` behaviour for height-sensor cars.

**Enabled when:** `heightSensorMode` is on **and** `maintainPressure` is on **and** `safetyMode` is off.
With `maintainPressure` off nothing changes (manual presets only). Pressure-sensor mode is untouched.

## What existed before on main

- `Wheel::maintainPressure()` per wheel: in height mode it re-filled when the selected height was 5 %
  below the preset baseline (fill only, no vent, no twist handling, no load/leak distinction).
- `Wheel::heightsensorlessLevelling()`: pressure-mode only (inferred weight change, no height sensors).
- `loadProfileAirUp()`: per-wheel goal to the profile preset (height % in height mode), applied on
  any preset button / phone app "air up quick".

There was no height-sensor leveling routine with twist acceptance, leak detection or load detection.

## Vehicle ON / OFF gate (`isVehicleInUse()`)

`isVehicleOn()` stays as-is (CAN awake via bridge / BLE client / ACC wire) and still drives power and
lifecycle behaviour. Automatic air-up, height holding and the compressor use the stricter
**`isVehicleInUse()`**:

- **ON** = phone app connected (`getBLEConnectedClientCount() > 0`; the CAN-bridge client role is
  excluded from that count) **OR** CAN bridge reports gear != P **OR** CAN bridge reports speed > 0.2 m/s
  **OR** (accessory-wire builds) the ACC wire is on.
- A parked, awake car with nobody in it and no phone app is **OFF** for automatic air movement.
- **OFF: no valve and no compressor activity from the controller/compressor**, even below min ride. The
  leak is only noted (serial log + sticky flag) and is lifted immediately when the vehicle turns ON.
  Explicit user commands still work (phone app connected = ON; `airOutOnShutoff` still calls
  `loadProfileAirUp(0)` when off).

## Behaviour

### OFF (not in use)
- Observes only, after any in-flight goal has finished (no snapshot mid-fill).
- Snapshots heights/pressures on going OFF; if a corner drops > `HH_LEAK_DROP` (4 %) while its pressure
  does not rise (> +1.0 psi), or drops below its calibrated min ride, the leak/sag is **noted**
  (`HEIGHTHOLD: leak/sag noted on <corner>`). A load while off (height down **and** pressure up) is not
  a leak and is still not aired.

### CAUTION (CAN bridge data was present and is now lost / stale / untrustworthy)
`vehicleSignalsCanCaution()` becomes true once a bridge has been seen and any of these hold: the BLE link
is disconnected, the last CANREPORT is older than 1 s, the report sequence stopped advancing, or the car
is CAN-awake but the speed signal is invalid. While in use, the controller then operates on the side of
caution:

- **Never vents and makes no hold corrections** — it does not assume the car is parked/moving and never
  airs down on untrusted data.
- **No twist adoption** — targets keep the last accepted twist state.
- **Only the hard min-ride floor lifts** (air up) to the current target; nothing else moves.
- Pressure/moving references are dropped (`haveRef_ = false`); the state resumes normal PARKED/DRIVING
  logic automatically when a fresh, valid CAN report returns.
- Serial: `HEIGHTHOLD: CAUTION (CAN lost: no auto vent, min-ride lift only)`.

CAN freshness rules behind this (see `docs/can-bridge.md`): bridge-side per-signal 1 s staleness, 10 Hz
CANREPORT with an advancing seq, manifold rejects reports older than 1 s or with a frozen seq, and only
accepts CANREPORT from the authenticated bridge-role client. On bridge loss:
`accessoryWireLoop()` does not treat the car as "off" for 60 s (`vehicleSignalsBridgeSeenRecently`) so no
shutdown/air-out-on-shutoff is triggered by a dropped link, and pressure-mode `heightsensorlessLevelling()`
is paused while caution is active.

### PARKED (vehicle ON, not moving or no speed signal)
- **Twist acceptance (uneven ground):** after a stop (2.5 s at < 0.2 m/s) or on first wake, the
  diagonal height pattern is measured after a 1.5 s settle:
  `twist = ((h_FP + h_RD) - (h_RP + h_FD)) / 4` and accepted when the pattern is predominantly diagonal
  (residual after removing the plane and twist ≤ 2.5 %, so a plane offset does not stop twist
  acceptance). Each corner's target becomes `preset ± twist` (FP/RD `+twist`,
  RP/FD `-twist`), so a slanted driveway spot that leaves FL+RR uncompressed and FR+RL compressed is
  held as-is: only the plane height is controlled. A single-corner drop (leak) or axle drop (load) has a
  large residual and is **not** swallowed as twist; it is corrected.
- **Holding:** per-corner error vs `preset ± twist`; beyond 2.5 % the corner gets a goal to the target
  (fill/vent via the normal `Wheel::initPressureGoal` goal routine).
- **Load detection:** height below target with bag pressure up > 1.2 psi vs the settled reference →
  classified `load`, filled back to target (e.g. passengers/trunk while stopped).
- **Leak detection:** height below target while pressure does not rise (≤ +1.0 psi vs reference) →
  classified `leak`, noted (`HEIGHTHOLD: leak/sag noted ...`), and filled back to target while ON.
- **Min-ride hard floor:** any corner below its calibrated min ride − 1 % is filled to its target
  immediately (raw reading, no filter/cooldown), while ON.
- **Above target:** height is the control variable — any corner above target by more than the deadband
  is vented back to target, whether the excess height came from thermal expansion, unloading or
  anything else. Pressure rising without a height change causes no vent and no fill.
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
- Coming to a stop: no corrections while stopping; after 2.5 s below 0.2 m/s the controller parks and
  re-measures twist. If the CAN speed signal is lost while driving, after 5 s it falls back to parked
  behaviour (no motion detector on this branch).

### Preset changes
`loadProfileAirUp(profileIndex)` records the active profile index (`getActiveProfileIndex()`) and
still issues the per-wheel goals. In height mode with the controller active, parked goals get the
accepted twist added; driving goals stay flat. The controller detects the new target preset by itself,
re-baselines and holds it (including retrying a corner that failed to reach it, e.g. empty tank).

## Logs (serial)

```
HEIGHTHOLD: PARKED (vehicle ON, twist=0.0 (none))
HEIGHTHOLD: leak/sag noted on REAR_DRIVER h=43.0 p=80.0 (vehicle OFF - no air added)
HEIGHTHOLD: REAR_PASSENGER -> 50% (load, h=44.0)
HEIGHTHOLD: DRIVING (vehicle ON, twist=0.0 (none))
HEIGHTHOLD: FRONT_DRIVER -> 70% (preset, h=50.0)
```

## Tunables (`src/heightHoldLogic.h`)

| Constant | Value | Meaning |
|---|---|---|
| `HH_DEADBAND_PARKED` | 2.5 % | height error ignored while parked |
| `HH_DEADBAND_DRIVE` | 4.0 % | filtered height error ignored while driving |
| `HH_DEADBAND_PRESET` | 2.0 % | deadband after a preset change |
| `HH_TWIST_ACCEPT` | 2.5 % | residual allowed to accept a pure twist pattern |
| `HH_LOAD_PRESSURE_RISE` | 1.2 psi | pressure rise vs reference = load |
| `HH_LEAK_PRESSURE_MARGIN` | 1.0 psi | "pressure not rising" margin for leak |
| `HH_LEAK_DROP` | 4.0 % | height drop while off that marks a leak/sag |
| `HH_MIN_RIDE_MARGIN` | 1.0 % | below calibrated min ride = urgent fill |
| `HH_STOP_SETTLE_MS` | 2500 ms | below stop speed this long = parked |
| `HH_ADOPT_SETTLE_MS` | 1500 ms | wait before measuring twist |
| `HH_STABLE_MS` | 1500 ms | near target this long = re-baseline refs |
| `HH_COOLDOWN_MS` | 2500 ms | min time between automatic batches |
| `HH_ACTIVE_GRACE_MS` | 1200 ms | wait after any wheel activity |
| `HH_DRIVE_SETTLE_MS` | 8000 ms | no hold corrections right after starting to drive |
| `HH_DRIVE_FILTER_TAU_MS` | 3000 ms | height filter while driving |
| `HH_PARK_FILTER_TAU_MS` | 400 ms | height filter while parked |

## Integration points

- `Wheel::maintainPressure()`: gated by `isVehicleInUse()`; returns early in height mode (controller
  owns it). Pressure mode unchanged otherwise.
- `Compressor::loop()`: automatic compressor requires `isVehicleOn() && isVehicleInUse()`.
- `loadProfileAirUp()`: records active profile index and applies accepted twist to height-mode goals.
- `task_heightHold` (`tasks.cpp`): calls `heightHoldLoop()` every 200 ms.

## Bench verification

- `OASMan_ESP32/test/run_tests.sh` (plain g++, no PlatformIO): **53/53** checks over 14 scenarios:
  flat hold; load detection (pressure up) -> fill; load while off (not a leak, no air, fixed on ON);
  leak while off (noted, no air, lifted on ON; in-flight goal not a false leak; below min ride noted);
  twist parking (accepted, held, load corrected to preset+twist); twist + plane low (twist accepted,
  plane raised to preset+twist); preset change while driving; preset change while parked on twist;
  driving hold; min-ride floor; above-target venting (pressure rise alone ignored, height+pressure
  rise vented, unload vented); activity/cooldown; CAN bridge lost -> caution (no vent, min-ride lift
  only, no twist adoption, resumes on return); disabled.
- `OASMan_ESP32`: `manifold_v4_dev` and `manifold_v4_release` build with the controller included.

## Open / limits

- Not yet field-tested in the car; thresholds are deliberately conservative and live in one header.
- Twist detection assumes the diagonal pattern is measured after stopping/waking; a twist change while
  parked without any reference is re-measured only when references are re-baselined.
- Pressure is used qualitatively only (rise vs not rising), no calibrated force model.
- Without the CAN bridge speed signal the controller cannot tell "driving" from "parked" and behaves
  as parked.
