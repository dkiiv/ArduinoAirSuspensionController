# CAN bridge (ESP32-DualCAN → manifold)

Adds vehicle CAN awareness to the manifold with **no CAN hardware on the manifold**: a separate
ESP32-DualCAN board (`DualCAN_ESP32/`) reads the car's two CAN buses, decodes labelled signals and sends
them over the manifold's existing BLE GATT server. Read-only: the bridge never transmits on CAN.

## Data path

```
Tesla CAN0 (VehicleCAN: DI_speed, DI_systemStatus) ─┐
                                                     ├─ ESP32-DualCAN ── BLE CANREPORT (10 Hz) ──▶ manifold
Tesla CAN1 (ChassisCAN: SCCM_steeringAngleSensor) ──┘   (DualCAN_ESP32/)     auth role = CAN bridge
                                                          ▲   │
                         SPIFFS /spiffs:                  │   └─ DBC parse + decode (opendbc DBC)
                         profile.cfg + tesla_model3_party.dbc
                                                                                        │
                                                     ble.cpp: bridge client role, vehicleSignals cache
                                                                                        │
                                                              isVehicleOn() / accessory loop ◀── vehicleSignals
                                                              (speed / gear / steering / lateral accel available)
```

## Car DBC + profile (on the DualCAN board only)

The DBC and car config live in `DualCAN_ESP32/dbc/` (`profile.cfg` + the DBC file it names, currently the
comma.ai opendbc `tesla_model3_party.dbc`) and are flashed to the board's SPIFFS partition with
`pio run -e esp32-c6 -t uploadfs`. The firmware parses the DBC at boot — no car tables are compiled in, so
another make/model is a `dbc/` edit + `uploadfs`, no firmware rebuild. `profile.cfg` also carries the bus
number per message (DBCs don't have one), `speed_unit`, optional steering validity/status gates, the gear
map fallback, and the car geometry (`wheelbase_m`, `steer_ratio`) used for lateral acceleration. See
`DualCAN_ESP32/README.md` for the full key reference and the "using another car" steps.

Lateral acceleration is derived **on the bridge**: `a_lat = v^2 * tan(steering_wheel_angle / steer_ratio)
/ wheelbase_m`, sent as 0.01 m/s² when speed + steering are valid and both geometry values are set
(`wheelbase_m=0` disables it). The manifold exposes it as `VehicleSignals::latAccelMs2` /
`latAccelValid` for control logic (e.g. roll expectation while driving).

## BLE protocol (`ESP32_SHARED_LIBS/src/CanBridgeProtocol.h`)

- The bridge authenticates on the manifold's REST characteristic exactly like the phone app (AUTHPACKET,
  same passkey, default 202778) and sets byte `args[8] = 1` (role = CAN bridge; every existing client sends
  0 there).
- `ble.cpp` records bridge-role connections in `canBridgeClients`:
  - `getBLEConnectedClientCount()` does **not** count them (they are not phone/UI clients; the app can still
    connect normally and see the status stream).
  - Status notifications (4 Hz) are not sent to the bridge; only REST auth + CANREPORT cross the link.
  - On disconnect the bridge's vehicle state is dropped.
- New packet `CANREPORT = 40` (BTOasIdentifier), version 2: flags (awake, speed/gear/steering/lateral-accel
  valid, BUS0/1 alive), gear (1=P..4=D), speed 0.01 m/s, steering 0.1 deg, seq/uptime ms, lateral
  acceleration 0.01 m/s² at byte offset 16. Decoded and validated in `vehicleSignals.cpp`; values older
  than 1 s are ignored.
- **Freshness / bridge still there:** only the authenticated bridge-role client's CANREPORT is accepted.
  `vehicleSignalsGet()` requires the bridge connected flag, report age ≤ `CAN_BRIDGE_REPORT_STALE_MS`
  (1 s; bridge sends at 10 Hz) **and** the report `seq` to keep advancing (a frozen/repeated report is
  stale even if packets still arrive). BLE disconnect fires `vehicleSignalsOnBridgeDisconnect()` which
  drops the cached report and clears the connected flag. Bridge-side, each signal is only flagged valid
  for 1 s after its decoded CAN frame (bus alive 1 s, awake 3 s), so the manifold trusts the bridge's
  per-signal validity rather than the last decoded value.
- **Bridge loss = side of caution:** `vehicleSignalsCanCaution()` is true once a bridge has been seen and
  its data is now missing/stale/frozen, or CAN is awake while speed is invalid. The height-hold controller
  then enters CAUTION (no auto vent, no twist adoption, min-ride lift only — see `docs/height-hold.md`),
  pressure-mode sensorless leveling pauses, and `accessoryWireLoop()` keeps vehicle-on for a 60 s grace
  after the last bridge data instead of treating the link drop as vehicle-off (no shutdown /
  air-out-on-shutoff from a lost bridge).

## Vehicle-on semantics

Before: with `BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON = true`, `isVehicleOn()` was "an
authenticated BLE client is connected" (phone = ignition).

Now, in `accessoryWireLoop()` (`airSuspensionUtil.cpp`):

- **Bridge connected** → vehicle-on = the bridge's `AWAKE` flag ("frames on either CAN bus within 3 s").
  The car is awake/sleeping on its own terms; the phone app is optional for the air system to be on, and the
  bridge being powered does not hold the manifold awake.
- **No bridge** (bench, phone-only builds, or bridge link lost) → legacy behaviour: authenticated BLE client
  count > 0.

Everything that already keys off `isVehicleOn()` (wheel maintain routines, status `ACC_STATUS_ON`, etc.)
follows the car without further changes. The decoded speed / gear / steering values are cached in
`vehicleSignals` (thread-safe snapshot) for control logic on top of this branch.

For **automatic air movement / compressor** the firmware uses the stricter `isVehicleInUse()`:
phone app connected (`getBLEConnectedClientCount() > 0`) **OR** gear != P (bridge) **OR** speed > 0.2 m/s
(bridge) **OR** ACC wire (accessory builds). A parked, CAN-awake car with nobody in it and no phone app
is not "in use": the height-hold controller (`docs/height-hold.md`) and the compressor do nothing while
OFF (leaks are noted only) and resume when ON. Legacy pressure-mode `maintainPressure()` uses the same gate.

## Diagnostics

Manifold serial (any build; printed from `vehicleSignals` on request):

```
VEH fresh=1 bridge=1 awake=1 bus0=1 bus1=1 spd=11.11 gear=4 steer=12.3 age=45
```

`(invalid)` is appended to any signal that is not fresh/valid. See `DualCAN_ESP32/README.md` for the serial
log on the bridge side and the on-car validation checklist.

## Bench verification

- `DualCAN_ESP32/test/run_tests.sh`: 68/68 checks (DBC parser on the real opendbc Tesla DBC + a synthetic
  non-Tesla Motorola/mph fixture; profile loading; speed/gear/steering scaling; SNA + implausible values;
  steering validity/status gates; lateral acceleration formula + disabled geometry; wrong-bus/unknown
  ID/short frame rejection; staleness, awake/bus-alive; CANREPORT v2 packet round-trip incl. lateral
  accel; bridge auth role byte).
- `OASMan_ESP32/test/run_tests.sh`: 53/53 checks over 14 scenarios for the height-hold controller (incl.
  CAN-loss CAUTION: no vent, min-ride lift only, resumes on fresh data); see `docs/height-hold.md`.
- `DualCAN_ESP32`: `pio run -e esp32-c6` builds (ESP-IDF 5.5, ~678 KB image) and `-t buildfs` creates the
  1.875 MB SPIFFS image from `dbc/`.
- `OASMan_ESP32`: `manifold_v4_dev` and `manifold_v4_release` build on this branch.

## Open items

- On-car validation once the ESP32-DualCAN board arrives (flash firmware + `uploadfs`, `VEH` line,
  speed/gear/steering vs touchscreen; see `DualCAN_ESP32/README.md` for the DBC layout note).
- DBC upload over BLE/USB (today: drop files in `DualCAN_ESP32/dbc/` + `uploadfs`; the on-device DBC parser
  is already in place, so an upload path only needs to write `/spiffs/<file>`).
