# CAN bridge (ESP32-DualCAN → manifold)

Adds vehicle CAN awareness to the manifold with **no CAN hardware on the manifold**: a separate
ESP32-DualCAN board (`DualCAN_ESP32/`) reads the car's two CAN buses, decodes labelled signals and sends
them over the manifold's existing BLE GATT server. Read-only: the bridge never transmits on CAN.

## Data path

```
Tesla CAN0 (VehicleCAN: DI_speed, DI_systemStatus) ─┐
                                                     ├─ ESP32-DualCAN ── BLE CANREPORT (10 Hz) ──▶ manifold
Tesla CAN1 (ChassisCAN: SCCM_steeringAngleSensor) ──┘   (DualCAN_ESP32/)     auth role = CAN bridge
                                                                                        │
                                                     ble.cpp: bridge client role, vehicleSignals cache
                                                                                        │
                                                              isVehicleOn() / accessory loop ◀── vehicleSignals
                                                              (speed / gear / steering available for control logic)
```

## BLE protocol (`ESP32_SHARED_LIBS/src/CanBridgeProtocol.h`)

- The bridge authenticates on the manifold's REST characteristic exactly like the phone app (AUTHPACKET,
  same passkey, default 202778) and sets byte `args[8] = 1` (role = CAN bridge; every existing client sends
  0 there).
- `ble.cpp` records bridge-role connections in `canBridgeClients`:
  - `getBLEConnectedClientCount()` does **not** count them (they are not phone/UI clients; the app can still
    connect normally and see the status stream).
  - Status notifications (4 Hz) are not sent to the bridge; only REST auth + CANREPORT cross the link.
  - On disconnect the bridge's vehicle state is dropped.
- New packet `CANREPORT = 40` (BTOasIdentifier): version, flags (awake, speed/gear/steering valid, BUS0/1
  alive), gear (1=P..4=D), speed 0.01 m/s, steering 0.1 deg, seq/uptime ms. Decoded and validated in
  `vehicleSignals.cpp`; values older than 1 s are ignored.

## Vehicle-on semantics

Before: with `BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON = true`, `isVehicleOn()` was "an
authenticated BLE client is connected" (phone = ignition).

Now, in `accessoryWireLoop()` (`airSuspensionUtil.cpp`):

- **Bridge connected** → vehicle-on = the bridge's `AWAKE` flag ("frames on either CAN bus within 3 s").
  The car is awake/sleeping on its own terms; the phone app is optional for the air system to be on, and the
  bridge being powered does not hold the manifold awake.
- **No bridge** (bench, phone-only builds, or bridge link lost) → legacy behaviour: authenticated BLE client
  count > 0.

Everything that already keys off `isVehicleOn()` (wheel maintain routines, compressor permit, status
`ACC_STATUS_ON`, etc.) follows the car without further changes. The decoded speed / gear / steering values
are cached in `vehicleSignals` (thread-safe snapshot) for control logic on top of this branch.

## Diagnostics

Manifold serial (any build; printed from `vehicleSignals` on request):

```
VEH fresh=1 bridge=1 awake=1 bus0=1 bus1=1 spd=11.11 gear=4 steer=12.3 age=45
```

`(invalid)` is appended to any signal that is not fresh/valid. See `DualCAN_ESP32/README.md` for the serial
log on the bridge side and the on-car validation checklist.

## Bench verification

- `DualCAN_ESP32/test/run_tests.sh`: 42/42 decode/validity/packet checks (Intel + Motorola extraction,
  speed/gear/steering scaling, SNA + implausible values, steering validity/status gates, wrong-bus/unknown
  ID/short frame rejection, staleness, awake/bus-alive, packet round-trip, bridge auth role byte).
- `DualCAN_ESP32`: `pio run -e esp32-c6` builds (ESP-IDF 5.5, ~620 KB image).
- `OASMan_ESP32`: `manifold_v4_release` builds on this branch.

## Open items

- On-car validation once the ESP32-DualCAN board arrives (flash, `VEH` line, speed/gear/steering vs
  touchscreen; see `DualCAN_ESP32/README.md` for the `DI_vehicleSpeed` layout note).
- DBC upload → on-device signal table (universal: hand a `.dbc` to the module).
