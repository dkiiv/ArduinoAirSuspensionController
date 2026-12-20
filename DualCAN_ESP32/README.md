# DualCAN_ESP32 — CAN → BLE bridge for the OASMan manifold

Replacement firmware for the **ESP32-DualCAN** board (github.com/opencartools/ESP32-DualCAN, "Dorky
Commander"): a read-only dual-CAN node that decodes labelled vehicle signals and streams them to the
OASMan air-suspension manifold over BLE. It never transmits CAN frames.

- **Hardware only** comes from opencartools/ESP32-DualCAN (schematic, PCB, case; CERN-OHL-W). All firmware
  here is new and lives in this repository (GPLv3, like the manifold firmware). The manifold's antenna is
  the same BLE link the phone app uses; the bridge is a second, distinct client role.
- **Universal decoder, Tesla profile built in for now.** Every signal is a table entry
  (`signal_decode.h`, `tesla_model3_profile.c`): bus, message ID, DBC start bit / length, byte order,
  scaling, SNA raw value and plausibility window. The built-in profile is Tesla Model 3 / Y (2025 Highland)
  from the 2026.05 DBCs shipped in ESP32-DualCAN (`dbc/Model3_VEH.dbc` = CAN0, `dbc/Model3_CH.dbc` = CAN1).
  The next step is loading a compact table built from an uploaded `.dbc` file (same structs), so a new car
  needs no firmware change.

## Hardware / wiring

| | ESP32-C6-Zero + 2x TCAN1044 (stock ESP32-DualCAN board) |
|---|---|
| CAN0 | TX GPIO2, RX GPIO1, STB GPIO19 — Tesla **VehicleCAN** (DI_speed, DI_systemStatus) |
| CAN1 | TX GPIO4, RX GPIO3, STB GPIO18 — Tesla **ChassisCAN** (SCCM_steeringAngleSensor) |
| Bitrate | 500 kbit/s (both buses) |
| Power | 9-58 V via the Molex harness connector (same harness family as Enhauto / S3XY) |

Both buses are needed for the three signals (speed+gear on VehicleCAN, steering on ChassisCAN). Confirm the
harness exposes both CAN pairs before installing.

## Decoded Tesla Model 3 signals (sourced from the bundled 2026.05 DBCs)

| Label | DBC signal | Bus / ID | Layout | Notes |
|---|---|---|---|---|
| speed | `DI_vehicleSpeed` | 0 / 0x257 (599) | 43\|13 @1+ (0.08, -40) km/h | SNA raw 8191, plausible 0-300 km/h; sent as 0.01 m/s |
| gear | `DI_gear` | 0 / 0x118 (280) | 21\|3 @1+ (1, 0) | 1=P 2=R 3=N 4=D; 0/7 rejected |
| steering | `SCCM_steeringAngle` | 1 / 0x129 (297) | 16\|14 @1+ (0.1, -819.2) deg | SNA 16383; only valid when `SCCM_steeringAngleValidity` (30\|2) == 1 and `SCCM_steeringAngleSensorStatus` (14\|2) == 0 |

Note: newer cars use the 13-bit `DI_vehicleSpeed` at bit 43; older DBCs (e.g. opendbc's
`tesla_model3_party.dbc`) have a 12-bit field at bit 12. If `spd` stays invalid in the car log while driving,
the car has the older layout: edit `src/tesla_model3_profile.c` (or wait for the DBC upload path). The
manifold diag build prints a `VEH` line every second once the bridge is connected, which is the quickest way
to confirm speed/gear/steering against the car.

## Wire protocol (shared header: `ESP32_SHARED_LIBS/src/CanBridgeProtocol.h`)

The manifold's existing GATT server is used; no new GATT service.

1. Scan for a device advertising the local name `OASMan` (or the OASMan service UUID
   `679425c8-d3b4-4491-9eb2-3e3d15b625f0`), connect, exchange MTU, discover the OASMan service and its REST
   characteristic `f573f13f-b38e-415e-b8f0-59a6a19a4e02`.
2. Subscribe to REST notifications (auth response arrives there), then write an `AUTHPACKET` (cmd 22) with
   the manifold passkey (`CAN_BRIDGE_PASSKEY`, default `202778` = `BLE_PASSKEY` in `user_defines.h`; if the
   passkey was changed in the manifold app/NVS, build the bridge with `-D CAN_BRIDGE_PASSKEY=<value>`) and a
   role byte: `args[8] = 1` (CAN bridge). The manifold authenticates it like any client but records the
   connection as the CAN bridge: it is **excluded from `getBLEConnectedClientCount()`** (not a phone/UI
   client) and its vehicle state drives `isVehicleOn()` (vehicle-on) instead of the phone connection.
3. Every 100 ms write a `CANREPORT` packet (cmd 40) to REST:

| args offset | Type | Field |
|---|---|---|
| 0 | u8 | version = 1 |
| 1 | u8 | flags: bit0 awake, bit1 speed valid, bit2 gear valid, bit3 steering valid, bit4 CAN0 alive, bit5 CAN1 alive |
| 2 | u8 | gear (1=P 2=R 3=N 4=D; 0 unknown) |
| 4 | u16 LE | speed, 0.01 m/s |
| 6 | i16 LE | steering angle, 0.1 deg |
| 8 | u32 LE | seq (bridge uptime ms) |
| 12 | u32 LE | uptime ms |

`awake` = a frame was seen on either bus within 3 s; `busN alive` = within 1 s; each signal is only marked
valid while a decoded frame is younger than 1 s. Validity, SNA raw values, range checks and DLC checks are
all enforced in the decoder (see `test/test_vehicle_state.c`).

## Build, flash, test

```bash
cd DualCAN_ESP32
pio run -e esp32-c6            # build (ESP-IDF 5.5 via the pioarduino platform used by ESP32-DualCAN)
pio run -e esp32-c6 -t upload  # flash over USB-C (board enters download mode over USB-JTAG)
pio device monitor             # 115200 baud serial log
test/run_tests.sh              # host unit tests (plain gcc): decoder, validity, noise, packet codec
```

PlatformIO Core >= 6.2.0 is needed for the pinned pioarduino platform. The first build downloads the ESP-IDF
toolchain (~1 GB); later builds are ~30 s.

Serial log shows bus frame counters, BLE state (`searching` / `ready`) and the latest decoded values every
10 s. On the board:
- `bus0 rx` / `bus1 rx` must increase with the car awake; `ble=ready` after the manifold accepts the link.
- On the manifold (diag build) look for `CAN bridge authenticated on handle N`, `CAN bridge disconnected`,
  and the 1 Hz `VEH fresh=1 bridge=1 awake=1 ... spd=.. gear=.. steer=..` line.
- Verify with a real drive: speed matches the touchscreen, gear follows P/R/N/D, steering sign follows the
  wheel (positive/negative DBC sign).

## Not yet done / next

- DBC upload + on-device table build (accept a `.dbc` file over BLE/USB and send labelled signals selected
  from it); this is the "hand a DBC file to the module" milestone.
- Verify the 2026.05 Tesla layouts on the car (see the `DI_vehicleSpeed` note above).
- LED status indication (optional).
- Only the labelled values the manifold needs are sent; raw frame streaming / trace is not implemented.

## Files

| File | Purpose |
|---|---|
| `src/CanBridgeProtocol.h` (in `ESP32_SHARED_LIBS/src/`) | packet constants + encode/decode, shared with the manifold |
| `src/signal_decode.c/.h` | DBC-style Intel/Motorola bit extraction, signed/scale/offset, SNA + range checks |
| `src/tesla_model3_profile.c/.h` | built-in Tesla Model 3 signal table |
| `src/vehicle_state.c/.h` | per-signal freshness/validity, awake/bus-alive, CANREPORT build |
| `src/can_bus.c/.h` | dual TWAI (v2 API), STB pins, bus-off recovery, read-only |
| `src/ble_bridge.c/.h` | NimBLE central: scan → connect → MTU → discover → subscribe → auth → CANREPORT |
| `src/main.c` | init + main loop |
| `test/test_vehicle_state.c`, `test/run_tests.sh` | 42 host checks |
