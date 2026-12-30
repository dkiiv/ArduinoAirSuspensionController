# DualCAN_ESP32 — CAN → BLE bridge for the OASMan manifold

Replacement firmware for the **ESP32-DualCAN** board (github.com/opencartools/ESP32-DualCAN, "Dorky Commander"): a read-only dual-CAN node that decodes DBC-labelled vehicle signals and streams them to the OASMan air-suspension manifold over BLE. It never transmits CAN frames.

- **Hardware only** is from opencartools/ESP32-DualCAN (schematic, PCB, case; CERN-OHL-W); firmware here is new (GPLv3). The bridge is a second, distinct BLE client role alongside the phone app.
- **Universal decoder, DBC-driven.** No car tables in firmware. `dbc/profile.cfg` selects the DBC and maps signals to roles (speed, gear, steering); the DBC supplies IDs, bit layout, byte order, scaling, SNA raw values and gear `VAL_` tables. Change cars by editing `dbc/` and flashing SPIFFS — no firmware change or recompile.
- **Tesla Model 3 / Y extract included**: `dbc/tesla_model3_party.dbc` is trimmed from comma.ai opendbc [`tesla_model3_party.dbc`](https://github.com/commaai/opendbc/blob/master/opendbc/dbc/tesla_model3_party.dbc) (MIT, © comma.ai), keeping only the 3 messages, 5 signals and 4 `VAL_` tables the shipped profile uses. Retained signal definitions and `VAL_` rows (bit positions, scaling, offsets, limits, value names) are byte-identical to upstream; the unused `NS_` block and unused `SG_` rows were removed.

## DBC, provisioning and flashing

Everything car-specific lives in **`DualCAN_ESP32/dbc/`** (PlatformIO `data_dir = dbc`), flashed into SPIFFS (`spiffs`, 0x210000, 1.875 MB). At boot firmware mounts `/spiffs` and loads `/spiffs/profile.cfg` plus the DBC it names:

```
DualCAN_ESP32/dbc/
├── profile.cfg              ← selects DBC + maps its signals to speed/gear/steering + car geometry
└── tesla_model3_party.dbc   ← trimmed comma.ai opendbc extract for the Tesla Model 3 / Y profile
```

> **Shipped `profile.cfg` is a non-connecting placeholder:** `ble_name=CHG-0000` and `bridge_key=0x00000000`. The bridge still loads the DBC and decodes CAN, but provisioning is fail-closed: BLE stays disabled until you set a unique `ble_name` (1..8 chars, matching the manifold's saved BLE name, not `OASMan`) and a unique non-zero, non-default bridge key matching the manifold's non-default `-DCAN_BRIDGE_AUTH_KEY`. The shipped placeholder lines take priority over build flags, so replace `ble_name=` and replace or delete `bridge_key=` (`bridge_key=` in profile.cfg wins when present; the `-DCAN_BRIDGE_AUTH_KEY` build macro is the fallback only when the line is omitted). See **Provisioning** below.

Flash firmware/data with the PlatformIO commands under **Build, flash, test** (`uploadfs` for `dbc/`). No DBC handling exists in the manifold firmware — the DBC lives only on the DualCAN board.

## Hardware / wiring

| | ESP32-C6-Zero + 2x TCAN1044 (stock ESP32-DualCAN board) |
|---|---|
| CAN0 | TX GPIO2, RX GPIO1, STB GPIO19 — Tesla **VehicleCAN** (`DI_speed`, `DI_systemStatus`) |
| CAN1 | TX GPIO4, RX GPIO3, STB GPIO18 — Tesla **ChassisCAN** (`SCCM_steeringAngleSensor`) |
| Bitrate | `bitrate_kbps` from `profile.cfg` (Tesla: 500), applied to both buses at boot |
| Power | 9-58 V via the Molex harness connector (same harness family as Enhauto / S3XY) |

A DBC does not say which physical bus carries a message; the `,0` / `,1` suffix in `profile.cfg` sets it (`any` accepts either). In the shipped Tesla profile every signal has an explicit bus: `speed=DI_vehicleSpeed,0`, `gear=DI_gear,0` (CAN0 = VehicleCAN) and `steering=SCCM_steeringAngle,1` plus its validity/status gates (CAN1 = ChassisCAN). Both buses are needed; confirm the harness exposes both CAN pairs before installing. `any` is covered by `test/fixtures/generic/profile.cfg` (`steering=SteeringAngle,any`).

## Decoded Tesla Model 3 / Y signals (from `dbc/tesla_model3_party.dbc`)

| Role | DBC signal | Bus / ID | Layout (from the DBC) | Notes |
|---|---|---|---|---|
| speed | `DI_vehicleSpeed` | 0 / 0x257 (599) | 12\|12 @1+ (0.08, -40) kph, range -40..285 | SNA raw 4095; report layer accepts to -0.14 m/s and clamps to 0 (more negative rejected); sent as 0.01 m/s |
| gear | `DI_gear` | 0 / 0x118 (280) | 21\|3 @1+ (1, 0), range 0..7 | `VAL_`: 1=P 2=R 3=N 4=D; 0=INVALID, 7=SNA |
| steering | `SCCM_steeringAngle` | 1 / 0x129 (297) | 16\|14 @1+ (0.1, -819.2) deg, range -819.2..819 | valid only when `SCCM_steeringAngleValidity` (30\|2) == 1 and `SCCM_steeringAngleSensorStatus` (14\|2) == 0 |

The DBC `VAL_` table drives gear mapping (1→P, 2→R, 3→N, 4→D); `0`/`7` never become a gear position. Steering has no SNA entry in opendbc; raw 16383 decodes to 819.1° (outside DBC range) and is rejected. Validity has `VAL_` 3="SNA", so raw 3 is rejected too. This replaces the earlier built-in profile (2026.05 ESP32-DualCAN DBCs; `DI_vehicleSpeed` was 43|13 there). Watch `flags=` in the serial log to see valid signals.

## Using another car

1. **Get a `.dbc`** (e.g. from [comma.ai opendbc](https://github.com/commaai/opendbc/tree/master/opendbc/dbc) or the manufacturer/community DBC) and copy it into `DualCAN_ESP32/dbc/` (several DBCs may coexist; `profile.cfg` selects one).
2. **Edit `DualCAN_ESP32/dbc/profile.cfg`** — full example with every key:

   ```ini
   dbc=mycar.dbc                 # DBC file in this folder (required)
   bitrate_kbps=500              # 125, 250, 500 or 1000 (default 500); both buses use it
   speed=VehicleSpeed,0          # <DBC signal name>,<bus>   bus 0, 1, or "any"
   speed_unit=mph                # kph (default), mph, or ms (m/s) — the unit the DBC scale produces
   gear=GearPosition,0           # optional; P/R/N/D from the DBC VAL_ table or gear_map
   gear_map=1:P,2:R,3:N,4:D      # optional; only needed if the DBC has no P/R/N/D VAL_ texts
   steering=SteeringAngle,any    # optional; steering wheel angle in degrees (signed)
   steering_validity=SteerValid,0
   steering_validity_ok=1        # value that means VALID (default 1)
   steering_status=SteerStatus,0
   steering_status_ok=0          # value that means OK (default 0)
   wheelbase_m=2.875             # metres; 0 disables lateral acceleration
   steer_ratio=12.0              # steering wheel degrees per road-wheel degree (1.0 = DBC is road-wheel angle)
   ble_name=OASM-01             # REQUIRED for BLE: exact manifold bleName, 1..8 chars, not "OASMan"
   bridge_key=0x12345678        # for BLE: unique bridge-role key; match manifold CAN_BRIDGE_AUTH_KEY
                                 # (may be omitted only if built with a non-default, non-zero
                                 # -DCAN_BRIDGE_AUTH_KEY; the profile value wins when present)
   ```

   Profile/DBC rules and limits:
   - Signal syntax is `Name,bus`; CAN0 and CAN1 are both listened to (11-bit standard data frames only; 29-bit extended IDs ignored). The parser reads `BO_`, `SG_`, `VAL_` in two passes (so `VAL_` may precede `SG_`): Intel (`@1`)/Motorola (`@0`), signed/unsigned, scale/offset, `[min|max]`, `VAL_` raw→text tables; `VAL_` texts containing `SNA` set the SNA raw value. Multiplexed signals (`m1 :`/`M :`) are skipped; duplicate names use the first match. A frame shorter than the `BO_` declared DLC invalidates its signals even if the bits fit (longer frames are tolerated).
   - Speed is required; gear and steering are optional. A configured signal missing from the DBC is a load error (serial log; profile invalid, bridge keeps CAN alive but disables BLE like any unprovisioned profile).
   - Gear: P/R/N/D come from `VAL_` texts ending `_P/_R/_N/_D` or plain `P/R/N/D` (or `PARK/REVERSE/NEUTRAL/DRIVE`), ignoring texts containing `SNA`/`INVALID`/`UNKNOWN`; other words such as `SLEEP`/`ERROR`/`NOT_DEFINED` never map. Alternatively set `gear_map` (raw:letter pairs); more than 8 mapped gears (from `VAL_` or `gear_map`) is a load error, not a silent truncation.
   - Unknown keys in `profile.cfg` are a load error naming the key, and so is a line without `=`; blank lines and `#` comments are accepted.
   - `speed_unit`: bridge needs m/s; set the unit the DBC scale produces. The DBC upper bound (`285` in the Tesla DBC) sets the max when sane; the loader overrides decoded speed minimum to -2.0 in DBC units regardless, and the report layer accepts to -0.14 m/s and clamps to 0.
   - Steering: give **steering wheel** angle and set `steer_ratio` (1.0 if the DBC is road-wheel angle). `steering_validity` and `steering_status` are optional gates; when configured both must be fresh and equal to `_ok` or steering is invalid. `wheelbase_m=0` disables lateral acceleration.
   - No DBC upload over BLE yet: change car = edit `dbc/` + `pio run -e esp32-c6 -t uploadfs`.
3. **Flash** firmware + data: `pio run -e esp32-c6 -t upload -t uploadfs` (or the separate commands).
4. **Check the serial log** (115200 baud, USB-Serial-JTAG):

   ```
   profile: tesla_model3_party.dbc (DI_vehicleSpeed) bitrate=500 kbps wheelbase=2.875 m steer_ratio=12.00
     speed bus=0 gear=DI_gear(g4) steering=SCCM_steeringAngle+validity+status
   bus0 rx=... bus1 rx=... ble=ready flags=0x7f speed=1111 gear=4 steer=123 latacc=45
   ```

   `flags=0x7f` shows all roles valid (bit0 awake, bit1 speed, bit2 gear, bit3 steering, bit4/5 bus0/1 alive, bit6 lateral accel); with a live Tesla CAN stream the expected full-profile mask is `0x7f`. `0x6f` is possible on a generic single-bus setup; `0x4f` (both bus-alive bits clear) is impossible while any signal is valid. On `car profile load failed: ...`, fix `profile.cfg`/DBC and re-flash `uploadfs`. If a signal stays invalid while driving, check its bus number first, then bit layout.
5. **Verify in the car** against the touchscreen: speed matches, gear follows P/R/N/D, steering sign follows the wheel (positive/negative is the DBC sign; both directions use the same convention).

## Wire protocol, provisioning and security

See [`../OASMan_ESP32/docs/can-bridge.md`](../OASMan_ESP32/docs/can-bridge.md) for the complete wire protocol (`CANREPORT` v3 layout, auth role/key, exact 104-byte REST packets, MTU/GATT timeouts, single-bridge rule), fail-closed provisioning, BLE security limitations, vehicle-on/freshness semantics and diagnostics. The shared packet layout lives in `../ESP32_SHARED_LIBS/src/CanBridgeProtocol.h`.

Provisioning summary: `dbc/profile.cfg` must set a unique `ble_name=` (1..8 chars, matching the manifold's saved `bleName`, not `OASMan`) and a unique non-zero non-default bridge key (`bridge_key=` wins over `-DCAN_BRIDGE_AUTH_KEY=...`), and the manifold must be built with the matching non-default `-DCAN_BRIDGE_AUTH_KEY`; the shipped profile is a non-connecting placeholder whose `ble_name=` and `bridge_key=` lines take priority over build flags, so replace `ble_name=` and replace or delete `bridge_key=`. For a deliberate bench session only, build both sides with `-DCAN_BRIDGE_ALLOW_DEFAULT_PROVISIONING=1` and set `ble_name=OASMan` (or delete the `ble_name=` line).

The bridge requires exact 104-byte REST packets, rejects MTU < 107, times out every GATT/auth state and reconnects if a CANREPORT write callback is lost. Both TWAI controllers run in `TWAI_MODE_LISTEN_ONLY`: the board never ACKs or drives a dominant bit (strict read-only). An isolated bench bus with no other ACKing node will not deliver frames — test on the car or with a second ACKing ECU.

## Build, flash, test

```bash
cd DualCAN_ESP32
pio run -e esp32-c6             # build (ESP-IDF 5.5 via the pioarduino platform used by ESP32-DualCAN)
pio run -e esp32-c6 -t upload   # flash firmware over USB-C (download mode over USB-JTAG)
pio run -e esp32-c6 -t uploadfs # flash dbc/ (profile.cfg + DBC) into SPIFFS
pio run -e esp32-c6 -t upload -t uploadfs # both in one go
pio device monitor              # 115200 baud serial log
test/run_tests.sh               # host unit tests (plain gcc): DBC parser, profile loader, decoder, report codec
```

PlatformIO Core >= 6.2.0 is needed for the pinned pioarduino platform. First build downloads the ESP-IDF toolchain (~1 GB); later builds ~30 s. `test/run_tests.sh` needs no PlatformIO (gcc + libm) and runs 118 checks including the real Tesla DBC and the synthetic fixtures (generic Motorola/mph/`any`-bus, edge, `VAL_`-before-`SG_`, 10-entry `VAL_`, first-SNA, strict `gear_map`); `test/run_audit6f_tests.sh` adds 23 strict-parsing checks.

Serial log every 10 s shows loaded profile, bus frame counters, BLE state (`searching` / `ready`) and latest decoded values. On the board: `bus0 rx`/`bus1 rx` must increase with the car awake; `ble=ready` after the manifold accepts the link; `flags=` shows valid bits. On the manifold (diag build) look for `CAN bridge authenticated on handle N`, `CAN bridge disconnected`, and the 1 Hz `VEH fresh=1 bridge=1 caution=0 awake=1 bus0=1 bus1=1 spd=.. gear=.. steer=.. age=..` line.

## Not yet done / next

- DBC upload over BLE/USB from the phone app (currently edit `dbc/` + `uploadfs`; the device parses at boot, so an upload path only needs to write `/spiffs/<dbc>`); verify the opendbc Tesla layout on the car; optional LED status. Raw frame streaming/trace is not implemented.

## Files

| File | Purpose |
|---|---|
| `dbc/profile.cfg`, `dbc/tesla_model3_party.dbc` | car profile (DBC selection, signal→role/bus, units, gear map, geometry) + trimmed comma.ai opendbc extract (MIT), 3 messages, 4 VAL_ tables |
| `../ESP32_SHARED_LIBS/src/CanBridgeProtocol.h` | packet constants + encode/decode, shared with the manifold |
| `src/signal_decode.c/.h`, `src/dbc_parser.c/.h` | Intel/Motorola bit extraction, SNA/range checks; minimal DBC reader (`BO_`, `SG_`, `VAL_`) |
| `src/car_profile.c/.h`, `src/vehicle_state.c/.h` | profile/DBC load + role/gear map; freshness/validity, awake/bus-alive, CANREPORT incl. lateral accel |
| `src/can_bus.c/.h`, `src/ble_bridge.c/.h`, `src/main.c` | dual TWAI read-only + STB/recovery; NimBLE central scan→auth→CANREPORT; SPIFFS/profile init + loop |
| `test/` | host suites (118 + 23 checks) and fixtures for generic/edge/valfirst/valmany/twosna/gearmap |
