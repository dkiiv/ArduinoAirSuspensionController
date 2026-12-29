# DualCAN_ESP32 — CAN → BLE bridge for the OASMan manifold

Replacement firmware for the **ESP32-DualCAN** board (github.com/opencartools/ESP32-DualCAN, "Dorky
Commander"): a read-only dual-CAN node that decodes labelled vehicle signals from a **DBC file** and
streams them to the OASMan air-suspension manifold over BLE. It never transmits CAN frames.

- **Hardware only** comes from opencartools/ESP32-DualCAN (schematic, PCB, case; CERN-OHL-W). All firmware
  here is new and lives in this repository (GPLv3, like the manifold firmware). The manifold's antenna is
  the same BLE link the phone app uses; the bridge is a second, distinct client role.
- **Universal decoder, DBC-driven.** The firmware contains no car-specific tables. A small **car profile**
  (`dbc/profile.cfg`) names the DBC file and maps its signals to the bridge's labelled roles (speed, gear,
  steering angle). The DBC itself (`BO_` / `SG_` / `VAL_` lines) supplies message IDs, bit positions, byte
  order, scaling, SNA raw values and gear value tables. **To change cars you edit files in `dbc/` and
  flash the data partition — no firmware change or recompile.**
- **Tesla Model 3 / Y profile included for now**: the comma.ai opendbc
  [`tesla_model3_party.dbc`](https://github.com/commaai/opendbc/blob/master/opendbc/dbc/tesla_model3_party.dbc)
  is shipped verbatim in `dbc/tesla_model3_party.dbc` (MIT, © comma.ai) and selected by `dbc/profile.cfg`.

## Where the DBC goes (and how to flash it)

Everything car-specific lives in **`DualCAN_ESP32/dbc/`**:

```
DualCAN_ESP32/dbc/
├── profile.cfg              ← selects the DBC + says which DBC signal is speed / gear / steering + car geometry
└── tesla_model3_party.dbc   ← comma.ai opendbc Tesla Model 3 / Y DBC (plain .dbc, unmodified)
```

> **Shipped `profile.cfg` is a placeholder and will not connect out of the box:** it has
> `ble_name=CHG-0000` and `bridge_key=0x00000000`. The bridge loads the DBC and keeps decoding CAN
> frames, but provisioning is fail-closed, so BLE stays disabled until you set a unique `ble_name`
> (1..8 chars, matching the manifold's saved BLE name, not the shared default `OASMan`) and a
> unique non-zero, non-default bridge key (matching the manifold's non-default
> `-DCAN_BRIDGE_AUTH_KEY`; either `bridge_key=` in this file or a non-default
> `-DCAN_BRIDGE_AUTH_KEY` build flag — the profile value wins when present, the macro is the
> fallback when `bridge_key=` is omitted). See **Provisioning** below.

The folder is the PlatformIO data directory (`data_dir = dbc` in `platformio.ini`). It is flashed into the
board's SPIFFS partition (`spiffs`, 0x210000, 1.875 MB) as a filesystem image; at boot the firmware mounts
`/spiffs` and loads `/spiffs/profile.cfg` and the DBC file it names:

```bash
cd DualCAN_ESP32
pio run -e esp32-c6 -t upload     # firmware (once, or when the firmware changes)
pio run -e esp32-c6 -t uploadfs   # profile.cfg + *.dbc -> SPIFFS partition (whenever the car config changes)
pio run -e esp32-c6 -t upload -t uploadfs   # both in one go
```

No DBC handling exists in the manifold firmware — the DBC lives only on the DualCAN board.

## Hardware / wiring

| | ESP32-C6-Zero + 2x TCAN1044 (stock ESP32-DualCAN board) |
|---|---|
| CAN0 | TX GPIO2, RX GPIO1, STB GPIO19 — Tesla **VehicleCAN** (`DI_speed`, `DI_systemStatus`) |
| CAN1 | TX GPIO4, RX GPIO3, STB GPIO18 — Tesla **ChassisCAN** (`SCCM_steeringAngleSensor`) |
| Bitrate | `bitrate_kbps` from `profile.cfg` (Tesla: 500), applied to both buses at boot |
| Power | 9-58 V via the Molex harness connector (same harness family as Enhauto / S3XY) |

A DBC file does not say which physical bus a message is on; that is what the `,0` / `,1` suffix in
`profile.cfg` sets (an optional `any` accepts either bus). In the shipped Tesla profile every signal has
an explicit bus: `speed=DI_vehicleSpeed,0`, `gear=DI_gear,0` (CAN0 = VehicleCAN) and
`steering=SCCM_steeringAngle,1` plus its validity/status gates (CAN1 = ChassisCAN). `any` is only an
option for other cars when you don't know which bus carries a signal — see
`test/fixtures/generic/profile.cfg` (`steering=SteeringAngle,any`). Both buses are needed for the Tesla
signals. Confirm the harness exposes both CAN pairs before installing.

## Decoded Tesla Model 3 / Y signals (from `dbc/tesla_model3_party.dbc`)

| Role | DBC signal | Bus / ID | Layout (from the DBC) | Notes |
|---|---|---|---|---|
| speed | `DI_vehicleSpeed` | 0 / 0x257 (599) | 12\|12 @1+ (0.08, -40) kph, range -40..285 | SNA raw 4095; report layer accepts values down to -0.14 m/s and clamps them to 0 (more negative rejected); sent as 0.01 m/s |
| gear | `DI_gear` | 0 / 0x118 (280) | 21\|3 @1+ (1, 0), range 0..7 | `VAL_`: 1=P 2=R 3=N 4=D; 0=INVALID, 7=SNA |
| steering | `SCCM_steeringAngle` | 1 / 0x129 (297) | 16\|14 @1+ (0.1, -819.2) deg, range -819.2..819 | only valid when `SCCM_steeringAngleValidity` (30\|2) == 1 and `SCCM_steeringAngleSensorStatus` (14\|2) == 0 |

The DBC's `VAL_` table drives the gear mapping (1→P, 2→R, 3→N, 4→D); `0`/`7` never become a gear
position. Steering has no SNA entry in the opendbc DBC; raw 16383 decodes to 819.1° which is outside the
DBC range and is rejected. Validity has `VAL_` 3="SNA" so raw 3 is rejected too.

> Note: this replaces the earlier built-in profile, which used the 2026.05 ESP32-DualCAN DBCs
> (`DI_vehicleSpeed` was 43|13 there). The opendbc layout above is what the firmware now uses. If a car
> turns out to speak a different layout, drop that DBC in `dbc/` and point `profile.cfg` at it — no
> firmware change. Watch the `flags=` value in the serial log (below) to see which signals are valid.

## Using another car (other makes / models)

The decoder is generic. To add a car:

1. **Get a `.dbc` for the car** (e.g. from [comma.ai opendbc](https://github.com/commaai/opendbc/tree/master/opendbc/dbc)
   or the manufacturer's/community DBC). Copy it into `DualCAN_ESP32/dbc/`. You can keep several DBC files
   there; `profile.cfg` selects one.
2. **Edit `DualCAN_ESP32/dbc/profile.cfg`** (same folder). Full example with every key:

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

   Rules and limits of the profile/DBC support:
   - Signal syntax is `Name,bus`; the bus is not in the DBC, so you must know (or try `any`) which bus
     carries each message. CAN0 and CAN1 are both listened to (11-bit standard data frames only; 29-bit
     extended IDs are ignored).
   - The DBC parser reads `BO_`, `SG_` and `VAL_` lines in two passes (so `VAL_` tables may appear
     before the `SG_` definitions): Intel (`@1`) and Motorola (`@0`) byte order, unsigned/signed,
     scale/offset, `[min|max]` range, and `VAL_` raw→text tables. `VAL_` texts containing `SNA` set the
     SNA raw value. Multiplexed signals (`SG_ ... m1 :` / `M :`) are skipped. If a signal name appears in
     several messages only the first match is used — pick unique signal names. A received frame shorter
     than the `BO_` declared message DLC invalidates its signals even if the signal bits happen to fit
     (frames longer than the declared DLC are tolerated).
   - Speed is required; gear and steering are optional. A configured signal missing from the DBC is a
     load error (printed on serial; the profile is invalid and the bridge keeps CAN alive but disables
     BLE, like any unprovisioned profile).
   - Gear: P/R/N/D are derived from `VAL_` texts ending in `_P`/`_R`/`_N`/`_D` or plain `P`/`R`/`N`/`D`
     (or `PARK`/`REVERSE`/`NEUTRAL`/`DRIVE`), ignoring texts containing `SNA`/`INVALID`/`UNKNOWN`. Only an exact
     single letter or an explicit `_P/_R/_N/_D`/word maps: other words such as `SLEEP`/`ERROR`/`NOT_DEFINED`
     never become a gear; or set
     `gear_map` explicitly (raw:letter pairs). `VAL_` text like `DI_GEAR_P` works out of the box.
   - `speed_unit`: the bridge needs m/s; set the unit the DBC's scale/offset produces (many DBCs are km/h,
     some mph). The DBC upper bound (`285` in the Tesla DBC) sets the max when sane; the loader overrides
     the decoded speed minimum to -2.0 in the DBC's decoded units (e.g. kph, not m/s) regardless of the
     DBC, and the report layer (not the decoder) accepts values down to -0.14 m/s and clamps them to 0
     (more negative rejected).
   - Steering: give the **steering wheel** angle (not road-wheel angle) and set `steer_ratio` to the car's
     steering ratio; set `steer_ratio=1.0` if the DBC signal is already road-wheel angle. `steering_validity`
     and `steering_status` are optional gates; when configured, both must be fresh and equal to the `_ok`
     values or steering is marked invalid.
   - Geometry is car-specific: `wheelbase_m` is the distance between axles; `steer_ratio` is steering wheel
     degrees per road-wheel degree. Both come from the car's spec sheet / service manual. `wheelbase_m=0`
     disables lateral acceleration (speed/steering still reported).
   - No DBC upload over BLE yet: changing car = edit `dbc/` + `pio run -e esp32-c6 -t uploadfs`.
3. **Flash firmware + data**: `pio run -e esp32-c6 -t upload -t uploadfs` (or the two separate commands).
4. **Check the serial log** (115200 baud, USB-Serial-JTAG):

   ```
   profile: tesla_model3_party.dbc (DI_vehicleSpeed) bitrate=500 kbps wheelbase=2.875 m steer_ratio=12.00
     speed bus=0 gear=DI_gear(g4) steering=SCCM_steeringAngle+validity+status
   bus0 rx=... bus1 rx=... ble=ready flags=0x7f speed=1111 gear=4 steer=123 latacc=45
   ```

   `flags=0x7f` shows all roles valid (bit0 awake, bit1 speed, bit2 gear, bit3 steering, bit4/5
   bus0/1 alive, bit6 lateral accel); with a live Tesla CAN stream the bus-alive and awake bits are
   set, so the expected full-profile mask is `0x7f`. `0x6f` is possible on a generic single-bus setup
   (one bus-alive bit clear); `0x4f` (both bus-alive bits clear) is impossible while any signal is
   valid, since a valid signal implies its source bus is alive. If the log shows `car profile load failed: ...`, fix
   `profile.cfg`/DBC and re-flash `uploadfs`. If a signal stays invalid while driving, check the bus number
   in `profile.cfg` first, then the DBC bit layout.
5. **Verify in the car** against the touchscreen: speed matches, gear follows P/R/N/D, steering sign
   follows the wheel (positive/negative is the DBC sign; it does not need to be flipped for roll because
   both left/right directions use the same sign convention).

The test suite includes a synthetic non-Tesla fixture (`test/fixtures/generic/`: Motorola speed in mph,
signed steering on `any` bus, single-letter `VAL_` gear texts) plus an edge-case fixture and a
`VAL_`-before-`SG_` fixture (`test/fixtures/valfirst/`, also using a 4-byte message to cover DLC
enforcement), a 10-entry `VAL_` fixture (`test/fixtures/valmany/`), a first-SNA-wins fixture
(`test/fixtures/twosna/`), and strict `gear_map` fixtures (`test/fixtures/gearmap*/`), so at least
one "other make" path and the DBC parser edge cases are exercised on every test run.

## Lateral acceleration (derived from steering + speed + wheelbase)

The manifold wants a roll expectation while driving; the bridge derives it from the car geometry in
`profile.cfg` using the kinematic bicycle model:

```
a_lat = v^2 * tan(steering_wheel_angle_deg / steer_ratio * pi/180) / wheelbase_m   [m/s^2]
```

- Uses the **steering wheel angle** from the DBC divided by `steer_ratio` (steering wheel degrees per
  road-wheel degree) and `wheelbase_m` in metres.
- Sign follows steering sign; positive/negative doesn't matter for roll magnitude, keep the DBC sign.
- Reported only when speed valid **and** steering valid **and** `wheelbase_m > 0.1` **and**
  `steer_ratio > 0.5`; otherwise `LAT_ACCEL_VALID` flag is clear.
- Sent in `CANREPORT` v3 as `i16` LE at offset 16, units 0.01 m/s² (e.g. 1217 = 12.17 m/s²), clamped to
  ±327.67 m/s². It is an advisory/expected value from a simple kinematic model — no tire slip, no
  suspension geometry, no lateral load transfer; good enough as a roll expectation, not a traction metric.

## Wire protocol (shared header: `ESP32_SHARED_LIBS/src/CanBridgeProtocol.h`)

The manifold's existing GATT server is used; no new GATT service.

1. Scan for a device advertising **both** the expected local name (`ble_name=` exact, else the `OASMan`
   prefix) **and** the OASMan service UUID `679425c8-d3b4-4491-9eb2-3e3d15b625f0`; connect, exchange MTU
   (must be ≥ 107), discover the OASMan service and its REST characteristic
   `f573f13f-b38e-415e-b8f0-59a6a19a4e02`.
2. Subscribe to REST notifications (auth response arrives there), then write an `AUTHPACKET` (cmd 22) with
   the manifold passkey (`CAN_BRIDGE_PASSKEY`, default `202778` = `BLE_PASSKEY` in `user_defines.h`; if the
   passkey was changed in the manifold app/NVS, build the bridge with `-D CAN_BRIDGE_PASSKEY=<value>`), a
   role byte `args[8] = 1` (CAN bridge), and the 32-bit bridge auth key `args[9..12]` LE (default
   `0x4F41534D` = `CAN_BRIDGE_DEFAULT_KEY`, override per vehicle with `-D CAN_BRIDGE_AUTH_KEY=0x...` on
   either build and/or `bridge_key=` here; the profile value wins on DualCAN and the macro is the
   fallback when `bridge_key=` is absent). The manifold requires that key for the bridge role (a UI
   client that sets the role byte without it is rejected), accepts only one bridge, and records the
   connection as the CAN bridge: it is **excluded from `getBLEConnectedClientCount()`** (not a phone/UI
   client) and its vehicle state drives `isVehicleOn()` (vehicle-on) instead of the phone connection.
3. Every 100 ms write a `CANREPORT` packet (cmd 40) to REST. CANREPORT/auth writes from the bridge are
   exactly 104 bytes; the manifold also accepts two legacy short app string commands (BROADCASTNAME,
   UPDATESTATUSREQUEST) but rejects every other short/truncated write:

| args offset | Type | Field |
|---|---|---|
| 0 | u8 | version = 3 |
| 1 | u8 | flags: bit0 awake, bit1 speed valid, bit2 gear valid, bit3 steering valid, bit4 CAN0 alive, bit5 CAN1 alive, bit6 lateral accel valid |
| 2 | u8 | gear (1=P 2=R 3=N 4=D; 0 unknown) |
| 4 | u16 LE | speed, 0.01 m/s |
| 6 | i16 LE | steering angle, 0.1 deg |
| 8 | u32 LE | seq (bridge uptime ms) |
| 12 | u32 LE | uptime ms |
| 16 | i16 LE | lateral acceleration, 0.01 m/s² (v²·tan(steer/ratio)/wheelbase) |
| 18 | u16 LE | sample_age_ms: age of the oldest CAN sample in this report (end-to-end freshness) |

`awake` = a frame was seen on either bus within 3 s; `busN alive` = within 1 s; each signal is only marked
valid while a decoded frame is younger than 700 ms (leaving room for the 100 ms report cadence inside the
manifold's 1 s end-to-end budget). The report layer accepts speed values down to -0.14 m/s (standstill
noise / reverse) and clamps them to 0. Validity, SNA raw values, range checks, signal bit-fit and
message-DLC checks are all enforced in the decoder/state (see `test/test_vehicle_state.c`).

## Build, flash, test

```bash
cd DualCAN_ESP32
pio run -e esp32-c6            # build (ESP-IDF 5.5 via the pioarduino platform used by ESP32-DualCAN)
pio run -e esp32-c6 -t upload  # flash firmware over USB-C (board enters download mode over USB-JTAG)
pio run -e esp32-c6 -t uploadfs # flash dbc/ (profile.cfg + DBC) into SPIFFS
pio device monitor             # 115200 baud serial log
test/run_tests.sh              # host unit tests (plain gcc): DBC parser, profile loader, decoder, report codec
```

PlatformIO Core >= 6.2.0 is needed for the pinned pioarduino platform. The first build downloads the ESP-IDF
toolchain (~1 GB); later builds are ~30 s. `test/run_tests.sh` needs no PlatformIO (gcc + libm) and runs
118 checks including the real opendbc Tesla DBC, the generic non-Tesla fixture, the edge-case fixture,
the `VAL_`-before-`SG_` / message-DLC fixture, and the >8-entry `VAL_`, first-SNA, and strict
`gear_map` fixtures.

Both TWAI controllers run in `TWAI_MODE_LISTEN_ONLY`: the board never ACKs or drives a dominant bit
(strict read-only). An isolated bench bus with no other ACKing node will not deliver frames — test on the
car or with a second ACKing ECU. The bridge also requires exact 104-byte REST packets, rejects MTU < 107,
times out every GATT/auth state and reconnects if a CANREPORT write callback is lost.

Serial log shows the loaded profile, bus frame counters, BLE state (`searching` / `ready`) and the latest
decoded values every 10 s. On the board:
- `bus0 rx` / `bus1 rx` must increase with the car awake; `ble=ready` after the manifold accepts the link.
- `flags=` must show the valid bits for the signals the car is producing (bit1 speed while moving, bit2
  gear, bit3 steering, bit6 lateral accel while moving with steering).
- On the manifold (diag build) look for `CAN bridge authenticated on handle N`, `CAN bridge disconnected`,
  and the 1 Hz `VEH fresh=1 bridge=1 caution=0 awake=1 bus0=1 bus1=1 spd=.. gear=.. steer=.. age=..` line.
- Verify with a real drive: speed matches the touchscreen, gear follows P/R/N/D, steering sign follows the
  wheel.

- **Provisioning (required, fail-closed):** the bridge refuses to start BLE unless `profile.cfg`
  sets a unique `ble_name=` (1..8 chars — the manifold advertisement carries at most 8 chars; exact
  manifold saved `bleName`, not the shared default `OASMan`) and the effective bridge key is unique
  and non-zero (not `CAN_BRIDGE_DEFAULT_KEY`). The effective key is `bridge_key=` from
  `profile.cfg` when present, otherwise the compile-time `CAN_BRIDGE_AUTH_KEY` (the profile loader
  defaults `bridge_key` to that macro), so `bridge_key=` may be omitted when the firmware is built
  with a non-default, non-zero `-DCAN_BRIDGE_AUTH_KEY=...`; the shipped `dbc/profile.cfg` is a
  non-connecting placeholder (`ble_name=CHG-0000`, `bridge_key=0x00000000`, which overrides any
  build-flag key). Build the manifold with the matching non-default
  `-DCAN_BRIDGE_AUTH_KEY=0x...` (the manifold rejects the bridge role unless its build uses that
  matching non-default key) and set its saved `bleName` to the same name. The manifold also rejects
  BLE names longer than 8 chars. For a deliberate bench/setup session only, build both with
  `-DCAN_BRIDGE_ALLOW_DEFAULT_PROVISIONING=1`.
- **BLE transport security (residual risk):** the GATT link is not bonded/encrypted; the UI passkey,
  bridge key and CANREPORT traffic rely on the existing unencrypted BLE transport. On the manifold,
  auth responses are scrubbed to just the result (passkey/role/bridge key not echoed), bridge handles
  cannot read characteristics, and auth packets are not serial-dumped; `STARTWEB` packets (Wi-Fi
  SSID/password) are also excluded from the serial dump, so the shared REST read buffer and serial
  log do not leak those secrets to an authed UI client; the residual risk is the unencrypted transport
  itself. Implement bonded LE Secure Connections or an authenticated challenge/session before trusting
  it in hostile RF environments.
- **CAN message integrity:** `DI_speed` (CRC) and `SCCM_steeringAngleSensor` (checksum/counter) fields in
  the Tesla DBC are **not validated** by the decoder. SNA, message DLC, signal freshness (700 ms) and
  plausibility ranges are checked, but plausible corrupted/replayed frames are accepted. Do not rely on
  this bridge as protection against corrupted or replayed CAN traffic until per-message CRC/counter checks
  are implemented; treat CAN as trusted-wire input.
- **Passkey alignment:** bridge default `CAN_BRIDGE_PASSKEY` (202778) now matches the shared
  `BLE_PASSKEY` default in `ESP32_SHARED_LIBS/src/user_defines.h` (202778, same as `origin/tesla`). If the
  manifold passkey was changed in the app/NVS, rebuild the bridge with `-DCAN_BRIDGE_PASSKEY=<value>`.
  The upstream mobile app default is still 202777; this 202778 default is a Tesla-branch choice and is
  documented to be reverted to 202777 before an upstream PR (with the DualCAN build matching).
- **Manifold opt-in:** the manifold must be built with `ENABLE_CAN_BRIDGE 1` in `user_defines.h` for the
  bridge role / CANREPORT / height-hold integration to be active; `0` is the intended upstream-PR default
  (shared branch fixes such as REST write-length validation and advertisement refresh remain active).

## Not yet done / next

- Uploading a DBC over BLE/USB from the phone app (currently the DBC is dropped into `dbc/` and flashed with
  `uploadfs`; the device already parses the DBC at boot, so an upload path only needs to write the file into
  `/spiffs`).
- Verify the opendbc Tesla layout on the car (see the `DI_vehicleSpeed` note above; swap DBC via `dbc/` if
  needed).
- LED status indication (optional).
- Only the labelled values the manifold needs are sent; raw frame streaming / trace is not implemented.

## Files

| File | Purpose |
|---|---|
| `dbc/profile.cfg` | car profile: DBC file, signal→role mapping with bus, units, gear map, wheelbase, steer ratio |
| `dbc/tesla_model3_party.dbc` | comma.ai opendbc Tesla Model 3 / Y DBC (MIT), unmodified |
| `src/CanBridgeProtocol.h` (in `ESP32_SHARED_LIBS/src/`) | packet constants + encode/decode, shared with the manifold |
| `src/signal_decode.c/.h` | DBC-style Intel/Motorola bit extraction, signed/scale/offset, SNA + range checks |
| `src/dbc_parser.c/.h` | minimal DBC reader (`BO_`, `SG_`, `VAL_`); fills signal definitions + value tables |
| `src/car_profile.c/.h` | loads `profile.cfg`, resolves signals in the DBC, builds role defs + gear map |
| `src/vehicle_state.c/.h` | per-signal freshness/validity, awake/bus-alive, CANREPORT build incl. lateral accel |
| `src/can_bus.c/.h` | dual TWAI (v2 API), STB pins, bus-off recovery, read-only |
| `src/ble_bridge.c/.h` | NimBLE central: scan → connect → MTU → discover → subscribe → auth → CANREPORT |
| `src/main.c` | SPIFFS mount, profile load, CAN bitrate from profile, init + main loop |
| `test/test_vehicle_state.c`, `test/run_tests.sh` | 118 host checks (real opendbc DBC + generic + edge + valfirst + valmany/twosna/gearmap fixtures) |
| `test/fixtures/generic/` | synthetic non-Tesla DBC + profile used by the host tests |
| `test/fixtures/valfirst/` | `VAL_`-before-`SG_` DBC + 4-byte message fixture used by the host tests |
