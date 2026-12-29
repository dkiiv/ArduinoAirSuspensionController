# CAN bridge (ESP32-DualCAN → manifold)

Adds vehicle CAN awareness to the manifold with **no CAN hardware on the manifold**: a separate
ESP32-DualCAN board (`DualCAN_ESP32/`) reads the car's two CAN buses, decodes labelled signals and sends
them over the manifold's existing BLE GATT server. Read-only: the bridge never transmits on CAN.

**Optional feature:** the manifold-side integration is runtime-enabled only when `ENABLE_CAN_BRIDGE` is `1`
in `ESP32_SHARED_LIBS/src/user_defines.h` (`0` is the intended upstream-PR default; `origin/main` has no
such define until this lands; this Tesla branch ships `1`). With `0` the bridge role/auth, bridge-aware
vehicle-on/in-use gating (helpers remain compiled; `freshVehicleMoving()`/status notify still run
in all builds but are inert — `vehicleSignalsGet()` returns false without a bridge, and name-length
rejection is flag-1 only), height-hold controller/task and
deferred rise-on-start are runtime-disabled/not created and legacy maintain/sensorless/compressor/RF paths
are used; `heightHold.cpp`, `heightHoldLogic.cpp` and `stance.cpp` are still compiled and linked (not
removed by the preprocessor); shared
safety/correctness fixes in this branch (REST write-length validation, BLE advertisement refresh/truncation, auth-reply
secret scrubbing, profile-storage read/write mutex, profile-index read/save bounds, non-air-out active-profile split,
Wheel goal arbitration/cancellation infrastructure) remain active. The DualCAN board
firmware itself is always bridge firmware; build the manifold with the switch flipped for the integration.
In an `ENABLE_CAN_BRIDGE 1` build, height hold works **fill-only**
without a bridge connected (CAUTION: never auto vent, min-ride + below-target air-up allowed); the
bridge/speed evidence is required for automatic venting, twist adoption, driving hold and `riseOnStart`.
With `ENABLE_CAN_BRIDGE 0` height hold is runtime-disabled: `heightHold.cpp`, `heightHoldLogic.cpp` and
`stance.cpp` are still compiled and linked, but `heightHoldEnabled()` returns false, the height-hold task
is not created, and the legacy paths are used.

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
/ wheelbase_m`, sent as 0.01 m/s² when speed + steering are valid and both geometry gates pass
(`wheelbase_m > 0.1`, `steer_ratio > 0.5`). The manifold exposes it as `VehicleSignals::latAccelMs2` /
`latAccelValid` for control logic (e.g. roll expectation while driving).

## BLE protocol (`ESP32_SHARED_LIBS/src/CanBridgeProtocol.h`)

- The bridge authenticates on the manifold's REST characteristic like the phone app (AUTHPACKET, same
  passkey) and sets byte `args[8] = 1` (role = CAN bridge; every existing client sends 0 there) plus a
  dedicated 32-bit bridge auth key in `args[9..12]` (LE; default `0x4F41534D`, override with
  `-DCAN_BRIDGE_AUTH_KEY=0x...` on either build — on DualCAN the macro is the default/fallback when
  `profile.cfg` omits `bridge_key=` — or set `bridge_key=0x...` in the bridge `profile.cfg`). Only one bridge
  client is accepted; a second bridge-role or UI client self-asserting the role without the key is
  rejected. This keeps the bridge role separate from the UI passkey (a UI client cannot become the bridge
  just by setting the role byte).
- All binary REST writes must be exactly 104 bytes (`BTOAS_PACKET_SIZE`). Zero-length writes are always
  rejected; every other truncated/short write is rejected with ATT `INVALID_ATTRIBUTE_VALUE_LENGTH`
  instead of being zero-padded and parsed as a full packet, **except** the two legacy string commands
  the mobile app still sends as short raw writes (`BROADCASTNAME`, `UPDATESTATUSREQUEST`, accepted at
  4..103 bytes and zero-filled) so the existing app keeps working. The bridge accepts only
  exact-104-byte auth notifications while in `BB_AUTH_SENDING`/`BB_WAIT_AUTH` (a fast response may
  arrive before the write callback), with timeouts on every GATT/auth state, MTU < 107 rejected, and a
  1 s write-callback watchdog that reconnects. Changing the BLE name via
  `BROADCASTNAME` now rebuilds/re-applies the advertisement immediately (so the bridge's exact-name scan
  sees it without a manifold reboot).
- The bridge matches only advertisers that carry **both** the expected manifold name (exact `ble_name=`
  from the profile when set, otherwise the `OASMan` prefix) and the OASMan service UUID, so two vehicles
  in range do not cross-connect. Provision a unique `ble_name`/bridge key per vehicle where needed
  (the manifold's saved BLE name is `bleName`, default `BT_NAME` = `OASMan`; set it per vehicle and match
  it with `ble_name=`).
- `ble.cpp` records bridge-role connections in `canBridgeClients`:
  - `getBLEConnectedClientCount()` does **not** count them (they are not phone/UI clients; the app can still
    connect normally and see the status stream).
  - Status notifications (4 Hz) are not sent to the bridge; only REST auth + CANREPORT cross the link.
  - Characteristic reads from a bridge handle are denied (`ATT_ERROR_READ_NOT_PERMITTED`): the bridge
    never needs to read the shared REST buffer.
  - An already-authenticated bridge handle that re-authenticates with any role != 1 (non-bridge, e.g.
    `args[8] = 0`) is removed from `canBridgeClients`; the bridge-connected flag and reset-on-disconnect
    hook are updated (it becomes a normal UI client). Same-handle bridge re-auth still works and a second
    bridge is rejected.
  - Auth responses are scrubbed before queueing (`args[0..3]` passkey, `args[8]` role, `args[9..12]`
    bridge key zeroed; only the result in `args[4..7]` remains), auth packets are not dumped to serial,
    and `STARTWEB` packets (which carry the Wi-Fi SSID/password) are also excluded from the serial dump,
    so the shared REST read buffer / log cannot echo secrets to an authed UI client.
  - On disconnect the bridge's vehicle state is dropped only when the last bridge client is gone.
- New packet `CANREPORT = 40` (BTOasIdentifier), version 3: flags (awake, speed/gear/steering/lateral-accel
  valid, BUS0/1 alive), gear (1=P..4=D), speed 0.01 m/s, steering 0.1 deg, seq/uptime ms, lateral
  acceleration 0.01 m/s² at byte offset 16, and `sample_age_ms` at offset 18 (age of the oldest CAN sample
  in the report). Decoded and validated in `vehicleSignals.cpp`.
- **Freshness / bridge still there:** only the authenticated bridge-role client's CANREPORT is accepted.
  `vehicleSignalsGet()` requires the bridge connected flag, report age ≤ `CAN_BRIDGE_REPORT_STALE_MS`
  (1 s; bridge sends at 10 Hz), the report `seq` to keep advancing (a frozen/repeated report is stale even
  if packets still arrive), and an **end-to-end** budget: `report age + sample_age_ms ≤ 1 s`. BLE disconnect
  fires `vehicleSignalsOnBridgeDisconnect()` which drops the cached report and clears the connected flag.
  Bridge-side, each signal is only flagged valid for 700 ms after its decoded CAN frame (leaving room
  for the 100 ms report cadence inside the manifold 1 s end-to-end budget; bus alive 1 s, awake 3 s); a
  current frame that is SNA/out-of-range/truncated/message-DLC-short invalidates that signal immediately
  instead of leaving the previous value fresh. **Frozen/repeated or stale-source reports do not update healthy
  history or motion state** (so they cannot refresh the 60 s grace or clear the motion latch). The bridge
  flushes both RX queues after a >200 ms main-loop stall because queued classic-TWAI frames carry no
  receive timestamp (prevents expired frames from being timestamped fresh on drain).
- **Bridge loss = side of caution:** `vehicleSignalsCanCaution()` is true once a bridge has been seen and
  its data is now missing/stale/frozen, or CAN is awake while speed is invalid, or the car was last seen
  driving / not in P and then reports no CAN awake (total CAN loss is not confused with a parked sleep
  until a fresh awake parked report with valid speed ≤0.2 m/s AND valid gear=P is seen). The height-hold
  controller then enters CAUTION (no auto vent, automatic goal cancelled, no twist adoption, **fill-only
  below-target air-up** + min-ride air-up — see `docs/height-hold.md`), height hold also treats missing
  speed validity as caution (this includes a bridge-less car: height hold still fills air-up-only but
  never auto vents), pressure-mode sensorless leveling pauses, and `accessoryWireLoop()` keeps vehicle-on
  for a 60 s grace after the last bridge data instead of treating the link drop as vehicle-off (no shutdown /
  air-out-on-shutoff from a lost bridge). The motion latch also keeps `isVehicleInUse()` true
  **unless one of**: a fresh valid awake parked report (speed <=0.2 m/s, gear P); or a fresh report
  with `awake=0` received at least 30 s after the last awake report (car asleep/shut down -> latch
  clears; once the motion-unresolved latch is clear, a fresh `awake=0` report also makes
  `isVehicleInUse()` false even with phone/ACC, so height hold is OFF with no automatic valve activity).
  Note a bridge link drop does **not** clear the latch
  (disconnect stays conservative). Invalid gear does NOT clear it, so no-phone/no-ACC CAN loss stays
  in CAUTION with fill-only / protective min-ride lift rather than OFF.
- **Provisioning is fail-closed:** the bridge only starts BLE when `profile.cfg` has a non-empty
  `ble_name` of 1..8 characters (the manifold advertisement carries at most 8; names > 8 are rejected by
  the manifold and truncated defensively in the advertisement, and the shared default `OASMan` is
  rejected) and a non-zero `bridge_key` that is not `CAN_BRIDGE_DEFAULT_KEY`; the manifold rejects the
  bridge role unless its build uses a matching non-default `CAN_BRIDGE_AUTH_KEY`. Build a deliberate
  bench/setup exception with `-DCAN_BRIDGE_ALLOW_DEFAULT_PROVISIONING=1` on both sides. This makes
  cross-connection between two identically-defaulted vehicles impossible by default; two installs copying
  the same custom values are still the operator's responsibility to make unique per vehicle.
- **Least-privilege bridge role:** an authenticated bridge-role connection may send only `CANREPORT`
  (and auth on the REST characteristic). All UI/actuation/config/reboot commands, direct valve
  characteristic writes and characteristic reads from a bridge handle are ignored/denied. Bridge state
  is accepted only after exact 104-byte auth + matching bridge key + single bridge connection. An
  already-authenticated bridge handle that re-authenticates with any role != 1 (non-bridge) loses the
  bridge role. A failed auth/re-auth attempt from an already-authenticated handle drops its privileges
  and releases any valves it held.
- **Passkey:** both firmwares now default to `BLE_PASSKEY = 202778` in
  `ESP32_SHARED_LIBS/src/user_defines.h`, matching `origin/tesla`; the DualCAN default `CAN_BRIDGE_PASSKEY`
  is 202778 too. **Documented for the future upstream PR:** the upstream mobile app default is still
  `202777` and existing manifolds' NVS may hold `202777`; change the shared default back to `202777` before
  an upstream PR (and rebuild DualCAN with the same). If the manifold app/NVS passkey was changed, build
  the bridge with `-DCAN_BRIDGE_PASSKEY=<value>`.
- **BLE transport security (residual risk):** the manifold GATT link is not bonded/encrypted; the UI
  passkey, bridge key and CANREPORT packets cross the existing unencrypted BLE connection. A nearby
  attacker able to observe/capture traffic could impersonate a peer or inject vehicle state. Auth
  responses no longer echo the passkey/role/bridge key, bridge handles cannot read characteristics,
  auth packets are not serial-dumped, and `STARTWEB` (Wi-Fi credential) packets are excluded from the
  serial dump, so the shared REST read buffer / serial log no longer exposes those secrets to an authed
  UI client; the remaining risk is the unencrypted transport itself. Use only in a trusted RF
  environment until LE Secure Connections/bonded characteristics or an authenticated session challenge
  is implemented.
- **No-ACC / BT-only builds:** `isVehicleInUse()` has NO always-true wire fallback. v2/no-ACC builds
  consider the vehicle in use only with a connected phone app or fresh bridge gear≠P/speed>0.2 (or the
  motion-unresolved latch); a fresh bridge report with `awake=0` returns false (asleep) once the motion
  latch is clear, even with phone/ACC; BT-only boards behave the same way. ACC-wire builds (v3/v4)
  additionally accept the ACC wire.
- **CAN message integrity gap (documented, not implemented):** the Tesla `DI_speed` (CRC) and
  `SCCM_steeringAngleSensor` (checksum/counter) messages carry integrity fields that the current bridge
  decoder does **not** validate. Plausible corrupted/replayed speed or steering frames can be accepted
  (SNA, message DLC, range and signal freshness are checked). Treat CAN data as trusted-wire input for now; add
  per-message CRC/counter checks before relying on it against corrupted/replayed traffic.

## Vehicle status to UI clients (`ESP32_SHARED_LIBS/src/VehicleStatus.h`)

The 4 Hz `STATUSREPORT` to UI clients carries this block. The touchscreen reads it; the mobile app does
not yet. Multi-byte values are little-endian.

| `args[]` byte | Content |
|---|---|
| 16 | block version = 1 (0 = manifold firmware without the block) |
| 17 | flags: 1 fresh, 2 awake, 4 speed valid, 8 gear valid, 16 CAN caution |
| 18 | gear: 1=P 2=R 3=N 4=D, 0 unknown |
| 19 | active preset index, 0-based (0 air-out internal, 1 Low, 2 Medium, 3 High; 4 spare) |
| 20-21 | speed, u16, 0.01 m/s |
| 22-23 | age of the CAN data when sent, u16, ms |
| 24 | live stance (`stanceGet()`): 0 none, 1 air out, 2 cheetah, 3 axle lift |

Without fresh bridge data, awake, gear, speed, age and the valid flags are all 0. The stock Wireless
controller does not currently display this block; compatible firmware that reads it should treat a missing
or stale status (older than 1 s) as unavailable.

## Vehicle-on semantics (only when `ENABLE_CAN_BRIDGE 1`)

Before: with `BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON = true`, `isVehicleOn()` was "an
authenticated BLE client is connected" (phone = ignition).

Now, in `accessoryWireLoop()` (`airSuspensionUtil.cpp`), when `ENABLE_CAN_BRIDGE 1` and the build uses the
BT/vehicle-on path (`BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON = true`):

- **Bridge connected** → vehicle-on = the bridge's `AWAKE` flag ("frames on either CAN bus within 3 s").
  The car is awake/sleeping on its own terms; the phone app is optional for the air system to be on, and the
  bridge being powered does not hold the manifold awake. (Exception: while the bridge is in
  CAUTION/stale/frozen data, vehicle-on is held true only while `vehicleSignalsBridgeSeenRecently(60000)`
  is still true from the last accepted fresh report — a frozen/stale bridge stops holding vehicle-on
  after 60 s and the shutdown timer resumes.)
- **No bridge** (bench, phone-only builds, or bridge link lost) → legacy behaviour: authenticated BLE client
  count > 0.
- On ACC-wire builds (`BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON = false`) vehicle-on still follows
  the ACC wire as upstream; the bridge drives `isVehicleInUse()` (gear/speed) and height-hold instead.
- With `ENABLE_CAN_BRIDGE 0` the bridge-aware vehicle-on path is not used (legacy BLE-client / ACC-wire
  path); shared fixes in the branch still apply as documented above.

Everything that already keys off `isVehicleOn()` (wheel maintain routines, status `ACC_STATUS_ON`, etc.)
follows the car without further changes where that path is active. The decoded speed / gear / steering
values are cached in `vehicleSignals` (thread-safe snapshot) for control logic on top of this branch.

For **automatic air movement / compressor** the firmware uses the stricter `isVehicleInUse()`:
phone app connected (`getBLEConnectedClientCount() > 0`) **OR** gear != P (bridge) **OR** speed > 0.2 m/s
(bridge) **OR** ACC wire (accessory builds) **OR** the motion-unresolved latch; a fresh bridge report
with `awake=0` (car asleep) returns false even with phone/ACC once the motion latch is clear. A parked, CAN-awake car with nobody in it and no phone app
is not "in use": the height-hold controller (`docs/height-hold.md`) and the compressor do nothing while
OFF (leaks are noted only) and resume when ON. Legacy pressure-mode `maintainPressure()` uses the same gate.

## Wireless controller safety gating and orphaned drive code (consolidation decisions)

- **Stock Wireless controller Presets actuate ungated, exactly as on `main`.** Consolidation
  reverted the controller UI to stock `main`; the Drive/Manual controller-side gates were removed
  with the UI rewrite. This is not a regression versus `main`, but the manifold interlock /
  height-hold remains active: `isVehicleInUse()` / OFF and CAUTION gating, the height-hold
  controller, manifold motion interlock and valve/height guards still run in the manifold
  firmware. Do not read the controller UI as preserving the removed Drive/Manual gates.
- **Orphaned `Wireless_Controller/src/drive/drive_mode.*` + `preset_map.h` are retained
  (test-locked).** They have no production callers after consolidation, but existing test files
  cannot be modified or deleted under the current user rule, and 170 of the 193 Wireless host
  checks cover them. Decision: retain these files and their tests until tests may change; revisit
  deletion or wiring `DriveMode` into a screen then.

## Diagnostics

Manifold serial (printed at 1 Hz from the CANREPORT handler in `ble.cpp`):

```
VEH fresh=1 bridge=1 caution=0 awake=1 bus0=1 bus1=1 spd=11.11 gear=4 steer=12.3 age=45
```

`(invalid)` is appended to any signal that is not fresh/valid. See `DualCAN_ESP32/README.md` for the serial
log on the bridge side and the on-car validation checklist.

## Bench verification

- `DualCAN_ESP32/test/run_tests.sh`: 118/118 checks (DBC parser on the real opendbc Tesla DBC + synthetic
  non-Tesla, edge, VAL_-before-SG_, >8-entry VAL_, first-SNA-wins and strict gear_map fixtures; profile loading incl. `bridge_key=`/`ble_name=` and
  `msg_dlc`; speed/gear/steering scaling; raw gear lookup with scaled DBC gear; SNA/signed
  SNA/implausible/truncated frames invalidate immediately; frame DLC shorter than the declared message
  DLC invalidates even when the signal bits fit; steering validity/status gates; lateral acceleration
  formula + disabled geometry; wrong-bus/unknown ID/short frame rejection; staleness (700 ms),
  awake/bus-alive (including t=0 frame), sample age; CANREPORT v3 packet round-trip incl. lateral accel; bridge auth role
  byte + bridge key + auth-result classification/scrub).
- `OASMan_ESP32/test/run_tests.sh`: 110/110 height-hold checks over 27 scenarios + 22/22 valve-response
  guard checks + 30/30 vehicleSignals checks + 12/12 in-use decision checks + 8/8 profile-index
  bounds checks + 28/28 vehicle-status block checks + 53/53 stance-rule checks + 25/25
  motion-interlock checks + 17/17 auth-throttle checks + 55/55 web-controller compat checks; see `docs/height-hold.md` and
  `docs/can-bridge.md`.
- `DualCAN_ESP32`: `pio run -e esp32-c6` builds (ESP-IDF 5.5, ~682 KB image) and `-t buildfs` creates the
  1.875 MB SPIFFS image from `dbc/`. TWAI runs in `TWAI_MODE_LISTEN_ONLY` (no ACK / no dominant bits):
  strict read-only, but an isolated bench bus with no other ACKing node will not deliver frames — use the
  car or a second ACKing ECU on the bench.
- `OASMan_ESP32`: `manifold_v4_dev` and `manifold_v4_release` build on this branch (with
  `ENABLE_CAN_BRIDGE 1`; `0` disables the bridge/height-hold paths and uses legacy control). Note this branch also
  carries `origin/tesla`'s valve/pressure-sensor pin reorder and `BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON true`
  in `user_defines.h` plus `default_envs = manifold_v4_release` in `platformio.ini`.

## Open items

- On-car validation once the ESP32-DualCAN board arrives (flash firmware + `uploadfs`, `VEH` line,
  speed/gear/steering vs touchscreen; see `DualCAN_ESP32/README.md` for the DBC layout note).
- DBC upload over BLE/USB (today: drop files in `DualCAN_ESP32/dbc/` + `uploadfs`; the on-device DBC parser
  is already in place, so an upload path only needs to write `/spiffs/<file>`).
