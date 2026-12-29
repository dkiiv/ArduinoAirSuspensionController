# Web controller compatibility (feature/can-bridge)

Audit of the upstream Web Bluetooth controller at <https://oasman.co/controller/> against the
feature/can-bridge manifold firmware (new touchscreen UI, CAN bridge role, stance, and the
`StatusPacket` vehicle-status block).

Web-controller facts were extracted from the deployed Next.js bundle
(`/_next/static/chunks/67df07d6d3200d03.js`) and mirrored in
`OASMan_ESP32/test/test_web_controller_compat.cpp` (55 checks, run by `test/run_tests.sh`).
Web Bluetooth itself cannot run headless, so verification is static protocol analysis plus
host-side packet round-trips through the real `BTOas.cpp` packers/accessors and this branch's
`VehicleStatus` / `CanBridgeProtocol` / `profile_index` helpers.

## Wire contract used by the web controller

| Item | Web controller | Branch behaviour | Verdict |
|---|---|---|---|
| Service filter | `navigator.bluetooth.requestDevice({filters:[{services:["679425c8-d3b4-4491-9eb2-3e3d15b625f0"]}]})` — no name filter | Advertisement still carries the same 128-bit service UUID; name is capped/truncated to 8 chars so the UUID AD structure stays intact | **OK** |
| Characteristics | `f573f13f-…` REST notify (auth/config/preset/status-text), `66fda100-…` status notify (pressures/flags), `e225a15a-…` valve write | Handles/characteristics unchanged | **OK** |
| Packet framing | Every REST write is a full 104-byte `BTOasPacket` (`cmd u16 LE`, sender, recipient, `args[100]`); valve write is 4 bytes | 104-byte packets unchanged. Short-write rejection only applies to REST; valve still accepts 4 bytes (and legacy short valve writes). The web UI sends 104-byte REST writes; the mobile app sends short raw writes for two legacy string commands (`BROADCASTNAME`, `UPDATESTATUSREQUEST`, 4..103 bytes), which the manifold accepts and zero-pads; every other short write is rejected | **OK** |
| Auth | Writes cmd 22 with `args[0..3]=passkey`, `args[4..7]=0` (WAITING), rest zero; expects cmd 22 reply with result at `args[4..7]` (1=success, 2=fail). Passkey field defaults to `202777` (overridable per browser via localStorage) | `args[8]` is 0 for the web client, so it is treated as a normal UI client (not the CAN bridge role). Reply still 104-byte cmd 22 with result 1/2 | **Protocol OK; passkey default mismatch (below)** |
| Status packet | Requires `byteLength >= 20` and cmd 1; reads `args16[0..4]` pressures, `args8[10]` AI%, `args8[11]` reserved, `args32[3]` (bytes 12..15) status bitset | Same 104-byte `StatusPacket`; `args[0..15]` untouched. New `VehicleStatus` block occupies `args[16..24]` only; web ignores it. Old manifold (zero block) is ignored by new `decodeVehicleStatus` (version 0) | **OK** |
| Config read/save | Cmd 21 (104 bytes), `setValues` at `args[15]`; reads fields at args 0..3, 4..7 (flags), 8..9, 12, 13, 14, 15, 16..19, 20, 21, 22, 24..27; save rebuilds from received `rawArgs`, sets `args[15]=1` | Layout and `ConfigValuesPacket` accessors unchanged; flag bits 0..6 unchanged (bit 5 retired/unused on both sides). Branch only adds goal-cancel side effect when `heightSensorMode` changes | **OK** |
| Presets | Requests presets 0..4 (cmd 18, index at `args16[4]`), saves current pressures (cmd 17, int32 `args[0]`), loads preset (cmd 7, int32 `args[0]`) | 5 presets (`MAX_PROFILE_COUNT=5`); requests 0..4 accepted. Branch adds bounds check 0..4 (index 5 now rejected; web never sends it) | **OK** |
| Valves | 4-byte little-endian bitset write to `e225a15a-…`, release writes 0 | Same bitset handling; now tracks the owning connection and only releases held valves when that connection drops. Web release-on-pointer-up still clears it | **OK** |
| Other commands | Cmd 36 update-status (104 B, text at args[0]); cmd 35 broadcast name (104 B, <=8 chars, NUL-terminated); cmd 24 compressor, cmd 37 RF, cmd 30 BP32, cmd 38 aux, cmd 39 height calibrate, cmd 14 Wi-Fi OTA, cmd 12 reboot, cmd 25 turn off, cmd 27/29 maintenance | All handled unchanged; broadcast-name validation accepts 1..8 chars (web disables empty). Status-text reply still 104 bytes | **OK** |
| Packet ids | Sends only 7, 12, 14, 17, 18, 21, 22, 24, 25, 27, 29, 30, 35, 36, 37, 38, 39 | New ids 40 (`CANREPORT`) and 41 (`STANCECMD`) are unused upstream and never sent by the web controller. Bridge-only filtering (`isCanBridge`) does not affect UI clients | **OK** |

## Compatibility issues / deviations

1. **Default passkey differs (reported, not changed).** The web UI pre-fills `202777`; this branch
   defines `BLE_PASSKEY 202778` (documented Tesla-fork setting matching `origin/tesla`). The web
   controller lets the user edit the passkey and sends whatever is entered, so entering `202778`
   authenticates normally. A freshly flashed manifold (or one with cleared NVS) rejects the
   pre-filled default with "incorrect passkey" until the user enters `202778`. An upgraded manifold
   keeps the passkey already stored in NVS. Left unchanged per branch policy.
2. **Short REST writes are rejected** except `BROADCASTNAME` / `UPDATESTATUSREQUEST` (safety
   hardening for truncated auth/CANREPORT). The web controller sends full 104-byte packets; the
   upstream mobile app also sends 104-byte packets except its two legacy short string writes
   (`BROADCASTNAME` / `UPDATESTATUSREQUEST`, 4..103 bytes), which remain accepted and zero-padded.
   Any third-party client that sent other truncated binary packets would now be rejected.
3. **Pre-auth characteristic reads are denied** (`ATT_ERROR_READ_NOT_PERMITTED` for status/REST/valve
   values). The web controller never reads values (it only subscribes to notifications and writes),
   so this does not affect it. Untested against every browser's Web Bluetooth implementation.
4. **Vehicle-on/in-use gating (behaviour, not protocol).** With the CAN bridge connected and a fresh
   report saying the car is asleep (`awake=0`), automatic compressor/maintain/height-hold stays off
   even while the web controller is connected; explicit valve writes, preset loads, config and
   preset saves are still accepted. When the bridge reports the car awake, or when no bridge is
   present, the web controller counts as a BLE client as before.

## Verification run

- `OASMan_ESP32/test/run_tests.sh` — all suites pass, including new `test_web_controller_compat.cpp`
  (55/55): status/config/preset/auth round-trips in both directions, 5-preset bounds, broadcast
  name, 4-byte valve bitset, packet-id disjointness, auth-reply secret scrubbing.
- `Wireless_Controller/test/run_tests.sh` — 193 checks pass (161/161 drive-mode + 9/9 preset-map +
  9/9 motion-interlock + 14/14 BLE notify-guard).
- Firmware build: `cd OASMan_ESP32 && version_num=test release_tag_name=build-local pio run -e manifold_v4_release`
  — SUCCESS (RAM 34.8%, flash 76.4%).

## Residual risks / untested

- Real Web Bluetooth session in Chrome/Android/iOS Bluefy (only static bundle analysis + host
  packet simulation possible here).
- Mobile app and other BLE clients beyond the web controller were checked only at the packet-size
  level: full 104-byte REST writes, except the mobile app's two legacy short string writes
  (`BROADCASTNAME` / `UPDATESTATUSREQUEST`, 4..103 bytes) that the manifold accepts and zero-pads.
- Hardware-in-the-loop behaviour with a CAN bridge simultaneously connected (bridge + web client
  concurrency) was not exercised on a device.
