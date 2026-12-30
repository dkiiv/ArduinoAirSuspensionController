# controller-web-sim

Compiles the real controller LVGL UI (`ui_scrDrive.cpp`, `ui_scrManual.cpp`, `ui_scrSettings.cpp`,
`ui_scrSettings_colorpicker.cpp`, `components/option.cpp`, `radioOption.cpp`, `drive_mode.cpp`,
`ESP32_SHARED_LIBS/src/BTOas.cpp`, subset `font_mont_30/20.c`, LVGL + `Wireless_Controller/include/lv_conf.h`)
to WebAssembly and runs it in the browser. Two shells share the same WASM and the inlined
`src/sim_canvas.js` canvas/touch/SIM partial:

- **`dist/live.html`** (hosted at <https://controller.4xavior.com/>) — a real Web Bluetooth
  controller for a manifold running this branch's firmware: state-based Drive, Manual valve
  pills, and the real ESP32 Settings screen.
- **`dist/index.html`** (hosted at `/test/`) — the fake-car test emulator (speed slider, gear,
  CAN/link toggles). The fake manifold answers auth/config/preset/status packets so Settings
  works there too.

## Prerequisites
- emsdk at `~/emsdk` (sources `emsdk_env.sh`; needs modern python3 in PATH, see `build.sh`).
- LVGL at `Wireless_Controller/.pio/libdeps/controller_ws3p5_release/lvgl`, or run
  `pio run -e controller_ws3p5_release` in `Wireless_Controller` once.

## Build and open
    cd tools/controller-web-sim && ./build.sh   # -> dist/sim.js, dist/index.html, dist/live.html
    open dist/live.html                         # Web Bluetooth (Chrome/Edge/Bluefy), file:// works
    open dist/index.html                        # fake-car test emulator, file:// works
    CLEAN=1 ./build.sh                          # wipe build/ first

`build.sh` writes `build/sources.txt` from `REAL_SRC` (no second hand-maintained source list),
compiles/links with `-Oz -flto`, inlines `src/sim_canvas.js` and the single-file WASM
(`-sSINGLE_FILE=1`, `-sFILESYSTEM=0`) for `file://`, and refreshes the committed
`docs/controller-ui/index.html` copy from `dist/index.html`.

## Live page (`dist/live.html`)

- **Connect** calls `navigator.bluetooth.requestDevice({filters:[{services:
  ['679425c8-d3b4-4491-9eb2-3e3d15b625f0']}]})`, connects GATT, gets the three characteristics
  and subscribes to notifications:
  - `66fda100-8972-4ec7-971c-3fd30b3072ac` — status (StatusPacket, cmd 1, 104 bytes)
  - `f573f13f-b38e-415e-b8f0-59a6a19a4e02` — REST (auth/config/preset/status text, 104 bytes)
  - `e225a15a-e816-4e9d-99b7-c384f91f273b` — valve write (4-byte LE bitset)
- Writes the passkey auth packet (cmd 22, `args[0..3]` = passkey LE, `args[4..7]` = WAITING) using
  the input pre-filled `202778` (this branch's `BLE_PASSKEY`; editable, 1-8 digits validated,
  remembered in `localStorage` as `oasman_passkey`). The page sends its passkey to the WASM via
  `sim_set_passkey` so a later passkey-change re-auth uses the same key. Changing "Bluetooth
  Passkey" in the LVGL Settings screen calls `requestPasskeyChange()`: WAITING with the current
  key, then UPDATEKEY with the new key only after a SUCCESS reply (FAIL keeps the old key and
  shows "Passkey not changed"). In live mode the harness sends UPDATEKEY without committing;
  the page commits it only when the UPDATEKEY write succeeds (`sim_passkey_update_result` ->
  `setblePasskey`, which updates the page input + localStorage via `OAS_BLE_PASSKEY_CHANGED`)
  and shows "Passkey changed"; a rejected/timed-out UPDATEKEY write or a disconnect shows
  "Passkey not changed" and keeps the old key. A pending change with no auth reply within 3 s
  is dropped, and a second request while one is pending is ignored (same rules as `ble_loop`).
  A failure shows a persistent "Incorrect passkey" notice; edit and
  press Authenticate again. Auth waits at most 6 s (the controller firmware uses 5 s) before
  showing a timeout with retry/disconnect.
- REST writes (104 bytes) use one serialised queue with a 3 s timeout; a timeout or failure from
  an old connection is ignored (guarded by the connection generation). REST does not start the
  next write while a valve write is in flight or unacknowledged (it yields to the valve pump and
  the wait ends when the connection changes, so a lost link cannot deadlock it). Valve bitsets
  use a latest-value pump with a 1 s write timeout and one write in flight: a settle re-sends the
  latest bitset when it differs from the acknowledged one, a rejection retries the current
  bitset every 100 ms, and if the desired bitset is still unacknowledged 1 s after the first
  unacknowledged attempt the page disconnects (the manifold closes the valves on disconnect). A
  new press or release does not restart that 1 s clock, and a write that times out disconnects
  at once. The write starts synchronously so a `pagehide` release is issued
  before the disconnect. Short REST notifications (<104 bytes for cmd 18/21/22) are ignored,
  not zero-padded. Tab hide / window blur / pagehide cancel the touch and close valves
  (`sim_release_valves()`); pagehide also best-effort disconnects.
- On auth success (cmd 22 reply args[4..7]=1) it requests config (cmd 21, `setValues=0`), preset
  reports 0..4 (cmd 18) and status text (cmd 36).
- Incoming notifications are decoded in the WASM (`sim_ble_rx`) with the same field decoding
  and a fixed-size length policy for cmd 18/21/22 (the firmware has its own per-command length
  guards and accepts some shorter replies):
  - REST cmd 18 → `profilePressures[idx]`; cmd 21 → `util_configValues` (`_setValues=true` for
    the Settings loop); cmd 36 → `util_statusRequestPacket`; cmd 22 → auth result.
  - Status cmd 1 → `currentPressures[0..4]`, `statusBittset`, `AIPercentage` and
    `decodeVehicleStatus(args[16..24])` → `getVehicleStatus()`. Staleness is 1 s (same as firmware)
    and the connection state is the real GATT connection.
- Every UI command (`sendRestPacket`) is forwarded to the REST characteristic; manual valve holds
  call `setValveBit`/`unsetValveBit`, writing the 4-byte bitset on press and a cleared bitset on
  finger-up (and on leaving Manual / closing the screen). Drive stance taps send `STANCECMD`
  (cmd 41, `args[0]` stance 1 air-out / 2 cheetah / 3 axle-lift, `args[1]` on/off).
- The page has no fake-car controls and links to the test emulator at `/test/`; without Web Bluetooth
  (Safari/Firefox/iOS) a notice points to Chrome/Edge, Bluefy/WebBLE (iOS) or Lemur (Android), and the
  LVGL UI still renders offline.

## Real Settings screen (both builds)

The real `ui_scrSettings.cpp` (+ colorpicker, `option.cpp`, `radioOption.cpp`) is compiled into
the WASM. The Drive gear opens it; its Back pill returns to Drive. Back and the section dropdown
share one top row (Back = left third, dropdown = right two thirds), using the same
`settingsTopRowGeometry()` numbers in `ui.cpp` (firmware), `harness.cpp` (WASM) and
`ui_scrSettings.cpp`, in landscape and portrait. Opening Settings calls `closeValves()` (same
as `ui.cpp`), closing any held manual solenoid. Sections: Status, Game Controller, Basic
settings (maintain height / rise on start / safety mode / key fob / AI data), Levelling Mode,
Auxillary Output, Units, Screen Settings (dim, preset buttons, theme presets and custom color
picker), Config (bag max, passkey, shutoff, compressor on/off PSI, sensor rating, bag stretch,
crank offset, RF buttons), Wifi / Update.

- **Live behaviour via cmd 21**: every config toggle/slider/text field edits
  `util_configValues` and sends `GETCONFIGVALUES` with `args[15]=1`; the device echo updates the
  controls. Preset reports and status text use cmd 18 / 36. All pages and the confirm msgbox
  (e.g. sensor-mode change, reboot) are the firmware code.
- **Fake manifold in `dist/index.html`**: answers auth (cmd 22), config read/save (cmd 21),
  preset reports (cmd 18), status text (cmd 36), compressor/aux control, stances, air-up/save;
  editing a switch in Settings updates the fake config and round-trips through cmd 21. Stances
  need height-sensor mode and maintain-pressure on and safety mode off, like `heightHoldEnabled()`
  (the default fake config sets the first two); UPDATEKEY is accepted only within 10 s of a
  successful WAITING auth, like the manifold.
- **Emulated/stubbed hardware-only bits** (no ESP32 in the browser): Wi-Fi scan returns no
  networks ("No networks found!") and Wi-Fi/OTA update only sends `STARTWEB`; Reboot/Turn Off
  send cmd 12/25 and show the firmware toast; screen dim/brightness/orientation are stored
  preferences only (the canvas stays 480×320 landscape); battery voltage is a fixed stub; custom
  car USB upload/clear are no-ops; auto-rotate/wake-on-movement are hidden (no IMU); controller
  preferences (units, passkey, theme colours, preset count) are in-memory statics, not persisted
  to NVS. The Bluetooth Passkey field calls `requestPasskeyChange()`: `AUTHPACKET` WAITING with
  the current key, then UPDATEKEY (cmd 22) with the new key only after a SUCCESS reply (FAIL
  shows "Passkey not changed" and keeps the old key); the fake manifold commits at once with the
  same dialogs, while in the live page the commit only happens after the UPDATEKEY write
  succeeds and also updates the browser's passkey input + localStorage
  (`OAS_BLE_PASSKEY_CHANGED`); the test emulator has no connect input to sync.
- The toast is HTML (LVGL has no toast); `SIM.advance(ms)` pumps simulated time. Text fields use
  LVGL's on-screen keyboard; sliders use the real slider event handler.

## State / test API

`SIM.state()` returns a JSON snapshot: transport (`fake`/`live`), linked, ble, auth (0 waiting /
1 success / 2 fail), gear, mph, stance, preset, screen (`drive`/`manual`/`settings`), lastAirup,
lastSave, valves, preset pressures, config values and status text. `SIM.touch(x,y,pressed)` /
`SIM.press` / `SIM.release` / `SIM.advance(ms)` drive the canvas and simulated clock.
The WASM exports `sim_init`, `sim_tick`, `sim_touch`, `sim_set_mode(live)`,
`sim_set_ble_connected`, `sim_ble_rx_buf`, `sim_ble_rx(kind, ptr, len)` (kind 0 REST, 1 status),
`sim_set_passkey`, `sim_request_passkey_change`, `sim_passkey_update_result`, `sim_open_settings`
plus the fake-car setters (`sim_set_linked`, `sim_set_can`, `sim_set_gear`, `sim_set_speed`,
`sim_set_preset`) used only by the test emulator. The live shell implements
`window.OAS_BLE_SEND(kind, bytes)` (kind 0 REST packet, kind 1 valve bitset).

## What is real vs shimmed

- **Real, compiled unchanged**: the UI screens/components above, `drive_mode.cpp`,
  `ESP32_SHARED_LIBS/src/BTOas.cpp` with the real `BTOas.h` packet classes/enums and 104-byte
  wire layout, and the real `utils/util.h`, `ui/components/Scr.h`, `option.h`, `radioOption.h`
  declarations (only the LVGL-facing implementations live in `harness.cpp`).
- **Minimal HAL shims in `src/shim/`**: `Arduino.h` (no-op `Serial`/`HEX` for
  `BTOasPacket::dump()`), `bt/ble.h`, `NimBLEDevice.h`, `directdownload.h`, `device_lib_exports.h`,
  `ui/ui.h`, `navbar.h`/`statusbar.h`, `alert.h`, `touch_lib.h`, `waveshare/*`, `Preferences.h`/`SPIFFS.h`.
- **`src/harness.cpp`**: LVGL port, fake car/manifold, live transport bridge and notification
  decoder, controller preference emulation, `Scr` base class, `Option` keyboard/slider handlers.
- **Fake car**: presets 0 = air out (manifold internal only), 1 = Low, 2 = Medium, 3 = High,
  4 = spare; heights 35/50/66 %, stances from the real `stance_logic.h`, manual valve bits,
  CAN-bridge and link toggles. The drive screen's keys only ever load/save profile 1/2/3.
