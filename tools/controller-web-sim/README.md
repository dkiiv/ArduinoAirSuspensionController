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
  the input pre-filled `202778` (this branch's `BLE_PASSKEY`; editable, 4-8 digits validated,
  remembered in `localStorage` as `oasman_passkey`). Changing "Bluetooth Passkey" in the LVGL
  Settings screen updates the page input + localStorage via `OAS_BLE_PASSKEY_CHANGED`. A failure
  shows a persistent "Incorrect passkey" notice; edit and press Authenticate again. Auth waits
  at most 6 s (same as the upstream firmware) before showing a timeout with retry/disconnect.
- Writes have a 3 s timeout; REST writes (104 bytes) use one serialised queue and valve bitsets
  use a separate immediate queue so a release is never stuck behind a hung REST write. Short
  REST notifications (<104 bytes for cmd 18/21/22) are ignored, not zero-padded. Tab hide /
  window blur / pagehide cancel the touch and close valves (`sim_release_valves()`); pagehide
  also best-effort disconnects.
- On auth success (cmd 22 reply args[4..7]=1) it requests config (cmd 21, `setValues=0`), preset
  reports 0..4 (cmd 18) and status text (cmd 36).
- Incoming notifications are decoded in the WASM (`sim_ble_rx`) exactly like the firmware's
  `Wireless_Controller/src/bt/ble.cpp`:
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
`ui_scrSettings.cpp`, in landscape and portrait. Sections: Status, Game Controller, Basic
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
  editing a switch in Settings updates the fake config and round-trips through cmd 21.
- **Emulated/stubbed hardware-only bits** (no ESP32 in the browser): Wi-Fi scan returns no
  networks ("No networks found!") and Wi-Fi/OTA update only sends `STARTWEB`; Reboot/Turn Off
  send cmd 12/25 and show the firmware toast; screen dim/brightness/orientation are stored
  preferences only (the canvas stays 480×320 landscape); battery voltage is a fixed stub; custom
  car USB upload/clear are no-ops; auto-rotate/wake-on-movement are hidden (no IMU); controller
  preferences (units, passkey, theme colours, preset count) are in-memory statics, not persisted
  to NVS. The Bluetooth Passkey field sends `AUTHPACKET` with `UPDATEKEY` (cmd 22) as the
  firmware does; in the live page it also updates the browser's passkey input + localStorage
  (`OAS_BLE_PASSKEY_CHANGED`), while the test emulator has no connect input to sync.
- The toast is HTML (LVGL has no toast); `SIM.advance(ms)` pumps simulated time. Text fields use
  LVGL's on-screen keyboard; sliders use the real slider event handler.

## State / test API

`SIM.state()` returns a JSON snapshot: transport (`fake`/`live`), linked, ble, auth (0 waiting /
1 success / 2 fail), gear, mph, stance, preset, screen (`drive`/`manual`/`settings`), lastAirup,
lastSave, valves, preset pressures, config values and status text. `SIM.touch(x,y,pressed)` /
`SIM.press` / `SIM.release` / `SIM.advance(ms)` drive the canvas and simulated clock.
The WASM exports `sim_init`, `sim_tick`, `sim_touch`, `sim_set_mode(live)`,
`sim_set_ble_connected`, `sim_ble_rx_buf`, `sim_ble_rx(kind, ptr, len)` (kind 0 REST, 1 status)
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
