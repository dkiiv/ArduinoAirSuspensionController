# controller-web-sim

Compiles the real controller LVGL UI (`ui_scrDrive.cpp`, `ui_scrManual.cpp`, `drive_mode.cpp`,
`font_mont_30/20/18/16.c`, LVGL 9.4 + `Wireless_Controller/include/lv_conf.h`) to WebAssembly and
runs it in the browser against a fake car, so the web demo is the ESP32 UI.

## Prerequisites
- emsdk at `~/emsdk` (script sources `emsdk_env.sh`; needs a modern python3 in PATH, see `build.sh`).
- LVGL 9.4 in `Wireless_Controller/.pio/libdeps/controller_ws3p5_release/lvgl` — if missing, run
  `pio run -e controller_ws3p5_release` in `Wireless_Controller` once.

Hosted copy (auto-deployed from `dist/index.html`): <https://controller.4xavior.com>

## Build and open
    cd tools/controller-web-sim && ./build.sh        # -> dist/index.html (self-contained, no network)
    open dist/index.html                             # file:// works; canvas 480x320 shown at 2x

## What is stubbed
- ESP32/BLE HAL: `src/shim/` shadows `device_lib_exports.h`, `Arduino.h`, `BTOas.h`, `bt/ble.h`,
  `ui/ui.h`, `ui/components/Scr.h`, `utils/util.h` (status block, packets, valves, `showDialog`).
- Fake car in `src/harness.cpp`: presets 0 = air out (manifold internal only), 1 = Low,
  2 = Medium, 3 = High, 4 = spare; heights 35/50/66 %, stances from the real `stance_logic.h`,
  manual valve bits, CAN-bridge and link toggles; `sendRestPacket` plays the manifold. The drive
  screen's Low/Medium/High keys only ever load/save profiles 1/2/3; `SIM.state()` exposes
  `preset`/`presetName`, highlighted `key`, `lastAirup`/`lastSave`, and `SIM.setPreset(idx)`
  emulates another client changing the active preset.
- **Settings is a stub**: the gear button records the tap (readout `settings taps`) and toasts
  "Settings"; this build has no Settings screen. Manual is the real `ui_scrManual` screen.
- The toast is HTML (LVGL has no toast); `SIM.advance(ms)` in the console pumps simulated time.
