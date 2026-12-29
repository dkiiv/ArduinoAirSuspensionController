#!/usr/bin/env bash
# Build the controller web-sim: the real LVGL drive/manual UI + fonts + drive_mode.cpp compiled
# with Emscripten against a stub ESP32/BLE HAL and a fake car, then inlined into one HTML file.
#
#   ./build.sh          -> dist/sim.js, dist/index.html
#   CLEAN=1 ./build.sh  -> wipe build/ first
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
WC="$ROOT/Wireless_Controller"
LVGL="$WC/.pio/libdeps/controller_ws3p5_release/lvgl"
BUILD="$HERE/build"
OBJ="$BUILD/obj"
DIST="$HERE/dist"
JOBS="${JOBS:-$(sysctl -n hw.ncpu 2>/dev/null || echo 4)}"
PY="${PYTHON:-python3}"

if [ "${CLEAN:-0}" = "1" ]; then rm -rf "$BUILD"; fi
mkdir -p "$OBJ" "$DIST"

# --- toolchain -------------------------------------------------------------
if ! command -v emcc >/dev/null 2>&1; then
  # emsdk's own python needs a modern interpreter; the system python3 on macOS is too old.
  export PATH="$HOME/.hermes/tools/python-3.14.9+20261021-darwin-arm64/bin:$PATH"
  if [ -f "$HOME/emsdk/emsdk_env.sh" ]; then
    # shellcheck disable=SC1090
    source "$HOME/emsdk/emsdk_env.sh" >/dev/null 2>&1 || true
  fi
fi
command -v emcc >/dev/null 2>&1 || { echo "emcc not found (install emsdk to ~/emsdk)" >&2; exit 1; }

if [ ! -d "$LVGL/src" ]; then
  echo "LVGL 9.4 not found at $LVGL" >&2
  echo "run once: (cd $WC && pio run -e controller_ws3p5_release)" >&2
  exit 1
fi

# --- flags -----------------------------------------------------------------
INCS=(
  "-I$HERE/src/shim"                  # shadows the ESP32/BLE/Arduino headers (searched first)
  "-I$WC/src"                         # real ui.hpp / drive_mode.h / screens
  "-I$ROOT/ESP32_SHARED_LIBS/src"     # real user_defines.h, VehicleStatus.h, CanBridgeProtocol.h
  "-I$ROOT/OASMan_ESP32/src/components" # real stance_logic.h
  "-I$LVGL"
  "-I$LVGL/src"
  "-I$WC/include"                     # real lv_conf.h
)
DEFS=(
  -DLV_CONF_INCLUDE_SIMPLE
  -DLV_COLOR_DEPTH=16
  -DLV_COLOR_16_SWAP=0
  -DPROJECT_IS_CONTROLLER
  -DENABLE_DRIVE_UI=1
  -DOFFICIAL_RELEASE  # the release firmware build: lv_conf drops the sysmon FPS overlay
)
COMMON_FLAGS="${DEFS[*]} ${INCS[*]}"
CFLAGS_C="-O2 -std=gnu11 -w"
CXXFLAGS_CXX="-O2 -std=gnu++17 -fno-exceptions -fno-rtti -w"

# --- sources ---------------------------------------------------------------
# LVGL core for the software renderer + default theme + label/obj widgets + montserrat fonts.
# Excluded: host drivers, other accelerators, language bindings, libs, demos.
LVGL_SRC=()
while IFS= read -r f; do LVGL_SRC+=("$f"); done < <(
  find "$LVGL/src" -name '*.c' | LC_ALL=C sort | grep -Ev \
    '/drivers/|/debugging/(monkey|test|vg_lite_tvg)/|/draw/(dma2d|espressif|eve|nanovg|nema_gfx|nxp|opengles|renesas|sifli|sdl|vg_lite)/|/draw/sw/blend/(arm2d|neon|riscv_v|sve2)/|/font/(freetype|tiny_ttf)/|/widgets/(ffmpeg|gstreamer|lottie)/|/stdlib/(clib|micropython|rtthread|uefi)/|/others/file_explorer/|/themes/(mono|simple)/'
)

REAL_SRC=(
  "$WC/src/ui/screens/ui_scrDrive.cpp"
  "$WC/src/ui/screens/ui_scrManual.cpp"
  "$WC/src/ui/screens/ui_scrSettings.cpp"
  "$WC/src/ui/screens/ui_scrSettings_colorpicker.cpp"
  "$WC/src/ui/components/option.cpp"
  "$WC/src/ui/components/radioOption.cpp"
  "$WC/src/drive/drive_mode.cpp"
  "$WC/src/ui/fonts/font_mont_30.c"
  "$WC/src/ui/fonts/font_mont_20.c"
  "$WC/src/ui/fonts/font_mont_18.c"
  "$WC/src/ui/fonts/font_mont_16.c"
  "$HERE/src/harness.cpp"
)

echo "LVGL sources: ${#LVGL_SRC[@]}  real UI sources: ${#REAL_SRC[@]}  jobs: $JOBS"

compile_one() {
  local f="$1" is_c="$2" ck o
  ck="$(printf '%s' "$f" | md5 -q 2>/dev/null || printf '%s' "$f" | md5sum | cut -d' ' -f1)"
  o="$OBJ/$ck.o"
  if [ -f "$o" ] && [ "$o" -nt "$f" ] && [ "${FORCE:-0}" != "1" ]; then return 0; fi
  if [ "$is_c" = "c" ]; then
    # shellcheck disable=SC2086
    emcc $CFLAGS_C $COMMON_FLAGS -c "$f" -o "$o"
  else
    # shellcheck disable=SC2086
    em++ $CXXFLAGS_CXX $COMMON_FLAGS -c "$f" -o "$o"
  fi
}
export -f compile_one
export OBJ COMMON_FLAGS CFLAGS_C CXXFLAGS_CXX
export FORCE="${FORCE:-0}"

: > "$BUILD/sources.txt"
for f in "${LVGL_SRC[@]}"; do printf 'c %s\n' "$f" >> "$BUILD/sources.txt"; done
printf 'cxx %s\ncxx %s\ncxx %s\ncxx %s\ncxx %s\ncxx %s\ncxx %s\nc %s\nc %s\nc %s\nc %s\ncxx %s\n' \
  "$WC/src/ui/screens/ui_scrDrive.cpp" "$WC/src/ui/screens/ui_scrManual.cpp" \
  "$WC/src/ui/screens/ui_scrSettings.cpp" "$WC/src/ui/screens/ui_scrSettings_colorpicker.cpp" \
  "$WC/src/ui/components/option.cpp" "$WC/src/ui/components/radioOption.cpp" \
  "$WC/src/drive/drive_mode.cpp" \
  "$WC/src/ui/fonts/font_mont_30.c" "$WC/src/ui/fonts/font_mont_20.c" "$WC/src/ui/fonts/font_mont_18.c" \
  "$WC/src/ui/fonts/font_mont_16.c" "$HERE/src/harness.cpp" >> "$BUILD/sources.txt"

# Compile in parallel; each line is "<lang> <path>" (no spaces in these paths).
xargs -P "$JOBS" -n 2 bash -c 'compile_one "$1" "$0"' < "$BUILD/sources.txt"

# --- link ------------------------------------------------------------------
EXPORTS="_sim_init,_sim_tick,_sim_touch,_sim_set_linked,_sim_set_can,_sim_set_gear,_sim_set_speed,_sim_set_preset,_sim_fb_ptr,_sim_frame_gen,_sim_settings_count,_sim_toast_text,_sim_toast_ms,_sim_state_json,_sim_set_mode,_sim_set_ble_connected,_sim_ble_rx,_sim_ble_rx_buf,_sim_release_valves,_sim_get_passkey,_sim_set_landscape,_sim_landscape"
echo "linking dist/sim.js"
em++ -O2 "$OBJ"/*.o -o "$DIST/sim.js" \
  -sMODULARIZE=1 -sEXPORT_NAME=createSim -sSINGLE_FILE=1 -sENVIRONMENT=web \
  -sALLOW_MEMORY_GROWTH=1 -sINITIAL_MEMORY=33554432 -sSTACK_SIZE=1048576 \
  -sFILESYSTEM=0 \
  -sEXPORTED_FUNCTIONS="$EXPORTS" \
  -sEXPORTED_RUNTIME_METHODS=UTF8ToString,HEAPU8

# --- single-file HTML ------------------------------------------------------
echo "inlining into dist/index.html"
"$PY" - "$HERE/src/shell.html" "$DIST/sim.js" "$DIST/index.html" <<'EOF'
import sys, pathlib
shell = pathlib.Path(sys.argv[1]).read_text()
sim = pathlib.Path(sys.argv[2]).read_text()
sim = sim.replace('</script', '<\\/script')
pathlib.Path(sys.argv[3]).write_text(shell.replace('/*__SIM_JS__*/', sim))
EOF

# --- live Web Bluetooth page (same WASM, different shell) -------------------
if [ -f "$HERE/src/live.html" ]; then
  echo "inlining into dist/live.html"
  "$PY" - "$HERE/src/live.html" "$DIST/sim.js" "$DIST/live.html" <<'EOF'
import sys, pathlib
shell = pathlib.Path(sys.argv[1]).read_text()
sim = pathlib.Path(sys.argv[2]).read_text()
sim = sim.replace('</script', '<\\/script')
pathlib.Path(sys.argv[3]).write_text(shell.replace('/*__SIM_JS__*/', sim))
EOF
fi

# --- refresh the committed docs copy so it cannot go stale ------------------
DOCS_COPY="$ROOT/docs/controller-ui/index.html"
mkdir -p "$(dirname "$DOCS_COPY")"
cp -f "$DIST/index.html" "$DOCS_COPY"
echo "refreshed docs copy: $DOCS_COPY"

ls -lh "$DIST/sim.js" "$DIST/index.html" "$DIST/live.html" 2>/dev/null | awk '{print $5, $9}'
echo "open: file://$DIST/index.html  file://$DIST/live.html"
