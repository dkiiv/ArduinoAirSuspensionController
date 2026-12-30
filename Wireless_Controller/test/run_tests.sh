#!/usr/bin/env bash
# Host tests for the touchscreen's driving-mode rules
# (plain g++, no PlatformIO/Arduino needed).
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/oasman_drive_mode_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    ../src/drive/drive_mode.cpp test_drive_mode.cpp \
    -lm -o "$OUT"
"$OUT"

OUT2="${TMPDIR:-/tmp}/oasman_preset_map_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    test_preset_map.cpp \
    -lm -o "$OUT2"
"$OUT2"

OUT3="${TMPDIR:-/tmp}/oasman_ui_motion_interlock_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I ../../ESP32_SHARED_LIBS/src \
    test_motion_interlock.cpp \
    -lm -o "$OUT3"
"$OUT3"

OUT4="${TMPDIR:-/tmp}/oasman_ble_notify_guard_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I ../src \
    test_ble_notify_guards.cpp \
    -lm -o "$OUT4"
"$OUT4"
