#!/usr/bin/env bash
# Host tests for the manifold's height-hold logic and height-mode valve response guard
# (plain g++, no PlatformIO/Arduino needed).
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/oasman_height_hold_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    ../src/heightHoldLogic.cpp test_height_hold.cpp \
    -lm -o "$OUT"
"$OUT"

OUT2="${TMPDIR:-/tmp}/oasman_valve_guard_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    test_valve_guard.cpp \
    -lm -o "$OUT2"
"$OUT2"

OUT3="${TMPDIR:-/tmp}/oasman_vehicle_signals_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I stubs -I ../src -I ../../ESP32_SHARED_LIBS/src \
    ../src/vehicleSignals.cpp test_vehicle_signals.cpp \
    -lm -o "$OUT3"
"$OUT3"

OUT4="${TMPDIR:-/tmp}/oasman_in_use_logic_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I ../src -I ../../ESP32_SHARED_LIBS/src \
    test_in_use_logic.cpp \
    -lm -o "$OUT4"
"$OUT4"

OUT5="${TMPDIR:-/tmp}/oasman_profile_index_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I ../src \
    test_profile_index.cpp \
    -lm -o "$OUT5"
"$OUT5"

OUT6="${TMPDIR:-/tmp}/oasman_vehicle_status_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I ../../ESP32_SHARED_LIBS/src \
    test_vehicle_status.cpp \
    -lm -o "$OUT6"
"$OUT6"

OUT7="${TMPDIR:-/tmp}/oasman_stance_logic_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    test_stance_logic.cpp \
    -lm -o "$OUT7"
"$OUT7"

OUT8="${TMPDIR:-/tmp}/oasman_web_controller_compat_tests"
# -Wno-sign-compare: BTOas.cpp is upstream firmware code; keep -Werror for the test itself.
g++ -std=c++17 -Wall -Wextra -Werror -Wno-sign-compare -O1 \
    -I stubs_bt -I ../../ESP32_SHARED_LIBS/src -I ../src -I ../src/components \
    ../../ESP32_SHARED_LIBS/src/BTOas.cpp test_web_controller_compat.cpp \
    -lm -o "$OUT8"
"$OUT8"

OUT9="${TMPDIR:-/tmp}/oasman_motion_interlock_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I ../../ESP32_SHARED_LIBS/src \
    test_motion_interlock.cpp \
    -lm -o "$OUT9"
"$OUT9"

OUT10="${TMPDIR:-/tmp}/oasman_auth_throttle_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I ../src \
    test_auth_throttle.cpp \
    -lm -o "$OUT10"
"$OUT10"
