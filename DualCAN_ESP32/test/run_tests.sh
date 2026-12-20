#!/usr/bin/env bash
# Host unit tests for the DualCAN bridge decode core (no ESP-IDF needed).
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/dualcan_bridge_tests"
gcc -std=c11 -Wall -Wextra -Werror -O1 \
    -I../src -I../../ESP32_SHARED_LIBS/src \
    ../src/signal_decode.c ../src/dbc_parser.c ../src/car_profile.c ../src/vehicle_state.c test_vehicle_state.c \
    -lm -o "$OUT"
"$OUT"
