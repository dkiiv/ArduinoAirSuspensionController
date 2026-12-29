#!/usr/bin/env bash
# Regression tests for the 6f97a495 DualCAN audit fixes (P1-1, P2-1..P2-4).
# NEW runner: the frozen run_tests.sh / test_vehicle_state.c are untouched.
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/dualcan_audit6f_tests"
gcc -std=c11 -Wall -Wextra -Werror -O1 \
    -I../src -I../../ESP32_SHARED_LIBS/src \
    ../src/signal_decode.c ../src/dbc_parser.c ../src/car_profile.c ../src/vehicle_state.c test_audit6f.c \
    -lm -o "$OUT"
"$OUT"
