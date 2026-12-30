#!/usr/bin/env bash
# Regression tests for the DualCAN audit fixes P2-13, P2-14, P2-30.
# NEW runner: the frozen run_tests.sh / run_audit6f_tests.sh are untouched.
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/dualcan_audit9a_tests"
gcc -std=c11 -Wall -Wextra -Werror -O1 \
    -I../src -I../../ESP32_SHARED_LIBS/src \
    ../src/signal_decode.c ../src/dbc_parser.c ../src/car_profile.c test_audit9a.c \
    -lm -o "$OUT"
"$OUT"
