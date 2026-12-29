#!/usr/bin/env bash
# NEW runner for P1-2/P2-6/P2-9 BLE auth-gate regression tests (pure headers).
# Existing run_tests.sh is frozen and untouched.
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/oasman_ble_auth_gates_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I ../src \
    test_ble_auth_gates.cpp \
    -lm -o "$OUT"
"$OUT"
