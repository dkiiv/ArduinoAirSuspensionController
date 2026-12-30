#!/usr/bin/env bash
# New host tests for audit-9a fixes (P2-9 twist adoption during stance, P2-29 stale-source reports).
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/oasman_audit9a_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I stubs -I ../src -I ../../ESP32_SHARED_LIBS/src \
    ../src/heightHoldLogic.cpp ../src/vehicleSignals.cpp test_audit9a.cpp \
    -lm -o "$OUT"
"$OUT"
