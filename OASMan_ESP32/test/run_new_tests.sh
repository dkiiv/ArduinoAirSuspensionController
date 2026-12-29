#!/usr/bin/env bash
# New host tests added alongside the safety/auth audit. Existing run_tests.sh is frozen.
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/oasman_audit6f_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    -I ../src -I ../../ESP32_SHARED_LIBS/src \
    test_audit6f.cpp \
    -lm -o "$OUT"
"$OUT"
