#!/usr/bin/env bash
# Host tests for the manifold's height-hold logic (plain g++, no PlatformIO/Arduino needed).
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/oasman_height_hold_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    ../src/heightHoldLogic.cpp test_height_hold.cpp \
    -lm -o "$OUT"
"$OUT"
