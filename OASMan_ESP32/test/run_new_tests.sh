#!/usr/bin/env bash
# New host tests added alongside the safety/docs audit. Existing run_tests.sh is frozen.
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/oasman_compressor_freeze_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    test_compressor_freeze.cpp \
    -lm -o "$OUT"
"$OUT"

OUT2="${TMPDIR:-/tmp}/oasman_ebrake_debounce_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    test_ebrake_debounce.cpp \
    -lm -o "$OUT2"
"$OUT2"
