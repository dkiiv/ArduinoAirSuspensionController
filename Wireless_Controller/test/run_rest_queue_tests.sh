#!/usr/bin/env bash
# Host tests for the REST packet FIFO ring.
set -euo pipefail
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/oasman_rest_queue_tests"
g++ -std=c++17 -Wall -Wextra -Werror -O1 \
    test_rest_queue.cpp \
    -o "$OUT"
"$OUT"
