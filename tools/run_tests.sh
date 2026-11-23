#!/usr/bin/env bash
# Build and run the host-side unit tests with plain g++ (no toolchain downloads).
set -e
cd "$(dirname "$0")/.."

OUT="${TMPDIR:-/tmp}/nanofc_esp32_tests"
g++ -std=gnu++17 -O2 -Wall -Wextra -Isrc \
    test/*.cpp \
    src/storage/params.cpp \
    -o "$OUT"

"$OUT"
