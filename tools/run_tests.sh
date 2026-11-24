#!/usr/bin/env bash
# Build and run the host-side unit tests with plain g++ (no toolchain downloads).
set -e
cd "$(dirname "$0")/.."

OUT="${TMPDIR:-/tmp}/nanofc_esp32_tests"
# test/stubs provides minimal Arduino.h / freertos headers so the comms layer
# (link.h, telemetry.h, state.h) compiles on the host.
g++ -std=gnu++17 -O2 -Wall -Wextra -Isrc -Itest/stubs \
    test/*.cpp \
    src/storage/params.cpp \
    -o "$OUT"

"$OUT"
