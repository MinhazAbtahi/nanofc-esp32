# Licensing and provenance

## This project

All source code, documentation and tests in this repository are original work,
released under the MIT License (see [LICENSE](LICENSE)). No third-party
firmware source code is included.

## Compatibility information

To work as a drop-in replacement on the target ESP32-C3 board, NanoFC-ESP32
matches some functional facts of the board's stock firmware:

- hardware pin assignments (motors, I2C, sensors),
- default tuning values (PID gains, filter constants, limits),
- the HTTP endpoint names and telemetry/parameter field names.

These are interface and configuration facts needed for interoperability. They
are marked `[compat]` in [SPEC.md](SPEC.md); everything marked `[ours]` is this
project's own design.

## Dependencies in compiled firmware

The source tree has no third-party code, but compiled firmware links:

- [Arduino-ESP32 core](https://github.com/espressif/arduino-esp32) — LGPL-2.1
- [ESP-IDF](https://github.com/espressif/esp-idf) — Apache-2.0

If you distribute compiled `.bin` images, follow those licences (for example,
keep their notices and point users to the corresponding source).

## Trademarks

NanoFC-ESP32 is an independent project and is not affiliated with or endorsed
by the manufacturer of any board it runs on.
