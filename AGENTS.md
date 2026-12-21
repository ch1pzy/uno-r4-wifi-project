# Project Agent & Verification Workflow

## Architecture & Portability
- Separate pure logic (parsers, state machines, PID/filters, ring buffers) into `lib/` using standard C++17 with **zero Arduino.h dependencies** so it can run on host native unit tests.
- Keep hardware-specific HAL code (GPIO, I2C, SPI, UART) isolated in `src/` or dedicated driver wrappers.

## Build & Verification Commands (PlatformIO CLI)
Before completing any task, verify your changes using the terminal:
1. **Run Native Unit Tests (Fast, No Hardware Required):**
   `pio test -e native`
2. **Compile Firmware for Target Board(s):**
   `pio run` (or `pio run -e uno_r4_minima` / `pio run -e esp32dev`)
3. **Check Static Memory Usage:**
   Inspect the RAM/Flash summary at the end of `pio run`. Flag any static RAM increase > 1 KB on 32 KiB targets.

## Hands-Free Hardware Testing (MCP & Serial)
- When an **Arduino MCP server** or serial monitor tool is connected:
  1. Flash firmware via `pio run -t upload`.
  2. Open the serial port at the baud rate defined in `platformio.ini` (`monitor_speed`).
  3. Capture boot logs and `[TEST_PASS]` / `[TEST_FAIL]` assertions for 5–10 seconds to verify runtime behavior before reporting success.
- Format all firmware debug logs consistently (`[TAG] message`) so automated test parsers can read them cleanly.
