## Hardware-in-the-Loop (HIL) Verification Workflow (Arduino UNO R4 WiFi)

### 1. Execution Command
- Never run `pio test` or `pio debug` interactively.
- To build, flash, and verify firmware behavior on the physical Renesas RA4M1 target, execute:
  `python scripts/run_hil.py`
- Always check the process exit code (`$LASTEXITCODE` in PowerShell):
  - `0`: Build succeeded, firmware flashed, and hardware assertions passed.
  - `1`: Compilation error, OpenOCD USB connection failure, or C++ state assertion failed.
  - `124`: Execution timed out (15s limit). Indicates an infinite loop, deadlock, or missed `onTestComplete` breakpoint.

### 2. Firmware Test Hook Requirements
- When writing or modifying testable logic, expose verification state via a deterministic, non-heap global struct (e.g., `volatile HilResult g_hilResult;`).
- Trigger test completion by calling the `extern "C" __attribute__((noinline, used)) void onTestComplete(void)` hook. Never rely on `Serial.print()` timing alone to verify state.
- Ensure `platformio.ini` retains `build_flags = -g3 -Og` so GDB can resolve struct members without compiler optimization stripping them.

### 3. Failure & Crash Triage Protocol
- **On Exit Code `1` (Assertion Failure):** Read the `[HIL FAIL]` output and GDB `backtrace` printed to stdout. Fix the logic defect and re-run `python scripts/run_hil.py`.
- **On Exit Code `124` (Timeout / Hang):** Do not blindly retry. Inspect the code path leading to `onTestComplete` for blocking `while` loops, uninitialized peripherals, or interrupt deadlocks.
- **On OpenOCD USB Error (`unable to open CMSIS-DAP`):** Stop and notify the user to check the USB-C connection or close any active VS Code debug session holding the CMSIS-DAP interface. Do not attempt to modify Windows drivers or run WSL `usbipd` commands.
