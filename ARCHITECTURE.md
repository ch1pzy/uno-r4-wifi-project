# Table Tennis Robot Firmware Architecture

**Target Board:** Arduino UNO R4 WiFi (`R7FA4M1AB3CFM` ARM Cortex-M4F @ `48 MHz`, `PCLKB = 24 MHz`)  
**Memory Budget:** `256 KiB` Code Flash (`240 KiB` usable from `0x4000`), `32 KiB` SRAM, `8 KiB` Data Flash (`8 × 1 KiB` erase blocks at `0x40100000`).  
**Coding Standard:** Deterministic zero-heap embedded C++17 (`-fno-exceptions -fno-rtti -Wall -Wextra -Werror -Wshadow -Wconversion -Waggregate-return`). See [.agents/rules/cpp-embedded.md](.agents/rules/cpp-embedded.md) and [AGENTS.md](AGENTS.md).

---

## 1. Repository Layout

| Path | Responsibility | Arduino Dependency |
| :--- | :--- | :---: |
| `include/board_config.h` | Single source of truth for GPIO pinout, I2C addresses, PCA9685 channels, safety clamps, calibrated axis defaults, NVIC priorities, `ENABLE_EXT_ESTOP_PIN`, and `static_assert` invariants. | None |
| `lib/tt_core/` | Portable pure C++17 core logic (`tt_types`, `SpscRingBuffer`, `hal_interfaces`, `CommandBus`, `EncoderDecoder`, `StepperPulseGenerator`, `OpticalTriggerFilter`, `SafetySupervisor`, `pca9685_math`, `I2cHealthTracker`, `ServoAxis`, `EscController`, `crc32`, `ConfigSchema`/`ConfigStore`, `LogRingBuffer`, `CliParser`, `ShotKinematics`, `FeederFsm`, `DrillCatalog`, `DrillSequencer`, `LcdShadowBuffer`, `MenuController`, `RobotApp`). | None |
| `src/` | Renesas RA4M1 hardware drivers (`src/hal/`: `critical_section`, `port_io`, `FspTimerService`, `OpticalIrq`, `SafetyWdt`, `I2cBusGuard`, `Pca9685Driver`, `Pcf8574Lcd`, `DataFlashStore`, `SerialCli`) and composition root (`src/main.cpp`). Legacy `My-TT-Robot-v3.cpp` & `Sweeper.*` remain on disk untouched but excluded via `build_src_filter`. | Yes |
| `test/` | Native host Unity unit tests (`test_tt_core/`, `test_stage1_core/`, `test_stage2_actuators/`, `test_stage3_storage_cli/`, `test_stage4_kinematics/`, `test_stage5_drill/`, `test_stage6_ui_app/`) validating `lib/tt_core/` and `include/board_config.h` via `pio test -e native`. | None |

---

## 2. Locked Hardware Pinout & PCA9685 Map

### UNO R4 WiFi GPIO Allocation

| MCU Pin | Port / Capability | Signal | Mode / Safety Notes |
| :--- | :--- | :--- | :--- |
| `A4 (D18)` / `A5 (D19)` | `P101` / `P100` (`IIC1`) | `I2C SDA` / `SCL` | `100 kHz` Standard Mode; shared PCA9685 (`0x40`) + 16×2 LCD PCF8574 (`0x24`); `4.7 kΩ` pull-ups. |
| `D4` | `P106` | `PCA9685 /OE` | Output, active-LOW. **External `10 kΩ` pull-up to `5 V`** holds all PWM channels Hi-Z during reset/WDT/fault. |
| `D5` | `P107` | `A4988 /EN` | Output, active-LOW. **External `10 kΩ` pull-up to `5 V`** keeps agitator coils off when idle/faulted. |
| `D6` | `P111` | `A4988 STEP` | Output, toggled directly via `R_PORT1->PCNTR3` in `4 kHz` `FspTimer` ISR (`1/16` microstep). |
| `D7` | `P112` | `A4988 DIR` | Output, constant agitator direction (configurable invert bit in Data Flash). |
| `D8` | `P304` (`IRQ9`) | `IR_BREAK_BEAM` | Input (`INPUT_PULLUP`), NPN open-collector, `R_ICU` digital filter enabled. Recommended ext `4.7 kΩ` pull-up to `5 V`. |
| `D9` / `D10` | `P303` / `P103` | `ENC_A` / `ENC_B` | Input (`INPUT_PULLUP`), sampled at `1 kHz` inside `FspTimer` ISR (no external IRQ on `D9/D10`). |
| `D11` | `P411` | `ENC_SW` | Input (`INPUT_PULLUP`), `1 kHz` debounced: short press = select, `800 ms` = back, **`1500 ms` = global Soft E-Stop**. |
| `D2` | `P104` (`IRQ1`) | `EXT_ESTOP` | Optional hardware E-Stop input (active-LOW, `INPUT_PULLUP`). |
| `D12`, `D13` | `P410`, `P102` | **Unassigned** | Deliberately freed to avoid `D13` (`LED_BUILTIN`) bootloader PWM hazard on ESCs. |

### PCA9685 Channels (`0x40`, `50 Hz`)

| Channel | Actuator | Calibrated Defaults (`µs`) | Geometric / Control Range |
| :---: | :--- | :--- | :--- |
| `0` | Top BLHeli 3D ESC | `1040 / 1500 / 1968` | Deadband `1470–1530 µs`; `2000 ms` neutral arm dwell. |
| `1` | Bottom BLHeli 3D ESC | `1040 / 1500 / 1968` | Phase-swapped hardware so `> 1500 µs` propels forward on both. |
| `2` | Horizontal Pan Servo | `1000 / 1475 / 1875` | `0.0°..45.0°` (`22.5°` center = table midline). |
| `3` | Vertical Tilt Servo | `1291 / 1512 / 1807` | `0.0°..42.0°` mechanical linkage span. |
| `4` | Head Roll / Spin Servo | `1000 / 1480 / 1969` | `-90.0°..+90.0°` (`0.0°` upright; differential wheels handle all 9 spins). |
| `5` | Ball Feeder (`HS-5955TG`) | `1000 / 1500 / 2000` | `0.0°..180.0°`; default `minDwellMs = 250 ms`, `maxDwellMs = 75 ms`. |

### Power & Sensor Safety Notes
- **ESC 3-pin middle (`+5 V`) wire:** De-pin/isolate red `+5 V` wires if ESCs contain internal BECs so they never fight the `10 A SBEC` powering the PCA9685 `V+` rail.
- **Rail decoupling:** Fit a `1000 µF` low-ESR electrolytic capacitor across the PCA9685 `V+` terminal block to absorb `HS-5955TG` reversal transients (`~4.5 A` peak) and protect the RA4M1 from brownouts.
- **Optical IR placement:** Mount the `2 ms`-response NPN break-beam **pre-wheel (just past the upper launch-tube retainer, before the launch wheels)** where balls transit in `25–130 ms` rather than at the muzzle (`1.0–1.3 ms` at `30–40 m/s`).

---

## 3. Concurrency, Execution Model & CommandBus

- **Architecture:** Bare-metal cooperative superloop + two minimal hardware ISRs (no RTOS RAM overhead):
  1. **`IRQ9` (`D8` Optical, NVIC prio `6`):** Captures `micros()`, filters `< 400 µs` glitches, applies `150 ms` lockout, pushes `OpticalShotEvent` into a lock-free `SpscRingBuffer`.
  2. **`FspTimer` (`4 kHz` / `250 µs`, NVIC prio `8`):** Advances A4988 `STEP_PIN` via atomic `R_PORT1->PCNTR3` register writes and decimates `÷4` (`1 kHz`) to poll quadrature encoder `D9/D10/D11` into an `SpscRingBuffer<InputEvent, ...>`.
- **Transport-Agnostic `CommandBus` (`lib/tt_core/src/command_bus.h`):** All control producers—the `16×2` LCD menu (`UiMenu`), `115200`-baud Serial CLI (`SerialCli`), internal fault handler (`SafetySupervisor`), and future ESP32-S3 WiFi/BLE bridge (`RemoteApp`)—emit compact `Command` records (`<= 16 B`, trivially copyable) consumed deterministically by the foreground FSM.
- **Watchdog:** Hardware RA4M1 `WDT` (`2000 ms`) refreshed once per completed superloop pass only when ISR heartbeat advances.

---

## 4. Pipelined Feeder Choreography & Persistence

1. **`PUSH_STROKE (Min -> Max)`:** Pushes the ~10-ball launch-tube stack up until pre-wheel `IRQ9` triggers, then waits `launchClearanceMs` (`50 ms`).
2. **`RETRACT_AND_SLEW` (Overlapped):** Retracts feeder `Max -> Min` and holds `minDwellMs` (`250 ms`) concurrently while slewing Pan/Tilt/Roll and spooling/reversing the 3D ESCs for the next shot.
3. **Jam / Empty Fault:** `3` consecutive strokes without `IRQ9` confirmation transition to `FaultCode::JamOrEmpty`, spindown ESCs to `1500 µs` neutral, return feeder to `Min`, and raise A4988 `/EN` HIGH.
4. **Data Flash Persistence (`8 KiB`):** Direct `DataFlashBlockDevice` access using a static `1024 B` scratch buffer (never `EEPROM.h`'s heap-allocating `veeprom`). Blocks `0–1` store A/B ping-pong calibration records (`magic`, `schemaVersion`, `seqNum`, `CRC32`); Blocks `2–3` are reserved for V2 user drill sequences. Writes occur strictly in `Idle` or `Calibrating`.

---

## 5. Phased Roadmap

- **Stage 0 (Complete):** `platformio.ini` hygiene, `include/board_config.h`, `lib/tt_core/` scaffolding, native Unity tests, `ARCHITECTURE.md`, dead code cleanup.
- **Stage 1 (Complete):** Portable `EncoderDecoder`, `StepperPulseGenerator`, `OpticalTriggerFilter`, `SafetySupervisor` in `lib/tt_core/src/`; RA4M1 `src/hal/` wrappers (`critical_section`, `port_io`, `FspTimerService`, `OpticalIrq`, `SafetyWdt`); `test_stage1_core` native tests.
- **Stage 2 (Complete):** Portable `pca9685_math`, `I2cHealthTracker`, `ServoAxis`, `EscController` in `lib/tt_core/src/`; zero-heap RA4M1 `I2cBusGuard` & `Pca9685Driver` in `src/hal/`; `test_stage2_actuators` native tests.
- **Stage 3 (Complete):** Portable `crc32`, `ConfigSchema`/`ConfigStore` (A/B ping-pong + IEEE CRC32), `LogRingBuffer`, `CliParser` in `lib/tt_core/src/`; zero-heap RA4M1 `DataFlashStore` (avoids `DataFlashBlockDevice::init()` SDK bug) & non-blocking `115200`-baud `SerialCli` in `src/hal/`; `test_stage3_storage_cli` native tests.
- **Stage 4 (Complete):** Portable `ShotKinematics` (5/7-lane geometry, 9 spin modes within `±90°` roll, `ExtraHigh` topspin unlock, anti-jam guard, Magnus pitch/yaw trim LUTs) + `ShotDepth` in `lib/tt_core/src/`; `test_stage4_kinematics` exhaustive sweep tests.
- **Stage 5 (Complete):** Portable pipelined `FeederFsm` (launch-tube push/clearance/retract/dwell + open-loop fallback + jam detection), Flash `DrillCatalog` presets, and master `DrillSequencer` FSM (`Fixed`, `Random`, `TwoPoint`, `Preset`, pause/resume, dry-run) in `lib/tt_core/src/`; `test_stage5_drill` native tests.
- **Stage 6 (Complete):** Time-sliced `LcdShadowBuffer` (`<= 2` chars/tick, retry-on-error), table-driven `MenuController` with global `1.5 s` Soft E-Stop, portable `RobotApp` orchestrator, zero-heap `Pcf8574Lcd` driver, `src/main.cpp` composition root, `DataFlashStore` redundant buffer removal (`-1 KiB` SRAM), removal of all 5 legacy third-party Arduino libraries (`Adafruit PWM Servo Driver Library`, `RC_ESC`, `LcdMenu`, `LiquidCrystal_I2C`, `SimpleRotary`), and `test_stage6_ui_app` integration tests.
- **V2 Extension:** 26 Power Pong preset drills in Flash, 9 custom user sequences (Data Flash Blocks `2–3`), and ESP32-S3 WiFi/BLE `RemoteApp` transport adapter.

### Measured `uno_r4_wifi` Footprint (V1 Complete Cutover)
- **RAM:** `8,148 / 32,768 B` (`24.9%` — `24,620 B` free). Largest app symbols: `g_app` `1,936 B` (incl. `ConfigStore::blockBuf_` `1,024 B`), `g_cli` `600 B`, `g_timer` `308 B`, `g_optical` `164 B`. (`DataFlashStore` contributes `0 B` staging buffer.)
- **Flash:** `71,452 / 262,144 B` (`27.3%` — `190,692 B` free).
- **Linked Libraries:** Built-in Renesas/Arduino libraries only (`BlockDevices`, `WDT`, `Wire`) + local `tt_core`.
- **Native Tests:** `47 / 47 PASS` across 7 Unity suites (`pio test -e native`).

---

## 6. Build & Verification Commands

```powershell
# Compile target firmware (Arduino UNO R4 WiFi)
pio run -e uno_r4_wifi

# Run portable pure-C++17 unit tests on host (requires MSYS2 UCRT64 gcc/g++ on PATH)
pio test -e native
```

- `scripts/native_cxx_flags.py` appends strict C++17 flags (`-std=c++17 -Wall -Wextra -Werror -Wshadow -Wconversion -Waggregate-return -fno-exceptions -fno-rtti`) exclusively to `projenv["CXXFLAGS"]` so C test harness sources (`unity.c`, `unity_config.c`) compile cleanly.
- `[platformio] build_dir` redirects ephemeral build artifacts to `${sysenv.LOCALAPPDATA}/pio-builds/261025-153522-uno_r4_wifi` to prevent OneDrive Files-on-Demand reparse-point errors with MSYS2 binutils (`as.exe`/`ar.exe`/`ranlib.exe`).
