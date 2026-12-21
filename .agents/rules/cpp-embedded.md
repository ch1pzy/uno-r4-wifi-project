---
trigger: glob
globs: "*.ino, *.cpp, *.c, *.hpp, *.h, *.cc, *.hh"
description: "Deterministic embedded C++17 guidelines for Arduino, PlatformIO, AVR, Renesas, and ESP32."
---

# Embedded C++17 Coding Standards

## Target Environment & Dialects
- Target **C++17** (`gnu++17` / `c++17`), which is the baseline across modern Arduino cores (AVR, Renesas RA4M1, ESP32).
- Assume `-fno-exceptions` and `-fno-rtti` are active. Never use `try`, `catch`, `throw`, `dynamic_cast`, or `typeid`.
- Avoid STL headers that pull in dynamic memory or heavy flash overhead (`<iostream>`, `<filesystem>`, `<thread>`, `<mutex>`, `<regex>`).
- On **AVR (8-bit)** targets, remember that `<array>`, `<span>`, and standard `<algorithm>` headers may be unavailable or incomplete unless using a third-party STL wrapper; prefer lightweight `constexpr` templates or fixed C-arrays wrapped in structs.

## Memory & Determinism (Zero-Heap Policy)
- **No dynamic allocation after `setup()`:** Never use `new`, `delete`, `malloc`, `free`, `std::vector`, `std::map`, `std::shared_ptr`, or Arduino `String` in runtime loops.
- **Stack & Static Allocation:** Use `std::array<T, N>` (on 32-bit targets), fixed-size ring buffers, `char` buffers (`snprintf` / `strncpy`), and `std::string_view` for read-only string slicing.
- **Flash Storage:** Store read-only lookup tables, strings, and constants in flash (`constexpr` on 32-bit; `PROGMEM` / `F()` macro when targeting AVR).

## Hardware, Timing & Concurrency
- **Non-blocking execution:** Never use `delay()` inside `loop()` or state machines. Use `millis()` / `micros()` delta comparisons (`uint32_t now = millis(); if (now - lastTick >= interval)`).
- **Interrupt Service Routines (ISRs):**
  - Keep ISRs minimal (set a flag or push to a lock-free ring buffer).
  - Mark shared variables `volatile` (or `std::atomic` on 32-bit Renesas/ESP32).
  - Use `IRAM_ATTR` on ESP32 ISRs and critical callbacks.
  - Never call `Serial.print()`, `malloc()`, or I2C/SPI transactions inside an ISR.
- **Pin & Register Safety:** Define all pins and hardware thresholds as `constexpr uint8_t` (or `uint32_t`).

## Nomenclature & Structure
- **Types / Classes / Structs / Enums:** `PascalCase`
- **Functions / Methods / Variables:** `camelCase`
- **Boolean variables & functions:** Prefix with `is`, `has`, `can`, or `should` (`isConnected`, `hasTimedOut()`).
- **Constants & Macros:** `ALL_CAPS` (prefer `constexpr` over `#define` for typed constants).
- **Files & Directories:** `snake_case` with `#pragma once` in all headers.
- **Doxygen:** Document all public classes, structs, and hardware driver interfaces with Doxygen (`/** @brief ... */`).

## Functions & Error Handling
- Keep functions small, single-purpose, and flat (use early returns to avoid deep nesting).
- Pass structs by `const T&` to avoid unnecessary stack copies.
- Return lightweight `enum class ErrorCode : uint8_t` or `bool` status flags instead of exceptions or `std::optional` with large payloads.
- Always mark hardware-init and read functions returning status codes as `[[nodiscard]]`.
