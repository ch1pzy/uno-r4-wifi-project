#pragma once

/**
 * @file critical_section.h
 * @brief Lightweight RAII interrupt-mask guard for single-core Cortex-M4 targets.
 *
 * Preserves the caller's prior PRIMASK state so nested critical sections never
 * prematurely re-enable interrupts.
 */

#include <cstdint>

#if defined(ARDUINO_ARCH_RENESAS)
#include <Arduino.h>
#endif

namespace tt::hal {

/**
 * @brief Scoped interrupt disable guard using CMSIS PRIMASK on Renesas RA4M1.
 */
class CriticalSection {
  public:
    /** @brief Saves PRIMASK and disables maskable interrupts on construction. */
    CriticalSection() noexcept
#if defined(ARDUINO_ARCH_RENESAS)
        : primask_(__get_PRIMASK()) {
        __disable_irq();
    }
#else
        : primask_(0U) {}
#endif

    /** @brief Restores the saved PRIMASK state on scope exit. */
    ~CriticalSection() noexcept {
#if defined(ARDUINO_ARCH_RENESAS)
        __set_PRIMASK(primask_);
#else
        (void)primask_;
#endif
    }

    CriticalSection(const CriticalSection&) = delete;
    CriticalSection& operator=(const CriticalSection&) = delete;
    CriticalSection(CriticalSection&&) = delete;
    CriticalSection& operator=(CriticalSection&&) = delete;

  private:
    uint32_t primask_;
};

} // namespace tt::hal
