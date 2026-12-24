#pragma once

/**
 * @file safety_wdt.h
 * @brief Hardware watchdog, reset-cause classifier, and `/OE` + `/EN` fail-safe guard.
 *
 * Wraps the portable `tt::SafetySupervisor` FSM with Renesas RA4M1 `WDT`,
 * `R_SYSTEM->RSTSR0/1`, PCA9685 `/OE` (`D4`), A4988 `/EN` (`D5`), and optional
 * hardware E-Stop (`D2 / IRQ1`).
 */

#include <atomic>
#include <cstdint>

#include "port_io.h"
#include "safety_supervisor.h"

namespace tt::hal {

/**
 * @brief Owns physical output-enable kill lines and RA4M1 watchdog refresh.
 */
class SafetyWdt {
  public:
    /** @brief Constructs an uninitialized safety/watchdog controller. */
    SafetyWdt() noexcept = default;

    SafetyWdt(const SafetyWdt&) = delete;
    SafetyWdt& operator=(const SafetyWdt&) = delete;

    /**
     * @brief Drives `/OE` and `/EN` HIGH, inspects reset cause, and starts WDT.
     *
     * @param enableExtEStop True to attach optional active-LOW E-Stop on `D2 / IRQ1`.
     * @return True if pins resolved and hardware WDT started cleanly; false otherwise.
     */
    [[nodiscard]] bool begin(bool enableExtEStop) noexcept;

    /**
     * @brief Immediately forces PCA9685 `/OE` HIGH and A4988 `/EN` HIGH (ISR-safe).
     */
    void applyHardwareKill() noexcept;

    /**
     * @brief Refreshes the hardware WDT directly during bounded `setup()` init steps.
     *
     * Prevents `TwoWire`'s 1000 ms timeouts on unpopulated I2C buses from tripping
     * the 2000 ms watchdog before the cooperative superloop begins.
     */
    void kickBootWatchdog() noexcept;

    /**
     * @brief Enforces output enable lines and refreshes WDT when ISR heartbeat advances.
     *
     * Invoke once per completed cooperative superloop pass.
     *
     * @param currentIsrHeartbeat Monotonic tick count from `FspTimerService`.
     */
    void service(uint32_t currentIsrHeartbeat) noexcept;

    /**
     * @brief Sets whether the application desires PCA9685 outputs enabled.
     *
     * Physical `/OE` is driven LOW only when both `isRequested` and
     * `supervisor_.isSafeToEnableOutputs()` are true.
     *
     * @param isRequested True once all PCA9685 channels hold safe neutral/default pulses.
     */
    void setOutputsRequested(bool isRequested) noexcept;

    /** @brief Returns mutable reference to the underlying portable SafetySupervisor. */
    SafetySupervisor& getSupervisor() noexcept;

    /** @brief Returns const reference to the underlying portable SafetySupervisor. */
    const SafetySupervisor& getSupervisor() const noexcept;

    /** @brief Returns true if RA4M1 LVD0/LVD1 brownout flags were set at boot. */
    bool wasBrownoutReset() const noexcept;

    /** @brief Returns true if optional external E-Stop pin is physically asserted LOW. */
    bool isExtEStopActive() const noexcept;

  private:
    static void extEStopIsr();

    SafetySupervisor supervisor_{};
    PortPin oePin_{nullptr, 0U};
    PortPin stepperEnPin_{nullptr, 0U};
    PortPin extEStopPin_{nullptr, 0U};

    bool isExtEStopEnabled_{false};
    bool isOutputsRequested_{false};
    bool wasBrownoutReset_{false};
    std::atomic<bool> isHardEStopLatched_{false};
};

} // namespace tt::hal
