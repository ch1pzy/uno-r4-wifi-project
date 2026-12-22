#pragma once

/**
 * @file safety_supervisor.h
 * @brief Top-level safety state machine and ISR-heartbeat watchdog gate.
 *
 * Pure C++17 with zero Arduino.h dependencies. Enforces safe boot lockout
 * after WDT resets, mandatory ESC arming transitions, E-Stop latching, and
 * fault clear interlocks.
 */

#include <cstdint>

#include "tt_types.h"

namespace tt {

/**
 * @brief Governs system state transitions, fault latches, and WDT refresh gating.
 */
class SafetySupervisor {
  public:
    /** @brief Constructs supervisor in `SystemState::Boot` with no fault. */
    constexpr SafetySupervisor() noexcept = default;

    /**
     * @brief Completes boot safety classification.
     *
     * If the MCU reset was caused by the hardware watchdog, the supervisor
     * enters `SystemState::Fault` (`FaultCode::WatchdogReset`) and blocks
     * actuator arming until explicitly cleared by the operator.
     *
     * @param wasWatchdogReset True if reset status registers indicate WDT/IWDT reset.
     */
    void initialize(bool wasWatchdogReset) noexcept;

    /**
     * @brief Immediately latches `SystemState::EmergencyStop`.
     *
     * Overrides any running or fault state and cannot be exited without calling
     * `clearFault()` once hardware interlocks are released.
     */
    void triggerEmergencyStop() noexcept;

    /**
     * @brief Latches a non-E-Stop fault condition.
     *
     * Ignored if `fault == FaultCode::None` or if already in `EmergencyStop`
     * (preserving the highest-severity latch).
     *
     * @param fault Specific fault code to latch.
     */
    void raiseFault(FaultCode fault) noexcept;

    /**
     * @brief Attempts to clear a latched `Fault` or `EmergencyStop` back to `Idle`.
     *
     * @param isEStopInputActive True if external E-Stop button/line is still asserted.
     * @param isOpticalStuck True if the optical break-beam sensor is stuck occluded.
     * @return ErrorCode::Ok if cleared (or not faulted); SafetyInterlock if blocked.
     */
    [[nodiscard]] ErrorCode clearFault(bool isEStopInputActive, bool isOpticalStuck) noexcept;

    /**
     * @brief Validates and executes a requested normal state transition.
     *
     * Transitions out of `Boot`, `Fault`, or `EmergencyStop` are always rejected
     * with `ErrorCode::SafetyInterlock`. Direct `Idle -> Running` skips `Arming`
     * and is rejected with `ErrorCode::SafetyInterlock`.
     *
     * @param nextState Target state requested by the application controller.
     * @return ErrorCode::Ok if transitioned, or SafetyInterlock/InvalidArgument.
     */
    [[nodiscard]] ErrorCode requestTransition(SystemState nextState) noexcept;

    /**
     * @brief Determines whether the hardware watchdog may be refreshed this cycle.
     *
     * Returns true on the first call to seed the heartbeat baseline, and
     * thereafter only when `currentIsrTickCount` has advanced since the last
     * successful refresh—ensuring a stalled timer ISR trips the watchdog.
     *
     * @param currentIsrTickCount Monotonic tick counter incremented by timer ISR.
     * @return True if caller should invoke `WDT.refresh()`.
     */
    [[nodiscard]] bool shouldRefreshWatchdog(uint32_t currentIsrTickCount) noexcept;

    /** @brief Returns the active system state. */
    SystemState getState() const noexcept;

    /** @brief Returns the currently latched fault code (or `FaultCode::None`). */
    FaultCode getFault() const noexcept;

    /** @brief Returns true when in `Fault` or `EmergencyStop`. */
    bool isFaulted() const noexcept;

    /** @brief Returns true when PCA9685 `/OE` may safely be driven active (LOW). */
    bool isSafeToEnableOutputs() const noexcept;

    /** @brief Returns true when the agitator stepper is permitted to energize. */
    bool isStepperAllowed() const noexcept;

  private:
    SystemState state_{SystemState::Boot};
    FaultCode fault_{FaultCode::None};
    bool isHeartbeatInitialized_{false};
    uint32_t lastHeartbeat_{0U};
};

} // namespace tt
