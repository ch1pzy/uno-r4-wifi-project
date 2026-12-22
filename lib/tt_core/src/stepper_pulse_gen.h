#pragma once

/**
 * @file stepper_pulse_gen.h
 * @brief Bresenham phase-accumulator STEP pulse generator with A4988 t_WAKE dwell.
 *
 * Pure C++17 with zero Arduino.h dependencies. Intended to be clocked from a
 * fixed-rate hardware timer ISR (e.g., 4 kHz on RA4M1).
 */

#include <cstdint>

namespace tt {

/**
 * @brief Generates jitter-free STEP pin logic states from a fixed timer tick.
 *
 * Caller must protect concurrent foreground mutations (`setEnabled`,
 * `setStepRateHz`, `resetStepCount`) against ISR calls to `tick()`.
 */
class StepperPulseGenerator {
  public:
    /**
     * @brief Constructs a pulse generator for a given timer tick rate.
     *
     * @param tickFreqHz Fixed interrupt tick rate in Hz (e.g., 4000 Hz).
     * @param wakeDelayMs Minimum delay after enable before emitting steps (ms).
     */
    explicit StepperPulseGenerator(uint32_t tickFreqHz = 4000U, uint16_t wakeDelayMs = 2U) noexcept;

    /**
     * @brief Enables or disables pulse generation.
     *
     * Transitioning `false -> true` resets phase and arms the A4988 wake dwell
     * timer (`t_WAKE`). Disabling immediately forces output LOW.
     *
     * @param isEnabled True to enable stepping; false to stop immediately.
     */
    void setEnabled(bool isEnabled) noexcept;

    /**
     * @brief Sets the target step rate in microsteps per second.
     *
     * Values above `tickFreqHz / 2` are clamped to guarantee Nyquist pulse integrity.
     *
     * @param stepsPerSec Desired step frequency in Hz (0 pauses stepping).
     */
    void setStepRateHz(uint16_t stepsPerSec) noexcept;

    /**
     * @brief Advances the generator by one timer tick and returns STEP pin level.
     *
     * Increments `totalSteps_` on each rising edge (`false -> true`).
     *
     * @return Desired logic level for the STEP output pin (true = HIGH).
     */
    [[nodiscard]] bool tick() noexcept;

    /** @brief Returns true if stepping is logically enabled. */
    bool isEnabled() const noexcept;

    /** @brief Returns true while waiting out the A4988 wake-up dwell interval. */
    bool isWaking() const noexcept;

    /** @brief Returns the clamped active step rate in microsteps per second. */
    uint16_t getStepRateHz() const noexcept;

    /** @brief Returns the maximum supported step rate (`tickFreqHz / 2`). */
    uint16_t getMaxStepRateHz() const noexcept;

    /** @brief Returns cumulative rising-edge step pulses emitted. */
    uint32_t getTotalSteps() const noexcept;

    /** @brief Resets the cumulative step pulse counter to zero. */
    void resetStepCount() noexcept;

  private:
    uint32_t tickFreqHz_;
    uint16_t maxStepRateHz_;
    uint16_t wakeTicks_;
    uint16_t wakeCountdown_{0U};
    uint16_t stepRateHz_{0U};
    uint32_t phaseAccum_{0U};
    uint32_t totalSteps_{0U};
    bool isEnabled_{false};
    bool isStepHigh_{false};
};

} // namespace tt
