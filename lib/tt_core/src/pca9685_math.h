#pragma once

/**
 * @file pca9685_math.h
 * @brief Exact 64-bit integer PCA9685 prescaler and pulse-width tick conversions.
 *
 * Pure C++17 header with zero Arduino.h dependencies and zero floating-point
 * math. Eliminates the legacy double-mapping bug and uncalibrated 60 Hz tick
 * assumptions.
 */

#include <cstdint>

namespace tt::pca9685 {

/** @brief Minimum datasheet prescaler value for PCA9685 PRE_SCALE register. */
constexpr uint8_t PRESCALE_MIN = 3U;

/** @brief Maximum datasheet prescaler value for PCA9685 PRE_SCALE register. */
constexpr uint8_t PRESCALE_MAX = 255U;

/** @brief Maximum 12-bit PWM OFF count value (`0..4095`). */
constexpr uint16_t MAX_TICKS = 4095U;

/** @brief Full-off bit (bit 4) of PCA9685 LEDn_OFF_H register. */
constexpr uint8_t FULL_OFF_BIT = 0x10U;

/**
 * @brief Computes the rounded PCA9685 PRE_SCALE register value.
 *
 * Formula (NXP datasheet §7.3.5): `round(osc_clock / (4096 * update_rate)) - 1`.
 *
 * @param oscFreqHz Actual or nominal PCA9685 oscillator frequency in Hz.
 * @param pwmFreqHz Desired PWM frame frequency in Hz (e.g., 50 Hz).
 * @return Prescaler byte clamped to `[PRESCALE_MIN, PRESCALE_MAX]`.
 */
constexpr uint8_t computePrescale(uint32_t oscFreqHz, uint16_t pwmFreqHz) noexcept {
    if (pwmFreqHz == 0U) {
        return PRESCALE_MAX;
    }
    const uint64_t denominator = 4096ULL * static_cast<uint64_t>(pwmFreqHz);
    const uint64_t roundedRatio = (static_cast<uint64_t>(oscFreqHz) + (denominator / 2ULL)) / denominator;
    const uint64_t rawPrescale = (roundedRatio > 0ULL) ? (roundedRatio - 1ULL) : 0ULL;
    if (rawPrescale < static_cast<uint64_t>(PRESCALE_MIN)) {
        return PRESCALE_MIN;
    }
    if (rawPrescale > static_cast<uint64_t>(PRESCALE_MAX)) {
        return PRESCALE_MAX;
    }
    return static_cast<uint8_t>(rawPrescale);
}

/**
 * @brief Converts a desired high-pulse duration (us) to a 12-bit PCA9685 OFF tick.
 *
 * @param pulseUs Desired pulse width in microseconds.
 * @param oscFreqHz Oscillator frequency in Hz.
 * @param prescale Active PCA9685 PRE_SCALE register value.
 * @return Rounded 12-bit tick count clamped to `[0, MAX_TICKS]`.
 */
constexpr uint16_t pulseUsToTicks(uint16_t pulseUs, uint32_t oscFreqHz, uint8_t prescale) noexcept {
    if (oscFreqHz == 0U) {
        return 0U;
    }
    const uint64_t numerator = static_cast<uint64_t>(pulseUs) * static_cast<uint64_t>(oscFreqHz);
    const uint64_t denominator = 1000000ULL * (static_cast<uint64_t>(prescale) + 1ULL);
    const uint64_t ticks = (numerator + (denominator / 2ULL)) / denominator;
    if (ticks > static_cast<uint64_t>(MAX_TICKS)) {
        return MAX_TICKS;
    }
    return static_cast<uint16_t>(ticks);
}

/**
 * @brief Converts a 12-bit PCA9685 OFF tick count back to microseconds.
 *
 * @param ticks Tick count (`0..4095`).
 * @param oscFreqHz Oscillator frequency in Hz.
 * @param prescale Active PCA9685 PRE_SCALE register value.
 * @return Rounded pulse width in microseconds clamped to `uint16_t`.
 */
constexpr uint16_t ticksToPulseUs(uint16_t ticks, uint32_t oscFreqHz, uint8_t prescale) noexcept {
    if (oscFreqHz == 0U) {
        return 0U;
    }
    const uint64_t numerator =
        static_cast<uint64_t>(ticks) * (static_cast<uint64_t>(prescale) + 1ULL) * 1000000ULL;
    const uint64_t osc = static_cast<uint64_t>(oscFreqHz);
    const uint64_t pulseUs = (numerator + (osc / 2ULL)) / osc;
    if (pulseUs > 65535ULL) {
        return 65535U;
    }
    return static_cast<uint16_t>(pulseUs);
}

} // namespace tt::pca9685
