#pragma once

/**
 * @file servo_axis.h
 * @brief Single-stage calibrated servo axis controller with hard clamps,
 *        slew-rate limiting, settle estimation, and dirty-write suppression.
 *
 * Replaces the legacy `Sweeper` class (fixes double-mapping bug, uninitialized
 * member state, and blind tick-vs-microsecond conversions). Zero Arduino.h
 * dependencies.
 */

#include <cstdint>

#include "hal_interfaces.h"
#include "tt_types.h"

namespace tt {

/**
 * @brief Controls one logical servo axis in decidegrees (0.1 deg) or microseconds.
 */
class ServoAxis {
  public:
    /** @brief Calibrated bounds, safety clamps, and motion parameters for one axis. */
    struct Config {
        uint8_t channel;            /**< PCA9685 channel index (0..15). */
        uint16_t minUs;             /**< Calibrated minimum travel pulse width (us). */
        uint16_t centerUs;          /**< Calibrated geometric center pulse width (us). */
        uint16_t maxUs;             /**< Calibrated maximum travel pulse width (us). */
        int16_t minDeciDeg;         /**< Geometric angle at `minUs` (0.1 deg units). */
        int16_t maxDeciDeg;         /**< Geometric angle at `maxUs` (0.1 deg units). */
        uint16_t hardMinUs;         /**< Absolute hard lower clamp in us. */
        uint16_t hardMaxUs;         /**< Absolute hard upper clamp in us. */
        uint16_t slewLimitUsPerSec; /**< Software ramp limit (us/s); 0 = step immediately. */
        uint16_t mechSpeedUsPerSec; /**< Estimated horn speed for `isSettled()` (us/s); 0 = instant. */
    };

    /** @brief Minimum required travel span between `minUs` and `maxUs` in us. */
    static constexpr uint16_t MIN_TRAVEL_SPAN_US = 50U;

    /** @brief Constructs an unconfigured servo axis. */
    constexpr ServoAxis() noexcept = default;

    /**
     * @brief Validates and loads axis configuration, initializing state to `centerUs`.
     *
     * @param cfg Axis configuration record.
     * @return ErrorCode::Ok if valid; OutOfRange or InvalidArgument otherwise.
     */
    [[nodiscard]] ErrorCode configure(const Config& cfg) noexcept;

    /**
     * @brief Maps a geometric angle (0.1 deg) to a calibrated microsecond pulse.
     *
     * Uses piecewise-linear interpolation anchored through `centerUs` at the
     * geometric midpoint so asymmetric linkage trims stay accurate.
     *
     * @param deciDeg Target angle in decidegrees (clamped to `[minDeciDeg, maxDeciDeg]`).
     * @return Clamped pulse width in microseconds.
     */
    uint16_t deciDegToPulseUs(int16_t deciDeg) const noexcept;

    /**
     * @brief Commands a new target angle in decidegrees.
     *
     * @param deciDeg Desired geometric angle in 0.1 deg units.
     * @param nowMs Current monotonic millisecond timestamp.
     * @return ErrorCode::Ok, or NotReady if unconfigured.
     */
    [[nodiscard]] ErrorCode setTargetDeciDeg(int16_t deciDeg, uint32_t nowMs) noexcept;

    /**
     * @brief Commands a new target pulse width in microseconds.
     *
     * @param pulseUs Desired pulse width in microseconds.
     * @param nowMs Current monotonic millisecond timestamp.
     * @param allowCalibrationRange If true, clamps to `[hardMinUs, hardMaxUs]`;
     *        otherwise clamps to `[minUs, maxUs]`.
     * @return ErrorCode::Ok, or NotReady if unconfigured.
     */
    [[nodiscard]] ErrorCode setTargetPulseUs(
        uint16_t pulseUs,
        uint32_t nowMs,
        bool allowCalibrationRange = false) noexcept;

    /**
     * @brief Commands the axis to its calibrated geometric center (`centerUs`).
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @return ErrorCode::Ok, or NotReady if unconfigured.
     */
    [[nodiscard]] ErrorCode moveToCenter(uint32_t nowMs) noexcept;

    /**
     * @brief Advances slew limiting and emits a PWM write only when output changed.
     *
     * Shadow state (`lastWrittenPulseUs_`) is updated only when `pwm.setPulseUs()`
     * returns `ErrorCode::Ok`, guaranteeing failed I2C writes are retried on the
     * next call.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param pwm Hardware PWM driver interface.
     * @return ErrorCode::Ok on success/no-op, or propagated driver error code.
     */
    [[nodiscard]] ErrorCode update(uint32_t nowMs, hal::IPwmDriver& pwm) noexcept;

    /**
     * @brief Returns true when software ramp reached target and mechanical settle elapsed.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @return True if settled at target.
     */
    bool isSettled(uint32_t nowMs) const noexcept;

    /** @brief Returns true if `configure()` succeeded. */
    bool isConfigured() const noexcept;

    /** @brief Returns the configured PCA9685 channel index. */
    uint8_t getChannel() const noexcept;

    /** @brief Returns the current commanded pulse width (post-slew) in us. */
    uint16_t getCurrentPulseUs() const noexcept;

    /** @brief Returns the target pulse width in us. */
    uint16_t getTargetPulseUs() const noexcept;

    /**
     * @brief Copies the active axis configuration into `outCfg`.
     *
     * Uses an out-parameter to satisfy `-Waggregate-return`.
     *
     * @param outCfg Destination configuration struct.
     */
    void getConfig(Config& outCfg) const noexcept;

  private:
    static uint16_t clampU16(uint16_t value, uint16_t minVal, uint16_t maxVal) noexcept;

    Config cfg_{};
    bool isConfigured_{false};
    bool hasWrittenOnce_{false};
    bool hasLastUpdate_{false};

    uint16_t currentPulseUs_{0U};
    uint16_t targetPulseUs_{0U};
    uint16_t lastWrittenPulseUs_{0U};

    uint32_t lastUpdateMs_{0U};
    uint32_t slewAccum_{0U};
    uint32_t moveStartMs_{0U};
    uint32_t estimatedSettleDurationMs_{0U};
};

} // namespace tt
