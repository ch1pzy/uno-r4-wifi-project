#pragma once

/**
 * @file esc_controller.h
 * @brief Dual 3D BLHeli brushless ESC controller with neutral arming dwell,
 *        deadband clearance, signed ramp limiting, polarity override, and
 *        dry-run mode.
 *
 * Replaces `rb-enantel/RC_ESC` (fixes 500 us reverse stop pulse bug and
 * `Servo::attach()` slot leaks). Zero Arduino.h dependencies.
 */

#include <cstdint>

#include "hal_interfaces.h"
#include "tt_types.h"

namespace tt {

/** @brief Operational state of the dual 3D brushless ESC controller. */
enum class EscState : uint8_t {
    Disarmed = 0U, /**< Safe neutral output (`neutralUs`); throttle commands rejected. */
    Arming,        /**< Holding neutral dwell (`armDwellMs`) prior to Ready. */
    Ready,         /**< Armed and tracking ramped throttle targets (or 0 in dry-run). */
    Faulted        /**< Latched fault lockout forcing neutral until disarmed. */
};

/**
 * @brief Manages top and bottom BLHeli 3D ESC channels over `IPwmDriver`.
 *
 * Signed throttle uses permille (`-1000..+1000`):
 * - `0` -> exact `neutralUs` (`1500 us`).
 * - `+1..+1000` -> `[neutralUs + deadbandHalfUs, maxUs]`.
 * - `-1..-1000` -> `[neutralUs - deadbandHalfUs, minUs]`.
 */
class EscController {
  public:
    /** @brief Calibrated pulse widths, polarity flags, and ramp timings. */
    struct Config {
        uint8_t topChannel;          /**< PCA9685 channel for top wheel ESC. */
        uint8_t bottomChannel;       /**< PCA9685 channel for bottom wheel ESC. */
        uint16_t minUs;              /**< Calibrated full-reverse pulse width (us). */
        uint16_t neutralUs;          /**< Zero-thrust neutral pulse width (us). */
        uint16_t maxUs;              /**< Calibrated full-forward pulse width (us). */
        uint16_t deadbandHalfUs;     /**< Half-width of BLHeli 3D neutral deadband (us). */
        uint16_t hardMinUs;          /**< Absolute hard lower clamp (us). */
        uint16_t hardMaxUs;          /**< Absolute hard upper clamp (us). */
        uint32_t armDwellMs;         /**< Required neutral dwell time to arm (ms). */
        uint16_t rampPermillePerSec; /**< Max slew rate (permille/s); 0 = instant. */
        uint16_t spoolSettleMs;      /**< Post-ramp settle time before `isSpooledUp()` (ms). */
        bool isTopInverted;          /**< Software polarity invert for top wheel. */
        bool isBottomInverted;       /**< Software polarity invert for bottom wheel. */
    };

    /** @brief Constructs an unconfigured disarmed ESC controller. */
    constexpr EscController() noexcept = default;

    /**
     * @brief Validates and loads ESC configuration.
     *
     * @param cfg ESC channel, pulse limit, polarity, and timing config.
     * @return ErrorCode::Ok if valid; InvalidArgument or OutOfRange otherwise.
     */
    [[nodiscard]] ErrorCode configure(const Config& cfg) noexcept;

    /**
     * @brief Maps a signed permille throttle (`-1000..+1000`) to microseconds.
     *
     * @param permille Desired signed throttle (`0` = neutral stop).
     * @param isInverted True to negate direction before pulse mapping.
     * @return Pulse width clamped inside `[hardMinUs, hardMaxUs]`.
     */
    uint16_t permilleToPulseUs(int16_t permille, bool isInverted) const noexcept;

    /**
     * @brief Begins the mandatory neutral arming dwell sequence.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param pwm Hardware PWM driver interface.
     * @return ErrorCode::Ok, NotReady, SafetyInterlock (if faulted), or PWM error.
     */
    [[nodiscard]] ErrorCode beginArming(uint32_t nowMs, hal::IPwmDriver& pwm) noexcept;

    /**
     * @brief Disarms both ESCs immediately to `neutralUs` (clears `Faulted`).
     *
     * @param pwm Hardware PWM driver interface.
     * @return ErrorCode::Ok, NotReady, or propagated PWM error.
     */
    [[nodiscard]] ErrorCode disarm(hal::IPwmDriver& pwm) noexcept;

    /**
     * @brief Forces best-effort `neutralUs` output and latches `EscState::Faulted`.
     *
     * @param pwm Hardware PWM driver interface.
     */
    void faultLockout(hal::IPwmDriver& pwm) noexcept;

    /**
     * @brief Updates requested signed wheel throttles (`EscState::Ready` only).
     *
     * @param topPermille Top wheel throttle in `[-1000, +1000]`.
     * @param botPermille Bottom wheel throttle in `[-1000, +1000]`.
     * @param nowMs Current monotonic millisecond timestamp.
     * @return ErrorCode::Ok, or NotReady if not in `EscState::Ready`.
     */
    [[nodiscard]] ErrorCode setTargetThrottle(
        int16_t topPermille,
        int16_t botPermille,
        uint32_t nowMs) noexcept;

    /**
     * @brief Enables or disables dry-run mode (locks physical outputs at neutral).
     *
     * @param isDryRun True to hold both ESCs at `neutralUs` while tracking requests.
     */
    void setDryRun(bool isDryRun) noexcept;

    /**
     * @brief Advances arming dwell, throttle ramping, and dirty-checked PWM writes.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param pwm Hardware PWM driver interface.
     * @return ErrorCode::Ok, NotReady, or propagated PWM driver error.
     */
    [[nodiscard]] ErrorCode update(uint32_t nowMs, hal::IPwmDriver& pwm) noexcept;

    /** @brief Returns the active ESC operational state. */
    EscState getState() const noexcept;

    /** @brief Returns true when in `EscState::Ready`. */
    bool isReady() const noexcept;

    /** @brief Returns true when dry-run mode locks outputs to neutral. */
    bool isDryRun() const noexcept;

    /**
     * @brief Returns true when ESCs are Ready, at target, and settled.
     *
     * Returns true immediately in `EscState::Ready` when `isDryRun_` is active.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @return True if safe to feed a ball into the wheels.
     */
    bool isSpooledUp(uint32_t nowMs) const noexcept;

    /** @brief Returns current ramped top wheel throttle (`-1000..+1000`). */
    int16_t getCurrentTopPermille() const noexcept;

    /** @brief Returns current ramped bottom wheel throttle (`-1000..+1000`). */
    int16_t getCurrentBotPermille() const noexcept;

    /** @brief Returns current top wheel pulse width in microseconds. */
    uint16_t getCurrentTopUs() const noexcept;

    /** @brief Returns current bottom wheel pulse width in microseconds. */
    uint16_t getCurrentBotUs() const noexcept;

  private:
    static int16_t clampPermille(int16_t value) noexcept;
    static int16_t stepToward(int16_t current, int16_t target, uint32_t dtMs, uint16_t ratePerSec, uint32_t& accum) noexcept;
    [[nodiscard]] ErrorCode writeNeutralBoth(hal::IPwmDriver& pwm) noexcept;
    [[nodiscard]] ErrorCode flushOutputs(hal::IPwmDriver& pwm) noexcept;

    Config cfg_{};
    bool isConfigured_{false};
    EscState state_{EscState::Disarmed};
    bool isDryRun_{false};

    int16_t requestedTopPermille_{0};
    int16_t requestedBotPermille_{0};
    int16_t currentTopPermille_{0};
    int16_t currentBotPermille_{0};

    uint16_t currentTopUs_{0U};
    uint16_t currentBotUs_{0U};
    uint16_t lastWrittenTopUs_{0U};
    uint16_t lastWrittenBotUs_{0U};
    bool hasWrittenTop_{false};
    bool hasWrittenBot_{false};

    bool hasLastUpdate_{false};
    bool isAtTarget_{true};
    uint32_t armStartMs_{0U};
    uint32_t lastUpdateMs_{0U};
    uint32_t targetReachedMs_{0U};
    uint32_t rampAccumTop_{0U};
    uint32_t rampAccumBot_{0U};
};

} // namespace tt
