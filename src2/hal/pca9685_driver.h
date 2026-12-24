#pragma once

/**
 * @file pca9685_driver.h
 * @brief Zero-heap PCA9685 16-channel PWM driver implementing `tt::hal::IPwmDriver`.
 *
 * Talks directly through `I2cBusGuard` (avoiding `Adafruit_PWMServoDriver`'s
 * heap-allocated `Adafruit_I2CDevice`) and enforces hardware `/OE` (`D4`)
 * kill-line safety during init and faults.
 */

#include <cstdint>

#include "board_config.h"
#include "hal_interfaces.h"
#include "i2c_bus_guard.h"
#include "port_io.h"
#include "tt_types.h"

namespace tt::hal {

/**
 * @brief Zero-heap PCA9685 register driver for 4 servos and 2 BLHeli 3D ESCs.
 */
class Pca9685Driver : public IPwmDriver {
  public:
    /**
     * @brief Constructs a PCA9685 driver attached to an `I2cBusGuard`.
     *
     * @param bus Guarded I2C bus instance.
     * @param i2cAddr 7-bit PCA9685 address (default `0x40`).
     */
    explicit Pca9685Driver(
        I2cBusGuard& bus,
        uint8_t i2cAddr = board::PCA9685_I2C_ADDR) noexcept;

    Pca9685Driver(const Pca9685Driver&) = delete;
    Pca9685Driver& operator=(const Pca9685Driver&) = delete;

    /**
     * @brief Asserts `/OE` HIGH, probes PCA9685, configures prescaler, and blanks all channels.
     *
     * Contains one boot-only `delay(5)` for oscillator stabilization after waking
     * from `MODE1_SLEEP` per NXP datasheet §7.3.5.
     *
     * @param oscFreqHz Calibrated or nominal PCA9685 oscillator frequency (Hz).
     * @param pwmFreqHz Target PWM frame frequency (default 50 Hz).
     * @return ErrorCode::Ok on success, or HardwareFault / Timeout on I2C failure.
     */
    [[nodiscard]] ErrorCode begin(
        uint32_t oscFreqHz = board::PCA_DEFAULT_OSC_HZ,
        uint16_t pwmFreqHz = board::PCA_PWM_FREQ_HZ) noexcept;

    /**
     * @brief Programs a hard-clamped microsecond pulse onto one PCA9685 channel.
     *
     * @param channel Channel index (`0..15`).
     * @param pulseUs Desired high-pulse width (clamped to `[SERVO_ABS_MIN_US, SERVO_ABS_MAX_US]`).
     * @return ErrorCode::Ok, NotReady, OutOfRange, Timeout, or HardwareFault.
     */
    [[nodiscard]] ErrorCode setPulseUs(uint8_t channel, uint16_t pulseUs) override;

    /**
     * @brief Sets one PCA9685 channel to full-off.
     *
     * @param channel Channel index (`0..15`).
     * @return ErrorCode::Ok, NotReady, OutOfRange, Timeout, or HardwareFault.
     */
    [[nodiscard]] ErrorCode setChannelOff(uint8_t channel) override;

    /**
     * @brief Sets all 16 PCA9685 channels to full-off simultaneously.
     *
     * @return ErrorCode::Ok, Timeout, or HardwareFault.
     */
    [[nodiscard]] ErrorCode setAllOff() override;

    /**
     * @brief Controls the global active-LOW PCA9685 `/OE` GPIO (`D4`).
     *
     * @param isEnabled True drives `/OE` LOW only if initialized; false drives HIGH.
     * @return ErrorCode::Ok, or NotReady if enabling prior to successful `begin()`.
     */
    [[nodiscard]] ErrorCode setOutputEnabled(bool isEnabled) override;

    /**
     * @brief Updates the calibrated oscillator frequency and reprograms PRE_SCALE.
     *
     * Caller should disable outputs or run only in `Idle` / `Calibrating`.
     *
     * @param oscFreqHz Measured oscillator frequency in Hz (must be > 0).
     * @return ErrorCode::Ok, NotReady, InvalidArgument, or I2C error.
     */
    [[nodiscard]] ErrorCode setOscFreqHz(uint32_t oscFreqHz) noexcept;

    /** @brief Returns the active PRE_SCALE register value. */
    uint8_t getPrescale() const noexcept;

    /** @brief Returns the active oscillator frequency in Hz. */
    uint32_t getOscFreqHz() const noexcept;

    /** @brief Returns true if `begin()` completed successfully. */
    bool isInitialized() const noexcept;

  private:
    [[nodiscard]] ErrorCode writeReg(uint8_t reg, uint8_t value) noexcept;
    [[nodiscard]] ErrorCode applyPrescale(uint8_t prescale) noexcept;

    I2cBusGuard& bus_;
    uint8_t i2cAddr_;
    uint32_t oscFreqHz_{board::PCA_DEFAULT_OSC_HZ};
    uint16_t pwmFreqHz_{board::PCA_PWM_FREQ_HZ};
    uint8_t prescale_{121U};
    bool isInitialized_{false};
    PortPin oePin_{nullptr, 0U};
};

} // namespace tt::hal
