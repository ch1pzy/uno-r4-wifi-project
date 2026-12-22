#pragma once

/**
 * @file hal_interfaces.h
 * @brief Abstract hardware interfaces decoupling portable `tt_core` logic from
 *        Renesas RA4M1 peripherals so host native unit tests can inject mocks.
 *
 * Pure C++17 with zero Arduino.h dependencies.
 */

#include <cstddef>
#include <cstdint>

#include "tt_types.h"

namespace tt::hal {

/**
 * @brief Monotonic timebase abstraction for rollover-safe non-blocking timing.
 */
class ITimeSource {
  public:
    virtual ~ITimeSource() = default;

    /** @brief Returns monotonic milliseconds since boot (may wrap at 2^32). */
    virtual uint32_t getMillis() const = 0;

    /** @brief Returns monotonic microseconds since boot (may wrap at 2^32). */
    virtual uint32_t getMicros() const = 0;
};

/**
 * @brief Multi-channel PWM driver interface (implemented by PCA9685 driver on target).
 */
class IPwmDriver {
  public:
    virtual ~IPwmDriver() = default;

    /**
     * @brief Commands a pulse width in microseconds on a PWM channel.
     *
     * Implementations must enforce hard safety clamps and report I2C failures.
     *
     * @param channel PWM channel index (0..15).
     * @param pulseUs Desired high-pulse width in microseconds.
     * @return ErrorCode::Ok on success, or OutOfRange / HardwareFault on failure.
     */
    [[nodiscard]] virtual ErrorCode setPulseUs(uint8_t channel, uint16_t pulseUs) = 0;

    /**
     * @brief Disables output pulses on a single PWM channel (full-off).
     *
     * @param channel PWM channel index (0..15).
     * @return ErrorCode::Ok on success, or OutOfRange / HardwareFault on failure.
     */
    [[nodiscard]] virtual ErrorCode setChannelOff(uint8_t channel) = 0;

    /**
     * @brief Disables output pulses on all PWM channels simultaneously.
     *
     * @return ErrorCode::Ok on success, or HardwareFault on I2C failure.
     */
    [[nodiscard]] virtual ErrorCode setAllOff() = 0;

    /**
     * @brief Controls the global hardware Output Enable (/OE) pin.
     *
     * @param isEnabled True to enable outputs (/OE LOW); false for Hi-Z kill (/OE HIGH).
     * @return ErrorCode::Ok on success, or HardwareFault if unsupported/failed.
     */
    [[nodiscard]] virtual ErrorCode setOutputEnabled(bool isEnabled) = 0;
};

/**
 * @brief Agitator stepper motor driver interface (A4988 STEP/DIR//EN on target).
 */
class IStepperDriver {
  public:
    virtual ~IStepperDriver() = default;

    /**
     * @brief Energizes or de-energizes stepper motor coils via active-LOW /EN.
     *
     * @param isEnabled True to enable driver output; false to disable coils.
     */
    virtual void setEnabled(bool isEnabled) = 0;

    /**
     * @brief Sets stepper rotation direction.
     *
     * @param isClockwise True for clockwise direction; false for counter-clockwise.
     */
    virtual void setDirection(bool isClockwise) = 0;

    /**
     * @brief Configures target step rate in microsteps per second (0 stops pulsing).
     *
     * @param stepsPerSec Target step frequency in Hz.
     */
    virtual void setStepRateHz(uint16_t stepsPerSec) = 0;

    /** @brief Returns true if the stepper driver output stage is currently enabled. */
    virtual bool isEnabled() const = 0;
};

/**
 * @brief Block-level non-volatile storage interface (RA4M1 Data Flash on target).
 */
class IStorageBlock {
  public:
    virtual ~IStorageBlock() = default;

    /**
     * @brief Reads bytes from the beginning of a logical storage block.
     *
     * @param blockIndex Zero-based block index (< `getBlockCount()`).
     * @param outBuffer Destination buffer pointer (must not be null).
     * @param length Number of bytes to read (`<= getBlockSize()`).
     * @return ErrorCode::Ok on success, or InvalidArgument / OutOfRange / HardwareFault.
     */
    [[nodiscard]] virtual ErrorCode readBlock(uint8_t blockIndex, uint8_t* outBuffer, std::size_t length) const = 0;

    /**
     * @brief Erases (if required) and writes bytes to a logical storage block.
     *
     * Callers must only invoke this in Idle or Calibrating states because
     * internal flash erase/program may temporarily stall execution.
     *
     * @param blockIndex Zero-based block index (< `getBlockCount()`).
     * @param data Source buffer pointer (must not be null).
     * @param length Number of bytes to write (`<= getBlockSize()`).
     * @return ErrorCode::Ok on success, or InvalidArgument / OutOfRange / HardwareFault.
     */
    [[nodiscard]] virtual ErrorCode writeBlock(uint8_t blockIndex, const uint8_t* data, std::size_t length) = 0;

    /** @brief Returns the size of a single erase/program block in bytes. */
    virtual std::size_t getBlockSize() const = 0;

    /** @brief Returns the total number of addressable storage blocks. */
    virtual uint8_t getBlockCount() const = 0;
};

/**
 * @brief Low-level character cell display interface (PCF8574 16x2 LCD on target).
 */
class ICharDisplay {
  public:
    virtual ~ICharDisplay() = default;

    /**
     * @brief Writes one printable ASCII character to a specific display cell.
     *
     * @param col Zero-based column index.
     * @param row Zero-based row index.
     * @param ch Character byte to render.
     * @return ErrorCode::Ok on success, or OutOfRange / HardwareFault on failure.
     */
    [[nodiscard]] virtual ErrorCode writeCell(uint8_t col, uint8_t row, char ch) = 0;

    /**
     * @brief Controls the display backlight state.
     *
     * @param isOn True to enable backlight; false to turn off.
     * @return ErrorCode::Ok on success, or HardwareFault on I2C failure.
     */
    [[nodiscard]] virtual ErrorCode setBacklight(bool isOn) = 0;
};

} // namespace tt::hal
