#pragma once

/**
 * @file pcf8574_lcd.h
 * @brief Zero-heap PCF8574 HD44780 16x2 character LCD driver implementing `ICharDisplay`.
 *
 * Replaces `LiquidCrystal_I2C` and `LcdMenu`, sharing the guarded 100 kHz
 * `I2cBusGuard` bus with the PCA9685 PWM driver without blocking `delay()` calls
 * during runtime cell updates.
 */

#include <cstdint>

#include "board_config.h"
#include "hal_interfaces.h"
#include "i2c_bus_guard.h"
#include "tt_types.h"

namespace tt::hal {

/**
 * @brief 4-bit HD44780 driver over a PCF8574 I2C I/O expander backpack.
 */
class Pcf8574Lcd : public ICharDisplay {
  public:
    /**
     * @brief Constructs an uninitialized LCD driver attached to an `I2cBusGuard`.
     *
     * @param bus Shared guarded I2C bus instance.
     * @param i2cAddr 7-bit PCF8574 address (default `0x24`).
     */
    explicit Pcf8574Lcd(
        I2cBusGuard& bus,
        uint8_t i2cAddr = board::LCD_I2C_ADDR) noexcept;

    Pcf8574Lcd(const Pcf8574Lcd&) = delete;
    Pcf8574Lcd& operator=(const Pcf8574Lcd&) = delete;

    /**
     * @brief Probes the PCF8574 backpack and runs HD44780 4-bit boot initialization.
     *
     * Contains bounded boot-only delays required by the HD44780 reset sequence.
     *
     * @return ErrorCode::Ok on success, or Timeout / HardwareFault on I2C failure.
     */
    [[nodiscard]] ErrorCode begin() noexcept;

    /**
     * @brief Writes one printable ASCII character to `(col, row)`.
     *
     * Skips redundant `SETDDRAMADDR` commands when the cursor is already at
     * the requested cell, halving I2C traffic across sequential cell updates.
     *
     * @param col Zero-based column index (`0..15`).
     * @param row Zero-based row index (`0..1`).
     * @param ch Character byte to display.
     * @return ErrorCode::Ok, NotReady, OutOfRange, Timeout, or HardwareFault.
     */
    [[nodiscard]] ErrorCode writeCell(uint8_t col, uint8_t row, char ch) override;

    /**
     * @brief Enables or disables the PCF8574 LCD backlight bit (`P3`).
     *
     * @param isOn True to turn backlight on; false to turn off.
     * @return ErrorCode::Ok, NotReady, Timeout, or HardwareFault.
     */
    [[nodiscard]] ErrorCode setBacklight(bool isOn) override;

    /** @brief Returns true if `begin()` completed cleanly. */
    bool isInitialized() const noexcept;

  private:
    [[nodiscard]] ErrorCode writeExpander(uint8_t value) noexcept;
    [[nodiscard]] ErrorCode writeNibble(uint8_t highNibble, uint8_t rsBit) noexcept;
    [[nodiscard]] ErrorCode writeByte(uint8_t value, uint8_t rsBit) noexcept;

    I2cBusGuard& bus_;
    uint8_t i2cAddr_;
    uint8_t backlightMask_{0x08U};
    uint8_t cursorCol_{0U};
    uint8_t cursorRow_{0U};
    bool isCursorValid_{false};
    bool isInitialized_{false};
};

} // namespace tt::hal
