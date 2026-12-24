/**
 * @file pcf8574_lcd.cpp
 * @brief Implementation of the zero-heap PCF8574 16x2 HD44780 LCD driver.
 */

#include "pcf8574_lcd.h"

#include <Arduino.h>

namespace tt::hal {

namespace {

constexpr uint8_t PIN_RS = 0x01U;
constexpr uint8_t PIN_EN = 0x04U;
constexpr uint8_t PIN_BACKLIGHT = 0x08U;

constexpr uint8_t CMD_CLEAR_DISPLAY = 0x01U;
constexpr uint8_t CMD_ENTRY_MODE_INC = 0x06U;
constexpr uint8_t CMD_DISPLAY_ON = 0x0CU;
constexpr uint8_t CMD_FUNCTION_4BIT_2L = 0x28U;
constexpr uint8_t CMD_SET_DDRAM_ADDR = 0x80U;

constexpr uint8_t ROW_OFFSETS[board::LCD_ROWS] = {0x00U, 0x40U};

} // namespace

Pcf8574Lcd::Pcf8574Lcd(I2cBusGuard& bus, uint8_t i2cAddr) noexcept
    : bus_(bus), i2cAddr_(i2cAddr) {}

ErrorCode Pcf8574Lcd::writeExpander(uint8_t value) noexcept {
    const uint8_t byte = static_cast<uint8_t>(value | backlightMask_);
    return bus_.writeBytes(i2cAddr_, &byte, 1U);
}

ErrorCode Pcf8574Lcd::writeNibble(uint8_t highNibble, uint8_t rsBit) noexcept {
    const uint8_t base = static_cast<uint8_t>((highNibble & 0xF0U) | rsBit | backlightMask_);
    const uint8_t frame[2] = {
        static_cast<uint8_t>(base | PIN_EN),
        base};
    return bus_.writeBytes(i2cAddr_, frame, sizeof(frame));
}

ErrorCode Pcf8574Lcd::writeByte(uint8_t value, uint8_t rsBit) noexcept {
    const uint8_t hi = static_cast<uint8_t>((value & 0xF0U) | rsBit | backlightMask_);
    const uint8_t lo = static_cast<uint8_t>(((value << 4U) & 0xF0U) | rsBit | backlightMask_);
    // Batches both EN-strobed nibbles into one I2C frame (~450 us @ 100 kHz),
    // satisfying HD44780 timing without runtime delayMicroseconds() calls.
    const uint8_t frame[4] = {
        static_cast<uint8_t>(hi | PIN_EN),
        hi,
        static_cast<uint8_t>(lo | PIN_EN),
        lo};
    return bus_.writeBytes(i2cAddr_, frame, sizeof(frame));
}

ErrorCode Pcf8574Lcd::begin() noexcept {
    isInitialized_ = false;
    isCursorValid_ = false;

    if (!bus_.probeDevice(i2cAddr_)) {
        return ErrorCode::HardwareFault;
    }

    // Standard HD44780 4-bit initialization sequence (boot only).
    delay(50U);
    ErrorCode err = writeExpander(0x00U);
    if (err != ErrorCode::Ok) {
        return err;
    }

    err = writeNibble(0x30U, 0U);
    if (err != ErrorCode::Ok) {
        return err;
    }
    delay(5U);

    err = writeNibble(0x30U, 0U);
    if (err != ErrorCode::Ok) {
        return err;
    }
    delayMicroseconds(150U);

    err = writeNibble(0x30U, 0U);
    if (err != ErrorCode::Ok) {
        return err;
    }
    delayMicroseconds(150U);

    err = writeNibble(0x20U, 0U);
    if (err != ErrorCode::Ok) {
        return err;
    }

    err = writeByte(CMD_FUNCTION_4BIT_2L, 0U);
    if (err != ErrorCode::Ok) {
        return err;
    }
    err = writeByte(CMD_DISPLAY_ON, 0U);
    if (err != ErrorCode::Ok) {
        return err;
    }
    err = writeByte(CMD_CLEAR_DISPLAY, 0U);
    if (err != ErrorCode::Ok) {
        return err;
    }
    delay(2U);

    err = writeByte(CMD_ENTRY_MODE_INC, 0U);
    if (err != ErrorCode::Ok) {
        return err;
    }

    cursorCol_ = 0U;
    cursorRow_ = 0U;
    isCursorValid_ = true;
    isInitialized_ = true;
    return ErrorCode::Ok;
}

ErrorCode Pcf8574Lcd::writeCell(uint8_t col, uint8_t row, char ch) {
    if (!isInitialized_) {
        return ErrorCode::NotReady;
    }
    if ((col >= board::LCD_COLS) || (row >= board::LCD_ROWS)) {
        return ErrorCode::OutOfRange;
    }

    if (!isCursorValid_ || (cursorCol_ != col) || (cursorRow_ != row)) {
        const uint8_t addrCmd = static_cast<uint8_t>(CMD_SET_DDRAM_ADDR | (ROW_OFFSETS[row] + col));
        const ErrorCode addrErr = writeByte(addrCmd, 0U);
        if (addrErr != ErrorCode::Ok) {
            isCursorValid_ = false;
            return addrErr;
        }
        cursorCol_ = col;
        cursorRow_ = row;
        isCursorValid_ = true;
    }

    const ErrorCode dataErr = writeByte(static_cast<uint8_t>(ch), PIN_RS);
    if (dataErr != ErrorCode::Ok) {
        isCursorValid_ = false;
        return dataErr;
    }

    ++cursorCol_;
    if (cursorCol_ >= board::LCD_COLS) {
        isCursorValid_ = false;
    }
    return ErrorCode::Ok;
}

ErrorCode Pcf8574Lcd::setBacklight(bool isOn) {
    backlightMask_ = isOn ? PIN_BACKLIGHT : 0x00U;
    if (!isInitialized_) {
        return ErrorCode::NotReady;
    }
    return writeExpander(0x00U);
}

bool Pcf8574Lcd::isInitialized() const noexcept {
    return isInitialized_;
}

} // namespace tt::hal
