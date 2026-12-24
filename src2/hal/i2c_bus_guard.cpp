/**
 * @file i2c_bus_guard.cpp
 * @brief Implementation of the RA4M1 TwoWire guard and 9-clock SCL bus recovery.
 */

#include "i2c_bus_guard.h"

#include <Arduino.h>

#include "board_config.h"

namespace tt::hal {

namespace {

ErrorCode mapWireError(uint8_t wireRc) noexcept {
    if (wireRc == END_TX_TIMEOUT) {
        return ErrorCode::Timeout;
    }
    return ErrorCode::HardwareFault;
}

} // namespace

I2cBusGuard::I2cBusGuard(TwoWire& wire, uint8_t faultThreshold) noexcept
    : wire_(wire), health_(faultThreshold) {}

bool I2cBusGuard::begin() noexcept {
    wire_.begin();
    wire_.setClock(board::I2C_CLOCK_HZ);
    return true;
}

ErrorCode I2cBusGuard::writeOnce(
    uint8_t address,
    const uint8_t* data,
    std::size_t length,
    bool sendStop,
    uint8_t& outWireRc) noexcept {
    wire_.beginTransmission(address);
    const std::size_t queued = wire_.write(data, length);
    if (queued != length) {
        outWireRc = END_TX_DATA_TOO_LONG;
        return ErrorCode::InvalidArgument;
    }
    outWireRc = wire_.endTransmission(sendStop);
    if (outWireRc == END_TX_OK) {
        return ErrorCode::Ok;
    }
    return mapWireError(outWireRc);
}

ErrorCode I2cBusGuard::writeBytes(
    uint8_t address,
    const uint8_t* data,
    std::size_t length) noexcept {
    if ((data == nullptr) || (length == 0U)) {
        return ErrorCode::InvalidArgument;
    }

    uint8_t wireRc = END_TX_OK;
    ErrorCode err = writeOnce(address, data, length, true, wireRc);
    if (err == ErrorCode::Ok) {
        health_.recordSuccess();
        return ErrorCode::Ok;
    }

    const bool shouldRecover = health_.recordError() || (wireRc == END_TX_TIMEOUT);
    if (!shouldRecover) {
        return err;
    }

    (void)recoverBus();
    err = writeOnce(address, data, length, true, wireRc);
    if (err == ErrorCode::Ok) {
        health_.recordSuccess();
        return ErrorCode::Ok;
    }
    (void)health_.recordError();
    return err;
}

ErrorCode I2cBusGuard::readRegister(
    uint8_t address,
    uint8_t reg,
    uint8_t& outValue) noexcept {
    uint8_t wireRc = END_TX_OK;
    ErrorCode err = writeOnce(address, &reg, 1U, false, wireRc);
    if (err != ErrorCode::Ok) {
        const bool shouldRecover = health_.recordError() || (wireRc == END_TX_TIMEOUT);
        if (!shouldRecover) {
            return err;
        }
        (void)recoverBus();
        err = writeOnce(address, &reg, 1U, false, wireRc);
        if (err != ErrorCode::Ok) {
            (void)health_.recordError();
            return err;
        }
    }

    const std::size_t received = wire_.requestFrom(address, static_cast<std::size_t>(1U), true);
    if ((received != 1U) || (wire_.available() <= 0)) {
        (void)health_.recordError();
        return ErrorCode::HardwareFault;
    }

    const int rawByte = wire_.read();
    if (rawByte < 0) {
        (void)health_.recordError();
        return ErrorCode::HardwareFault;
    }

    outValue = static_cast<uint8_t>(rawByte);
    health_.recordSuccess();
    return ErrorCode::Ok;
}

bool I2cBusGuard::probeDevice(uint8_t address) noexcept {
    wire_.beginTransmission(address);
    const uint8_t rc = wire_.endTransmission(true);
    if (rc == END_TX_OK) {
        health_.recordSuccess();
        return true;
    }
    (void)health_.recordError();
    return false;
}

bool I2cBusGuard::recoverBus() noexcept {
    health_.recordRecoveryAttempt();
    wire_.end();

    pinMode(board::PIN_I2C_SDA, INPUT_PULLUP);
    pinMode(board::PIN_I2C_SCL, OUTPUT);
    digitalWrite(board::PIN_I2C_SCL, HIGH);
    delayMicroseconds(5U);

    // Toggle SCL up to 9 times to clock out any slave holding SDA LOW.
    bool isSdaHigh = (digitalRead(board::PIN_I2C_SDA) == HIGH);
    for (uint8_t pulse = 0U; (pulse < 9U) && !isSdaHigh; ++pulse) {
        digitalWrite(board::PIN_I2C_SCL, LOW);
        delayMicroseconds(5U);
        digitalWrite(board::PIN_I2C_SCL, HIGH);
        delayMicroseconds(5U);
        isSdaHigh = (digitalRead(board::PIN_I2C_SDA) == HIGH);
    }

    // Generate a clean STOP condition (SDA LOW -> HIGH while SCL HIGH).
    pinMode(board::PIN_I2C_SDA, OUTPUT);
    digitalWrite(board::PIN_I2C_SDA, LOW);
    delayMicroseconds(5U);
    digitalWrite(board::PIN_I2C_SCL, HIGH);
    delayMicroseconds(5U);
    digitalWrite(board::PIN_I2C_SDA, HIGH);
    delayMicroseconds(5U);

    wire_.begin();
    wire_.setClock(board::I2C_CLOCK_HZ);
    return isSdaHigh;
}

uint32_t I2cBusGuard::getTotalErrors() const noexcept {
    return health_.getTotalErrors();
}

uint32_t I2cBusGuard::getRecoveryCount() const noexcept {
    return health_.getRecoveryCount();
}

bool I2cBusGuard::isBusFaulted() const noexcept {
    return health_.isFaulted();
}

void I2cBusGuard::resetHealth() noexcept {
    health_.reset();
}

} // namespace tt::hal
