/**
 * @file pca9685_driver.cpp
 * @brief Implementation of the zero-heap PCA9685 driver over `I2cBusGuard`.
 */

#include "pca9685_driver.h"

#include <Arduino.h>

#include "pca9685_math.h"

namespace tt::hal {

namespace {

constexpr uint8_t REG_MODE1 = 0x00U;
constexpr uint8_t REG_MODE2 = 0x01U;
constexpr uint8_t REG_LED0_ON_L = 0x06U;
constexpr uint8_t REG_ALL_LED_ON_L = 0xFAU;
constexpr uint8_t REG_PRESCALE = 0xFEU;

constexpr uint8_t MODE1_SLEEP = 0x10U;
constexpr uint8_t MODE1_AI = 0x20U;
constexpr uint8_t MODE1_RESTART = 0x80U;
constexpr uint8_t MODE2_OUTDRV = 0x04U;

uint16_t clampServoPulseUs(uint16_t pulseUs) noexcept {
    if (pulseUs < board::SERVO_ABS_MIN_US) {
        return board::SERVO_ABS_MIN_US;
    }
    if (pulseUs > board::SERVO_ABS_MAX_US) {
        return board::SERVO_ABS_MAX_US;
    }
    return pulseUs;
}

} // namespace

Pca9685Driver::Pca9685Driver(I2cBusGuard& bus, uint8_t i2cAddr) noexcept
    : bus_(bus), i2cAddr_(i2cAddr) {}

ErrorCode Pca9685Driver::writeReg(uint8_t reg, uint8_t value) noexcept {
    const uint8_t frame[2] = {reg, value};
    return bus_.writeBytes(i2cAddr_, frame, sizeof(frame));
}

ErrorCode Pca9685Driver::applyPrescale(uint8_t prescale) noexcept {
    uint8_t oldMode = 0U;
    ErrorCode err = bus_.readRegister(i2cAddr_, REG_MODE1, oldMode);
    if (err != ErrorCode::Ok) {
        return err;
    }

    const uint8_t sleepMode = static_cast<uint8_t>((oldMode & static_cast<uint8_t>(~MODE1_RESTART)) | MODE1_SLEEP);
    err = writeReg(REG_MODE1, sleepMode);
    if (err != ErrorCode::Ok) {
        return err;
    }

    err = writeReg(REG_PRESCALE, prescale);
    if (err != ErrorCode::Ok) {
        return err;
    }

    err = writeReg(REG_MODE1, static_cast<uint8_t>(oldMode & static_cast<uint8_t>(~MODE1_SLEEP)));
    if (err != ErrorCode::Ok) {
        return err;
    }

    delay(5U); // NXP PCA9685 datasheet §7.3.5: min 500 us oscillator startup.

    err = writeReg(REG_MODE1, static_cast<uint8_t>(MODE1_AI | MODE1_RESTART));
    if (err != ErrorCode::Ok) {
        return err;
    }

    prescale_ = prescale;
    return ErrorCode::Ok;
}

ErrorCode Pca9685Driver::begin(uint32_t oscFreqHz, uint16_t pwmFreqHz) noexcept {
    if ((oscFreqHz == 0U) || (pwmFreqHz == 0U)) {
        return ErrorCode::InvalidArgument;
    }

    // Keep PCA9685 outputs physically disabled throughout initialization.
    pinMode(board::PIN_PCA_OE, OUTPUT);
    digitalWrite(board::PIN_PCA_OE, HIGH);
    if (!resolveArduinoPin(board::PIN_PCA_OE, oePin_)) {
        return ErrorCode::HardwareFault;
    }
    writeHigh(oePin_);

    if (!bus_.probeDevice(i2cAddr_)) {
        isInitialized_ = false;
        return ErrorCode::HardwareFault;
    }

    oscFreqHz_ = oscFreqHz;
    pwmFreqHz_ = pwmFreqHz;
    isInitialized_ = false;

    ErrorCode err = writeReg(REG_MODE1, MODE1_AI);
    if (err != ErrorCode::Ok) {
        return err;
    }

    err = writeReg(REG_MODE2, MODE2_OUTDRV);
    if (err != ErrorCode::Ok) {
        return err;
    }

    const uint8_t targetPrescale = pca9685::computePrescale(oscFreqHz_, pwmFreqHz_);
    err = applyPrescale(targetPrescale);
    if (err != ErrorCode::Ok) {
        return err;
    }

    err = setAllOff();
    if (err != ErrorCode::Ok) {
        return err;
    }

    isInitialized_ = true;
    return ErrorCode::Ok;
}

ErrorCode Pca9685Driver::setPulseUs(uint8_t channel, uint16_t pulseUs) {
    if (!isInitialized_) {
        return ErrorCode::NotReady;
    }
    if (channel >= 16U) {
        return ErrorCode::OutOfRange;
    }

    const uint16_t clampedUs = clampServoPulseUs(pulseUs);
    const uint16_t offTick = pca9685::pulseUsToTicks(clampedUs, oscFreqHz_, prescale_);
    const uint8_t frame[5] = {
        static_cast<uint8_t>(REG_LED0_ON_L + (4U * channel)),
        0U,
        0U,
        static_cast<uint8_t>(offTick & 0xFFU),
        static_cast<uint8_t>((offTick >> 8U) & 0x0FU)};
    return bus_.writeBytes(i2cAddr_, frame, sizeof(frame));
}

ErrorCode Pca9685Driver::setChannelOff(uint8_t channel) {
    if (!isInitialized_) {
        return ErrorCode::NotReady;
    }
    if (channel >= 16U) {
        return ErrorCode::OutOfRange;
    }

    const uint8_t frame[5] = {
        static_cast<uint8_t>(REG_LED0_ON_L + (4U * channel)),
        0U,
        0U,
        0U,
        pca9685::FULL_OFF_BIT};
    return bus_.writeBytes(i2cAddr_, frame, sizeof(frame));
}

ErrorCode Pca9685Driver::setAllOff() {
    const uint8_t frame[5] = {
        REG_ALL_LED_ON_L,
        0U,
        0U,
        0U,
        pca9685::FULL_OFF_BIT};
    return bus_.writeBytes(i2cAddr_, frame, sizeof(frame));
}

ErrorCode Pca9685Driver::setOutputEnabled(bool isEnabled) {
    if (oePin_.port == nullptr) {
        return ErrorCode::NotReady;
    }
    if (isEnabled) {
        if (!isInitialized_) {
            writeHigh(oePin_);
            return ErrorCode::NotReady;
        }
        writeLow(oePin_);
    } else {
        writeHigh(oePin_);
    }
    return ErrorCode::Ok;
}

ErrorCode Pca9685Driver::setOscFreqHz(uint32_t oscFreqHz) noexcept {
    if (!isInitialized_) {
        return ErrorCode::NotReady;
    }
    if (oscFreqHz == 0U) {
        return ErrorCode::InvalidArgument;
    }
    const uint8_t newPrescale = pca9685::computePrescale(oscFreqHz, pwmFreqHz_);
    const ErrorCode err = applyPrescale(newPrescale);
    if (err == ErrorCode::Ok) {
        oscFreqHz_ = oscFreqHz;
    }
    return err;
}

uint8_t Pca9685Driver::getPrescale() const noexcept {
    return prescale_;
}

uint32_t Pca9685Driver::getOscFreqHz() const noexcept {
    return oscFreqHz_;
}

bool Pca9685Driver::isInitialized() const noexcept {
    return isInitialized_;
}

} // namespace tt::hal
