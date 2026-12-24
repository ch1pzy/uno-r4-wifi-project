#pragma once

/**
 * @file i2c_bus_guard.h
 * @brief Error-checking I2C wrapper with 9-clock SCL bus recovery for RA4M1 `TwoWire`.
 *
 * Prevents silent I2C failures (ignored return codes) and attempts automated
 * bus recovery on `END_TX_TIMEOUT` or consecutive NACK bursts.
 */

#include <cstddef>
#include <cstdint>

#include <Wire.h>

#include "i2c_health_tracker.h"
#include "tt_types.h"

namespace tt::hal {

/**
 * @brief Guards shared `TwoWire` transactions between PCA9685 and 16x2 LCD.
 */
class I2cBusGuard {
  public:
    /**
     * @brief Constructs a guarded wrapper over a `TwoWire` instance.
     *
     * @param wire Reference to hardware I2C peripheral (default `Wire`).
     * @param faultThreshold Consecutive errors before triggering bus recovery.
     */
    explicit I2cBusGuard(TwoWire& wire = Wire, uint8_t faultThreshold = 3U) noexcept;

    /**
     * @brief Initializes the underlying I2C bus at `tt::board::I2C_CLOCK_HZ` (100 kHz).
     *
     * @return True after initialization.
     */
    [[nodiscard]] bool begin() noexcept;

    /**
     * @brief Writes a raw byte frame to a 7-bit I2C device with retry-on-recovery.
     *
     * @param address 7-bit I2C slave address.
     * @param data Pointer to bytes to transmit (must not be null).
     * @param length Number of bytes to transmit (`> 0`).
     * @return ErrorCode::Ok, InvalidArgument, Timeout, or HardwareFault.
     */
    [[nodiscard]] ErrorCode writeBytes(
        uint8_t address,
        const uint8_t* data,
        std::size_t length) noexcept;

    /**
     * @brief Reads a single 8-bit register using repeated-start addressing.
     *
     * @param address 7-bit I2C slave address.
     * @param reg Register address byte.
     * @param outValue Destination reference populated only on ErrorCode::Ok.
     * @return ErrorCode::Ok, Timeout, or HardwareFault.
     */
    [[nodiscard]] ErrorCode readRegister(
        uint8_t address,
        uint8_t reg,
        uint8_t& outValue) noexcept;

    /**
     * @brief Checks whether a device acknowledges its 7-bit I2C address.
     *
     * @param address 7-bit I2C slave address.
     * @return True if device returned ACK (`END_TX_OK`).
     */
    [[nodiscard]] bool probeDevice(uint8_t address) noexcept;

    /**
     * @brief Executes standard I2C 9-clock SCL recovery to release a stuck SDA line.
     *
     * @return True if SDA returned HIGH and `TwoWire` re-initialized.
     */
    [[nodiscard]] bool recoverBus() noexcept;

    /** @brief Returns cumulative failed transactions. */
    uint32_t getTotalErrors() const noexcept;

    /** @brief Returns cumulative recovery attempts executed. */
    uint32_t getRecoveryCount() const noexcept;

    /** @brief Returns true if consecutive error count hit the fault threshold. */
    bool isBusFaulted() const noexcept;

    /** @brief Clears health error and recovery counters. */
    void resetHealth() noexcept;

  private:
    [[nodiscard]] ErrorCode writeOnce(
        uint8_t address,
        const uint8_t* data,
        std::size_t length,
        bool sendStop,
        uint8_t& outWireRc) noexcept;

    TwoWire& wire_;
    I2cHealthTracker health_;
};

} // namespace tt::hal
