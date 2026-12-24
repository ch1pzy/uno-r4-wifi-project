#pragma once

/**
 * @file port_io.h
 * @brief Single-cycle atomic GPIO helpers using Renesas RA4M1 PCNTR2/PCNTR3 registers.
 *
 * Safe for execution inside high-frequency timer and external interrupt handlers
 * because PCNTR3 uses atomic set/reset bitfields without read-modify-write races.
 */

#include <cstdint>

#include <Arduino.h>

namespace tt::hal {

/** @brief Cached register pointer and bitmask for one RA4M1 GPIO pin. */
struct PortPin {
    R_PORT0_Type* port; /**< Base pointer for R_PORT0..R_PORT5. */
    uint16_t mask;      /**< Bitmask (`1U << pinBit`) within the port. */
};

/**
 * @brief Resolves a numeric RA4M1 port index (0..5) to its register block pointer.
 *
 * @param portIdx Hardware port index extracted from `bsp_io_port_pin_t`.
 * @return Pointer to `R_PORTx`, or `nullptr` if out of range.
 */
inline R_PORT0_Type* portFromIndex(uint8_t portIdx) noexcept {
    switch (portIdx) {
        case 0U:
            return R_PORT0;
        case 1U:
            return R_PORT1;
        case 2U:
            return R_PORT2;
        case 3U:
            return R_PORT3;
        case 4U:
            return R_PORT4;
        case 5U:
            return R_PORT5;
        default:
            return nullptr;
    }
}

/**
 * @brief Resolves an Arduino digital pin number into a fast `PortPin` descriptor.
 *
 * @param arduinoPin Digital pin index (e.g., `tt::board::PIN_STEPPER_STEP`).
 * @param outPin Destination descriptor written only when returning true.
 * @return True if resolved to a valid RA4M1 port register; false otherwise.
 */
[[nodiscard]] inline bool resolveArduinoPin(uint8_t arduinoPin, PortPin& outPin) noexcept {
    if (arduinoPin >= static_cast<uint8_t>(PINS_COUNT)) {
        return false;
    }
    const bsp_io_port_pin_t ioPin = g_pin_cfg[arduinoPin].pin;
    const uint8_t portIdx = static_cast<uint8_t>((static_cast<uint32_t>(ioPin) >> 8U) & 0xFFU);
    const uint8_t bitIdx = static_cast<uint8_t>(static_cast<uint32_t>(ioPin) & 0xFFU);
    if (bitIdx >= 16U) {
        return false;
    }
    R_PORT0_Type* port = portFromIndex(portIdx);
    if (port == nullptr) {
        return false;
    }
    outPin.port = port;
    outPin.mask = static_cast<uint16_t>(1U << bitIdx);
    return true;
}

/** @brief Atomically drives the output pin HIGH via PCNTR3.POSR. */
inline void writeHigh(const PortPin& pin) noexcept {
    pin.port->PCNTR3 = static_cast<uint32_t>(pin.mask);
}

/** @brief Atomically drives the output pin LOW via PCNTR3.PORR. */
inline void writeLow(const PortPin& pin) noexcept {
    pin.port->PCNTR3 = static_cast<uint32_t>(pin.mask) << 16U;
}

/** @brief Reads the instantaneous pin input level from PCNTR2.PIDR. */
inline bool readInput(const PortPin& pin) noexcept {
    return (pin.port->PCNTR2 & static_cast<uint32_t>(pin.mask)) != 0U;
}

} // namespace tt::hal
