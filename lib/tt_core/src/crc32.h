#pragma once

/**
 * @file crc32.h
 * @brief Compact IEEE 802.3 CRC32 (nibble-table) for Data Flash schema integrity.
 *
 * Pure C++17 header with zero Arduino.h dependencies and zero dynamic memory.
 * Uses a 16-entry table (64 B Flash) instead of a 256-entry table (1 KiB Flash).
 */

#include <cstddef>
#include <cstdint>

namespace tt::crc {

/** @brief Reflected IEEE 802.3 nibble lookup table (polynomial 0xEDB88320). */
constexpr uint32_t CRC32_NIBBLE_TABLE[16] = {
    0x00000000UL, 0x1DB71064UL, 0x3B6E20C8UL, 0x26D930ACUL,
    0x76DC4190UL, 0x6B6B51F4UL, 0x4DB26158UL, 0x5005713CUL,
    0xEDB88320UL, 0xF00F9344UL, 0xD6D6A3E8UL, 0xCB61B38CUL,
    0x9B64C2B0UL, 0x86D3D2D4UL, 0xA00AE278UL, 0xBDBDF21CUL};

/**
 * @brief Computes IEEE 802.3 CRC32 over a byte range.
 *
 * Verified against standard test vector: `computeCrc32("123456789", 9) == 0xCBF43926UL`.
 *
 * @param data Pointer to input byte buffer (may be null only when `length == 0`).
 * @param length Number of bytes to hash.
 * @return 32-bit CRC checksum, or `0` if `data == nullptr && length > 0`.
 */
constexpr uint32_t computeCrc32(const uint8_t* data, std::size_t length) noexcept {
    if ((data == nullptr) && (length > 0U)) {
        return 0U;
    }

    uint32_t crc = 0xFFFFFFFFUL;
    for (std::size_t i = 0U; i < length; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        crc = CRC32_NIBBLE_TABLE[crc & 0x0FU] ^ (crc >> 4U);
        crc = CRC32_NIBBLE_TABLE[crc & 0x0FU] ^ (crc >> 4U);
    }
    return crc ^ 0xFFFFFFFFUL;
}

} // namespace tt::crc
