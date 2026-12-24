#pragma once

/**
 * @file data_flash_store.h
 * @brief Zero-heap Renesas RA4M1 Data Flash wrapper implementing `IStorageBlock`.
 *
 * Bypasses `EEPROM.h` (`veeprom::read_block()` allocates `new uint8_t[1024]` at
 * runtime) and avoids the verified `DataFlashBlockDevice::init()` SDK bug.
 */

#include <cstddef>
#include <cstdint>

#include "hal_interfaces.h"
#include "tt_types.h"

namespace tt::hal {

/**
 * @brief Block storage adapter over the RA4M1 8 KiB internal Data Flash (8 x 1 KiB).
 *
 * IMPORTANT: Never calls `DataFlashBlockDevice::getInstance().init()`. In the
 * Renesas Arduino core (`DataFlashBlockDevice.cpp`), calling `init()` leaves
 * `opened = true`, which causes `read()` to return `FSP_ERR_INVALID_POINTER`
 * and `erase()` to silently skip erasing. Leaving it closed lets each call
 * cleanly auto-open and auto-close.
 */
class DataFlashStore : public IStorageBlock {
  public:
    /** @brief Erase/program block size in bytes (1 KiB on RA4M1 LP Flash). */
    static constexpr std::size_t BLOCK_SIZE = 1024U;

    /** @brief Total number of 1 KiB blocks in the 8 KiB Data Flash region. */
    static constexpr uint8_t BLOCK_COUNT = 8U;

    /** @brief Constructs a zero-heap Data Flash block store adapter. */
    constexpr DataFlashStore() noexcept = default;

    DataFlashStore(const DataFlashStore&) = delete;
    DataFlashStore& operator=(const DataFlashStore&) = delete;

    /**
     * @brief Reads up to `BLOCK_SIZE` bytes from a logical Data Flash block.
     *
     * @param blockIndex Zero-based block index (`0..7`).
     * @param outBuffer Destination buffer (must not be null).
     * @param length Byte count (`1..1024`).
     * @return ErrorCode::Ok, InvalidArgument, OutOfRange, or HardwareFault.
     */
    [[nodiscard]] ErrorCode readBlock(
        uint8_t blockIndex,
        uint8_t* outBuffer,
        std::size_t length) const override;

    /**
     * @brief Erases one 1 KiB block and programs a 4-byte-aligned full block directly.
     *
     * Avoids duplicating a 1 KiB staging buffer inside `DataFlashStore`; callers
     * (such as `ConfigStore`) pass their existing `alignas(4)` padded block buffer.
     *
     * @param blockIndex Zero-based block index (`0..7`).
     * @param data Source bytes (must not be null and must be 4-byte aligned).
     * @param length Must equal `BLOCK_SIZE` (`1024`).
     * @return ErrorCode::Ok, InvalidArgument, OutOfRange, or HardwareFault.
     */
    [[nodiscard]] ErrorCode writeBlock(
        uint8_t blockIndex,
        const uint8_t* data,
        std::size_t length) override;

    /** @brief Returns `BLOCK_SIZE` (1024 bytes). */
    std::size_t getBlockSize() const override;

    /** @brief Returns `BLOCK_COUNT` (8 blocks). */
    uint8_t getBlockCount() const override;
};

} // namespace tt::hal
