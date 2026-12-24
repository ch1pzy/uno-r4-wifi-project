/**
 * @file data_flash_store.cpp
 * @brief Implementation of the zero-heap Renesas RA4M1 Data Flash block adapter.
 */

#include "data_flash_store.h"

#include <DataFlashBlockDevice.h>

namespace tt::hal {

ErrorCode DataFlashStore::readBlock(
    uint8_t blockIndex,
    uint8_t* outBuffer,
    std::size_t length) const {
    if ((outBuffer == nullptr) || (length == 0U)) {
        return ErrorCode::InvalidArgument;
    }
    if ((blockIndex >= BLOCK_COUNT) || (length > BLOCK_SIZE)) {
        return ErrorCode::OutOfRange;
    }

    const bd_addr_t addr = static_cast<bd_addr_t>(blockIndex) * static_cast<bd_addr_t>(BLOCK_SIZE);
    const int rc = DataFlashBlockDevice::getInstance().read(outBuffer, addr, static_cast<bd_size_t>(length));
    return (rc == 0) ? ErrorCode::Ok : ErrorCode::HardwareFault;
}

ErrorCode DataFlashStore::writeBlock(
    uint8_t blockIndex,
    const uint8_t* data,
    std::size_t length) {
    if ((data == nullptr) ||
        (length != BLOCK_SIZE) ||
        ((reinterpret_cast<std::uintptr_t>(data) & 3U) != 0U)) {
        return ErrorCode::InvalidArgument;
    }
    if (blockIndex >= BLOCK_COUNT) {
        return ErrorCode::OutOfRange;
    }

    const bd_addr_t addr = static_cast<bd_addr_t>(blockIndex) * static_cast<bd_addr_t>(BLOCK_SIZE);
    DataFlashBlockDevice& flash = DataFlashBlockDevice::getInstance();

    if (flash.erase(addr, static_cast<bd_size_t>(BLOCK_SIZE)) != 0) {
        return ErrorCode::HardwareFault;
    }
    if (flash.program(const_cast<uint8_t*>(data), addr, static_cast<bd_size_t>(BLOCK_SIZE)) != 0) {
        return ErrorCode::HardwareFault;
    }
    return ErrorCode::Ok;
}

std::size_t DataFlashStore::getBlockSize() const {
    return BLOCK_SIZE;
}

uint8_t DataFlashStore::getBlockCount() const {
    return BLOCK_COUNT;
}

} // namespace tt::hal
