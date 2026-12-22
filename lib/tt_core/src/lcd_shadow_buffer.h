#pragma once

/**
 * @file lcd_shadow_buffer.h
 * @brief Non-blocking 16x2 character LCD shadow buffer emitting bounded dirty slices.
 *
 * Pure C++17 with zero Arduino.h dependencies and zero dynamic allocation.
 * Prevents shared 100 kHz I2C bus starvation by capping writes to `<= 2`
 * characters per cooperative superloop tick and automatically retrying cells
 * whose write failed.
 */

#include <array>
#include <cstdint>
#include <string_view>

#include "hal_interfaces.h"
#include "tt_types.h"

namespace tt {

/**
 * @brief Tracks target vs. physical 16x2 LCD contents and flushes changes incrementally.
 */
class LcdShadowBuffer {
  public:
    /** @brief Display column count. */
    static constexpr uint8_t COLS = 16U;

    /** @brief Display row count. */
    static constexpr uint8_t ROWS = 2U;

    /** @brief Total addressable character cells (`COLS * ROWS`). */
    static constexpr uint8_t TOTAL_CELLS = static_cast<uint8_t>(COLS * ROWS);

    /** @brief Constructs a shadow buffer with blank target and all cells marked dirty. */
    constexpr LcdShadowBuffer() noexcept {
        for (uint8_t r = 0U; r < ROWS; ++r) {
            for (uint8_t c = 0U; c < COLS; ++c) {
                target_[r][c] = ' ';
                current_[r][c] = '\0';
            }
        }
    }

    /**
     * @brief Copies `text` into the desired shadow row, padding remaining cells with spaces.
     *
     * Non-printable bytes outside `[0x20, 0x7E]` are sanitized to `' '`.
     *
     * @param row Zero-based row index (`0..1`).
     * @param text Source line text (truncated cleanly to `COLS` characters).
     */
    void setLine(uint8_t row, std::string_view text) noexcept;

    /** @brief Clears both desired target rows to ASCII spaces. */
    void clear() noexcept;

    /**
     * @brief Marks all cells dirty so the next `flushSlice()` passes rewrite the LCD.
     */
    void invalidateAll() noexcept;

    /**
     * @brief Flushes at most `maxChars` changed cells to `display` in round-robin order.
     *
     * Shadow state (`current_`) advances only when `display.writeCell()` returns
     * `ErrorCode::Ok`, guaranteeing transient I2C errors are retried cleanly.
     *
     * @param display Physical or mock character display driver.
     * @param maxChars Maximum dirty cells to transmit this slice (default `2`).
     * @param outWritten Optional output pointer receiving number of cells written.
     * @return ErrorCode::Ok if slice succeeded or nothing was dirty, else driver error.
     */
    [[nodiscard]] ErrorCode flushSlice(
        hal::ICharDisplay& display,
        uint8_t maxChars = 2U,
        uint8_t* outWritten = nullptr) noexcept;

    /** @brief Returns true if any cell differs between target and flushed shadow state. */
    bool hasDirtyCells() const noexcept;

    /**
     * @brief Copies a null-terminated snapshot of target row `row` into `outBuf`.
     *
     * @param row Zero-based row index (`0..1`).
     * @param outBuf Fixed destination buffer of length `COLS + 1`.
     */
    void getTargetLine(uint8_t row, char (&outBuf)[COLS + 1U]) const noexcept;

  private:
    std::array<std::array<char, COLS>, ROWS> target_{};
    std::array<std::array<char, COLS>, ROWS> current_{};
    uint8_t cursorCell_{0U};
};

} // namespace tt
