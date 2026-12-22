/**
 * @file lcd_shadow_buffer.cpp
 * @brief Implementation of the time-sliced 16x2 LCD shadow buffer.
 */

#include "lcd_shadow_buffer.h"

namespace tt {

namespace {

char sanitizeAscii(char ch) noexcept {
    if ((ch >= 0x20) && (ch <= 0x7E)) {
        return ch;
    }
    return ' ';
}

} // namespace

void LcdShadowBuffer::setLine(uint8_t row, std::string_view text) noexcept {
    if (row >= ROWS) {
        return;
    }
    const std::size_t copyLen = (text.size() < COLS) ? text.size() : COLS;
    for (std::size_t col = 0U; col < copyLen; ++col) {
        target_[row][col] = sanitizeAscii(text[col]);
    }
    for (std::size_t col = copyLen; col < COLS; ++col) {
        target_[row][col] = ' ';
    }
}

void LcdShadowBuffer::clear() noexcept {
    for (uint8_t row = 0U; row < ROWS; ++row) {
        for (uint8_t col = 0U; col < COLS; ++col) {
            target_[row][col] = ' ';
        }
    }
}

void LcdShadowBuffer::invalidateAll() noexcept {
    for (uint8_t row = 0U; row < ROWS; ++row) {
        for (uint8_t col = 0U; col < COLS; ++col) {
            current_[row][col] = '\0';
        }
    }
    cursorCell_ = 0U;
}

ErrorCode LcdShadowBuffer::flushSlice(
    hal::ICharDisplay& display,
    uint8_t maxChars,
    uint8_t* outWritten) noexcept {
    uint8_t written = 0U;
    if (maxChars == 0U) {
        if (outWritten != nullptr) {
            *outWritten = 0U;
        }
        return ErrorCode::Ok;
    }

    const uint8_t startCell = cursorCell_;
    for (uint8_t scanned = 0U; (scanned < TOTAL_CELLS) && (written < maxChars); ++scanned) {
        const uint8_t cellIdx = static_cast<uint8_t>((startCell + scanned) % TOTAL_CELLS);
        const uint8_t row = static_cast<uint8_t>(cellIdx / COLS);
        const uint8_t col = static_cast<uint8_t>(cellIdx % COLS);
        const char desired = target_[row][col];

        if (current_[row][col] == desired) {
            continue;
        }

        const ErrorCode err = display.writeCell(col, row, desired);
        if (err != ErrorCode::Ok) {
            // Keep cursorCell_ at the failed cell so next slice retries it immediately.
            cursorCell_ = cellIdx;
            if (outWritten != nullptr) {
                *outWritten = written;
            }
            return err;
        }

        current_[row][col] = desired;
        ++written;
        cursorCell_ = static_cast<uint8_t>((cellIdx + 1U) % TOTAL_CELLS);
    }

    if (outWritten != nullptr) {
        *outWritten = written;
    }
    return ErrorCode::Ok;
}

bool LcdShadowBuffer::hasDirtyCells() const noexcept {
    for (uint8_t row = 0U; row < ROWS; ++row) {
        for (uint8_t col = 0U; col < COLS; ++col) {
            if (current_[row][col] != target_[row][col]) {
                return true;
            }
        }
    }
    return false;
}

void LcdShadowBuffer::getTargetLine(uint8_t row, char (&outBuf)[COLS + 1U]) const noexcept {
    if (row >= ROWS) {
        outBuf[0] = '\0';
        return;
    }
    for (uint8_t col = 0U; col < COLS; ++col) {
        outBuf[col] = target_[row][col];
    }
    outBuf[COLS] = '\0';
}

} // namespace tt
