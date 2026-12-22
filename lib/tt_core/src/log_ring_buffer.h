#pragma once

/**
 * @file log_ring_buffer.h
 * @brief Fixed-capacity zero-heap byte ring buffer for non-blocking `[TAG]` UART logs.
 *
 * Pure C++17 with zero Arduino.h dependencies. Ensures diagnostic output never
 * stalls the cooperative superloop or stepper/encoder timing.
 */

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace tt {

/**
 * @brief Bounded FIFO byte buffer used by `SerialCli` for chunked non-blocking TX.
 */
class LogRingBuffer {
  public:
    /** @brief Total internal array size (511 usable bytes). */
    static constexpr std::size_t CAPACITY = 512U;

    /** @brief Constructs an empty log ring buffer. */
    constexpr LogRingBuffer() noexcept = default;

    /**
     * @brief Appends raw text bytes, dropping any tail bytes that do not fit.
     *
     * @param text Read-only character slice to enqueue.
     */
    void append(std::string_view text) noexcept {
        for (std::size_t i = 0U; i < text.size(); ++i) {
            const std::size_t nextHead = (head_ + 1U) & INDEX_MASK;
            if (nextHead == tail_) {
                droppedBytes_ += (text.size() - i);
                return;
            }
            buffer_[head_] = text[i];
            head_ = nextHead;
        }
    }

    /**
     * @brief Appends a consistently formatted `[TAG] message\r\n` log line.
     *
     * @param tag Short subsystem tag (e.g., `"BOOT"`, `"CLI"`, `"FAULT"`).
     * @param message Human- or parser-readable body text.
     */
    void appendLine(std::string_view tag, std::string_view message) noexcept {
        append("[");
        append(tag);
        append("] ");
        append(message);
        append("\r\n");
    }

    /**
     * @brief Drains up to `maxLen` buffered bytes into `outBuf`.
     *
     * @param outBuf Destination buffer pointer (must not be null if `maxLen > 0`).
     * @param maxLen Maximum bytes to copy.
     * @return Actual number of bytes copied.
     */
    [[nodiscard]] std::size_t popChunk(char* outBuf, std::size_t maxLen) noexcept {
        if ((outBuf == nullptr) || (maxLen == 0U)) {
            return 0U;
        }
        std::size_t count = 0U;
        while ((count < maxLen) && (tail_ != head_)) {
            outBuf[count] = buffer_[tail_];
            tail_ = (tail_ + 1U) & INDEX_MASK;
            ++count;
        }
        return count;
    }

    /** @brief Returns number of bytes currently awaiting TX. */
    std::size_t getPendingBytes() const noexcept {
        return (head_ - tail_) & INDEX_MASK;
    }

    /** @brief Returns cumulative bytes dropped due to buffer saturation. */
    std::size_t getDroppedBytes() const noexcept {
        return droppedBytes_;
    }

    /** @brief Returns true when no bytes are buffered. */
    bool isEmpty() const noexcept {
        return head_ == tail_;
    }

    /** @brief Clears buffered bytes and resets the dropped counter. */
    void reset() noexcept {
        head_ = 0U;
        tail_ = 0U;
        droppedBytes_ = 0U;
    }

  private:
    static constexpr std::size_t INDEX_MASK = CAPACITY - 1U;
    static_assert((CAPACITY & (CAPACITY - 1U)) == 0U, "LogRingBuffer CAPACITY must be a power of 2");

    std::array<char, CAPACITY> buffer_{};
    std::size_t head_{0U};
    std::size_t tail_{0U};
    std::size_t droppedBytes_{0U};
};

} // namespace tt
