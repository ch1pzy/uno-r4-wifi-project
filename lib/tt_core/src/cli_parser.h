#pragma once

/**
 * @file cli_parser.h
 * @brief Zero-heap line-oriented Serial CLI parser emitting `tt::Command` messages.
 *
 * Pure C++17 with zero Arduino.h dependencies. Safely rejects overlong lines,
 * malformed syntax, out-of-range arguments, and trailing garbage tokens.
 */

#include <array>
#include <cstdint>
#include <string_view>

#include "command_bus.h"

namespace tt {

/**
 * @brief Parses ASCII calibration/control lines into transport-agnostic Commands.
 */
class CliParser {
  public:
    /** @brief Fixed line buffer size (63 printable chars + null terminator). */
    static constexpr std::size_t MAX_LINE_LEN = 64U;

    /** @brief Status returned after feeding one character or parsing one line. */
    enum class FeedResult : uint8_t {
        Buffering = 0U, /**< Line still incomplete; awaiting CR/LF terminator. */
        EmptyLine,      /**< Blank/whitespace-only line ignored. */
        Dispatched,     /**< Valid command successfully pushed to `CommandBus`. */
        SyntaxError,    /**< Unknown command, missing arg, or trailing tokens. */
        RangeError,     /**< Overlong line (> 63 chars) or out-of-bounds integer arg. */
        QueueFull       /**< Command valid but `CommandBus` had no free slot. */
    };

    /** @brief Constructs an empty CLI parser. */
    constexpr CliParser() noexcept = default;

    /**
     * @brief Feeds one received byte into the line accumulator.
     *
     * @param ch Incoming byte from UART/transport stream.
     * @param nowMs Current monotonic millisecond timestamp stamped on dispatched Command.
     * @param bus Target `CommandBus` queue.
     * @return Result status describing whether a command was dispatched or rejected.
     */
    [[nodiscard]] FeedResult pushChar(char ch, uint32_t nowMs, CommandBus& bus) noexcept;

    /**
     * @brief Parses a complete single-line command without modifying the accumulator.
     *
     * @param line Complete command string view (no trailing CR/LF required).
     * @param nowMs Monotonic timestamp stamped onto the resulting Command.
     * @param bus Target `CommandBus` queue.
     * @return `EmptyLine`, `Dispatched`, `SyntaxError`, `RangeError`, or `QueueFull`.
     */
    [[nodiscard]] FeedResult parseLine(
        std::string_view line,
        uint32_t nowMs,
        CommandBus& bus) noexcept;

    /** @brief Clears the partial line buffer and overflow latch. */
    void reset() noexcept;

  private:
    std::array<char, MAX_LINE_LEN> lineBuf_{};
    std::size_t lineLen_{0U};
    bool isOverflowed_{false};
};

} // namespace tt
