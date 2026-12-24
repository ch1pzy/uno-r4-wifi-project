#pragma once

/**
 * @file serial_cli.h
 * @brief Non-blocking 115200-baud Serial CLI and ring-buffered `[TAG]` logger.
 *
 * Bridges Arduino `Stream` (`Serial`) to the portable `CliParser` and
 * `LogRingBuffer` with strict per-loop RX/TX byte caps so diagnostic traffic
 * never stalls real-time control loops.
 */

#include <cstddef>
#include <cstdint>
#include <string_view>

#include <Arduino.h>

#include "board_config.h"
#include "cli_parser.h"
#include "command_bus.h"
#include "config_schema.h"
#include "log_ring_buffer.h"

namespace tt::hal {

/**
 * @brief Non-blocking UART command console and structured `[TAG]` log sink.
 */
class SerialCli {
  public:
    /** @brief Maximum RX bytes processed per `poll()` call. */
    static constexpr std::size_t MAX_RX_BYTES_PER_SLICE = 32U;

    /** @brief Maximum TX bytes flushed per `poll()` call. */
    static constexpr std::size_t MAX_TX_BYTES_PER_SLICE = 32U;

    /**
     * @brief Maximum TX bytes flushed per `poll()` on unbuffered `NO_USB` hardware UART.
     *
     * Caps synchronous Renesas `UART` transmission to ~350 us at 115200 baud so
     * superloop jitter remains bounded when `availableForWrite()` returns 0.
     */
    static constexpr std::size_t MAX_SYNC_TX_BYTES_PER_SLICE = 4U;

    /**
     * @brief Constructs a CLI bound to an Arduino `Stream` (default `Serial`).
     *
     * @param stream Underlying UART/USB-CDC stream reference.
     */
    explicit SerialCli(Stream& stream = Serial) noexcept;

    /**
     * @brief Initializes USB `Serial` at `baud` without blocking for a host monitor.
     *
     * @param baud Serial baud rate (default `115200`).
     */
    void begin(uint32_t baud = board::SERIAL_BAUD) noexcept;

    /**
     * @brief Processes bounded RX bytes into `CommandBus` and flushes bounded TX logs.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param bus Target `CommandBus` receiving parsed commands.
     */
    void poll(uint32_t nowMs, CommandBus& bus) noexcept;

    /**
     * @brief Enqueues a `[TAG] message\r\n` log line for non-blocking transmission.
     *
     * @param tag Short subsystem tag (e.g., `"BOOT"`, `"CLI"`, `"DIAG"`).
     * @param msg Message body text.
     */
    void logLine(std::string_view tag, std::string_view msg) noexcept;

    /**
     * @brief Enqueues a compact summary of the active calibration record.
     *
     * @param rec Calibration record to format and queue over Serial.
     */
    void logCalibrationSummary(const CalibrationRecord& rec) noexcept;

    /** @brief Returns cumulative bytes dropped due to TX ring buffer saturation. */
    std::size_t getDroppedLogBytes() const noexcept;

  private:
    Stream& stream_;
    CliParser parser_{};
    LogRingBuffer logBuf_{};
};

} // namespace tt::hal
