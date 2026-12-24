/**
 * @file serial_cli.cpp
 * @brief Implementation of the non-blocking `SerialCli` transport adapter.
 */

#include "serial_cli.h"

#include <cstdio>

namespace tt::hal {

namespace {

std::size_t minSize(std::size_t a, std::size_t b) noexcept {
    return (a < b) ? a : b;
}

} // namespace

SerialCli::SerialCli(Stream& stream) noexcept : stream_(stream) {}

void SerialCli::begin(uint32_t baud) noexcept {
    Serial.begin(baud);
    parser_.reset();
    logBuf_.reset();
    logLine("BOOT", "CLI ready (115200 8N1)");
}

void SerialCli::poll(uint32_t nowMs, CommandBus& bus) noexcept {
    std::size_t rxProcessed = 0U;
    while ((rxProcessed < MAX_RX_BYTES_PER_SLICE) && (stream_.available() > 0)) {
        const int raw = stream_.read();
        if (raw < 0) {
            break;
        }
        ++rxProcessed;
        const CliParser::FeedResult res = parser_.pushChar(static_cast<char>(raw), nowMs, bus);
        switch (res) {
            case CliParser::FeedResult::Dispatched:
                logLine("CLI", "OK");
                break;
            case CliParser::FeedResult::SyntaxError:
                logLine("CLI", "ERR:SYNTAX");
                break;
            case CliParser::FeedResult::RangeError:
                logLine("CLI", "ERR:RANGE");
                break;
            case CliParser::FeedResult::QueueFull:
                logLine("CLI", "ERR:FULL");
                break;
            case CliParser::FeedResult::Buffering:
            case CliParser::FeedResult::EmptyLine:
            default:
                break;
        }
    }

    if (logBuf_.isEmpty()) {
        return;
    }

#if defined(NO_USB)
    // UNO R4 WiFi maps Serial to Renesas UART (_UART1_), which inherits
    // Print::availableForWrite() == 0. Flush a bounded 4-byte slice
    // (~350 us @ 115200 baud) so real-time superloop jitter stays low.
    const std::size_t budget = MAX_SYNC_TX_BYTES_PER_SLICE;
#else
    const int availTx = stream_.availableForWrite();
    if (availTx <= 0) {
        return;
    }

    const std::size_t budget = minSize(static_cast<std::size_t>(availTx), MAX_TX_BYTES_PER_SLICE);
#endif
    char chunk[MAX_TX_BYTES_PER_SLICE]{};
    const std::size_t count = logBuf_.popChunk(chunk, budget);
    if (count > 0U) {
        (void)stream_.write(reinterpret_cast<const uint8_t*>(chunk), count);
    }
}

void SerialCli::logLine(std::string_view tag, std::string_view msg) noexcept {
    logBuf_.appendLine(tag, msg);
}

void SerialCli::logCalibrationSummary(const CalibrationRecord& rec) noexcept {
    char line[80]{};
    int len = std::snprintf(
        line,
        sizeof(line),
        "seq=%lu osc=%lu esc=%u/%u/%u db=%u",
        static_cast<unsigned long>(rec.sequenceNumber),
        static_cast<unsigned long>(rec.pcaOscFreqHz),
        static_cast<unsigned int>(rec.escMinUs),
        static_cast<unsigned int>(rec.escNeutralUs),
        static_cast<unsigned int>(rec.escMaxUs),
        static_cast<unsigned int>(rec.escDeadbandHalfUs));
    if (len > 0) {
        const std::size_t safeLen = minSize(static_cast<std::size_t>(len), sizeof(line) - 1U);
        logLine("CAL", std::string_view(line, safeLen));
    }

    static constexpr const char* AXIS_NAMES[4] = {"feed", "pan", "tilt", "roll"};
    for (std::size_t i = 0U; i < rec.axes.size(); ++i) {
        const AxisCalibration& axis = rec.axes[i];
        len = std::snprintf(
            line,
            sizeof(line),
            "%s=%u/%u/%u deg=%d..%d",
            AXIS_NAMES[i],
            static_cast<unsigned int>(axis.minUs),
            static_cast<unsigned int>(axis.centerUs),
            static_cast<unsigned int>(axis.maxUs),
            static_cast<int>(axis.minDeciDeg),
            static_cast<int>(axis.maxDeciDeg));
        if (len > 0) {
            const std::size_t safeLen = minSize(static_cast<std::size_t>(len), sizeof(line) - 1U);
            logLine("CAL", std::string_view(line, safeLen));
        }
    }
}

std::size_t SerialCli::getDroppedLogBytes() const noexcept {
    return logBuf_.getDroppedBytes();
}

} // namespace tt::hal
