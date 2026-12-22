#pragma once

/**
 * @file encoder_decoder.h
 * @brief Pure C++17 quadrature rotary encoder and push-button classifier.
 *
 * Designed for deterministic 1 kHz timer ISR polling with zero Arduino.h
 * dependencies and rollover-safe millisecond hold detection.
 */

#include <cstdint>

#include "spsc_ring_buffer.h"
#include "tt_types.h"

namespace tt {

/**
 * @brief Decodes quadrature detents and debounces short/back/E-Stop button holds.
 */
class EncoderDecoder {
  public:
    /** @brief Queue capacity for ISR-to-foreground UI input events (15 usable). */
    static constexpr std::size_t EVENT_QUEUE_CAPACITY = 16U;

    /** @brief Tuning parameters for quadrature accumulation and button timing. */
    struct Config {
        uint8_t pulsesPerDetent; /**< Gray-code transitions per detent (typically 4). */
        uint8_t debounceTicks;   /**< Consecutive matching samples to accept press change. */
        uint16_t backHoldMs;     /**< Hold duration for LongPressBack on release (ms). */
        uint16_t estopHoldMs;    /**< Hold duration for immediate LongPressEStop (ms). */
    };

    /** @brief Constructs decoder with default hardware timings (4 PPD, 20 ms, 800/1500 ms). */
    constexpr EncoderDecoder() noexcept = default;

    /**
     * @brief Applies new encoder configuration parameters.
     *
     * @param cfg Desired quadrature and button hold thresholds.
     */
    void configure(const Config& cfg) noexcept;

    /**
     * @brief Resets quadrature history and button debounce state.
     *
     * @param isPinAHigh Current logic level of encoder channel A.
     * @param isPinBHigh Current logic level of encoder channel B.
     */
    void reset(bool isPinAHigh, bool isPinBHigh) noexcept;

    /**
     * @brief Processes one periodic sample (recommended 1 kHz) and enqueues events.
     *
     * Safe for ISR execution: performs only integer/table operations and lock-free
     * SPSC push into `outQueue`.
     *
     * @param isPinAHigh Current logic level of encoder channel A.
     * @param isPinBHigh Current logic level of encoder channel B.
     * @param isButtonPressed Logical active-true state of the encoder push switch.
     * @param nowMs Monotonic millisecond timestamp (rollover-safe delta math).
     * @param outQueue Producer target ring buffer for decoded InputEvent records.
     */
    void sample(
        bool isPinAHigh,
        bool isPinBHigh,
        bool isButtonPressed,
        uint32_t nowMs,
        SpscRingBuffer<InputEvent, EVENT_QUEUE_CAPACITY>& outQueue) noexcept;

    /** @brief Returns the current debounced button state (true = pressed). */
    bool isButtonDebouncedPressed() const noexcept;

  private:
    Config cfg_{4U, 20U, 800U, 1500U};
    uint8_t prevState_{0U};
    int8_t stepAccum_{0};

    bool isRawPressedLast_{false};
    bool isDebouncedPressed_{false};
    uint8_t debounceCount_{0U};

    uint32_t pressStartMs_{0U};
    bool hasFiredEStop_{false};
};

} // namespace tt
