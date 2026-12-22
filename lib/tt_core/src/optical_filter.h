#pragma once

/**
 * @file optical_filter.h
 * @brief Glitch-rejecting, lockout-enforcing IR break-beam edge filter.
 *
 * Pure C++17 with zero Arduino.h dependencies. Captures leading-to-trailing
 * occlusion pulse widths in microseconds for pre-wheel optical ball detection.
 */

#include <cstdint>

#include "spsc_ring_buffer.h"
#include "tt_types.h"

namespace tt {

/**
 * @brief Filters raw external interrupt edges from the IR break-beam sensor.
 *
 * Rejects short EMI spikes (`< minPulseUs`), enforces a post-trigger re-arm
 * lockout (`lockoutMs`), and detects stuck-occluded sensor faults.
 */
class OpticalTriggerFilter {
  public:
    /** @brief Queue capacity for ISR-to-foreground shot events (7 usable). */
    static constexpr std::size_t EVENT_QUEUE_CAPACITY = 8U;

    /** @brief Configurable electrical polarity and timing thresholds. */
    struct Config {
        bool isActiveLow;        /**< True when beam-break pulls pin LOW (NPN open-collector). */
        uint32_t minPulseUs;     /**< Minimum valid occlusion width to accept (us). */
        uint32_t lockoutMs;      /**< Post-trigger blanking interval (ms). */
        uint32_t stuckTimeoutMs; /**< Continuous occlusion duration declaring sensor stuck (ms). */
    };

    /** @brief Constructs filter with defaults (active-LOW, 400 us, 150 ms, 2000 ms). */
    constexpr OpticalTriggerFilter() noexcept = default;

    /**
     * @brief Applies new optical trigger configuration parameters.
     *
     * @param cfg Polarity, glitch rejection, lockout, and stuck thresholds.
     */
    void configure(const Config& cfg) noexcept;

    /**
     * @brief Resets edge tracking state and rejection counters to current pin level.
     *
     * @param isPinHigh Current physical logic level on the optical input pin.
     */
    void reset(bool isPinHigh) noexcept;

    /**
     * @brief Processes a pin edge transition from the external interrupt handler.
     *
     * Uses rollover-safe unsigned deltas for both `nowMicros` and `nowMillis`.
     *
     * @param isPinHigh Pin logic level sampled immediately after the edge.
     * @param nowMicros Monotonic microsecond timestamp.
     * @param nowMillis Monotonic millisecond timestamp.
     * @param outQueue Producer target ring buffer for validated shot events.
     */
    void onEdge(
        bool isPinHigh,
        uint32_t nowMicros,
        uint32_t nowMillis,
        SpscRingBuffer<OpticalShotEvent, EVENT_QUEUE_CAPACITY>& outQueue) noexcept;

    /** @brief Returns true if the optical beam is currently broken/occluded. */
    bool isOccluded() const noexcept;

    /**
     * @brief Returns true if the beam has remained continuously occluded past timeout.
     *
     * @param nowMillis Current monotonic millisecond timestamp.
     * @return True if stuck occluded for at least `stuckTimeoutMs`.
     */
    bool isBeamStuck(uint32_t nowMillis) const noexcept;

    /** @brief Returns count of pulses rejected as shorter than `minPulseUs`. */
    uint32_t getGlitchRejectedCount() const noexcept;

    /** @brief Returns count of valid pulses suppressed during `lockoutMs`. */
    uint32_t getLockoutRejectedCount() const noexcept;

  private:
    Config cfg_{true, 400U, 150U, 2000U};
    bool isOccluded_{false};
    bool hasLastTrigger_{false};
    uint32_t occludedStartUs_{0U};
    uint32_t occludedStartMs_{0U};
    uint32_t lastTriggerMs_{0U};
    uint32_t glitchRejectedCount_{0U};
    uint32_t lockoutRejectedCount_{0U};
};

} // namespace tt
