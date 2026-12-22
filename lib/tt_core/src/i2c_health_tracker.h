#pragma once

/**
 * @file i2c_health_tracker.h
 * @brief Pure C++17 consecutive-error tracker for I2C bus fault escalation.
 *
 * Zero Arduino.h dependencies; used by `I2cBusGuard` on target and unit-tested
 * directly on host.
 */

#include <cstdint>

namespace tt {

/**
 * @brief Tracks consecutive/cumulative I2C transaction errors and recovery count.
 */
class I2cHealthTracker {
  public:
    /**
     * @brief Constructs a health tracker with a consecutive-error fault threshold.
     *
     * @param faultThreshold Consecutive errors required to latch `isFaulted()` (>= 1).
     */
    explicit constexpr I2cHealthTracker(uint8_t faultThreshold = 3U) noexcept
        : faultThreshold_((faultThreshold == 0U) ? 1U : faultThreshold) {}

    /**
     * @brief Records one failed I2C transaction.
     *
     * @return True if consecutive errors have reached or exceeded `faultThreshold`.
     */
    [[nodiscard]] bool recordError() noexcept {
        ++totalErrors_;
        if (consecutiveErrors_ < 255U) {
            ++consecutiveErrors_;
        }
        return isFaulted();
    }

    /** @brief Records a successful I2C transaction, clearing the consecutive streak. */
    void recordSuccess() noexcept {
        consecutiveErrors_ = 0U;
    }

    /** @brief Increments the count of bus recovery sequences attempted. */
    void recordRecoveryAttempt() noexcept {
        ++recoveryCount_;
    }

    /** @brief Resets all error and recovery counters to zero. */
    void reset() noexcept {
        consecutiveErrors_ = 0U;
        totalErrors_ = 0U;
        recoveryCount_ = 0U;
    }

    /** @brief Returns true when consecutive errors meet or exceed the threshold. */
    bool isFaulted() const noexcept {
        return consecutiveErrors_ >= faultThreshold_;
    }

    /** @brief Returns the current consecutive error count. */
    uint8_t getConsecutiveErrors() const noexcept {
        return consecutiveErrors_;
    }

    /** @brief Returns cumulative I2C errors since construction or last `reset()`. */
    uint32_t getTotalErrors() const noexcept {
        return totalErrors_;
    }

    /** @brief Returns cumulative bus recovery attempts performed. */
    uint32_t getRecoveryCount() const noexcept {
        return recoveryCount_;
    }

  private:
    uint8_t faultThreshold_;
    uint8_t consecutiveErrors_{0U};
    uint32_t totalErrors_{0U};
    uint32_t recoveryCount_{0U};
};

} // namespace tt
