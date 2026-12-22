/**
 * @file servo_axis.cpp
 * @brief Implementation of the calibrated ServoAxis controller.
 */

#include "servo_axis.h"

namespace tt {

uint16_t ServoAxis::clampU16(uint16_t value, uint16_t minVal, uint16_t maxVal) noexcept {
    if (value < minVal) {
        return minVal;
    }
    if (value > maxVal) {
        return maxVal;
    }
    return value;
}

ErrorCode ServoAxis::configure(const Config& cfg) noexcept {
    if (cfg.channel >= 16U) {
        return ErrorCode::OutOfRange;
    }
    if (cfg.hardMinUs >= cfg.hardMaxUs) {
        return ErrorCode::InvalidArgument;
    }
    if ((cfg.minUs < cfg.hardMinUs) || (cfg.maxUs > cfg.hardMaxUs)) {
        return ErrorCode::OutOfRange;
    }
    if ((cfg.minUs + MIN_TRAVEL_SPAN_US) >= cfg.maxUs) {
        return ErrorCode::InvalidArgument;
    }
    if ((cfg.centerUs < cfg.minUs) || (cfg.centerUs > cfg.maxUs)) {
        return ErrorCode::OutOfRange;
    }
    if (cfg.minDeciDeg >= cfg.maxDeciDeg) {
        return ErrorCode::InvalidArgument;
    }

    cfg_ = cfg;
    isConfigured_ = true;
    hasWrittenOnce_ = false;
    hasLastUpdate_ = false;

    currentPulseUs_ = cfg_.centerUs;
    targetPulseUs_ = cfg_.centerUs;
    lastWrittenPulseUs_ = 0U;
    lastUpdateMs_ = 0U;
    slewAccum_ = 0U;
    moveStartMs_ = 0U;
    estimatedSettleDurationMs_ = 0U;
    return ErrorCode::Ok;
}

uint16_t ServoAxis::deciDegToPulseUs(int16_t deciDeg) const noexcept {
    if (!isConfigured_) {
        return 0U;
    }

    int32_t clamped = static_cast<int32_t>(deciDeg);
    const int32_t minDeg = static_cast<int32_t>(cfg_.minDeciDeg);
    const int32_t maxDeg = static_cast<int32_t>(cfg_.maxDeciDeg);
    if (clamped < minDeg) {
        clamped = minDeg;
    } else if (clamped > maxDeg) {
        clamped = maxDeg;
    }

    const int32_t midDeg = (minDeg + maxDeg) / 2;
    int32_t rawUs = static_cast<int32_t>(cfg_.centerUs);

    if (clamped <= midDeg) {
        const int32_t spanDeg = midDeg - minDeg;
        if (spanDeg > 0) {
            const int32_t deltaDeg = clamped - minDeg;
            const int32_t spanUs = static_cast<int32_t>(cfg_.centerUs) - static_cast<int32_t>(cfg_.minUs);
            rawUs = static_cast<int32_t>(cfg_.minUs) +
                    static_cast<int32_t>((static_cast<int64_t>(deltaDeg) * spanUs + (spanDeg / 2)) / spanDeg);
        }
    } else {
        const int32_t spanDeg = maxDeg - midDeg;
        if (spanDeg > 0) {
            const int32_t deltaDeg = clamped - midDeg;
            const int32_t spanUs = static_cast<int32_t>(cfg_.maxUs) - static_cast<int32_t>(cfg_.centerUs);
            rawUs = static_cast<int32_t>(cfg_.centerUs) +
                    static_cast<int32_t>((static_cast<int64_t>(deltaDeg) * spanUs + (spanDeg / 2)) / spanDeg);
        }
    }

    if (rawUs < 0) {
        rawUs = 0;
    } else if (rawUs > 65535) {
        rawUs = 65535;
    }

    const uint16_t bounded = clampU16(static_cast<uint16_t>(rawUs), cfg_.minUs, cfg_.maxUs);
    return clampU16(bounded, cfg_.hardMinUs, cfg_.hardMaxUs);
}

ErrorCode ServoAxis::setTargetDeciDeg(int16_t deciDeg, uint32_t nowMs) noexcept {
    if (!isConfigured_) {
        return ErrorCode::NotReady;
    }
    return setTargetPulseUs(deciDegToPulseUs(deciDeg), nowMs, false);
}

ErrorCode ServoAxis::setTargetPulseUs(
    uint16_t pulseUs,
    uint32_t nowMs,
    bool allowCalibrationRange) noexcept {
    if (!isConfigured_) {
        return ErrorCode::NotReady;
    }

    const uint16_t lower = allowCalibrationRange ? cfg_.hardMinUs : cfg_.minUs;
    const uint16_t upper = allowCalibrationRange ? cfg_.hardMaxUs : cfg_.maxUs;
    const uint16_t clamped = clampU16(pulseUs, lower, upper);

    if (clamped != targetPulseUs_) {
        const uint16_t deltaUs =
            (clamped > currentPulseUs_)
                ? static_cast<uint16_t>(clamped - currentPulseUs_)
                : static_cast<uint16_t>(currentPulseUs_ - clamped);
        targetPulseUs_ = clamped;
        moveStartMs_ = nowMs;
        if (cfg_.mechSpeedUsPerSec > 0U) {
            estimatedSettleDurationMs_ = static_cast<uint32_t>(
                ((static_cast<uint64_t>(deltaUs) * 1000ULL) + cfg_.mechSpeedUsPerSec - 1ULL) /
                cfg_.mechSpeedUsPerSec);
        } else {
            estimatedSettleDurationMs_ = 0U;
        }
    }
    return ErrorCode::Ok;
}

ErrorCode ServoAxis::moveToCenter(uint32_t nowMs) noexcept {
    if (!isConfigured_) {
        return ErrorCode::NotReady;
    }
    return setTargetPulseUs(cfg_.centerUs, nowMs, false);
}

ErrorCode ServoAxis::update(uint32_t nowMs, hal::IPwmDriver& pwm) noexcept {
    if (!isConfigured_) {
        return ErrorCode::NotReady;
    }

    if (!hasLastUpdate_) {
        lastUpdateMs_ = nowMs;
        hasLastUpdate_ = true;
    }

    const uint32_t dtMs = nowMs - lastUpdateMs_;
    lastUpdateMs_ = nowMs;

    if (currentPulseUs_ != targetPulseUs_) {
        if (cfg_.slewLimitUsPerSec == 0U) {
            currentPulseUs_ = targetPulseUs_;
            slewAccum_ = 0U;
        } else if (dtMs > 0U) {
            const uint64_t totalNumerator =
                static_cast<uint64_t>(slewAccum_) +
                (static_cast<uint64_t>(cfg_.slewLimitUsPerSec) * static_cast<uint64_t>(dtMs));
            const uint64_t maxStep = totalNumerator / 1000ULL;
            slewAccum_ = static_cast<uint32_t>(totalNumerator % 1000ULL);

            if (maxStep > 0ULL) {
                if (targetPulseUs_ > currentPulseUs_) {
                    const uint16_t remaining = static_cast<uint16_t>(targetPulseUs_ - currentPulseUs_);
                    currentPulseUs_ = (maxStep >= remaining)
                                          ? targetPulseUs_
                                          : static_cast<uint16_t>(currentPulseUs_ + static_cast<uint16_t>(maxStep));
                } else {
                    const uint16_t remaining = static_cast<uint16_t>(currentPulseUs_ - targetPulseUs_);
                    currentPulseUs_ = (maxStep >= remaining)
                                          ? targetPulseUs_
                                          : static_cast<uint16_t>(currentPulseUs_ - static_cast<uint16_t>(maxStep));
                }
                if (currentPulseUs_ == targetPulseUs_) {
                    slewAccum_ = 0U;
                }
            }
        }
    } else {
        slewAccum_ = 0U;
    }

    if (!hasWrittenOnce_ || (currentPulseUs_ != lastWrittenPulseUs_)) {
        const ErrorCode err = pwm.setPulseUs(cfg_.channel, currentPulseUs_);
        if (err != ErrorCode::Ok) {
            return err;
        }
        hasWrittenOnce_ = true;
        lastWrittenPulseUs_ = currentPulseUs_;
    }

    return ErrorCode::Ok;
}

bool ServoAxis::isSettled(uint32_t nowMs) const noexcept {
    if (!isConfigured_ || (currentPulseUs_ != targetPulseUs_)) {
        return false;
    }
    return (nowMs - moveStartMs_) >= estimatedSettleDurationMs_;
}

bool ServoAxis::isConfigured() const noexcept {
    return isConfigured_;
}

uint8_t ServoAxis::getChannel() const noexcept {
    return cfg_.channel;
}

uint16_t ServoAxis::getCurrentPulseUs() const noexcept {
    return currentPulseUs_;
}

uint16_t ServoAxis::getTargetPulseUs() const noexcept {
    return targetPulseUs_;
}

void ServoAxis::getConfig(Config& outCfg) const noexcept {
    outCfg = cfg_;
}

} // namespace tt
