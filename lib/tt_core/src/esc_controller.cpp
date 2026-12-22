/**
 * @file esc_controller.cpp
 * @brief Implementation of the dual 3D BLHeli brushless ESC controller.
 */

#include "esc_controller.h"

namespace tt {

int16_t EscController::clampPermille(int16_t value) noexcept {
    if (value < -1000) {
        return -1000;
    }
    if (value > 1000) {
        return 1000;
    }
    return value;
}

int16_t EscController::stepToward(
    int16_t current,
    int16_t target,
    uint32_t dtMs,
    uint16_t ratePerSec,
    uint32_t& accum) noexcept {
    if (current == target) {
        accum = 0U;
        return current;
    }
    if (ratePerSec == 0U) {
        accum = 0U;
        return target;
    }
    if (dtMs == 0U) {
        return current;
    }

    const uint64_t totalNumerator =
        static_cast<uint64_t>(accum) +
        (static_cast<uint64_t>(ratePerSec) * static_cast<uint64_t>(dtMs));
    const uint64_t maxStep = totalNumerator / 1000ULL;
    accum = static_cast<uint32_t>(totalNumerator % 1000ULL);
    if (maxStep == 0ULL) {
        return current;
    }

    const int32_t diff = static_cast<int32_t>(target) - static_cast<int32_t>(current);
    const uint32_t absDiff = (diff < 0) ? static_cast<uint32_t>(-diff) : static_cast<uint32_t>(diff);
    if (maxStep >= static_cast<uint64_t>(absDiff)) {
        accum = 0U;
        return target;
    }

    const int32_t signedStep = (diff > 0) ? static_cast<int32_t>(maxStep) : -static_cast<int32_t>(maxStep);
    return static_cast<int16_t>(static_cast<int32_t>(current) + signedStep);
}

ErrorCode EscController::configure(const Config& cfg) noexcept {
    if ((cfg.topChannel >= 16U) || (cfg.bottomChannel >= 16U)) {
        return ErrorCode::OutOfRange;
    }
    if (cfg.topChannel == cfg.bottomChannel) {
        return ErrorCode::InvalidArgument;
    }
    if ((cfg.hardMinUs > cfg.minUs) || (cfg.maxUs > cfg.hardMaxUs)) {
        return ErrorCode::OutOfRange;
    }
    if (cfg.deadbandHalfUs >= cfg.neutralUs) {
        return ErrorCode::InvalidArgument;
    }
    const uint16_t revStartUs = static_cast<uint16_t>(cfg.neutralUs - cfg.deadbandHalfUs);
    const uint16_t fwdStartUs = static_cast<uint16_t>(cfg.neutralUs + cfg.deadbandHalfUs);
    if ((cfg.minUs >= revStartUs) || (fwdStartUs >= cfg.maxUs)) {
        return ErrorCode::InvalidArgument;
    }

    cfg_ = cfg;
    isConfigured_ = true;
    state_ = EscState::Disarmed;
    isDryRun_ = false;
    requestedTopPermille_ = 0;
    requestedBotPermille_ = 0;
    currentTopPermille_ = 0;
    currentBotPermille_ = 0;
    currentTopUs_ = cfg_.neutralUs;
    currentBotUs_ = cfg_.neutralUs;
    lastWrittenTopUs_ = 0U;
    lastWrittenBotUs_ = 0U;
    hasWrittenTop_ = false;
    hasWrittenBot_ = false;
    hasLastUpdate_ = false;
    isAtTarget_ = true;
    armStartMs_ = 0U;
    lastUpdateMs_ = 0U;
    targetReachedMs_ = 0U;
    rampAccumTop_ = 0U;
    rampAccumBot_ = 0U;
    return ErrorCode::Ok;
}

uint16_t EscController::permilleToPulseUs(int16_t permille, bool isInverted) const noexcept {
    if (!isConfigured_) {
        return 0U;
    }

    int16_t effective = clampPermille(permille);
    if (isInverted) {
        effective = static_cast<int16_t>(-effective);
    }

    uint16_t rawUs = cfg_.neutralUs;
    if (effective > 0) {
        const uint32_t fwdStart = static_cast<uint32_t>(cfg_.neutralUs) + static_cast<uint32_t>(cfg_.deadbandHalfUs);
        const uint32_t fwdSpan = static_cast<uint32_t>(cfg_.maxUs) - fwdStart;
        const uint32_t mag = static_cast<uint32_t>(effective - 1);
        rawUs = static_cast<uint16_t>(fwdStart + (((mag * fwdSpan) + 499U) / 999U));
    } else if (effective < 0) {
        const uint32_t revStart = static_cast<uint32_t>(cfg_.neutralUs) - static_cast<uint32_t>(cfg_.deadbandHalfUs);
        const uint32_t revSpan = revStart - static_cast<uint32_t>(cfg_.minUs);
        const uint32_t mag = static_cast<uint32_t>((-effective) - 1);
        rawUs = static_cast<uint16_t>(revStart - (((mag * revSpan) + 499U) / 999U));
    }

    if (rawUs < cfg_.hardMinUs) {
        return cfg_.hardMinUs;
    }
    if (rawUs > cfg_.hardMaxUs) {
        return cfg_.hardMaxUs;
    }
    return rawUs;
}

ErrorCode EscController::writeNeutralBoth(hal::IPwmDriver& pwm) noexcept {
    requestedTopPermille_ = 0;
    requestedBotPermille_ = 0;
    currentTopPermille_ = 0;
    currentBotPermille_ = 0;
    currentTopUs_ = cfg_.neutralUs;
    currentBotUs_ = cfg_.neutralUs;
    rampAccumTop_ = 0U;
    rampAccumBot_ = 0U;
    isAtTarget_ = true;
    return flushOutputs(pwm);
}

ErrorCode EscController::flushOutputs(hal::IPwmDriver& pwm) noexcept {
    if (!hasWrittenTop_ || (currentTopUs_ != lastWrittenTopUs_)) {
        const ErrorCode topErr = pwm.setPulseUs(cfg_.topChannel, currentTopUs_);
        if (topErr != ErrorCode::Ok) {
            return topErr;
        }
        hasWrittenTop_ = true;
        lastWrittenTopUs_ = currentTopUs_;
    }

    if (!hasWrittenBot_ || (currentBotUs_ != lastWrittenBotUs_)) {
        const ErrorCode botErr = pwm.setPulseUs(cfg_.bottomChannel, currentBotUs_);
        if (botErr != ErrorCode::Ok) {
            return botErr;
        }
        hasWrittenBot_ = true;
        lastWrittenBotUs_ = currentBotUs_;
    }

    return ErrorCode::Ok;
}

ErrorCode EscController::beginArming(uint32_t nowMs, hal::IPwmDriver& pwm) noexcept {
    if (!isConfigured_) {
        return ErrorCode::NotReady;
    }
    if (state_ == EscState::Faulted) {
        return ErrorCode::SafetyInterlock;
    }

    armStartMs_ = nowMs;
    lastUpdateMs_ = nowMs;
    hasLastUpdate_ = true;
    state_ = EscState::Arming;
    hasWrittenTop_ = false;
    hasWrittenBot_ = false;
    return writeNeutralBoth(pwm);
}

ErrorCode EscController::disarm(hal::IPwmDriver& pwm) noexcept {
    if (!isConfigured_) {
        return ErrorCode::NotReady;
    }
    state_ = EscState::Disarmed;
    return writeNeutralBoth(pwm);
}

void EscController::faultLockout(hal::IPwmDriver& pwm) noexcept {
    if (!isConfigured_) {
        return;
    }
    state_ = EscState::Faulted;
    hasWrittenTop_ = false;
    hasWrittenBot_ = false;
    (void)writeNeutralBoth(pwm);
}

ErrorCode EscController::setTargetThrottle(
    int16_t topPermille,
    int16_t botPermille,
    uint32_t nowMs) noexcept {
    if (!isConfigured_ || (state_ != EscState::Ready)) {
        return ErrorCode::NotReady;
    }

    const int16_t newTop = clampPermille(topPermille);
    const int16_t newBot = clampPermille(botPermille);
    if ((newTop != requestedTopPermille_) || (newBot != requestedBotPermille_)) {
        requestedTopPermille_ = newTop;
        requestedBotPermille_ = newBot;
        if (!isDryRun_) {
            isAtTarget_ = (currentTopPermille_ == requestedTopPermille_) &&
                          (currentBotPermille_ == requestedBotPermille_);
            if (isAtTarget_) {
                targetReachedMs_ = nowMs;
            }
        }
    }
    return ErrorCode::Ok;
}

void EscController::setDryRun(bool isDryRun) noexcept {
    isDryRun_ = isDryRun;
    if (isDryRun_) {
        isAtTarget_ = true;
    } else if (state_ == EscState::Ready) {
        isAtTarget_ = (currentTopPermille_ == requestedTopPermille_) &&
                      (currentBotPermille_ == requestedBotPermille_);
    }
}

ErrorCode EscController::update(uint32_t nowMs, hal::IPwmDriver& pwm) noexcept {
    if (!isConfigured_) {
        return ErrorCode::NotReady;
    }

    if (!hasLastUpdate_) {
        lastUpdateMs_ = nowMs;
        hasLastUpdate_ = true;
    }
    const uint32_t dtMs = nowMs - lastUpdateMs_;
    lastUpdateMs_ = nowMs;

    if (state_ == EscState::Disarmed || state_ == EscState::Faulted) {
        currentTopPermille_ = 0;
        currentBotPermille_ = 0;
        currentTopUs_ = cfg_.neutralUs;
        currentBotUs_ = cfg_.neutralUs;
        return flushOutputs(pwm);
    }

    if (state_ == EscState::Arming) {
        currentTopPermille_ = 0;
        currentBotPermille_ = 0;
        currentTopUs_ = cfg_.neutralUs;
        currentBotUs_ = cfg_.neutralUs;
        const ErrorCode err = flushOutputs(pwm);
        if (err != ErrorCode::Ok) {
            return err;
        }
        if ((nowMs - armStartMs_) >= cfg_.armDwellMs) {
            state_ = EscState::Ready;
            targetReachedMs_ = nowMs;
            isAtTarget_ = true;
        }
        return ErrorCode::Ok;
    }

    const int16_t effectiveTop = isDryRun_ ? static_cast<int16_t>(0) : requestedTopPermille_;
    const int16_t effectiveBot = isDryRun_ ? static_cast<int16_t>(0) : requestedBotPermille_;

    currentTopPermille_ = stepToward(currentTopPermille_, effectiveTop, dtMs, cfg_.rampPermillePerSec, rampAccumTop_);
    currentBotPermille_ = stepToward(currentBotPermille_, effectiveBot, dtMs, cfg_.rampPermillePerSec, rampAccumBot_);

    currentTopUs_ = permilleToPulseUs(currentTopPermille_, cfg_.isTopInverted);
    currentBotUs_ = permilleToPulseUs(currentBotPermille_, cfg_.isBottomInverted);

    const bool nowAtTarget = (currentTopPermille_ == effectiveTop) && (currentBotPermille_ == effectiveBot);
    if (nowAtTarget && !isAtTarget_) {
        isAtTarget_ = true;
        targetReachedMs_ = nowMs;
    } else if (!nowAtTarget) {
        isAtTarget_ = false;
    }

    return flushOutputs(pwm);
}

EscState EscController::getState() const noexcept {
    return state_;
}

bool EscController::isReady() const noexcept {
    return state_ == EscState::Ready;
}

bool EscController::isDryRun() const noexcept {
    return isDryRun_;
}

bool EscController::isSpooledUp(uint32_t nowMs) const noexcept {
    if (state_ != EscState::Ready) {
        return false;
    }
    if (isDryRun_) {
        return true;
    }
    if (!isAtTarget_) {
        return false;
    }
    return (nowMs - targetReachedMs_) >= static_cast<uint32_t>(cfg_.spoolSettleMs);
}

int16_t EscController::getCurrentTopPermille() const noexcept {
    return currentTopPermille_;
}

int16_t EscController::getCurrentBotPermille() const noexcept {
    return currentBotPermille_;
}

uint16_t EscController::getCurrentTopUs() const noexcept {
    return currentTopUs_;
}

uint16_t EscController::getCurrentBotUs() const noexcept {
    return currentBotUs_;
}

} // namespace tt
