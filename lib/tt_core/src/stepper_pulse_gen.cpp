/**
 * @file stepper_pulse_gen.cpp
 * @brief Implementation of the Bresenham stepper pulse generator.
 */

#include "stepper_pulse_gen.h"

namespace tt {

StepperPulseGenerator::StepperPulseGenerator(uint32_t tickFreqHz, uint16_t wakeDelayMs) noexcept
    : tickFreqHz_((tickFreqHz < 2U) ? 2U : tickFreqHz),
      maxStepRateHz_(static_cast<uint16_t>(
          ((tickFreqHz_ / 2U) > 65535U) ? 65535U : (tickFreqHz_ / 2U))),
      wakeTicks_(static_cast<uint16_t>(
          ((static_cast<uint64_t>(tickFreqHz_) * wakeDelayMs) + 999ULL) / 1000ULL)) {}

void StepperPulseGenerator::setEnabled(bool isEnabled) noexcept {
    if (isEnabled && !isEnabled_) {
        isEnabled_ = true;
        wakeCountdown_ = wakeTicks_;
        phaseAccum_ = 0U;
        isStepHigh_ = false;
    } else if (!isEnabled) {
        isEnabled_ = false;
        wakeCountdown_ = 0U;
        phaseAccum_ = 0U;
        isStepHigh_ = false;
    }
}

void StepperPulseGenerator::setStepRateHz(uint16_t stepsPerSec) noexcept {
    stepRateHz_ = (stepsPerSec > maxStepRateHz_) ? maxStepRateHz_ : stepsPerSec;
    if (stepRateHz_ == 0U) {
        phaseAccum_ = 0U;
        isStepHigh_ = false;
    }
}

bool StepperPulseGenerator::tick() noexcept {
    if (!isEnabled_ || (stepRateHz_ == 0U)) {
        isStepHigh_ = false;
        return false;
    }

    if (wakeCountdown_ > 0U) {
        --wakeCountdown_;
        isStepHigh_ = false;
        return false;
    }

    phaseAccum_ += static_cast<uint32_t>(stepRateHz_) * 2U;
    if (phaseAccum_ >= tickFreqHz_) {
        phaseAccum_ -= tickFreqHz_;
        isStepHigh_ = !isStepHigh_;
        if (isStepHigh_) {
            ++totalSteps_;
        }
    }
    return isStepHigh_;
}

bool StepperPulseGenerator::isEnabled() const noexcept {
    return isEnabled_;
}

bool StepperPulseGenerator::isWaking() const noexcept {
    return isEnabled_ && (wakeCountdown_ > 0U);
}

uint16_t StepperPulseGenerator::getStepRateHz() const noexcept {
    return stepRateHz_;
}

uint16_t StepperPulseGenerator::getMaxStepRateHz() const noexcept {
    return maxStepRateHz_;
}

uint32_t StepperPulseGenerator::getTotalSteps() const noexcept {
    return totalSteps_;
}

void StepperPulseGenerator::resetStepCount() noexcept {
    totalSteps_ = 0U;
}

} // namespace tt
