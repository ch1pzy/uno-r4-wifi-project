/**
 * @file feeder_fsm.cpp
 * @brief Implementation of the pipelined ball-feeder and agitator FSM.
 */

#include "feeder_fsm.h"

namespace tt {

void FeederFsm::configure(const Config& cfg) noexcept {
    cfg_ = cfg;
    if (cfg_.jamMissThreshold == 0U) {
        cfg_.jamMissThreshold = 1U;
    }
    if (cfg_.pushTimeoutMs == 0U) {
        cfg_.pushTimeoutMs = 100U;
    }
}

void FeederFsm::commandFeedMin(uint32_t nowMs, ServoAxis& feedAxis) noexcept {
    if (!feedAxis.isConfigured()) {
        return;
    }
    ServoAxis::Config axisCfg{};
    feedAxis.getConfig(axisCfg);
    (void)feedAxis.setTargetDeciDeg(axisCfg.minDeciDeg, nowMs);
}

void FeederFsm::commandFeedMax(uint32_t nowMs, ServoAxis& feedAxis) noexcept {
    if (!feedAxis.isConfigured()) {
        return;
    }
    ServoAxis::Config axisCfg{};
    feedAxis.getConfig(axisCfg);
    (void)feedAxis.setTargetDeciDeg(axisCfg.maxDeciDeg, nowMs);
}

ErrorCode FeederFsm::startCycle(
    bool isEscReady,
    bool isEscSpooledUp,
    bool isDryRun,
    uint32_t nowMs,
    ServoAxis& feedAxis,
    hal::IStepperDriver& stepper) noexcept {
    if (!isEscReady || (state_ == FeederState::JamFault)) {
        return ErrorCode::SafetyInterlock;
    }
    if (!isEscSpooledUp || !feedAxis.isConfigured()) {
        return ErrorCode::NotReady;
    }
    if ((state_ != FeederState::Idle) && (state_ != FeederState::CycleComplete)) {
        return ErrorCode::NotReady;
    }

    stepper.setDirection(cfg_.isStepperClockwise);
    stepper.setStepRateHz(cfg_.stepperStepRateHz);
    stepper.setEnabled(true);

    commandFeedMax(nowMs, feedAxis);

    isDryRunCycle_ = isDryRun;
    hasSettledAtMax_ = false;
    lastCycleMissed_ = false;
    pushStartMs_ = nowMs;
    maxArrivedMs_ = nowMs;
    state_ = FeederState::PushStroke;
    return ErrorCode::Ok;
}

void FeederFsm::update(
    uint32_t nowMs,
    bool hasOpticalTrigger,
    ServoAxis& feedAxis,
    hal::IStepperDriver& stepper) noexcept {
    switch (state_) {
        case FeederState::PushStroke:
            if (!isDryRunCycle_ && hasOpticalTrigger) {
                consecutiveMisses_ = 0U;
                ++shotsConfirmed_;
                clearanceStartMs_ = nowMs;
                state_ = FeederState::LaunchClearance;
                return;
            }

            if (feedAxis.isSettled(nowMs) && !hasSettledAtMax_) {
                hasSettledAtMax_ = true;
                maxArrivedMs_ = nowMs;
            }

            if (cfg_.isOpenLoopFallback || isDryRunCycle_) {
                if (hasSettledAtMax_ && ((nowMs - maxArrivedMs_) >= static_cast<uint32_t>(cfg_.maxDwellMs))) {
                    consecutiveMisses_ = 0U;
                    ++shotsConfirmed_;
                    clearanceStartMs_ = nowMs;
                    state_ = FeederState::LaunchClearance;
                }
                return;
            }

            if ((nowMs - pushStartMs_) >= static_cast<uint32_t>(cfg_.pushTimeoutMs)) {
                ++consecutiveMisses_;
                lastCycleMissed_ = true;
                commandFeedMin(nowMs, feedAxis);
                if (consecutiveMisses_ >= cfg_.jamMissThreshold) {
                    stepper.setEnabled(false);
                    state_ = FeederState::JamFault;
                } else {
                    state_ = FeederState::Retracting;
                }
            }
            return;

        case FeederState::LaunchClearance:
            if ((nowMs - clearanceStartMs_) >= static_cast<uint32_t>(cfg_.launchClearanceMs)) {
                commandFeedMin(nowMs, feedAxis);
                state_ = FeederState::Retracting;
            }
            return;

        case FeederState::Retracting:
            if (feedAxis.isSettled(nowMs)) {
                dwellStartMs_ = nowMs;
                state_ = FeederState::MinDwell;
            }
            return;

        case FeederState::MinDwell:
            if ((nowMs - dwellStartMs_) >= static_cast<uint32_t>(cfg_.minDwellMs)) {
                state_ = FeederState::CycleComplete;
            }
            return;

        case FeederState::Idle:
        case FeederState::CycleComplete:
        case FeederState::JamFault:
        default:
            return;
    }
}

void FeederFsm::stop(
    uint32_t nowMs,
    ServoAxis& feedAxis,
    hal::IStepperDriver& stepper,
    bool clearFaultState) noexcept {
    stepper.setEnabled(false);
    commandFeedMin(nowMs, feedAxis);
    hasSettledAtMax_ = false;
    isDryRunCycle_ = false;
    if (clearFaultState || (state_ != FeederState::JamFault)) {
        state_ = FeederState::Idle;
        consecutiveMisses_ = 0U;
    }
}

FeederState FeederFsm::getState() const noexcept {
    return state_;
}

bool FeederFsm::canSlewHeadNow() const noexcept {
    return (state_ == FeederState::Idle) ||
           (state_ == FeederState::Retracting) ||
           (state_ == FeederState::MinDwell) ||
           (state_ == FeederState::CycleComplete);
}

bool FeederFsm::isCycleComplete() const noexcept {
    return state_ == FeederState::CycleComplete;
}

bool FeederFsm::isJamFault() const noexcept {
    return state_ == FeederState::JamFault;
}

bool FeederFsm::didLastCycleMiss() const noexcept {
    return lastCycleMissed_;
}

uint32_t FeederFsm::getShotsConfirmed() const noexcept {
    return shotsConfirmed_;
}

uint8_t FeederFsm::getConsecutiveMisses() const noexcept {
    return consecutiveMisses_;
}

} // namespace tt
