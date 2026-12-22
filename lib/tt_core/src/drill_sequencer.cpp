/**
 * @file drill_sequencer.cpp
 * @brief Implementation of the pipelined non-blocking DrillSequencer FSM.
 */

#include "drill_sequencer.h"

namespace tt {

namespace {

constexpr uint16_t MIN_CADENCE_BPM = 25U;
constexpr uint16_t MAX_CADENCE_BPM = 100U;

uint32_t bpmToPeriodMs(uint16_t bpm) noexcept {
    const uint16_t clamped =
        (bpm < MIN_CADENCE_BPM) ? MIN_CADENCE_BPM : ((bpm > MAX_CADENCE_BPM) ? MAX_CADENCE_BPM : bpm);
    return (60000UL + (clamped / 2U)) / clamped;
}

} // namespace

bool DrillSequencer::isContextValid(const HardwareContext& hw) noexcept {
    return (hw.safety != nullptr) &&
           (hw.esc != nullptr) &&
           (hw.feedAxis != nullptr) &&
           (hw.panAxis != nullptr) &&
           (hw.tiltAxis != nullptr) &&
           (hw.rollAxis != nullptr) &&
           (hw.pwm != nullptr) &&
           (hw.stepper != nullptr) &&
           (hw.cal != nullptr);
}

void DrillSequencer::configureSession(const SessionConfig& cfg) noexcept {
    session_ = cfg;
    if (session_.laneCount == 0U) {
        session_.laneCount = 1U;
    } else if (session_.laneCount > ShotKinematics::MAX_LANE_COUNT) {
        session_.laneCount = ShotKinematics::MAX_LANE_COUNT;
    }
    if (session_.fixedLaneIndex >= session_.laneCount) {
        session_.fixedLaneIndex = static_cast<uint8_t>(session_.laneCount - 1U);
    }
    if (session_.twoPointLeftLane >= session_.laneCount) {
        session_.twoPointLeftLane = 0U;
    }
    if (session_.twoPointRightLane >= session_.laneCount) {
        session_.twoPointRightLane = static_cast<uint8_t>(session_.laneCount - 1U);
    }
    if (session_.spinIntensity > ShotKinematics::MAX_SPIN_INTENSITY) {
        session_.spinIntensity = ShotKinematics::MAX_SPIN_INTENSITY;
    }
    if (session_.cadenceBpm < MIN_CADENCE_BPM) {
        session_.cadenceBpm = MIN_CADENCE_BPM;
    } else if (session_.cadenceBpm > MAX_CADENCE_BPM) {
        session_.cadenceBpm = MAX_CADENCE_BPM;
    }
    activeCadenceMs_ = bpmToPeriodMs(session_.cadenceBpm);
}

void DrillSequencer::configureFeeder(const FeederFsm::Config& cfg) noexcept {
    feeder_.configure(cfg);
}

void DrillSequencer::seedRandom(uint32_t seed) noexcept {
    prngState_ = (seed == 0U) ? 0xA5A53C3CUL : seed;
}

uint8_t DrillSequencer::nextRandomLane(uint8_t laneCount) noexcept {
    if (laneCount <= 1U) {
        return 0U;
    }
    // Deterministic xorshift32 PRNG (zero stdlib rand() overhead).
    uint32_t x = prngState_;
    x ^= (x << 13U);
    x ^= (x >> 17U);
    x ^= (x << 5U);
    prngState_ = x;
    return static_cast<uint8_t>(x % laneCount);
}

void DrillSequencer::buildCurrentShotRequest(
    ShotKinematics::ShotRequest& outReq,
    uint32_t& outCadenceMs) const noexcept {
    outCadenceMs = bpmToPeriodMs(session_.cadenceBpm);

    if (session_.drillMode == DrillMode::Preset) {
        DrillDescriptor desc{};
        if (getPresetDrill(session_.presetIndex, desc) && (desc.stepCount > 0U)) {
            const uint8_t safeIdx = (stepIndex_ < desc.stepCount) ? stepIndex_ : 0U;
            const ShotStep& step = desc.steps[safeIdx];
            outReq.laneCount = desc.laneCount;
            outReq.laneIndex = (step.laneIndex == RANDOM_LANE_SENTINEL)
                                   ? currentLane_
                                   : ((step.laneIndex < desc.laneCount) ? step.laneIndex : static_cast<uint8_t>(desc.laneCount - 1U));
            outReq.depth = step.depth;
            outReq.spinMode = step.spinMode;
            outReq.spinIntensity = step.spinIntensity;
            outReq.speedTier = step.speedTier;
            outReq.customTopPermille = 0;
            outReq.customBotPermille = 0;
            if (step.cadenceOverrideMs > 0U) {
                outCadenceMs = step.cadenceOverrideMs;
            }
            return;
        }
    }

    outReq.laneCount = session_.laneCount;
    outReq.laneIndex = (currentLane_ < session_.laneCount) ? currentLane_ : static_cast<uint8_t>(session_.laneCount - 1U);
    outReq.depth = session_.depth;
    outReq.spinMode = session_.spinMode;
    outReq.spinIntensity = session_.spinIntensity;
    outReq.speedTier = session_.speedTier;
    outReq.customTopPermille = session_.customTopPermille;
    outReq.customBotPermille = session_.customBotPermille;
}

void DrillSequencer::advanceStep() noexcept {
    switch (session_.drillMode) {
        case DrillMode::Fixed:
            currentLane_ = session_.fixedLaneIndex;
            break;

        case DrillMode::TwoPoint:
            twoPointUseRight_ = !twoPointUseRight_;
            currentLane_ = twoPointUseRight_ ? session_.twoPointRightLane : session_.twoPointLeftLane;
            break;

        case DrillMode::Random:
            currentLane_ = nextRandomLane(session_.laneCount);
            break;

        case DrillMode::Preset: {
            DrillDescriptor desc{};
            if (getPresetDrill(session_.presetIndex, desc) && (desc.stepCount > 0U)) {
                if (stepRepeatRemaining_ > 1U) {
                    --stepRepeatRemaining_;
                } else {
                    stepIndex_ = static_cast<uint8_t>((stepIndex_ + 1U) % desc.stepCount);
                    const uint8_t rep = desc.steps[stepIndex_].repeatCount;
                    stepRepeatRemaining_ = (rep == 0U) ? 1U : rep;
                }
                const uint8_t lane = desc.steps[stepIndex_].laneIndex;
                currentLane_ = (lane == RANDOM_LANE_SENTINEL) ? nextRandomLane(desc.laneCount) : lane;
            }
            break;
        }

        case DrillMode::CustomSequence:
        case DrillMode::Count:
        default:
            currentLane_ = session_.fixedLaneIndex;
            break;
    }
}

ErrorCode DrillSequencer::applyCurrentShot(
    uint32_t nowMs,
    const HardwareContext& hw,
    bool commandEsc) noexcept {
    ShotKinematics::ShotRequest req{};
    uint32_t cadenceMs = bpmToPeriodMs(session_.cadenceBpm);
    buildCurrentShotRequest(req, cadenceMs);
    activeCadenceMs_ = cadenceMs;

    ShotKinematics::ActuatorTarget target{};
    const ErrorCode solveErr = ShotKinematics::solve(req, *hw.cal, target);
    if (solveErr != ErrorCode::Ok) {
        return solveErr;
    }

    ErrorCode err = hw.panAxis->setTargetDeciDeg(target.panDeciDeg, nowMs);
    if (err != ErrorCode::Ok) {
        return err;
    }
    err = hw.tiltAxis->setTargetDeciDeg(target.tiltDeciDeg, nowMs);
    if (err != ErrorCode::Ok) {
        return err;
    }
    err = hw.rollAxis->setTargetDeciDeg(target.rollDeciDeg, nowMs);
    if (err != ErrorCode::Ok) {
        return err;
    }

    if (commandEsc && hw.esc->isReady()) {
        err = hw.esc->setTargetThrottle(target.topEscPermille, target.botEscPermille, nowMs);
        if (err != ErrorCode::Ok) {
            return err;
        }
    }
    return ErrorCode::Ok;
}

ErrorCode DrillSequencer::updateAllActuators(uint32_t nowMs, const HardwareContext& hw) noexcept {
    ErrorCode err = hw.esc->update(nowMs, *hw.pwm);
    if (err != ErrorCode::Ok) {
        return err;
    }
    err = hw.feedAxis->update(nowMs, *hw.pwm);
    if (err != ErrorCode::Ok) {
        return err;
    }
    err = hw.panAxis->update(nowMs, *hw.pwm);
    if (err != ErrorCode::Ok) {
        return err;
    }
    err = hw.tiltAxis->update(nowMs, *hw.pwm);
    if (err != ErrorCode::Ok) {
        return err;
    }
    return hw.rollAxis->update(nowMs, *hw.pwm);
}

void DrillSequencer::enterFault(uint32_t nowMs, FaultCode fault, const HardwareContext& hw) noexcept {
    if (fault != FaultCode::None) {
        hw.safety->raiseFault(fault);
    }
    feeder_.stop(nowMs, *hw.feedAxis, *hw.stepper, false);
    hw.esc->faultLockout(*hw.pwm);
    phase_ = SeqPhase::Faulted;
}

ErrorCode DrillSequencer::start(uint32_t nowMs, const HardwareContext& hw) noexcept {
    if (!isContextValid(hw)) {
        return ErrorCode::InvalidArgument;
    }

    const ErrorCode transErr = hw.safety->requestTransition(SystemState::Arming);
    if (transErr != ErrorCode::Ok) {
        return transErr;
    }

    shotsFired_ = 0U;
    stepIndex_ = 0U;
    stepRepeatRemaining_ = 1U;
    twoPointUseRight_ = false;
    hasFiredFirstShot_ = false;
    hasPipelinedNextShot_ = false;
    lastShotStartMs_ = nowMs;

    if (session_.drillMode == DrillMode::Fixed) {
        currentLane_ = session_.fixedLaneIndex;
    } else if (session_.drillMode == DrillMode::TwoPoint) {
        currentLane_ = session_.twoPointLeftLane;
    } else if (session_.drillMode == DrillMode::Random) {
        currentLane_ = nextRandomLane(session_.laneCount);
    } else if (session_.drillMode == DrillMode::Preset) {
        DrillDescriptor desc{};
        if (getPresetDrill(session_.presetIndex, desc) && (desc.stepCount > 0U)) {
            const uint8_t rep = desc.steps[0].repeatCount;
            stepRepeatRemaining_ = (rep == 0U) ? 1U : rep;
            const uint8_t lane = desc.steps[0].laneIndex;
            currentLane_ = (lane == RANDOM_LANE_SENTINEL) ? nextRandomLane(desc.laneCount) : lane;
        }
    }

    feeder_.stop(nowMs, *hw.feedAxis, *hw.stepper, true);
    hw.esc->setDryRun(session_.isDryRun);
    ErrorCode err = hw.esc->beginArming(nowMs, *hw.pwm);
    if (err != ErrorCode::Ok) {
        enterFault(nowMs, FaultCode::I2cBusError, hw);
        return err;
    }

    // Pre-position head during the 2000 ms neutral arming dwell.
    err = applyCurrentShot(nowMs, hw, false);
    if (err != ErrorCode::Ok) {
        enterFault(nowMs, FaultCode::ActuatorLimit, hw);
        return err;
    }

    phase_ = SeqPhase::ArmingEsc;
    return ErrorCode::Ok;
}

ErrorCode DrillSequencer::pause(uint32_t nowMs, const HardwareContext& hw) noexcept {
    if (!isContextValid(hw)) {
        return ErrorCode::InvalidArgument;
    }
    if (phase_ == SeqPhase::ArmingEsc) {
        stop(nowMs, hw);
        return ErrorCode::Ok;
    }
    if ((phase_ != SeqPhase::PositionAndSpool) && (phase_ != SeqPhase::Firing)) {
        return ErrorCode::NotReady;
    }

    feeder_.stop(nowMs, *hw.feedAxis, *hw.stepper, false);
    if (hw.esc->isReady()) {
        (void)hw.esc->setTargetThrottle(0, 0, nowMs);
    }
    const ErrorCode transErr = hw.safety->requestTransition(SystemState::Paused);
    if (transErr != ErrorCode::Ok) {
        return transErr;
    }

    phase_ = SeqPhase::Paused;
    return ErrorCode::Ok;
}

ErrorCode DrillSequencer::resume(uint32_t nowMs, const HardwareContext& hw) noexcept {
    if (!isContextValid(hw)) {
        return ErrorCode::InvalidArgument;
    }
    if (phase_ != SeqPhase::Paused) {
        return ErrorCode::NotReady;
    }

    const ErrorCode transErr = hw.safety->requestTransition(SystemState::Running);
    if (transErr != ErrorCode::Ok) {
        return transErr;
    }

    const ErrorCode applyErr = applyCurrentShot(nowMs, hw, true);
    if (applyErr != ErrorCode::Ok) {
        enterFault(nowMs, FaultCode::ActuatorLimit, hw);
        return applyErr;
    }

    phase_ = SeqPhase::PositionAndSpool;
    return ErrorCode::Ok;
}

void DrillSequencer::stop(uint32_t nowMs, const HardwareContext& hw) noexcept {
    if (!isContextValid(hw)) {
        return;
    }

    feeder_.stop(nowMs, *hw.feedAxis, *hw.stepper, true);
    (void)hw.esc->disarm(*hw.pwm);
    if (hw.panAxis->isConfigured()) {
        (void)hw.panAxis->moveToCenter(nowMs);
    }
    if (hw.tiltAxis->isConfigured()) {
        (void)hw.tiltAxis->moveToCenter(nowMs);
    }
    if (hw.rollAxis->isConfigured()) {
        (void)hw.rollAxis->moveToCenter(nowMs);
    }
    if (!hw.safety->isFaulted()) {
        (void)hw.safety->requestTransition(SystemState::Idle);
    }
    phase_ = SeqPhase::Stopped;
}

void DrillSequencer::update(uint32_t nowMs, bool hasOpticalTrigger, const HardwareContext& hw) noexcept {
    if (!isContextValid(hw)) {
        return;
    }

    if (hw.safety->isFaulted()) {
        if (phase_ != SeqPhase::Faulted) {
            enterFault(nowMs, FaultCode::None, hw);
        }
        return;
    }

    const ErrorCode actErr = updateAllActuators(nowMs, hw);
    if (actErr != ErrorCode::Ok) {
        enterFault(nowMs, FaultCode::I2cBusError, hw);
        return;
    }

    switch (phase_) {
        case SeqPhase::ArmingEsc:
            if (hw.esc->isReady()) {
                if (hw.safety->requestTransition(SystemState::Running) != ErrorCode::Ok) {
                    enterFault(nowMs, FaultCode::EmergencyStop, hw);
                    return;
                }
                const ErrorCode err = applyCurrentShot(nowMs, hw, true);
                if (err != ErrorCode::Ok) {
                    enterFault(nowMs, FaultCode::ActuatorLimit, hw);
                    return;
                }
                phase_ = SeqPhase::PositionAndSpool;
            }
            return;

        case SeqPhase::PositionAndSpool: {
            const bool isHeadSettled =
                hw.panAxis->isSettled(nowMs) &&
                hw.tiltAxis->isSettled(nowMs) &&
                hw.rollAxis->isSettled(nowMs);
            const bool isWheelReady = hw.esc->isSpooledUp(nowMs);
            const bool isCadenceReady =
                !hasFiredFirstShot_ || ((nowMs - lastShotStartMs_) >= activeCadenceMs_);

            if (isHeadSettled && isWheelReady && isCadenceReady) {
                const ErrorCode startErr = feeder_.startCycle(
                    hw.esc->isReady(),
                    isWheelReady,
                    session_.isDryRun,
                    nowMs,
                    *hw.feedAxis,
                    *hw.stepper);
                if (startErr == ErrorCode::Ok) {
                    lastShotStartMs_ = nowMs;
                    hasFiredFirstShot_ = true;
                    hasPipelinedNextShot_ = false;
                    phase_ = SeqPhase::Firing;
                }
            }
            return;
        }

        case SeqPhase::Firing:
            feeder_.update(nowMs, hasOpticalTrigger, *hw.feedAxis, *hw.stepper);
            if (feeder_.isJamFault()) {
                enterFault(nowMs, FaultCode::JamOrEmpty, hw);
                return;
            }

            // Overlap next-shot head slew & ESC spooling with feeder retraction and MinDwell.
            if (!hasPipelinedNextShot_ && feeder_.canSlewHeadNow()) {
                if (!feeder_.didLastCycleMiss()) {
                    ++shotsFired_;
                    advanceStep();
                }
                const ErrorCode err = applyCurrentShot(nowMs, hw, true);
                if (err != ErrorCode::Ok) {
                    enterFault(nowMs, FaultCode::ActuatorLimit, hw);
                    return;
                }
                hasPipelinedNextShot_ = true;
            }

            if (feeder_.isCycleComplete()) {
                phase_ = SeqPhase::PositionAndSpool;
            }
            return;

        case SeqPhase::Stopped:
        case SeqPhase::Paused:
        case SeqPhase::Faulted:
        default:
            return;
    }
}

SeqPhase DrillSequencer::getPhase() const noexcept {
    return phase_;
}

uint32_t DrillSequencer::getShotsFired() const noexcept {
    return shotsFired_;
}

uint8_t DrillSequencer::getCurrentLane() const noexcept {
    return currentLane_;
}

uint8_t DrillSequencer::getCurrentStepIndex() const noexcept {
    return stepIndex_;
}

uint32_t DrillSequencer::getActiveCadenceMs() const noexcept {
    return activeCadenceMs_;
}

FeederState DrillSequencer::getFeederState() const noexcept {
    return feeder_.getState();
}

uint8_t DrillSequencer::getConsecutiveMisses() const noexcept {
    return feeder_.getConsecutiveMisses();
}

} // namespace tt
