/**
 * @file robot_app.cpp
 * @brief Implementation of the portable `tt::RobotApp` application orchestrator.
 */

#include "robot_app.h"

namespace tt {

namespace {

// Defaults mirror include/board_config.h to keep lib/tt_core self-contained.
constexpr uint8_t CH_ESC_TOP = 0U;
constexpr uint8_t CH_ESC_BOT = 1U;
constexpr uint8_t CH_SERVO_PAN = 2U;
constexpr uint8_t CH_SERVO_TILT = 3U;
constexpr uint8_t CH_SERVO_ROLL = 4U;
constexpr uint8_t CH_SERVO_FEED = 5U;

constexpr uint16_t SERVO_HARD_MIN_US = 600U;
constexpr uint16_t SERVO_HARD_MAX_US = 2400U;
constexpr uint16_t ESC_HARD_MIN_US = 1000U;
constexpr uint16_t ESC_HARD_MAX_US = 2000U;
constexpr uint32_t ESC_ARM_DWELL_MS = 2000U;
constexpr uint8_t JAM_MISS_THRESHOLD = 3U;
constexpr uint16_t STEPPER_FULL_STEPS_PER_REV = 200U;
constexpr uint16_t STEPPER_MICROSTEPS = 16U;

constexpr uint16_t ESC_DEFAULT_RAMP_PERMILLE_PER_SEC = 1000U;
constexpr uint16_t ESC_DEFAULT_SPOOL_SETTLE_MS = 100U;
constexpr uint16_t FEED_DEFAULT_PUSH_TIMEOUT_MS = 1500U;
constexpr uint16_t PAN_TILT_SLEW_US_PER_SEC = 1800U;
constexpr uint16_t PAN_TILT_MECH_US_PER_SEC = 2500U;
constexpr uint16_t ROLL_SLEW_US_PER_SEC = 2000U;
constexpr uint16_t ROLL_MECH_US_PER_SEC = 2500U;

uint8_t axisChannel(AxisId id) noexcept {
    switch (id) {
        case AxisId::Feed:
            return CH_SERVO_FEED;
        case AxisId::Pan:
            return CH_SERVO_PAN;
        case AxisId::Tilt:
            return CH_SERVO_TILT;
        case AxisId::Roll:
            return CH_SERVO_ROLL;
        default:
            return CH_SERVO_FEED;
    }
}

uint16_t clampU16(int32_t value, uint16_t minVal, uint16_t maxVal) noexcept {
    if (value < static_cast<int32_t>(minVal)) {
        return minVal;
    }
    if (value > static_cast<int32_t>(maxVal)) {
        return maxVal;
    }
    return static_cast<uint16_t>(value);
}

void initAxisConfigFromCal(AxisId id, const AxisCalibration& cal, ServoAxis::Config& outCfg) noexcept {
    outCfg.channel = axisChannel(id);
    outCfg.minUs = cal.minUs;
    outCfg.centerUs = cal.centerUs;
    outCfg.maxUs = cal.maxUs;
    outCfg.minDeciDeg = cal.minDeciDeg;
    outCfg.maxDeciDeg = cal.maxDeciDeg;
    outCfg.hardMinUs = SERVO_HARD_MIN_US;
    outCfg.hardMaxUs = SERVO_HARD_MAX_US;

    if (id == AxisId::Feed) {
        outCfg.slewLimitUsPerSec = 0U;
        outCfg.mechSpeedUsPerSec = 0U;
    } else if (id == AxisId::Roll) {
        outCfg.slewLimitUsPerSec = ROLL_SLEW_US_PER_SEC;
        outCfg.mechSpeedUsPerSec = ROLL_MECH_US_PER_SEC;
    } else {
        outCfg.slewLimitUsPerSec = PAN_TILT_SLEW_US_PER_SEC;
        outCfg.mechSpeedUsPerSec = PAN_TILT_MECH_US_PER_SEC;
    }
}

} // namespace

bool RobotApp::isHalValid(const AppHal& hal) noexcept {
    return (hal.safety != nullptr) &&
           (hal.pwm != nullptr) &&
           (hal.stepper != nullptr) &&
           (hal.storage != nullptr) &&
           (hal.display != nullptr);
}

void RobotApp::applyCalibrationToModules() noexcept {
    EscController::Config escCfg{};
    escCfg.topChannel = CH_ESC_TOP;
    escCfg.bottomChannel = CH_ESC_BOT;
    escCfg.minUs = cal_.escMinUs;
    escCfg.neutralUs = cal_.escNeutralUs;
    escCfg.maxUs = cal_.escMaxUs;
    escCfg.deadbandHalfUs = cal_.escDeadbandHalfUs;
    escCfg.hardMinUs = ESC_HARD_MIN_US;
    escCfg.hardMaxUs = ESC_HARD_MAX_US;
    escCfg.armDwellMs = ESC_ARM_DWELL_MS;
    escCfg.rampPermillePerSec = ESC_DEFAULT_RAMP_PERMILLE_PER_SEC;
    escCfg.spoolSettleMs = ESC_DEFAULT_SPOOL_SETTLE_MS;
    escCfg.isTopInverted = (cal_.escInvertFlags & ESC_FLAG_TOP_INVERT) != 0U;
    escCfg.isBottomInverted = (cal_.escInvertFlags & ESC_FLAG_BOT_INVERT) != 0U;
    (void)esc_.configure(escCfg);

    for (std::size_t i = 0U; i < axes_.size(); ++i) {
        ServoAxis::Config axisCfg{};
        initAxisConfigFromCal(static_cast<AxisId>(i), cal_.axes[i], axisCfg);
        (void)axes_[i].configure(axisCfg);
    }

    FeederFsm::Config feederCfg{};
    feederCfg.minDwellMs = cal_.feedMinDwellMs;
    feederCfg.maxDwellMs = cal_.feedMaxDwellMs;
    feederCfg.launchClearanceMs = cal_.launchClearanceMs;
    feederCfg.pushTimeoutMs = FEED_DEFAULT_PUSH_TIMEOUT_MS;
    feederCfg.jamMissThreshold = JAM_MISS_THRESHOLD;
    feederCfg.stepperStepRateHz =
        rpmX10ToStepRateHz(cal_.stepperRpmX10, STEPPER_FULL_STEPS_PER_REV, STEPPER_MICROSTEPS);
    feederCfg.isStepperClockwise = (cal_.sensorFlags & SENSOR_FLAG_STEPPER_DIR_CW) != 0U;
    feederCfg.isOpenLoopFallback = (cal_.sensorFlags & SENSOR_FLAG_OPEN_LOOP_FALLBACK) != 0U;
    sequencer_.configureFeeder(feederCfg);
    sequencer_.configureSession(session_);
}

void RobotApp::buildSequencerContext(const AppHal& hal, DrillSequencer::HardwareContext& outHw) noexcept {
    outHw.safety = hal.safety;
    outHw.esc = &esc_;
    outHw.feedAxis = &axes_[static_cast<std::size_t>(AxisId::Feed)];
    outHw.panAxis = &axes_[static_cast<std::size_t>(AxisId::Pan)];
    outHw.tiltAxis = &axes_[static_cast<std::size_t>(AxisId::Tilt)];
    outHw.rollAxis = &axes_[static_cast<std::size_t>(AxisId::Roll)];
    outHw.pwm = hal.pwm;
    outHw.stepper = hal.stepper;
    outHw.cal = &cal_;
}

ErrorCode RobotApp::initialize(uint32_t nowMs, const AppHal& hal) noexcept {
    if (!isHalValid(hal)) {
        return ErrorCode::InvalidArgument;
    }

    commandBus_.clear();
    menu_.reset();
    lcdShadow_.invalidateAll();
    hasPendingDiag_ = false;
    pendingDiagTopic_ = 0;
    lastCommandStatus_ = ErrorCode::Ok;
    needsLcdRender_ = true;
    lastLcdRenderMs_ = nowMs;

    const ErrorCode loadErr = configStore_.load(*hal.storage, cal_);
    isUsingDefaultCal_ = (loadErr != ErrorCode::Ok) || configStore_.isUsingDefaults();

    applyCalibrationToModules();
    sequencer_.seedRandom(nowMs ^ 0xA5A53C3CUL);

    hal.stepper->setEnabled(false);

    // Park feeder at Min (ready to load cup) and head axes at calibrated Center.
    const std::size_t feedIdx = static_cast<std::size_t>(AxisId::Feed);
    (void)axes_[feedIdx].setTargetPulseUs(cal_.axes[feedIdx].minUs, nowMs, false);
    for (std::size_t i = static_cast<std::size_t>(AxisId::Pan); i < axes_.size(); ++i) {
        (void)axes_[i].moveToCenter(nowMs);
    }

    (void)esc_.disarm(*hal.pwm);
    bool initPwmOk = (esc_.update(nowMs, *hal.pwm) == ErrorCode::Ok);
    for (std::size_t i = 0U; i < axes_.size(); ++i) {
        if (axes_[i].update(nowMs, *hal.pwm) != ErrorCode::Ok) {
            initPwmOk = false;
        }
    }

    if (hal.safety->isSafeToEnableOutputs() && initPwmOk) {
        (void)hal.pwm->setOutputEnabled(true);
    } else {
        (void)hal.pwm->setOutputEnabled(false);
    }

    UiSnapshot snap{};
    buildSnapshot(hal, snap);
    menu_.render(snap, lcdShadow_);
    needsLcdRender_ = false;
    isInitialized_ = true;

    return (loadErr == ErrorCode::StorageCorrupt) ? ErrorCode::StorageCorrupt : ErrorCode::Ok;
}

void RobotApp::stopOutputsSafe(uint32_t nowMs, const AppHal& hal, bool latchEscFault) noexcept {
    hal.stepper->setEnabled(false);
    DrillSequencer::HardwareContext hw{};
    buildSequencerContext(hal, hw);
    sequencer_.stop(nowMs, hw);
    if (latchEscFault) {
        esc_.faultLockout(*hal.pwm);
    } else {
        (void)esc_.disarm(*hal.pwm);
    }
    (void)hal.pwm->setOutputEnabled(false);
    needsLcdRender_ = true;
}

void RobotApp::handleCalEndpoint(
    AxisId axisId,
    uint8_t endpointKind,
    uint16_t pulseUs,
    const AppHal& hal) noexcept {
    const SystemState state = hal.safety->getState();
    if ((state != SystemState::Idle) && (state != SystemState::Calibrating)) {
        lastCommandStatus_ = ErrorCode::SafetyInterlock;
        return;
    }

    const std::size_t idx = static_cast<std::size_t>(axisId);
    if (idx >= axes_.size()) {
        lastCommandStatus_ = ErrorCode::OutOfRange;
        return;
    }

    AxisCalibration updated = cal_.axes[idx];
    if (endpointKind == 0U) {
        updated.minUs = pulseUs;
    } else if (endpointKind == 1U) {
        updated.centerUs = pulseUs;
    } else {
        updated.maxUs = pulseUs;
    }

    CalibrationRecord candidate = cal_;
    candidate.axes[idx] = updated;
    if (!validateCalibrationFields(candidate)) {
        lastCommandStatus_ = ErrorCode::OutOfRange;
        return;
    }

    cal_.axes[idx] = updated;
    ServoAxis::Config axisCfg{};
    initAxisConfigFromCal(axisId, cal_.axes[idx], axisCfg);
    lastCommandStatus_ = axes_[idx].configure(axisCfg);
}

void RobotApp::dispatchCommand(
    const Command& cmd,
    uint32_t nowMs,
    bool isExtEStopActive,
    bool isOpticalStuck,
    const AppHal& hal) noexcept {
    const SystemState state = hal.safety->getState();
    needsLcdRender_ = true;

    switch (cmd.type) {
        case CommandType::EmergencyStop:
            hal.safety->triggerEmergencyStop();
            stopOutputsSafe(nowMs, hal, true);
            lastCommandStatus_ = ErrorCode::Ok;
            return;

        case CommandType::ClearFault: {
            const ErrorCode err = hal.safety->clearFault(isExtEStopActive, isOpticalStuck);
            lastCommandStatus_ = err;
            if (err == ErrorCode::Ok) {
                (void)esc_.disarm(*hal.pwm);
                DrillSequencer::HardwareContext hw{};
                buildSequencerContext(hal, hw);
                sequencer_.stop(nowMs, hw);
                if (hal.safety->isSafeToEnableOutputs()) {
                    (void)hal.pwm->setOutputEnabled(true);
                }
            }
            return;
        }

        case CommandType::StartDrill: {
            if (state == SystemState::Calibrating) {
                (void)hal.safety->requestTransition(SystemState::Idle);
            }
            sequencer_.configureSession(session_);
            DrillSequencer::HardwareContext hw{};
            buildSequencerContext(hal, hw);
            lastCommandStatus_ = sequencer_.start(nowMs, hw);
            return;
        }

        case CommandType::PauseDrill: {
            DrillSequencer::HardwareContext hw{};
            buildSequencerContext(hal, hw);
            lastCommandStatus_ = sequencer_.pause(nowMs, hw);
            return;
        }

        case CommandType::ResumeDrill: {
            DrillSequencer::HardwareContext hw{};
            buildSequencerContext(hal, hw);
            lastCommandStatus_ = sequencer_.resume(nowMs, hw);
            return;
        }

        case CommandType::StopDrill: {
            DrillSequencer::HardwareContext hw{};
            buildSequencerContext(hal, hw);
            sequencer_.stop(nowMs, hw);
            lastCommandStatus_ = ErrorCode::Ok;
            return;
        }

        case CommandType::SetSpinMode:
            if ((cmd.arg0 >= 0) && (cmd.arg0 < static_cast<int16_t>(SpinMode::Count)) &&
                (cmd.arg1 >= 0) && (cmd.arg1 <= static_cast<int16_t>(ShotKinematics::MAX_SPIN_INTENSITY))) {
                session_.spinMode = static_cast<SpinMode>(cmd.arg0);
                session_.spinIntensity = static_cast<uint8_t>(cmd.arg1);
                sequencer_.configureSession(session_);
                lastCommandStatus_ = ErrorCode::Ok;
            } else {
                lastCommandStatus_ = ErrorCode::OutOfRange;
            }
            return;

        case CommandType::SetSpeedTier:
            if ((cmd.arg0 >= 0) && (cmd.arg0 < static_cast<int16_t>(SpeedTier::Count))) {
                session_.speedTier = static_cast<SpeedTier>(cmd.arg0);
                sequencer_.configureSession(session_);
                lastCommandStatus_ = ErrorCode::Ok;
            } else {
                lastCommandStatus_ = ErrorCode::OutOfRange;
            }
            return;

        case CommandType::SetCustomThrottle:
            session_.customTopPermille = static_cast<int16_t>(
                (cmd.arg0 < -1000) ? -1000 : ((cmd.arg0 > 1000) ? 1000 : cmd.arg0));
            session_.customBotPermille = static_cast<int16_t>(
                (cmd.arg1 < -1000) ? -1000 : ((cmd.arg1 > 1000) ? 1000 : cmd.arg1));
            session_.speedTier = SpeedTier::Custom;
            sequencer_.configureSession(session_);
            lastCommandStatus_ = ErrorCode::Ok;
            return;

        case CommandType::SetDrillMode:
            if ((cmd.arg0 >= 0) && (cmd.arg0 < static_cast<int16_t>(DrillMode::Count))) {
                session_.drillMode = static_cast<DrillMode>(cmd.arg0);
                if (session_.drillMode == DrillMode::Preset) {
                    const uint8_t count = getPresetDrillCount();
                    if ((cmd.arg1 >= 0) && (cmd.arg1 < static_cast<int16_t>(count))) {
                        session_.presetIndex = static_cast<uint8_t>(cmd.arg1);
                    }
                } else if ((cmd.arg1 >= 0) && (cmd.arg1 < static_cast<int16_t>(session_.laneCount))) {
                    session_.fixedLaneIndex = static_cast<uint8_t>(cmd.arg1);
                }
                sequencer_.configureSession(session_);
                lastCommandStatus_ = ErrorCode::Ok;
            } else {
                lastCommandStatus_ = ErrorCode::OutOfRange;
            }
            return;

        case CommandType::SetCadenceBpm:
            if ((cmd.arg0 >= 25) && (cmd.arg0 <= 100)) {
                session_.cadenceBpm = static_cast<uint16_t>(cmd.arg0);
                sequencer_.configureSession(session_);
                lastCommandStatus_ = ErrorCode::Ok;
            } else {
                lastCommandStatus_ = ErrorCode::OutOfRange;
            }
            return;

        case CommandType::SetDryRun:
            if ((cmd.arg0 == 0) || (cmd.arg0 == 1)) {
                session_.isDryRun = (cmd.arg0 != 0);
                esc_.setDryRun(session_.isDryRun);
                sequencer_.configureSession(session_);
                lastCommandStatus_ = ErrorCode::Ok;
            } else {
                lastCommandStatus_ = ErrorCode::OutOfRange;
            }
            return;

        case CommandType::ManualJogAxis: {
            if ((state != SystemState::Idle) && (state != SystemState::Calibrating)) {
                lastCommandStatus_ = ErrorCode::SafetyInterlock;
                return;
            }
            if (cmd.targetIndex >= axes_.size()) {
                lastCommandStatus_ = ErrorCode::OutOfRange;
                return;
            }
            if (state == SystemState::Idle) {
                (void)hal.safety->requestTransition(SystemState::Calibrating);
            }
            ServoAxis& axis = axes_[cmd.targetIndex];
            const int32_t requested =
                ((cmd.flags & 0x01U) != 0U)
                    ? (static_cast<int32_t>(axis.getCurrentPulseUs()) + static_cast<int32_t>(cmd.arg0))
                    : static_cast<int32_t>(cmd.arg0);
            const uint16_t clampedUs = clampU16(requested, SERVO_HARD_MIN_US, SERVO_HARD_MAX_US);
            lastCommandStatus_ = axis.setTargetPulseUs(clampedUs, nowMs, true);
            return;
        }

        case CommandType::ManualSetEscPct:
            if (cmd.arg0 == 0) {
                lastCommandStatus_ = esc_.disarm(*hal.pwm);
                return;
            }
            if (!esc_.isReady()) {
                lastCommandStatus_ = ErrorCode::NotReady;
                return;
            }
            {
                const int16_t permille = static_cast<int16_t>(cmd.arg0 * 10);
                int16_t top = esc_.getCurrentTopPermille();
                int16_t bot = esc_.getCurrentBotPermille();
                if (cmd.targetIndex == 0U) {
                    top = permille;
                } else if (cmd.targetIndex == 1U) {
                    bot = permille;
                } else {
                    top = permille;
                    bot = permille;
                }
                lastCommandStatus_ = esc_.setTargetThrottle(top, bot, nowMs);
            }
            return;

        case CommandType::CalibrateSetMin:
            handleCalEndpoint(
                static_cast<AxisId>(cmd.targetIndex),
                0U,
                clampU16(cmd.arg0, SERVO_HARD_MIN_US, SERVO_HARD_MAX_US),
                hal);
            return;

        case CommandType::CalibrateSetCenter:
            handleCalEndpoint(
                static_cast<AxisId>(cmd.targetIndex),
                1U,
                clampU16(cmd.arg0, SERVO_HARD_MIN_US, SERVO_HARD_MAX_US),
                hal);
            return;

        case CommandType::CalibrateSetMax:
            handleCalEndpoint(
                static_cast<AxisId>(cmd.targetIndex),
                2U,
                clampU16(cmd.arg0, SERVO_HARD_MIN_US, SERVO_HARD_MAX_US),
                hal);
            return;

        case CommandType::CalibrateCommit:
            lastCommandStatus_ = configStore_.save(*hal.storage, cal_, hal.safety->getState());
            if (lastCommandStatus_ == ErrorCode::Ok) {
                isUsingDefaultCal_ = false;
                if (hal.safety->getState() == SystemState::Calibrating) {
                    (void)hal.safety->requestTransition(SystemState::Idle);
                }
            }
            return;

        case CommandType::CalibrateReset:
            if ((state != SystemState::Idle) && (state != SystemState::Calibrating)) {
                lastCommandStatus_ = ErrorCode::SafetyInterlock;
                return;
            }
            initDefaultCalibration(cal_);
            applyCalibrationToModules();
            isUsingDefaultCal_ = true;
            lastCommandStatus_ = ErrorCode::Ok;
            return;

        case CommandType::RequestDiagnostics:
            hasPendingDiag_ = true;
            pendingDiagTopic_ = cmd.arg0;
            lastCommandStatus_ = ErrorCode::Ok;
            return;

        case CommandType::None:
        default:
            lastCommandStatus_ = ErrorCode::InvalidArgument;
            return;
    }
}

void RobotApp::onInputEvent(const InputEvent& ev, uint32_t nowMs, const AppHal& hal) noexcept {
    (void)nowMs;
    if (!isHalValid(hal)) {
        return;
    }
    UiSnapshot snap{};
    buildSnapshot(hal, snap);
    menu_.handleEvent(ev, snap, commandBus_);
    needsLcdRender_ = true;
}

void RobotApp::tick(
    uint32_t nowMs,
    bool hasOpticalTrigger,
    bool isExtEStopActive,
    bool isOpticalStuck,
    const AppHal& hal) noexcept {
    if (!isInitialized_ || !isHalValid(hal)) {
        return;
    }

    if (isExtEStopActive && (hal.safety->getState() != SystemState::EmergencyStop)) {
        hal.safety->triggerEmergencyStop();
        stopOutputsSafe(nowMs, hal, true);
    }

    const SystemState preState = hal.safety->getState();
    if (isOpticalStuck &&
        ((preState == SystemState::Arming) || (preState == SystemState::Running))) {
        hal.safety->raiseFault(FaultCode::OpticalStuck);
        stopOutputsSafe(nowMs, hal, true);
    }

    Command cmd{};
    uint8_t processed = 0U;
    while ((processed < MAX_COMMANDS_PER_TICK) && commandBus_.poll(cmd)) {
        dispatchCommand(cmd, nowMs, isExtEStopActive, isOpticalStuck, hal);
        ++processed;
    }

    const SystemState state = hal.safety->getState();
    if ((state == SystemState::Arming) ||
        (state == SystemState::Running) ||
        (state == SystemState::Paused) ||
        (sequencer_.getPhase() != SeqPhase::Stopped)) {
        DrillSequencer::HardwareContext hw{};
        buildSequencerContext(hal, hw);
        sequencer_.update(nowMs, hasOpticalTrigger, hw);
    } else if ((state == SystemState::Idle) || (state == SystemState::Calibrating)) {
        const ErrorCode escErr = esc_.update(nowMs, *hal.pwm);
        bool anyFault = (escErr == ErrorCode::HardwareFault) || (escErr == ErrorCode::Timeout);
        for (std::size_t i = 0U; i < axes_.size(); ++i) {
            const ErrorCode axisErr = axes_[i].update(nowMs, *hal.pwm);
            if ((axisErr == ErrorCode::HardwareFault) || (axisErr == ErrorCode::Timeout)) {
                anyFault = true;
            }
        }
        if (anyFault) {
            hal.safety->raiseFault(FaultCode::I2cBusError);
            stopOutputsSafe(nowMs, hal, true);
        }
    }

    if (needsLcdRender_ || (static_cast<uint32_t>(nowMs - lastLcdRenderMs_) >= LCD_RENDER_PERIOD_MS)) {
        UiSnapshot snap{};
        buildSnapshot(hal, snap);
        menu_.render(snap, lcdShadow_);
        lastLcdRenderMs_ = nowMs;
        needsLcdRender_ = false;
    }

    (void)lcdShadow_.flushSlice(*hal.display, LCD_CHARS_PER_TICK);
}

void RobotApp::setTimingStats(uint32_t minLoopUs, uint32_t maxLoopUs) noexcept {
    minLoopUs_ = minLoopUs;
    maxLoopUs_ = maxLoopUs;
}

void RobotApp::setI2cStats(uint32_t errors, uint32_t recoveries) noexcept {
    i2cErrors_ = errors;
    i2cRecoveries_ = recoveries;
}

bool RobotApp::consumeDiagnosticRequest(int16_t& outTopic) noexcept {
    if (!hasPendingDiag_) {
        return false;
    }
    outTopic = pendingDiagTopic_;
    hasPendingDiag_ = false;
    return true;
}

void RobotApp::buildSnapshot(const AppHal& hal, UiSnapshot& outSnap) const noexcept {
    outSnap.systemState = (hal.safety != nullptr) ? hal.safety->getState() : SystemState::Boot;
    outSnap.faultCode = (hal.safety != nullptr) ? hal.safety->getFault() : FaultCode::None;
    outSnap.drillMode = session_.drillMode;
    outSnap.laneIndex =
        (outSnap.systemState == SystemState::Running) ? sequencer_.getCurrentLane() : session_.fixedLaneIndex;
    outSnap.laneCount = session_.laneCount;
    outSnap.spinMode = session_.spinMode;
    outSnap.spinIntensity = session_.spinIntensity;
    outSnap.speedTier = session_.speedTier;
    outSnap.cadenceBpm = session_.cadenceBpm;
    outSnap.presetIndex = session_.presetIndex;
    outSnap.isDryRun = session_.isDryRun;
    outSnap.shotsFired = sequencer_.getShotsFired();
    outSnap.consecutiveMisses = sequencer_.getConsecutiveMisses();

    const uint8_t calAxis = menu_.getSelectedCalAxis();
    outSnap.activeCalAxis = (calAxis < axes_.size()) ? calAxis : 0U;
    outSnap.activeCalPulseUs = axes_[outSnap.activeCalAxis].getCurrentPulseUs();
    outSnap.minLoopUs = minLoopUs_;
    outSnap.maxLoopUs = maxLoopUs_;
    outSnap.i2cErrors = i2cErrors_;
    outSnap.i2cRecoveries = i2cRecoveries_;
    outSnap.calSeq = configStore_.getActiveSequence();
}

CommandBus& RobotApp::getCommandBus() noexcept {
    return commandBus_;
}

const CalibrationRecord& RobotApp::getCalibration() const noexcept {
    return cal_;
}

const ConfigStore& RobotApp::getConfigStore() const noexcept {
    return configStore_;
}

const DrillSequencer& RobotApp::getSequencer() const noexcept {
    return sequencer_;
}

const EscController& RobotApp::getEsc() const noexcept {
    return esc_;
}

const ServoAxis& RobotApp::getAxis(AxisId id) const noexcept {
    const std::size_t idx = static_cast<std::size_t>(id);
    return axes_[(idx < axes_.size()) ? idx : 0U];
}

const MenuController& RobotApp::getMenu() const noexcept {
    return menu_;
}

const LcdShadowBuffer& RobotApp::getLcdShadow() const noexcept {
    return lcdShadow_;
}

ErrorCode RobotApp::getLastCommandStatus() const noexcept {
    return lastCommandStatus_;
}

bool RobotApp::isUsingDefaultCalibration() const noexcept {
    return isUsingDefaultCal_;
}

} // namespace tt
