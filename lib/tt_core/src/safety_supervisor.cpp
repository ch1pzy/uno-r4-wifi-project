/**
 * @file safety_supervisor.cpp
 * @brief Implementation of the SafetySupervisor FSM and WDT heartbeat gate.
 */

#include "safety_supervisor.h"

namespace tt {

void SafetySupervisor::initialize(bool wasWatchdogReset) noexcept {
    if (wasWatchdogReset) {
        state_ = SystemState::Fault;
        fault_ = FaultCode::WatchdogReset;
    } else {
        state_ = SystemState::Idle;
        fault_ = FaultCode::None;
    }
}

void SafetySupervisor::triggerEmergencyStop() noexcept {
    state_ = SystemState::EmergencyStop;
    fault_ = FaultCode::EmergencyStop;
}

void SafetySupervisor::raiseFault(FaultCode fault) noexcept {
    if (fault == FaultCode::None) {
        return;
    }
    if (state_ == SystemState::EmergencyStop) {
        return;
    }
    state_ = SystemState::Fault;
    fault_ = fault;
}

ErrorCode SafetySupervisor::clearFault(bool isEStopInputActive, bool isOpticalStuck) noexcept {
    if ((state_ != SystemState::Fault) && (state_ != SystemState::EmergencyStop)) {
        return ErrorCode::Ok;
    }
    if (isEStopInputActive || isOpticalStuck) {
        return ErrorCode::SafetyInterlock;
    }
    fault_ = FaultCode::None;
    state_ = SystemState::Idle;
    return ErrorCode::Ok;
}

ErrorCode SafetySupervisor::requestTransition(SystemState nextState) noexcept {
    if ((state_ == SystemState::Boot) ||
        (state_ == SystemState::Fault) ||
        (state_ == SystemState::EmergencyStop)) {
        return ErrorCode::SafetyInterlock;
    }

    if (nextState == state_) {
        return ErrorCode::Ok;
    }

    bool isAllowed = false;
    switch (state_) {
        case SystemState::Idle:
            isAllowed = (nextState == SystemState::Arming) ||
                        (nextState == SystemState::Calibrating);
            break;
        case SystemState::Arming:
            isAllowed = (nextState == SystemState::Running) ||
                        (nextState == SystemState::Idle);
            break;
        case SystemState::Running:
            isAllowed = (nextState == SystemState::Paused) ||
                        (nextState == SystemState::Idle);
            break;
        case SystemState::Paused:
            isAllowed = (nextState == SystemState::Running) ||
                        (nextState == SystemState::Idle);
            break;
        case SystemState::Calibrating:
            isAllowed = (nextState == SystemState::Idle);
            break;
        default:
            isAllowed = false;
            break;
    }

    if (!isAllowed) {
        return ErrorCode::SafetyInterlock;
    }

    state_ = nextState;
    return ErrorCode::Ok;
}

bool SafetySupervisor::shouldRefreshWatchdog(uint32_t currentIsrTickCount) noexcept {
    if (!isHeartbeatInitialized_) {
        lastHeartbeat_ = currentIsrTickCount;
        isHeartbeatInitialized_ = true;
        return true;
    }
    if (currentIsrTickCount != lastHeartbeat_) {
        lastHeartbeat_ = currentIsrTickCount;
        return true;
    }
    return false;
}

SystemState SafetySupervisor::getState() const noexcept {
    return state_;
}

FaultCode SafetySupervisor::getFault() const noexcept {
    return fault_;
}

bool SafetySupervisor::isFaulted() const noexcept {
    return (state_ == SystemState::Fault) || (state_ == SystemState::EmergencyStop);
}

bool SafetySupervisor::isSafeToEnableOutputs() const noexcept {
    return (state_ == SystemState::Idle) ||
           (state_ == SystemState::Arming) ||
           (state_ == SystemState::Running) ||
           (state_ == SystemState::Paused) ||
           (state_ == SystemState::Calibrating);
}

bool SafetySupervisor::isStepperAllowed() const noexcept {
    return (state_ == SystemState::Running) || (state_ == SystemState::Calibrating);
}

} // namespace tt
