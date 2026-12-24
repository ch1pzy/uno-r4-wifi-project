/**
 * @file safety_wdt.cpp
 * @brief Implementation of RA4M1 watchdog, reset detection, and `/OE` + `/EN` kill logic.
 */

#include "safety_wdt.h"

#include <Arduino.h>
#include <WDT.h>

#include "board_config.h"

namespace tt::hal {

namespace {

SafetyWdt* g_activeSafetyWdt = nullptr;

} // namespace

bool SafetyWdt::begin(bool enableExtEStop) noexcept {
    // Assert safe disabled hardware state before resolving registers or starting WDT.
    pinMode(board::PIN_PCA_OE, OUTPUT);
    digitalWrite(board::PIN_PCA_OE, HIGH);
    pinMode(board::PIN_STEPPER_EN, OUTPUT);
    digitalWrite(board::PIN_STEPPER_EN, HIGH);

    if (!resolveArduinoPin(board::PIN_PCA_OE, oePin_) ||
        !resolveArduinoPin(board::PIN_STEPPER_EN, stepperEnPin_)) {
        return false;
    }

    applyHardwareKill();

    const bool wasWdtReset =
        (R_SYSTEM->RSTSR1_b.WDTRF != 0U) || (R_SYSTEM->RSTSR1_b.IWDTRF != 0U);
    wasBrownoutReset_ =
        (R_SYSTEM->RSTSR0_b.LVD0RF != 0U) || (R_SYSTEM->RSTSR0_b.LVD1RF != 0U);

    isOutputsRequested_ = false;
    isHardEStopLatched_.store(false, std::memory_order_relaxed);
    supervisor_.initialize(wasWdtReset);

    isExtEStopEnabled_ = enableExtEStop;
    if (isExtEStopEnabled_) {
        pinMode(board::PIN_EXT_ESTOP, INPUT_PULLUP);
        if (!resolveArduinoPin(board::PIN_EXT_ESTOP, extEStopPin_)) {
            return false;
        }
        g_activeSafetyWdt = this;
        attachInterrupt(digitalPinToInterrupt(board::PIN_EXT_ESTOP), &SafetyWdt::extEStopIsr, FALLING);
        if (!readInput(extEStopPin_)) {
            isHardEStopLatched_.store(true, std::memory_order_release);
            supervisor_.triggerEmergencyStop();
        }
    }

    return WDT.begin(board::WDT_TIMEOUT_MS) != 0;
}

void SafetyWdt::applyHardwareKill() noexcept {
    if (oePin_.port != nullptr) {
        writeHigh(oePin_);
    }
    if (stepperEnPin_.port != nullptr) {
        writeHigh(stepperEnPin_);
    }
}

void SafetyWdt::kickBootWatchdog() noexcept {
    WDT.refresh();
}

void SafetyWdt::service(uint32_t currentIsrHeartbeat) noexcept {
    if (isHardEStopLatched_.load(std::memory_order_acquire)) {
        supervisor_.triggerEmergencyStop();
        isHardEStopLatched_.store(false, std::memory_order_release);
    }

    if (supervisor_.isSafeToEnableOutputs() && isOutputsRequested_) {
        if (oePin_.port != nullptr) {
            writeLow(oePin_);
        }
    } else {
        if (oePin_.port != nullptr) {
            writeHigh(oePin_);
        }
    }

    if (!supervisor_.isStepperAllowed() && (stepperEnPin_.port != nullptr)) {
        writeHigh(stepperEnPin_);
    }

    if (supervisor_.shouldRefreshWatchdog(currentIsrHeartbeat)) {
        WDT.refresh();
    }
}

void SafetyWdt::setOutputsRequested(bool isRequested) noexcept {
    isOutputsRequested_ = isRequested;
    if (!isOutputsRequested_ && (oePin_.port != nullptr)) {
        writeHigh(oePin_);
    }
}

SafetySupervisor& SafetyWdt::getSupervisor() noexcept {
    return supervisor_;
}

const SafetySupervisor& SafetyWdt::getSupervisor() const noexcept {
    return supervisor_;
}

bool SafetyWdt::wasBrownoutReset() const noexcept {
    return wasBrownoutReset_;
}

bool SafetyWdt::isExtEStopActive() const noexcept {
    if (!isExtEStopEnabled_ || (extEStopPin_.port == nullptr)) {
        return false;
    }
    return !readInput(extEStopPin_);
}

void SafetyWdt::extEStopIsr() {
    if (g_activeSafetyWdt == nullptr) {
        return;
    }
    g_activeSafetyWdt->applyHardwareKill();
    g_activeSafetyWdt->isHardEStopLatched_.store(true, std::memory_order_release);
}

} // namespace tt::hal
