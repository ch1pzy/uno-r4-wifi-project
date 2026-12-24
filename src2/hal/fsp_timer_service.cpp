/**
 * @file fsp_timer_service.cpp
 * @brief Implementation of the Renesas RA4M1 4 kHz stepper + encoder timer ISR.
 */

#include "fsp_timer_service.h"

#include "board_config.h"
#include "critical_section.h"

namespace tt::hal {

FspTimerService::FspTimerService() noexcept
    : stepperGen_(board::FSP_TIMER_FREQ_HZ, board::STEPPER_WAKE_MS) {}

FspTimerService::~FspTimerService() {
    end();
}

bool FspTimerService::begin() noexcept {
    if (isStarted_) {
        return true;
    }

    // Fail-safe defaults: A4988 /EN HIGH (disabled), STEP LOW, DIR HIGH.
    pinMode(board::PIN_STEPPER_EN, OUTPUT);
    digitalWrite(board::PIN_STEPPER_EN, HIGH);
    pinMode(board::PIN_STEPPER_STEP, OUTPUT);
    digitalWrite(board::PIN_STEPPER_STEP, LOW);
    pinMode(board::PIN_STEPPER_DIR, OUTPUT);
    digitalWrite(board::PIN_STEPPER_DIR, HIGH);

    pinMode(board::PIN_ENC_A, INPUT_PULLUP);
    pinMode(board::PIN_ENC_B, INPUT_PULLUP);
    pinMode(board::PIN_ENC_SW, INPUT_PULLUP);

    if (!resolveArduinoPin(board::PIN_STEPPER_STEP, stepPin_) ||
        !resolveArduinoPin(board::PIN_STEPPER_DIR, dirPin_) ||
        !resolveArduinoPin(board::PIN_STEPPER_EN, enPin_) ||
        !resolveArduinoPin(board::PIN_ENC_A, encAPin_) ||
        !resolveArduinoPin(board::PIN_ENC_B, encBPin_) ||
        !resolveArduinoPin(board::PIN_ENC_SW, encSwPin_)) {
        return false;
    }

    writeHigh(enPin_);
    writeLow(stepPin_);

    EncoderDecoder::Config encCfg{};
    encCfg.pulsesPerDetent = 4U;
    encCfg.debounceTicks = 20U;
    encCfg.backHoldMs = board::BACK_HOLD_MS;
    encCfg.estopHoldMs = board::SOFT_ESTOP_HOLD_MS;
    encoder_.configure(encCfg);
    encoder_.reset(readInput(encAPin_), readInput(encBPin_));

    decimationCounter_ = 0U;
    isrMillis_ = 0U;
    heartbeatCount_.store(0U, std::memory_order_relaxed);
    inputQueue_.reset();

    uint8_t timerType = GPT_TIMER;
    const int8_t channel = FspTimer::get_available_timer(timerType);
    if (channel < 0) {
        return false;
    }

    if (!timer_.begin(
            TIMER_MODE_PERIODIC,
            timerType,
            static_cast<uint8_t>(channel),
            static_cast<float>(board::FSP_TIMER_FREQ_HZ),
            50.0f,
            &FspTimerService::timerCallback,
            this)) {
        return false;
    }

    if (!timer_.setup_overflow_irq(board::IRQ_PRIO_TIMER)) {
        timer_.end();
        return false;
    }

    if (!timer_.open() || !timer_.start()) {
        timer_.end();
        return false;
    }

    isStarted_ = true;
    return true;
}

void FspTimerService::end() noexcept {
    if (isStarted_) {
        (void)timer_.stop();
        timer_.end();
        isStarted_ = false;
    }
    if (enPin_.port != nullptr) {
        writeHigh(enPin_);
    }
    if (stepPin_.port != nullptr) {
        writeLow(stepPin_);
    }
    stepperGen_.setEnabled(false);
}

void FspTimerService::setEnabled(bool isEnabled) {
    {
        CriticalSection lock;
        stepperGen_.setEnabled(isEnabled);
    }
    if (enPin_.port != nullptr) {
        if (isEnabled) {
            writeLow(enPin_);
        } else {
            if (stepPin_.port != nullptr) {
                writeLow(stepPin_);
            }
            writeHigh(enPin_);
        }
    }
}

void FspTimerService::setDirection(bool isClockwise) {
    if (dirPin_.port == nullptr) {
        return;
    }
    if (isClockwise) {
        writeHigh(dirPin_);
    } else {
        writeLow(dirPin_);
    }
}

void FspTimerService::setStepRateHz(uint16_t stepsPerSec) {
    CriticalSection lock;
    stepperGen_.setStepRateHz(stepsPerSec);
}

bool FspTimerService::isEnabled() const {
    CriticalSection lock;
    return stepperGen_.isEnabled();
}

bool FspTimerService::pollInputEvent(InputEvent& outEvent) noexcept {
    return inputQueue_.pop(outEvent);
}

std::size_t FspTimerService::getDroppedInputCount() const noexcept {
    return inputQueue_.getDroppedCount();
}

uint32_t FspTimerService::getHeartbeatCount() const noexcept {
    return heartbeatCount_.load(std::memory_order_acquire);
}

uint32_t FspTimerService::getTotalSteps() const noexcept {
    CriticalSection lock;
    return stepperGen_.getTotalSteps();
}

void FspTimerService::timerCallback(timer_callback_args_t* args) {
    if ((args == nullptr) || (args->p_context == nullptr)) {
        return;
    }
    FspTimerService* self = static_cast<FspTimerService*>(const_cast<void*>(args->p_context));
    self->handleTick();
}

void FspTimerService::handleTick() noexcept {
    heartbeatCount_.fetch_add(1U, std::memory_order_release);

    if (stepperGen_.tick()) {
        writeHigh(stepPin_);
    } else {
        writeLow(stepPin_);
    }

    ++decimationCounter_;
    if (decimationCounter_ >= board::ENCODER_DECIMATION) {
        decimationCounter_ = 0U;
        ++isrMillis_;
        const bool isAHigh = readInput(encAPin_);
        const bool isBHigh = readInput(encBPin_);
        const bool isSwPressed = !readInput(encSwPin_);
        encoder_.sample(isAHigh, isBHigh, isSwPressed, isrMillis_, inputQueue_);
    }
}

} // namespace tt::hal
