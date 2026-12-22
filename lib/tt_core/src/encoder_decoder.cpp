/**
 * @file encoder_decoder.cpp
 * @brief Implementation of the quadrature encoder and button hold classifier.
 */

#include "encoder_decoder.h"

namespace tt {

namespace {

constexpr int8_t QUADRATURE_LUT[16] = {
    0, -1, 1, 0,
    1, 0, 0, -1,
    -1, 0, 0, 1,
    0, 1, -1, 0};

uint8_t packPinState(bool isPinAHigh, bool isPinBHigh) noexcept {
    const uint8_t bitA = isPinAHigh ? 2U : 0U;
    const uint8_t bitB = isPinBHigh ? 1U : 0U;
    return static_cast<uint8_t>(bitA | bitB);
}

void emitEvent(
    SpscRingBuffer<InputEvent, EncoderDecoder::EVENT_QUEUE_CAPACITY>& outQueue,
    InputEventType type,
    uint32_t nowMs) noexcept {
    const InputEvent ev{type, nowMs};
    (void)outQueue.push(ev);
}

} // namespace

void EncoderDecoder::configure(const Config& cfg) noexcept {
    cfg_.pulsesPerDetent = (cfg.pulsesPerDetent == 0U) ? 1U : cfg.pulsesPerDetent;
    cfg_.debounceTicks = (cfg.debounceTicks == 0U) ? 1U : cfg.debounceTicks;
    cfg_.backHoldMs = cfg.backHoldMs;
    cfg_.estopHoldMs = (cfg.estopHoldMs < cfg.backHoldMs) ? cfg.backHoldMs : cfg.estopHoldMs;
}

void EncoderDecoder::reset(bool isPinAHigh, bool isPinBHigh) noexcept {
    prevState_ = packPinState(isPinAHigh, isPinBHigh);
    stepAccum_ = 0;
    isRawPressedLast_ = false;
    isDebouncedPressed_ = false;
    debounceCount_ = 0U;
    pressStartMs_ = 0U;
    hasFiredEStop_ = false;
}

void EncoderDecoder::sample(
    bool isPinAHigh,
    bool isPinBHigh,
    bool isButtonPressed,
    uint32_t nowMs,
    SpscRingBuffer<InputEvent, EVENT_QUEUE_CAPACITY>& outQueue) noexcept {
    const uint8_t currState = packPinState(isPinAHigh, isPinBHigh);
    const uint8_t lutIndex = static_cast<uint8_t>(((static_cast<uint32_t>(prevState_) << 2U) | currState) & 0x0FU);
    prevState_ = currState;

    const int8_t delta = QUADRATURE_LUT[lutIndex];
    if (delta != 0) {
        stepAccum_ = static_cast<int8_t>(stepAccum_ + delta);
        const int8_t threshold = static_cast<int8_t>(cfg_.pulsesPerDetent);
        if (stepAccum_ >= threshold) {
            stepAccum_ = 0;
            emitEvent(outQueue, InputEventType::RotateCw, nowMs);
        } else if (stepAccum_ <= static_cast<int8_t>(-threshold)) {
            stepAccum_ = 0;
            emitEvent(outQueue, InputEventType::RotateCcw, nowMs);
        }
    }

    if (isButtonPressed == isRawPressedLast_) {
        if (debounceCount_ < cfg_.debounceTicks) {
            ++debounceCount_;
        }
    } else {
        isRawPressedLast_ = isButtonPressed;
        debounceCount_ = 1U;
    }

    if (debounceCount_ >= cfg_.debounceTicks) {
        if (isRawPressedLast_ != isDebouncedPressed_) {
            isDebouncedPressed_ = isRawPressedLast_;
            if (isDebouncedPressed_) {
                pressStartMs_ = nowMs;
                hasFiredEStop_ = false;
            } else if (!hasFiredEStop_) {
                const uint32_t holdMs = nowMs - pressStartMs_;
                const InputEventType releaseType =
                    (holdMs >= static_cast<uint32_t>(cfg_.backHoldMs))
                        ? InputEventType::LongPressBack
                        : InputEventType::ShortPress;
                emitEvent(outQueue, releaseType, nowMs);
            }
        }
    }

    if (isDebouncedPressed_ && !hasFiredEStop_) {
        const uint32_t holdMs = nowMs - pressStartMs_;
        if (holdMs >= static_cast<uint32_t>(cfg_.estopHoldMs)) {
            hasFiredEStop_ = true;
            emitEvent(outQueue, InputEventType::LongPressEStop, nowMs);
        }
    }
}

bool EncoderDecoder::isButtonDebouncedPressed() const noexcept {
    return isDebouncedPressed_;
}

} // namespace tt
