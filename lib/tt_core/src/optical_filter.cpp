/**
 * @file optical_filter.cpp
 * @brief Implementation of the IR break-beam glitch, lockout, and stuck filter.
 */

#include "optical_filter.h"

namespace tt {

void OpticalTriggerFilter::configure(const Config& cfg) noexcept {
    cfg_ = cfg;
}

void OpticalTriggerFilter::reset(bool isPinHigh) noexcept {
    isOccluded_ = cfg_.isActiveLow ? !isPinHigh : isPinHigh;
    hasLastTrigger_ = false;
    occludedStartUs_ = 0U;
    occludedStartMs_ = 0U;
    lastTriggerMs_ = 0U;
    glitchRejectedCount_ = 0U;
    lockoutRejectedCount_ = 0U;
}

void OpticalTriggerFilter::onEdge(
    bool isPinHigh,
    uint32_t nowMicros,
    uint32_t nowMillis,
    SpscRingBuffer<OpticalShotEvent, EVENT_QUEUE_CAPACITY>& outQueue) noexcept {
    const bool isBroken = cfg_.isActiveLow ? !isPinHigh : isPinHigh;

    if (isBroken && !isOccluded_) {
        isOccluded_ = true;
        occludedStartUs_ = nowMicros;
        occludedStartMs_ = nowMillis;
        return;
    }

    if (!isBroken && isOccluded_) {
        isOccluded_ = false;
        const uint32_t widthUs = nowMicros - occludedStartUs_;

        if (widthUs < cfg_.minPulseUs) {
            ++glitchRejectedCount_;
            return;
        }

        if (hasLastTrigger_ && ((nowMillis - lastTriggerMs_) < cfg_.lockoutMs)) {
            ++lockoutRejectedCount_;
            return;
        }

        hasLastTrigger_ = true;
        lastTriggerMs_ = nowMillis;
        const OpticalShotEvent ev{occludedStartUs_, widthUs};
        (void)outQueue.push(ev);
    }
}

bool OpticalTriggerFilter::isOccluded() const noexcept {
    return isOccluded_;
}

bool OpticalTriggerFilter::isBeamStuck(uint32_t nowMillis) const noexcept {
    return isOccluded_ && ((nowMillis - occludedStartMs_) >= cfg_.stuckTimeoutMs);
}

uint32_t OpticalTriggerFilter::getGlitchRejectedCount() const noexcept {
    return glitchRejectedCount_;
}

uint32_t OpticalTriggerFilter::getLockoutRejectedCount() const noexcept {
    return lockoutRejectedCount_;
}

} // namespace tt
