#pragma once

/**
 * @file optical_irq.h
 * @brief Renesas RA4M1 R_ICU external interrupt driver for the pre-wheel IR
 *        break-beam sensor (`D8 / P304 / IRQ9`) with hardware digital filtering.
 */

#include <cstdint>

#include <Arduino.h>
#include <IRQManager.h>

#include "optical_filter.h"
#include "port_io.h"
#include "spsc_ring_buffer.h"
#include "tt_types.h"

namespace tt::hal {

/**
 * @brief Captures pre-wheel optical break-beam edges in `IRQ9` at NVIC priority 6.
 *
 * Uses FSP `R_ICU` directly instead of Arduino `attachInterrupt()` so the
 * hardware digital noise filter (`PCLK/64`) and explicit NVIC priority
 * (`IRQ_PRIO_OPTICAL`) can be enabled cleanly.
 */
class OpticalIrq {
  public:
    /** @brief Constructs an uninitialized optical trigger interrupt driver. */
    OpticalIrq() noexcept;

    /** @brief Disables and closes the external interrupt on destruction. */
    ~OpticalIrq();

    OpticalIrq(const OpticalIrq&) = delete;
    OpticalIrq& operator=(const OpticalIrq&) = delete;

    /**
     * @brief Configures `D8 / IRQ9` with digital noise filtering and starts capture.
     *
     * @param cfg Polarity, glitch rejection, lockout, and stuck timeout thresholds.
     * @return True if ICU channel opened and enabled cleanly; false otherwise.
     */
    [[nodiscard]] bool begin(const OpticalTriggerFilter::Config& cfg) noexcept;

    /** @brief Disables and closes the ICU channel. */
    void end() noexcept;

    /**
     * @brief Dequeues the next validated optical ball trigger event.
     *
     * @param outEvent Destination record updated only when returning true.
     * @return True if a shot event was popped; false if empty.
     */
    [[nodiscard]] bool pollShotEvent(OpticalShotEvent& outEvent) noexcept;

    /** @brief Returns true if the IR beam is currently broken/occluded. */
    bool isBeamOccluded() const noexcept;

    /**
     * @brief Returns true if the beam has remained continuously occluded past timeout.
     *
     * @param nowMillis Current monotonic millisecond timestamp.
     * @return True if stuck occluded.
     */
    bool isBeamStuck(uint32_t nowMillis) const noexcept;

    /** @brief Returns count of short glitch edges rejected by software filter. */
    uint32_t getGlitchRejectedCount() const noexcept;

    /** @brief Returns count of valid pulses suppressed during re-arm lockout. */
    uint32_t getLockoutRejectedCount() const noexcept;

  private:
    static void irqCallback(external_irq_callback_args_t* args);
    void handleEdge() noexcept;

    icu_instance_ctrl_t irqCtrl_{};
    external_irq_cfg_t irqCfg_{};
    bool isStarted_{false};

    PortPin irPin_{nullptr, 0U};
    OpticalTriggerFilter filter_{};
    SpscRingBuffer<OpticalShotEvent, OpticalTriggerFilter::EVENT_QUEUE_CAPACITY> shotQueue_{};
};

} // namespace tt::hal
