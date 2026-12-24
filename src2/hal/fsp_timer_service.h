#pragma once

/**
 * @file fsp_timer_service.h
 * @brief Renesas RA4M1 4 kHz FspTimer service driving the A4988 STEP pin and
 *        decimated 1 kHz rotary encoder sampling.
 */

#include <atomic>
#include <cstdint>

#include <FspTimer.h>

#include "encoder_decoder.h"
#include "hal_interfaces.h"
#include "port_io.h"
#include "spsc_ring_buffer.h"
#include "stepper_pulse_gen.h"
#include "tt_types.h"

namespace tt::hal {

/**
 * @brief Hardware timer ISR owner for jitter-free stepping and encoder polling.
 *
 * Consumes one free RA4M1 timer channel (AGT1 or unreserved GPT) at 4 kHz
 * (`tt::board::FSP_TIMER_FREQ_HZ`) with NVIC priority `IRQ_PRIO_TIMER`.
 */
class FspTimerService : public IStepperDriver {
  public:
    /** @brief Constructs an uninitialized timer service instance. */
    FspTimerService() noexcept;

    /** @brief Stops and releases the FSP timer on destruction. */
    ~FspTimerService() override;

    FspTimerService(const FspTimerService&) = delete;
    FspTimerService& operator=(const FspTimerService&) = delete;

    /**
     * @brief Configures GPIO pins, resolves PCNTR handles, and starts the 4 kHz ISR.
     *
     * Leaves A4988 `/EN` HIGH (coils disabled) and `STEP` LOW on startup.
     *
     * @return True if timer allocation and startup succeeded; false otherwise.
     */
    [[nodiscard]] bool begin() noexcept;

    /** @brief Stops the timer ISR and de-energizes the A4988 driver output. */
    void end() noexcept;

    /**
     * @brief Energizes or de-energizes the A4988 via active-LOW `/EN` and arms `t_WAKE`.
     *
     * @param isEnabled True to enable driver coils and stepping; false to disable.
     */
    void setEnabled(bool isEnabled) override;

    /**
     * @brief Sets the A4988 DIR output polarity.
     *
     * @param isClockwise True drives DIR HIGH; false drives DIR LOW.
     */
    void setDirection(bool isClockwise) override;

    /**
     * @brief Sets target agitator microstep frequency (clamped to `tickFreqHz / 2`).
     *
     * @param stepsPerSec Desired microsteps per second (0 pauses stepping).
     */
    void setStepRateHz(uint16_t stepsPerSec) override;

    /** @brief Returns true if the A4988 output stage is currently enabled. */
    bool isEnabled() const override;

    /**
     * @brief Dequeues the next decoded rotary encoder or button event.
     *
     * @param outEvent Destination record updated only when returning true.
     * @return True if an event was popped; false if queue is empty.
     */
    [[nodiscard]] bool pollInputEvent(InputEvent& outEvent) noexcept;

    /** @brief Returns cumulative count of dropped encoder input events. */
    std::size_t getDroppedInputCount() const noexcept;

    /** @brief Returns the monotonic 4 kHz ISR heartbeat counter for WDT gating. */
    uint32_t getHeartbeatCount() const noexcept;

    /** @brief Returns cumulative rising-edge STEP pulses emitted to the A4988. */
    uint32_t getTotalSteps() const noexcept;

  private:
    static void timerCallback(timer_callback_args_t* args);
    void handleTick() noexcept;

    FspTimer timer_{};
    bool isStarted_{false};

    PortPin stepPin_{nullptr, 0U};
    PortPin dirPin_{nullptr, 0U};
    PortPin enPin_{nullptr, 0U};
    PortPin encAPin_{nullptr, 0U};
    PortPin encBPin_{nullptr, 0U};
    PortPin encSwPin_{nullptr, 0U};

    StepperPulseGenerator stepperGen_;
    EncoderDecoder encoder_{};
    SpscRingBuffer<InputEvent, EncoderDecoder::EVENT_QUEUE_CAPACITY> inputQueue_{};

    uint8_t decimationCounter_{0U};
    uint32_t isrMillis_{0U};
    std::atomic<uint32_t> heartbeatCount_{0U};
};

} // namespace tt::hal
