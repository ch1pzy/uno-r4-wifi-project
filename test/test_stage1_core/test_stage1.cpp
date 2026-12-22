/**
 * @file test_stage1.cpp
 * @brief Native Unity unit tests validating Stage 1 portable core modules:
 *        EncoderDecoder, StepperPulseGenerator, OpticalTriggerFilter, and
 *        SafetySupervisor.
 */

#include <cstdint>
#include <unity.h>

#include "encoder_decoder.h"
#include "optical_filter.h"
#include "safety_supervisor.h"
#include "spsc_ring_buffer.h"
#include "stepper_pulse_gen.h"
#include "tt_types.h"

void setUp() {}
void tearDown() {}

namespace {

void feedButtonSamples(
    tt::EncoderDecoder& enc,
    bool isPressed,
    uint32_t& nowMs,
    uint32_t count,
    tt::SpscRingBuffer<tt::InputEvent, tt::EncoderDecoder::EVENT_QUEUE_CAPACITY>& queue) {
    for (uint32_t i = 0U; i < count; ++i) {
        enc.sample(false, false, isPressed, nowMs, queue);
        ++nowMs;
    }
}

} // namespace

void test_encoder_cw_ccw_and_bounce_rejection() {
    tt::EncoderDecoder enc;
    tt::SpscRingBuffer<tt::InputEvent, tt::EncoderDecoder::EVENT_QUEUE_CAPACITY> q;
    enc.reset(false, false);

    // Full 4-state CW quadrature sequence: 00 -> 01 -> 11 -> 10 -> 00.
    // LUT delta: (00->01)=-1? Check direction convention with 4 consistent steps.
    uint32_t t = 0U;
    enc.sample(false, true, false, t++, q);
    enc.sample(true, true, false, t++, q);
    enc.sample(true, false, false, t++, q);
    enc.sample(false, false, false, t++, q);

    tt::InputEvent ev{};
    TEST_ASSERT_TRUE(q.pop(ev));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::InputEventType::RotateCcw), static_cast<uint8_t>(ev.type));
    TEST_ASSERT_FALSE(q.pop(ev));

    // Opposite sequence: 00 -> 10 -> 11 -> 01 -> 00.
    enc.sample(true, false, false, t++, q);
    enc.sample(true, true, false, t++, q);
    enc.sample(false, true, false, t++, q);
    enc.sample(false, false, false, t++, q);

    TEST_ASSERT_TRUE(q.pop(ev));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::InputEventType::RotateCw), static_cast<uint8_t>(ev.type));
    TEST_ASSERT_FALSE(q.pop(ev));

    // Contact bounce shorter than 20 ms must not trigger a button event.
    feedButtonSamples(enc, true, t, 10U, q);
    feedButtonSamples(enc, false, t, 25U, q);
    TEST_ASSERT_FALSE(enc.isButtonDebouncedPressed());
    TEST_ASSERT_FALSE(q.pop(ev));
}

void test_encoder_button_short_back_and_estop_hold() {
    tt::EncoderDecoder enc;
    tt::SpscRingBuffer<tt::InputEvent, tt::EncoderDecoder::EVENT_QUEUE_CAPACITY> q;
    enc.reset(false, false);

    uint32_t t = 0U;
    tt::InputEvent ev{};

    // Short press (120 ms held).
    feedButtonSamples(enc, true, t, 120U, q);
    TEST_ASSERT_TRUE(enc.isButtonDebouncedPressed());
    feedButtonSamples(enc, false, t, 25U, q);
    TEST_ASSERT_TRUE(q.pop(ev));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::InputEventType::ShortPress), static_cast<uint8_t>(ev.type));
    TEST_ASSERT_FALSE(q.pop(ev));

    // Long press BACK (900 ms held).
    feedButtonSamples(enc, true, t, 900U, q);
    feedButtonSamples(enc, false, t, 25U, q);
    TEST_ASSERT_TRUE(q.pop(ev));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::InputEventType::LongPressBack), static_cast<uint8_t>(ev.type));
    TEST_ASSERT_FALSE(q.pop(ev));

    // Long press E-Stop (fires immediately at 1500 ms, no duplicate on release).
    feedButtonSamples(enc, true, t, 1600U, q);
    TEST_ASSERT_TRUE(q.pop(ev));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::InputEventType::LongPressEStop), static_cast<uint8_t>(ev.type));
    feedButtonSamples(enc, false, t, 25U, q);
    TEST_ASSERT_FALSE(q.pop(ev));
}

void test_encoder_button_millis_rollover() {
    tt::EncoderDecoder enc;
    tt::SpscRingBuffer<tt::InputEvent, tt::EncoderDecoder::EVENT_QUEUE_CAPACITY> q;
    enc.reset(false, false);

    // Start just before 32-bit millis() wrap-around.
    uint32_t t = 0xFFFFFF00U;
    feedButtonSamples(enc, true, t, 1600U, q);

    tt::InputEvent ev{};
    TEST_ASSERT_TRUE(q.pop(ev));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::InputEventType::LongPressEStop), static_cast<uint8_t>(ev.type));
    TEST_ASSERT_FALSE(q.pop(ev));
}

void test_stepper_wake_delay_and_disable() {
    tt::StepperPulseGenerator gen(4000U, 2U); // 8 wake ticks.
    gen.setStepRateHz(1000U);

    // Disabled generator outputs LOW continuously.
    for (uint32_t i = 0U; i < 20U; ++i) {
        TEST_ASSERT_FALSE(gen.tick());
    }
    TEST_ASSERT_EQUAL_UINT32(0U, gen.getTotalSteps());

    // Enable -> must dwell LOW for 8 ticks (2 ms @ 4 kHz).
    gen.setEnabled(true);
    TEST_ASSERT_TRUE(gen.isWaking());
    for (uint32_t i = 0U; i < 8U; ++i) {
        TEST_ASSERT_FALSE(gen.tick());
    }
    TEST_ASSERT_FALSE(gen.isWaking());

    // After wake dwell, pulses should begin immediately.
    bool sawHigh = false;
    for (uint32_t i = 0U; i < 4U; ++i) {
        if (gen.tick()) {
            sawHigh = true;
        }
    }
    TEST_ASSERT_TRUE(sawHigh);
    TEST_ASSERT_TRUE(gen.getTotalSteps() >= 1U);

    // Disabling immediately returns LOW and clears waking.
    gen.setEnabled(false);
    TEST_ASSERT_FALSE(gen.isEnabled());
    TEST_ASSERT_FALSE(gen.isWaking());
    TEST_ASSERT_FALSE(gen.tick());
}

void test_stepper_frequency_accuracy_and_clamp() {
    tt::StepperPulseGenerator gen(4000U, 0U);
    TEST_ASSERT_EQUAL_UINT16(2000U, gen.getMaxStepRateHz());

    // Overspeed request clamps cleanly to Nyquist limit (tickFreqHz / 2).
    gen.setStepRateHz(5000U);
    TEST_ASSERT_EQUAL_UINT16(2000U, gen.getStepRateHz());

    gen.setStepRateHz(1000U);
    gen.setEnabled(true);
    for (uint32_t i = 0U; i < 4000U; ++i) {
        (void)gen.tick();
    }
    TEST_ASSERT_EQUAL_UINT32(1000U, gen.getTotalSteps());

    gen.resetStepCount();
    TEST_ASSERT_EQUAL_UINT32(0U, gen.getTotalSteps());
}

void test_optical_valid_shot_and_polarity() {
    tt::OpticalTriggerFilter filter;
    tt::SpscRingBuffer<tt::OpticalShotEvent, tt::OpticalTriggerFilter::EVENT_QUEUE_CAPACITY> q;
    tt::OpticalTriggerFilter::Config cfg{true, 400U, 150U, 2000U};
    filter.configure(cfg);
    filter.reset(true); // Active-LOW idle HIGH.

    // Simulate 30 ms pre-wheel ball occlusion.
    filter.onEdge(false, 10000U, 10U, q);
    TEST_ASSERT_TRUE(filter.isOccluded());
    filter.onEdge(true, 40000U, 40U, q);
    TEST_ASSERT_FALSE(filter.isOccluded());

    tt::OpticalShotEvent ev{};
    TEST_ASSERT_TRUE(q.pop(ev));
    TEST_ASSERT_EQUAL_UINT32(10000U, ev.triggerMicros);
    TEST_ASSERT_EQUAL_UINT32(30000U, ev.pulseWidthMicros);
    TEST_ASSERT_FALSE(q.pop(ev));

    // Active-HIGH polarity test.
    cfg.isActiveLow = false;
    filter.configure(cfg);
    filter.reset(false);
    filter.onEdge(true, 500000U, 500U, q);
    filter.onEdge(false, 520000U, 520U, q);
    TEST_ASSERT_TRUE(q.pop(ev));
    TEST_ASSERT_EQUAL_UINT32(20000U, ev.pulseWidthMicros);
}

void test_optical_glitch_and_lockout_rejection() {
    tt::OpticalTriggerFilter filter;
    tt::SpscRingBuffer<tt::OpticalShotEvent, tt::OpticalTriggerFilter::EVENT_QUEUE_CAPACITY> q;
    tt::OpticalTriggerFilter::Config cfg{true, 400U, 150U, 2000U};
    filter.configure(cfg);
    filter.reset(true);

    // 250 us EMI spike -> rejected.
    filter.onEdge(false, 1000U, 1U, q);
    filter.onEdge(true, 1250U, 1U, q);
    TEST_ASSERT_EQUAL_UINT32(1U, filter.getGlitchRejectedCount());
    TEST_ASSERT_TRUE(q.isEmpty());

    // Valid 1000 us pulse -> accepted at t=100 ms.
    filter.onEdge(false, 100000U, 100U, q);
    filter.onEdge(true, 101000U, 101U, q);
    TEST_ASSERT_EQUAL_UINT32(1U, static_cast<uint32_t>(q.getSize()));

    // Valid 1000 us bounce inside 150 ms lockout -> suppressed.
    filter.onEdge(false, 180000U, 180U, q);
    filter.onEdge(true, 181000U, 181U, q);
    TEST_ASSERT_EQUAL_UINT32(1U, filter.getLockoutRejectedCount());
    TEST_ASSERT_EQUAL_UINT32(1U, static_cast<uint32_t>(q.getSize()));

    // Next valid pulse after lockout expires -> accepted.
    filter.onEdge(false, 300000U, 300U, q);
    filter.onEdge(true, 305000U, 305U, q);
    TEST_ASSERT_EQUAL_UINT32(2U, static_cast<uint32_t>(q.getSize()));
}

void test_optical_stuck_beam_and_rollover() {
    tt::OpticalTriggerFilter filter;
    tt::SpscRingBuffer<tt::OpticalShotEvent, tt::OpticalTriggerFilter::EVENT_QUEUE_CAPACITY> q;
    tt::OpticalTriggerFilter::Config cfg{true, 400U, 150U, 2000U};
    filter.configure(cfg);
    filter.reset(true);

    const uint32_t startUs = 0xFFFFFF00U;
    const uint32_t startMs = 0xFFFFFE00U;
    filter.onEdge(false, startUs, startMs, q);
    TEST_ASSERT_FALSE(filter.isBeamStuck(startMs + 1999U));
    TEST_ASSERT_TRUE(filter.isBeamStuck(startMs + 2000U));

    // Rollover-safe pulse width calculation.
    filter.onEdge(true, startUs + 5000U, startMs + 5U, q);
    tt::OpticalShotEvent ev{};
    TEST_ASSERT_TRUE(q.pop(ev));
    TEST_ASSERT_EQUAL_UINT32(5000U, ev.pulseWidthMicros);
    TEST_ASSERT_FALSE(filter.isBeamStuck(startMs + 5000U));
}

void test_safety_boot_wdt_and_transitions() {
    tt::SafetySupervisor sup;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::SystemState::Boot), static_cast<uint8_t>(sup.getState()));

    // Watchdog reset forces latched Fault state.
    sup.initialize(true);
    TEST_ASSERT_TRUE(sup.isFaulted());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::FaultCode::WatchdogReset), static_cast<uint8_t>(sup.getFault()));
    TEST_ASSERT_FALSE(sup.isSafeToEnableOutputs());
    TEST_ASSERT_FALSE(sup.isStepperAllowed());
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::SafetyInterlock),
        static_cast<uint8_t>(sup.requestTransition(tt::SystemState::Arming)));

    // Clear with no interlocks -> Idle.
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(sup.clearFault(false, false)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::SystemState::Idle), static_cast<uint8_t>(sup.getState()));

    // Direct Idle -> Running must be blocked (Arming dwell mandatory).
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::SafetyInterlock),
        static_cast<uint8_t>(sup.requestTransition(tt::SystemState::Running)));

    // Valid cycle: Idle -> Arming -> Running -> Paused -> Running -> Idle.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(sup.requestTransition(tt::SystemState::Arming)));
    TEST_ASSERT_FALSE(sup.isStepperAllowed());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(sup.requestTransition(tt::SystemState::Running)));
    TEST_ASSERT_TRUE(sup.isStepperAllowed());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(sup.requestTransition(tt::SystemState::Paused)));
    TEST_ASSERT_FALSE(sup.isStepperAllowed());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(sup.requestTransition(tt::SystemState::Running)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(sup.requestTransition(tt::SystemState::Idle)));
}

void test_safety_estop_interlock_and_wdt_heartbeat() {
    tt::SafetySupervisor sup;
    sup.initialize(false);

    // E-Stop overrides any active fault and blocks lower-severity overwrite.
    sup.triggerEmergencyStop();
    sup.raiseFault(tt::FaultCode::JamOrEmpty);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::SystemState::EmergencyStop), static_cast<uint8_t>(sup.getState()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::FaultCode::EmergencyStop), static_cast<uint8_t>(sup.getFault()));
    TEST_ASSERT_FALSE(sup.isSafeToEnableOutputs());

    // Cannot clear while E-Stop or optical stuck interlock is active.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::SafetyInterlock), static_cast<uint8_t>(sup.clearFault(true, false)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::SafetyInterlock), static_cast<uint8_t>(sup.clearFault(false, true)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(sup.clearFault(false, false)));

    // Watchdog refresh allowed only when ISR heartbeat advances.
    TEST_ASSERT_TRUE(sup.shouldRefreshWatchdog(10U));
    TEST_ASSERT_FALSE(sup.shouldRefreshWatchdog(10U));
    TEST_ASSERT_TRUE(sup.shouldRefreshWatchdog(11U));
    TEST_ASSERT_FALSE(sup.shouldRefreshWatchdog(11U));
    TEST_ASSERT_TRUE(sup.shouldRefreshWatchdog(0U)); // Rollover treated as advanced.
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_encoder_cw_ccw_and_bounce_rejection);
    RUN_TEST(test_encoder_button_short_back_and_estop_hold);
    RUN_TEST(test_encoder_button_millis_rollover);
    RUN_TEST(test_stepper_wake_delay_and_disable);
    RUN_TEST(test_stepper_frequency_accuracy_and_clamp);
    RUN_TEST(test_optical_valid_shot_and_polarity);
    RUN_TEST(test_optical_glitch_and_lockout_rejection);
    RUN_TEST(test_optical_stuck_beam_and_rollover);
    RUN_TEST(test_safety_boot_wdt_and_transitions);
    RUN_TEST(test_safety_estop_interlock_and_wdt_heartbeat);
    return UNITY_END();
}
