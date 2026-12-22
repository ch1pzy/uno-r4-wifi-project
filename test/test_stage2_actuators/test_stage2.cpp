/**
 * @file test_stage2.cpp
 * @brief Native Unity unit tests validating Stage 2 actuator math & controllers:
 *        pca9685_math, ServoAxis, EscController, and I2cHealthTracker.
 */

#include <array>
#include <cstdint>
#include <unity.h>

#include "esc_controller.h"
#include "hal_interfaces.h"
#include "i2c_health_tracker.h"
#include "pca9685_math.h"
#include "servo_axis.h"
#include "tt_types.h"

void setUp() {}
void tearDown() {}

namespace {

class MockPwmDriver : public tt::hal::IPwmDriver {
  public:
    tt::ErrorCode setPulseUs(uint8_t channel, uint16_t pulseUs) override {
        if (channel >= 16U) {
            return tt::ErrorCode::OutOfRange;
        }
        if (nextError != tt::ErrorCode::Ok) {
            const tt::ErrorCode err = nextError;
            nextError = tt::ErrorCode::Ok;
            return err;
        }
        lastPulseUs[channel] = pulseUs;
        ++writeCount[channel];
        ++totalWrites;
        return tt::ErrorCode::Ok;
    }

    tt::ErrorCode setChannelOff(uint8_t channel) override {
        if (channel >= 16U) {
            return tt::ErrorCode::OutOfRange;
        }
        lastPulseUs[channel] = 0U;
        return tt::ErrorCode::Ok;
    }

    tt::ErrorCode setAllOff() override {
        lastPulseUs.fill(0U);
        return tt::ErrorCode::Ok;
    }

    tt::ErrorCode setOutputEnabled(bool isEnabled) override {
        isOutputEnabled = isEnabled;
        return tt::ErrorCode::Ok;
    }

    std::array<uint16_t, 16U> lastPulseUs{};
    std::array<uint32_t, 16U> writeCount{};
    uint32_t totalWrites{0U};
    bool isOutputEnabled{false};
    tt::ErrorCode nextError{tt::ErrorCode::Ok};
};

void initPanConfig(tt::ServoAxis::Config& cfg) {
    cfg.channel = 2U;
    cfg.minUs = 1000U;
    cfg.centerUs = 1475U;
    cfg.maxUs = 1875U;
    cfg.minDeciDeg = 0;
    cfg.maxDeciDeg = 450;
    cfg.hardMinUs = 600U;
    cfg.hardMaxUs = 2400U;
    cfg.slewLimitUsPerSec = 0U;
    cfg.mechSpeedUsPerSec = 1000U;
}

void initEscConfig(tt::EscController::Config& cfg) {
    cfg.topChannel = 0U;
    cfg.bottomChannel = 1U;
    cfg.minUs = 1040U;
    cfg.neutralUs = 1500U;
    cfg.maxUs = 1968U;
    cfg.deadbandHalfUs = 30U;
    cfg.hardMinUs = 1000U;
    cfg.hardMaxUs = 2000U;
    cfg.armDwellMs = 2000U;
    cfg.rampPermillePerSec = 2000U; // 500 ms for 0 -> 1000.
    cfg.spoolSettleMs = 150U;
    cfg.isTopInverted = false;
    cfg.isBottomInverted = false;
}

} // namespace

void test_pca9685_prescale_and_tick_math() {
    const uint8_t prescale25M = tt::pca9685::computePrescale(25000000UL, 50U);
    TEST_ASSERT_EQUAL_UINT8(121U, prescale25M);

    const uint16_t ticks1500 = tt::pca9685::pulseUsToTicks(1500U, 25000000UL, prescale25M);
    TEST_ASSERT_UINT16_WITHIN(1U, 307U, ticks1500);
    const uint16_t roundtripUs = tt::pca9685::ticksToPulseUs(ticks1500, 25000000UL, prescale25M);
    TEST_ASSERT_UINT16_WITHIN(5U, 1500U, roundtripUs);

    // Zero frequency guards and hard clamps.
    TEST_ASSERT_EQUAL_UINT8(tt::pca9685::PRESCALE_MAX, tt::pca9685::computePrescale(25000000UL, 0U));
    TEST_ASSERT_EQUAL_UINT16(tt::pca9685::MAX_TICKS, tt::pca9685::pulseUsToTicks(25000U, 25000000UL, prescale25M));
}

void test_servo_axis_config_validation() {
    tt::ServoAxis axis;
    tt::ServoAxis::Config cfg{};

    initPanConfig(cfg);
    cfg.channel = 16U;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::OutOfRange), static_cast<uint8_t>(axis.configure(cfg)));

    initPanConfig(cfg);
    cfg.minUs = 1500U;
    cfg.maxUs = 1520U; // Span < 50 us.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::InvalidArgument), static_cast<uint8_t>(axis.configure(cfg)));

    initPanConfig(cfg);
    cfg.centerUs = 900U; // Outside [minUs, maxUs].
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::OutOfRange), static_cast<uint8_t>(axis.configure(cfg)));

    initPanConfig(cfg);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.configure(cfg)));
    TEST_ASSERT_EQUAL_UINT16(1475U, axis.getCurrentPulseUs());
}

void test_servo_axis_piecewise_center_mapping_and_clamps() {
    tt::ServoAxis axis;
    tt::ServoAxis::Config cfg{};
    initPanConfig(cfg);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.configure(cfg)));

    TEST_ASSERT_EQUAL_UINT16(1000U, axis.deciDegToPulseUs(-100));
    TEST_ASSERT_EQUAL_UINT16(1000U, axis.deciDegToPulseUs(0));
    TEST_ASSERT_EQUAL_UINT16(1475U, axis.deciDegToPulseUs(225));
    TEST_ASSERT_EQUAL_UINT16(1875U, axis.deciDegToPulseUs(450));
    TEST_ASSERT_EQUAL_UINT16(1875U, axis.deciDegToPulseUs(900));

    // Normal mode clamps to [minUs, maxUs].
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.setTargetPulseUs(700U, 0U, false)));
    TEST_ASSERT_EQUAL_UINT16(1000U, axis.getTargetPulseUs());

    // Calibration mode permits jogging within [hardMinUs, hardMaxUs].
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.setTargetPulseUs(700U, 0U, true)));
    TEST_ASSERT_EQUAL_UINT16(700U, axis.getTargetPulseUs());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.setTargetPulseUs(3000U, 0U, true)));
    TEST_ASSERT_EQUAL_UINT16(2400U, axis.getTargetPulseUs());
}

void test_servo_axis_slew_dirty_suppression_and_settling() {
    MockPwmDriver pwm;
    tt::ServoAxis axis;
    tt::ServoAxis::Config cfg{};
    initPanConfig(cfg);
    cfg.slewLimitUsPerSec = 1000U; // 1 us/ms.
    cfg.mechSpeedUsPerSec = 1000U; // 1 us/ms.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.configure(cfg)));

    // First update writes center once.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.update(0U, pwm)));
    TEST_ASSERT_EQUAL_UINT32(1U, pwm.writeCount[2]);
    TEST_ASSERT_EQUAL_UINT16(1475U, pwm.lastPulseUs[2]);

    // Repeated idle update suppresses redundant I2C write.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.update(10U, pwm)));
    TEST_ASSERT_EQUAL_UINT32(1U, pwm.writeCount[2]);

    // Command +200 us move -> slews +50 us at +50 ms, finishes at +200 ms.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.setTargetPulseUs(1675U, 10U, false)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.update(60U, pwm)));
    TEST_ASSERT_EQUAL_UINT16(1525U, axis.getCurrentPulseUs());
    TEST_ASSERT_FALSE(axis.isSettled(60U));

    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.update(210U, pwm)));
    TEST_ASSERT_EQUAL_UINT16(1675U, axis.getCurrentPulseUs());
    TEST_ASSERT_TRUE(axis.isSettled(210U));

    // Confirm dirty suppression after settling.
    const uint32_t writesAtSettle = pwm.writeCount[2];
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.update(250U, pwm)));
    TEST_ASSERT_EQUAL_UINT32(writesAtSettle, pwm.writeCount[2]);
}

void test_servo_axis_pwm_error_does_not_update_shadow() {
    MockPwmDriver pwm;
    tt::ServoAxis axis;
    tt::ServoAxis::Config cfg{};
    initPanConfig(cfg);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.configure(cfg)));

    pwm.nextError = tt::ErrorCode::Timeout;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Timeout), static_cast<uint8_t>(axis.update(0U, pwm)));
    TEST_ASSERT_EQUAL_UINT32(0U, pwm.writeCount[2]);

    // Next update must retry the failed write even though pulse did not change.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.update(5U, pwm)));
    TEST_ASSERT_EQUAL_UINT32(1U, pwm.writeCount[2]);
    TEST_ASSERT_EQUAL_UINT16(1475U, pwm.lastPulseUs[2]);
}

void test_esc_arming_dwell_and_neutral_safety() {
    MockPwmDriver pwm;
    tt::EscController esc;
    tt::EscController::Config cfg{};
    initEscConfig(cfg);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.configure(cfg)));

    // Throttle rejected before arming.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::NotReady), static_cast<uint8_t>(esc.setTargetThrottle(500, 500, 0U)));

    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.beginArming(100U, pwm)));
    TEST_ASSERT_EQUAL_UINT16(1500U, pwm.lastPulseUs[0]);
    TEST_ASSERT_EQUAL_UINT16(1500U, pwm.lastPulseUs[1]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::EscState::Arming), static_cast<uint8_t>(esc.getState()));

    // Not ready at +1999 ms; ready at +2000 ms.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.update(2099U, pwm)));
    TEST_ASSERT_FALSE(esc.isReady());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.update(2100U, pwm)));
    TEST_ASSERT_TRUE(esc.isReady());

    // Disarm sends exact 1500 us neutral (never 500 us!).
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.disarm(pwm)));
    TEST_ASSERT_EQUAL_UINT16(1500U, pwm.lastPulseUs[0]);
    TEST_ASSERT_EQUAL_UINT16(1500U, pwm.lastPulseUs[1]);
    TEST_ASSERT_FALSE(esc.isReady());
}

void test_esc_3d_deadband_polarity_and_ramp_zero_crossing() {
    MockPwmDriver pwm;
    tt::EscController esc;
    tt::EscController::Config cfg{};
    initEscConfig(cfg);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.configure(cfg)));

    TEST_ASSERT_EQUAL_UINT16(1500U, esc.permilleToPulseUs(0, false));
    TEST_ASSERT_EQUAL_UINT16(1530U, esc.permilleToPulseUs(1, false));
    TEST_ASSERT_EQUAL_UINT16(1968U, esc.permilleToPulseUs(1000, false));
    TEST_ASSERT_EQUAL_UINT16(1470U, esc.permilleToPulseUs(-1, false));
    TEST_ASSERT_EQUAL_UINT16(1040U, esc.permilleToPulseUs(-1000, false));
    TEST_ASSERT_EQUAL_UINT16(1040U, esc.permilleToPulseUs(1000, true));

    // Arm and ramp +500 -> -500 at 2000 permille/s (500 ms total cross).
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.beginArming(0U, pwm)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.update(2000U, pwm)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.setTargetThrottle(500, 500, 2000U)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.update(2250U, pwm)));
    TEST_ASSERT_EQUAL_INT16(500, esc.getCurrentTopPermille());
    TEST_ASSERT_FALSE(esc.isSpooledUp(2300U));
    TEST_ASSERT_TRUE(esc.isSpooledUp(2400U)); // +150 ms settle complete.

    // Reverse through zero crossing starting from t = 2400 ms.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.update(2400U, pwm)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.setTargetThrottle(-500, -500, 2400U)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.update(2650U, pwm)));
    TEST_ASSERT_EQUAL_INT16(0, esc.getCurrentTopPermille());
    TEST_ASSERT_EQUAL_UINT16(1500U, esc.getCurrentTopUs());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.update(2900U, pwm)));
    TEST_ASSERT_EQUAL_INT16(-500, esc.getCurrentTopPermille());
}

void test_esc_dry_run_and_fault_lockout() {
    MockPwmDriver pwm;
    tt::EscController esc;
    tt::EscController::Config cfg{};
    initEscConfig(cfg);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.configure(cfg)));

    esc.setDryRun(true);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.beginArming(0U, pwm)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.update(2000U, pwm)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.setTargetThrottle(800, 800, 2000U)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.update(2500U, pwm)));
    TEST_ASSERT_EQUAL_UINT16(1500U, pwm.lastPulseUs[0]);
    TEST_ASSERT_EQUAL_UINT16(1500U, pwm.lastPulseUs[1]);
    TEST_ASSERT_TRUE(esc.isSpooledUp(2500U));

    // Fault lockout forces neutral and blocks re-arming until disarmed.
    esc.faultLockout(pwm);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::EscState::Faulted), static_cast<uint8_t>(esc.getState()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::SafetyInterlock), static_cast<uint8_t>(esc.beginArming(2600U, pwm)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.disarm(pwm)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(esc.beginArming(2700U, pwm)));
}

void test_i2c_health_tracker_escalation_and_reset() {
    tt::I2cHealthTracker tracker(3U);

    TEST_ASSERT_FALSE(tracker.recordError());
    TEST_ASSERT_EQUAL_UINT8(1U, tracker.getConsecutiveErrors());
    TEST_ASSERT_FALSE(tracker.recordError());
    TEST_ASSERT_EQUAL_UINT8(2U, tracker.getConsecutiveErrors());

    // Success clears consecutive streak but keeps cumulative total.
    tracker.recordSuccess();
    TEST_ASSERT_EQUAL_UINT8(0U, tracker.getConsecutiveErrors());
    TEST_ASSERT_EQUAL_UINT32(2U, tracker.getTotalErrors());
    TEST_ASSERT_FALSE(tracker.isFaulted());

    TEST_ASSERT_FALSE(tracker.recordError());
    TEST_ASSERT_FALSE(tracker.recordError());
    TEST_ASSERT_TRUE(tracker.recordError());
    TEST_ASSERT_TRUE(tracker.isFaulted());
    tracker.recordRecoveryAttempt();
    TEST_ASSERT_EQUAL_UINT32(1U, tracker.getRecoveryCount());
    TEST_ASSERT_EQUAL_UINT32(5U, tracker.getTotalErrors());

    tracker.reset();
    TEST_ASSERT_FALSE(tracker.isFaulted());
    TEST_ASSERT_EQUAL_UINT32(0U, tracker.getTotalErrors());
    TEST_ASSERT_EQUAL_UINT32(0U, tracker.getRecoveryCount());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_pca9685_prescale_and_tick_math);
    RUN_TEST(test_servo_axis_config_validation);
    RUN_TEST(test_servo_axis_piecewise_center_mapping_and_clamps);
    RUN_TEST(test_servo_axis_slew_dirty_suppression_and_settling);
    RUN_TEST(test_servo_axis_pwm_error_does_not_update_shadow);
    RUN_TEST(test_esc_arming_dwell_and_neutral_safety);
    RUN_TEST(test_esc_3d_deadband_polarity_and_ramp_zero_crossing);
    RUN_TEST(test_esc_dry_run_and_fault_lockout);
    RUN_TEST(test_i2c_health_tracker_escalation_and_reset);
    return UNITY_END();
}
