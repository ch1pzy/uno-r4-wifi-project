/**
 * @file test_stage5.cpp
 * @brief Native Unity unit tests validating FeederFsm, DrillCatalog, and
 *        pipelined DrillSequencer FSM across Fixed, TwoPoint, Random, Preset,
 *        DryRun, Pause/Resume, and JamFault escalation scenarios.
 */

#include <array>
#include <cstdint>
#include <unity.h>

#include "config_schema.h"
#include "drill_catalog.h"
#include "drill_sequencer.h"
#include "esc_controller.h"
#include "feeder_fsm.h"
#include "hal_interfaces.h"
#include "safety_supervisor.h"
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
        lastPulseUs[channel] = pulseUs;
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
    bool isOutputEnabled{false};
};

class MockStepperDriver : public tt::hal::IStepperDriver {
  public:
    void setEnabled(bool enabled) override { isEnabled_ = enabled; }
    void setDirection(bool isCw) override { isClockwise = isCw; }
    void setStepRateHz(uint16_t hz) override { stepRateHz = hz; }
    bool isEnabled() const override { return isEnabled_; }

    bool isEnabled_{false};
    bool isClockwise{true};
    uint16_t stepRateHz{0U};
};

struct Rig {
    tt::CalibrationRecord cal{};
    tt::SafetySupervisor safety{};
    tt::EscController esc{};
    tt::ServoAxis feedAxis{};
    tt::ServoAxis panAxis{};
    tt::ServoAxis tiltAxis{};
    tt::ServoAxis rollAxis{};
    MockPwmDriver pwm{};
    MockStepperDriver stepper{};
    tt::DrillSequencer seq{};
    tt::DrillSequencer::HardwareContext hw{};
};

void initRig(Rig& r) {
    tt::initDefaultCalibration(r.cal);
    r.safety.initialize(false);

    tt::EscController::Config escCfg{};
    escCfg.topChannel = 0U;
    escCfg.bottomChannel = 1U;
    escCfg.minUs = 1040U;
    escCfg.neutralUs = 1500U;
    escCfg.maxUs = 1968U;
    escCfg.deadbandHalfUs = 30U;
    escCfg.hardMinUs = 1000U;
    escCfg.hardMaxUs = 2000U;
    escCfg.armDwellMs = 2000U;
    escCfg.rampPermillePerSec = 0U; // Instant ramp for crisp deterministic FSM assertions.
    escCfg.spoolSettleMs = 100U;
    escCfg.isTopInverted = false;
    escCfg.isBottomInverted = false;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(r.esc.configure(escCfg)));

    auto cfgAxis = [&](tt::ServoAxis& axis, uint8_t ch, const tt::AxisCalibration& a) {
        tt::ServoAxis::Config sc{};
        sc.channel = ch;
        sc.minUs = a.minUs;
        sc.centerUs = a.centerUs;
        sc.maxUs = a.maxUs;
        sc.minDeciDeg = a.minDeciDeg;
        sc.maxDeciDeg = a.maxDeciDeg;
        sc.hardMinUs = 600U;
        sc.hardMaxUs = 2400U;
        sc.slewLimitUsPerSec = 0U;
        sc.mechSpeedUsPerSec = 5000U; // 200 ms for 1000 us swing.
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(axis.configure(sc)));
    };
    cfgAxis(r.feedAxis, 5U, r.cal.axes[static_cast<std::size_t>(tt::AxisId::Feed)]);
    cfgAxis(r.panAxis, 2U, r.cal.axes[static_cast<std::size_t>(tt::AxisId::Pan)]);
    cfgAxis(r.tiltAxis, 3U, r.cal.axes[static_cast<std::size_t>(tt::AxisId::Tilt)]);
    cfgAxis(r.rollAxis, 4U, r.cal.axes[static_cast<std::size_t>(tt::AxisId::Roll)]);

    tt::FeederFsm::Config fCfg{};
    fCfg.minDwellMs = 250U;
    fCfg.maxDwellMs = 75U;
    fCfg.launchClearanceMs = 50U;
    fCfg.pushTimeoutMs = 1000U;
    fCfg.jamMissThreshold = 3U;
    fCfg.stepperStepRateHz = tt::rpmX10ToStepRateHz(250U);
    fCfg.isStepperClockwise = true;
    fCfg.isOpenLoopFallback = false;
    r.seq.configureFeeder(fCfg);

    r.hw.safety = &r.safety;
    r.hw.esc = &r.esc;
    r.hw.feedAxis = &r.feedAxis;
    r.hw.panAxis = &r.panAxis;
    r.hw.tiltAxis = &r.tiltAxis;
    r.hw.rollAxis = &r.rollAxis;
    r.hw.pwm = &r.pwm;
    r.hw.stepper = &r.stepper;
    r.hw.cal = &r.cal;
}

void initSession(tt::DrillSequencer::SessionConfig& s) {
    s.drillMode = tt::DrillMode::Fixed;
    s.fixedLaneIndex = 2U;
    s.twoPointLeftLane = 0U;
    s.twoPointRightLane = 4U;
    s.laneCount = 5U;
    s.presetIndex = 0U;
    s.depth = tt::ShotDepth::Mid;
    s.spinMode = tt::SpinMode::Topspin;
    s.spinIntensity = 2U;
    s.speedTier = tt::SpeedTier::Medium;
    s.customTopPermille = 500;
    s.customBotPermille = 500;
    s.cadenceBpm = 60U; // 1000 ms period.
    s.isDryRun = false;
}

} // namespace

void test_feeder_interlock_refuses_disarmed_or_unspooled_esc() {
    Rig r;
    initRig(r);
    tt::FeederFsm feeder;

    // Disarmed ESC -> SafetyInterlock.
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::SafetyInterlock),
        static_cast<uint8_t>(feeder.startCycle(false, true, false, 0U, r.feedAxis, r.stepper)));
    TEST_ASSERT_FALSE(r.stepper.isEnabled());

    // Armed but not spooled up -> NotReady.
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::NotReady),
        static_cast<uint8_t>(feeder.startCycle(true, false, false, 0U, r.feedAxis, r.stepper)));
    TEST_ASSERT_FALSE(r.stepper.isEnabled());
}

void test_feeder_pipelined_optical_cycle_and_dwell() {
    Rig r;
    initRig(r);
    tt::FeederFsm feeder;
    tt::FeederFsm::Config fCfg{250U, 75U, 50U, 1000U, 3U, tt::rpmX10ToStepRateHz(250U), true, false};
    feeder.configure(fCfg);
    TEST_ASSERT_EQUAL_UINT16(1333U, fCfg.stepperStepRateHz);

    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(feeder.startCycle(true, true, false, 0U, r.feedAxis, r.stepper)));
    TEST_ASSERT_TRUE(r.stepper.isEnabled());
    TEST_ASSERT_FALSE(feeder.canSlewHeadNow());
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::FeederState::PushStroke), static_cast<uint8_t>(feeder.getState()));

    // Optical trigger at t=300 ms -> enters LaunchClearance (head still locked!).
    feeder.update(300U, true, r.feedAxis, r.stepper);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::FeederState::LaunchClearance), static_cast<uint8_t>(feeder.getState()));
    TEST_ASSERT_FALSE(feeder.canSlewHeadNow());
    TEST_ASSERT_EQUAL_UINT32(1U, feeder.getShotsConfirmed());

    // +50 ms clearance -> Retracting (head slew ALLOWED concurrently!).
    feeder.update(350U, false, r.feedAxis, r.stepper);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::FeederState::Retracting), static_cast<uint8_t>(feeder.getState()));
    TEST_ASSERT_TRUE(feeder.canSlewHeadNow());

    // Settle retract at +200 ms -> MinDwell.
    (void)r.feedAxis.update(550U, r.pwm);
    feeder.update(550U, false, r.feedAxis, r.stepper);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::FeederState::MinDwell), static_cast<uint8_t>(feeder.getState()));

    // +250 ms dwell -> CycleComplete.
    feeder.update(800U, false, r.feedAxis, r.stepper);
    TEST_ASSERT_TRUE(feeder.isCycleComplete());
}

void test_feeder_jam_fault_after_3_misses_and_open_loop_fallback() {
    Rig r;
    initRig(r);
    tt::FeederFsm feeder;
    tt::FeederFsm::Config fCfg{100U, 75U, 50U, 500U, 3U, 1000U, true, false};
    feeder.configure(fCfg);

    uint32_t t = 0U;
    for (int miss = 1; miss <= 3; ++miss) {
        TEST_ASSERT_EQUAL_UINT8(
            static_cast<uint8_t>(tt::ErrorCode::Ok),
            static_cast<uint8_t>(feeder.startCycle(true, true, false, t, r.feedAxis, r.stepper)));
        t += 500U;
        feeder.update(t, false, r.feedAxis, r.stepper);
        TEST_ASSERT_TRUE(feeder.didLastCycleMiss());
        if (miss < 3) {
            TEST_ASSERT_FALSE(feeder.isJamFault());
            t += 300U;
            (void)r.feedAxis.update(t, r.pwm);
            feeder.update(t, false, r.feedAxis, r.stepper);
            t += 150U;
            feeder.update(t, false, r.feedAxis, r.stepper);
            TEST_ASSERT_TRUE(feeder.isCycleComplete());
        } else {
            TEST_ASSERT_TRUE(feeder.isJamFault());
            TEST_ASSERT_FALSE(r.stepper.isEnabled());
        }
    }

    // Open-loop fallback completes without optical trigger.
    feeder.stop(t, r.feedAxis, r.stepper, true);
    fCfg.isOpenLoopFallback = true;
    feeder.configure(fCfg);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(feeder.startCycle(true, true, false, t, r.feedAxis, r.stepper)));
    t += 250U;
    (void)r.feedAxis.update(t, r.pwm);
    feeder.update(t, false, r.feedAxis, r.stepper);
    t += 80U;
    feeder.update(t, false, r.feedAxis, r.stepper);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::FeederState::LaunchClearance), static_cast<uint8_t>(feeder.getState()));
    TEST_ASSERT_EQUAL_UINT32(1U, feeder.getShotsConfirmed());
}

void test_drill_sequencer_fixed_and_two_point_pipelined_overlap() {
    Rig r;
    initRig(r);
    tt::DrillSequencer::SessionConfig s{};
    initSession(s);
    s.drillMode = tt::DrillMode::TwoPoint;
    s.twoPointLeftLane = 0U;
    s.twoPointRightLane = 4U;
    r.seq.configureSession(s);

    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(r.seq.start(0U, r.hw)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::SeqPhase::ArmingEsc), static_cast<uint8_t>(r.seq.getPhase()));
    TEST_ASSERT_EQUAL_UINT8(0U, r.seq.getCurrentLane());

    // Finish 2000 ms arming dwell -> instant ramp at 2001 ms -> spooled + settled at 2250 ms.
    r.seq.update(2000U, false, r.hw);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::SeqPhase::PositionAndSpool), static_cast<uint8_t>(r.seq.getPhase()));
    r.seq.update(2001U, false, r.hw);
    r.seq.update(2250U, false, r.hw);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::SeqPhase::Firing), static_cast<uint8_t>(r.seq.getPhase()));

    // Trigger ball #1 -> after 50 ms clearance, lane immediately flips to right (4) while retracting!
    r.seq.update(2500U, true, r.hw);
    TEST_ASSERT_EQUAL_UINT8(0U, r.seq.getCurrentLane()); // Locked during clearance!
    r.seq.update(2550U, false, r.hw);
    TEST_ASSERT_EQUAL_UINT8(4U, r.seq.getCurrentLane()); // Pipelined slew started!
    TEST_ASSERT_EQUAL_UINT32(1U, r.seq.getShotsFired());
}

void test_drill_sequencer_random_mode_and_pause_resume_retention() {
    Rig r;
    initRig(r);
    tt::DrillSequencer::SessionConfig s{};
    initSession(s);
    s.drillMode = tt::DrillMode::Random;
    s.laneCount = 5U;
    r.seq.seedRandom(42U);
    r.seq.configureSession(s);

    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(r.seq.start(0U, r.hw)));
    TEST_ASSERT_TRUE(r.seq.getCurrentLane() < 5U);

    r.seq.update(2000U, false, r.hw);
    r.seq.update(2001U, false, r.hw);
    r.seq.update(2250U, false, r.hw);
    r.seq.update(2500U, true, r.hw);
    r.seq.update(2550U, false, r.hw);
    TEST_ASSERT_EQUAL_UINT32(1U, r.seq.getShotsFired());

    const uint8_t laneBeforePause = r.seq.getCurrentLane();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(r.seq.pause(2600U, r.hw)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::SeqPhase::Paused), static_cast<uint8_t>(r.seq.getPhase()));
    TEST_ASSERT_FALSE(r.stepper.isEnabled());

    // Resume retains shot count and active lane.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(r.seq.resume(3000U, r.hw)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::SeqPhase::PositionAndSpool), static_cast<uint8_t>(r.seq.getPhase()));
    TEST_ASSERT_EQUAL_UINT32(1U, r.seq.getShotsFired());
    TEST_ASSERT_EQUAL_UINT8(laneBeforePause, r.seq.getCurrentLane());
}

void test_drill_sequencer_preset_repeat_and_jam_escalation() {
    Rig r;
    initRig(r);
    tt::DrillDescriptor desc{};
    TEST_ASSERT_TRUE(tt::getPresetDrill(1U, desc)); // "BH/FH 2-1"
    TEST_ASSERT_EQUAL_UINT8(2U, desc.stepCount);

    tt::DrillSequencer::SessionConfig s{};
    initSession(s);
    s.drillMode = tt::DrillMode::Preset;
    s.presetIndex = 1U;
    r.seq.configureSession(s);

    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(r.seq.start(0U, r.hw)));
    TEST_ASSERT_EQUAL_UINT8(4U, r.seq.getCurrentLane()); // First BH ball.

    // Step through 3 optical shots: expects lane 4 -> 4 -> 0 -> 4.
    uint32_t t = 2000U;
    r.seq.update(t, false, r.hw); // Enters PositionAndSpool.
    t += 1U;
    r.seq.update(t, false, r.hw); // Completes instant ramp, starts spoolSettleMs.
    for (int shot = 0; shot < 3; ++shot) {
        t += 1200U;
        r.seq.update(t, false, r.hw); // Starts Firing (PushStroke).
        t += 250U;
        r.seq.update(t, true, r.hw);  // Optical edge -> LaunchClearance.
        t += 60U;
        r.seq.update(t, false, r.hw); // Retracting -> pipelines next shot!
        if (shot == 0) {
            TEST_ASSERT_EQUAL_UINT8(4U, r.seq.getCurrentLane()); // 2nd BH ball.
        } else if (shot == 1) {
            TEST_ASSERT_EQUAL_UINT8(0U, r.seq.getCurrentLane()); // FH ball.
        } else {
            TEST_ASSERT_EQUAL_UINT8(4U, r.seq.getCurrentLane()); // Wrapped to BH.
        }
        t += 250U;
        r.seq.update(t, false, r.hw); // Retract settled -> MinDwell.
        t += 260U;
        r.seq.update(t, false, r.hw); // Dwell complete -> PositionAndSpool.
    }

    // Now simulate 3 consecutive missed shots -> FaultCode::JamOrEmpty + neutral ESCs!
    for (int miss = 0; miss < 3; ++miss) {
        t += 1200U;
        r.seq.update(t, false, r.hw); // Starts Firing.
        t += 1050U;
        r.seq.update(t, false, r.hw); // Push timeout -> miss!
        if (miss < 2) {
            t += 250U;
            r.seq.update(t, false, r.hw);
            t += 260U;
            r.seq.update(t, false, r.hw);
        }
    }

    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::SeqPhase::Faulted), static_cast<uint8_t>(r.seq.getPhase()));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::FaultCode::JamOrEmpty), static_cast<uint8_t>(r.safety.getFault()));
    TEST_ASSERT_EQUAL_UINT16(1500U, r.pwm.lastPulseUs[0]);
    TEST_ASSERT_EQUAL_UINT16(1500U, r.pwm.lastPulseUs[1]);
    TEST_ASSERT_FALSE(r.stepper.isEnabled());
}

void test_drill_sequencer_dry_run_mode() {
    Rig r;
    initRig(r);
    tt::DrillSequencer::SessionConfig s{};
    initSession(s);
    s.isDryRun = true;
    r.seq.configureSession(s);

    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(r.seq.start(0U, r.hw)));
    r.seq.update(2000U, false, r.hw);
    r.seq.update(2250U, false, r.hw);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::SeqPhase::Firing), static_cast<uint8_t>(r.seq.getPhase()));

    // ESCs remain strictly at 1500 us neutral throughout dry-run firing.
    TEST_ASSERT_EQUAL_UINT16(1500U, r.pwm.lastPulseUs[0]);
    TEST_ASSERT_EQUAL_UINT16(1500U, r.pwm.lastPulseUs[1]);

    // Advance past feed stroke + maxDwell + clearance -> advances shot count without IR edge.
    r.seq.update(2500U, false, r.hw);
    r.seq.update(2600U, false, r.hw);
    r.seq.update(2660U, false, r.hw);
    TEST_ASSERT_EQUAL_UINT32(1U, r.seq.getShotsFired());
    TEST_ASSERT_EQUAL_UINT16(1500U, r.pwm.lastPulseUs[0]);
    TEST_ASSERT_EQUAL_UINT16(1500U, r.pwm.lastPulseUs[1]);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_feeder_interlock_refuses_disarmed_or_unspooled_esc);
    RUN_TEST(test_feeder_pipelined_optical_cycle_and_dwell);
    RUN_TEST(test_feeder_jam_fault_after_3_misses_and_open_loop_fallback);
    RUN_TEST(test_drill_sequencer_fixed_and_two_point_pipelined_overlap);
    RUN_TEST(test_drill_sequencer_random_mode_and_pause_resume_retention);
    RUN_TEST(test_drill_sequencer_preset_repeat_and_jam_escalation);
    RUN_TEST(test_drill_sequencer_dry_run_mode);
    return UNITY_END();
}
