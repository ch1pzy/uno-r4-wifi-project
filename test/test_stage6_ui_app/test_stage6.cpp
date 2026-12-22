/**
 * @file test_stage6.cpp
 * @brief Native host Unity tests for Stage 6 UI & full application integration:
 *        LcdShadowBuffer, MenuController, and RobotApp.
 */

#include <unity.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <string_view>

#include "board_config.h"
#include "cli_parser.h"
#include "command_bus.h"
#include "config_schema.h"
#include "hal_interfaces.h"
#include "lcd_shadow_buffer.h"
#include "menu_controller.h"
#include "robot_app.h"
#include "safety_supervisor.h"

namespace {

class MockDisplay final : public tt::hal::ICharDisplay {
  public:
    MockDisplay() noexcept {
        for (uint8_t r = 0U; r < 2U; ++r) {
            for (uint8_t c = 0U; c < 16U; ++c) {
                cells[r][c] = '?';
            }
        }
    }

    tt::ErrorCode writeCell(uint8_t col, uint8_t row, char ch) override {
        if ((col >= 16U) || (row >= 2U)) {
            return tt::ErrorCode::OutOfRange;
        }
        ++totalCalls;
        lastCol = col;
        lastRow = row;
        if (failNextCount > 0U) {
            --failNextCount;
            return tt::ErrorCode::HardwareFault;
        }
        cells[row][col] = ch;
        ++successWrites;
        return tt::ErrorCode::Ok;
    }

    tt::ErrorCode setBacklight(bool isOn) override {
        backlightOn = isOn;
        return tt::ErrorCode::Ok;
    }

    void readRow(uint8_t row, char (&outBuf)[17]) const noexcept {
        for (uint8_t c = 0U; c < 16U; ++c) {
            outBuf[c] = cells[row][c];
        }
        outBuf[16] = '\0';
    }

    std::array<std::array<char, 16U>, 2U> cells{};
    uint32_t totalCalls{0U};
    uint32_t successWrites{0U};
    uint8_t failNextCount{0U};
    uint8_t lastCol{0U};
    uint8_t lastRow{0U};
    bool backlightOn{true};
};

class MockPwm final : public tt::hal::IPwmDriver {
  public:
    tt::ErrorCode setPulseUs(uint8_t channel, uint16_t pulseUs) override {
        if (channel >= 16U) {
            return tt::ErrorCode::OutOfRange;
        }
        pulses[channel] = pulseUs;
        ++writeCounts[channel];
        return tt::ErrorCode::Ok;
    }

    tt::ErrorCode setChannelOff(uint8_t channel) override {
        if (channel >= 16U) {
            return tt::ErrorCode::OutOfRange;
        }
        pulses[channel] = 0U;
        return tt::ErrorCode::Ok;
    }

    tt::ErrorCode setAllOff() override {
        for (uint8_t i = 0U; i < 16U; ++i) {
            pulses[i] = 0U;
        }
        return tt::ErrorCode::Ok;
    }

    tt::ErrorCode setOutputEnabled(bool isEnabled) override {
        outputEnabled = isEnabled;
        return tt::ErrorCode::Ok;
    }

    std::array<uint16_t, 16U> pulses{};
    std::array<uint32_t, 16U> writeCounts{};
    bool outputEnabled{false};
};

class MockStepper final : public tt::hal::IStepperDriver {
  public:
    void setEnabled(bool isOn) override {
        enabled = isOn;
    }

    void setDirection(bool isCw) override {
        clockwise = isCw;
    }

    void setStepRateHz(uint16_t hz) override {
        stepRateHz = hz;
    }

    bool isEnabled() const override {
        return enabled;
    }

    bool enabled{false};
    bool clockwise{true};
    uint16_t stepRateHz{0U};
};

class MockStorage final : public tt::hal::IStorageBlock {
  public:
    static constexpr std::size_t BLOCK_SIZE = 1024U;
    static constexpr uint8_t BLOCK_COUNT = 2U;

    MockStorage() noexcept {
        for (uint8_t b = 0U; b < BLOCK_COUNT; ++b) {
            blocks[b].fill(0xFFU);
        }
    }

    tt::ErrorCode readBlock(uint8_t blockIndex, uint8_t* outBuffer, std::size_t length) const override {
        if ((outBuffer == nullptr) || (length == 0U)) {
            return tt::ErrorCode::InvalidArgument;
        }
        if ((blockIndex >= BLOCK_COUNT) || (length > BLOCK_SIZE)) {
            return tt::ErrorCode::OutOfRange;
        }
        std::memcpy(outBuffer, blocks[blockIndex].data(), length);
        return tt::ErrorCode::Ok;
    }

    tt::ErrorCode writeBlock(uint8_t blockIndex, const uint8_t* data, std::size_t length) override {
        if ((data == nullptr) || (length != BLOCK_SIZE)) {
            return tt::ErrorCode::InvalidArgument;
        }
        if (blockIndex >= BLOCK_COUNT) {
            return tt::ErrorCode::OutOfRange;
        }
        if ((reinterpret_cast<std::uintptr_t>(data) & 3U) != 0U) {
            return tt::ErrorCode::InvalidArgument;
        }
        std::memcpy(blocks[blockIndex].data(), data, BLOCK_SIZE);
        ++writeCount;
        return tt::ErrorCode::Ok;
    }

    std::size_t getBlockSize() const override {
        return BLOCK_SIZE;
    }

    uint8_t getBlockCount() const override {
        return BLOCK_COUNT;
    }

    std::array<std::array<uint8_t, BLOCK_SIZE>, BLOCK_COUNT> blocks{};
    uint32_t writeCount{0U};
};

struct AppRig {
    tt::SafetySupervisor safety{};
    MockPwm pwm{};
    MockStepper stepper{};
    MockStorage storage{};
    MockDisplay display{};
    tt::RobotApp app{};

    void makeHal(tt::RobotApp::AppHal& outHal) noexcept {
        outHal.safety = &safety;
        outHal.pwm = &pwm;
        outHal.stepper = &stepper;
        outHal.storage = &storage;
        outHal.display = &display;
    }
};

void sendCliLine(tt::RobotApp& app, const char* line, uint32_t nowMs) {
    tt::CliParser parser{};
    const tt::CliParser::FeedResult res =
        parser.parseLine(std::string_view(line), nowMs, app.getCommandBus());
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::Dispatched),
        static_cast<uint8_t>(res));
}

void initDefaultSnapshot(tt::UiSnapshot& outSnap) noexcept {
    outSnap.systemState = tt::SystemState::Idle;
    outSnap.faultCode = tt::FaultCode::None;
    outSnap.drillMode = tt::DrillMode::Fixed;
    outSnap.laneIndex = 2U;
    outSnap.laneCount = 5U;
    outSnap.spinMode = tt::SpinMode::Topspin;
    outSnap.spinIntensity = 2U;
    outSnap.speedTier = tt::SpeedTier::Medium;
    outSnap.cadenceBpm = 40U;
    outSnap.presetIndex = 0U;
    outSnap.isDryRun = false;
    outSnap.shotsFired = 0U;
    outSnap.consecutiveMisses = 0U;
    outSnap.activeCalAxis = 0U;
    outSnap.activeCalPulseUs = 1500U;
    outSnap.minLoopUs = 120U;
    outSnap.maxLoopUs = 340U;
    outSnap.i2cErrors = 0U;
    outSnap.i2cRecoveries = 0U;
    outSnap.calSeq = 1U;
}

} // namespace

void setUp(void) {}
void tearDown(void) {}

void test_lcd_shadow_buffer_dirty_slicing_and_retry(void) {
    tt::LcdShadowBuffer shadow{};
    MockDisplay display{};

    shadow.setLine(0U, "Hello\nWorld!");
    shadow.setLine(1U, "LineTwo");

    char target0[17]{};
    char target1[17]{};
    shadow.getTargetLine(0U, target0);
    shadow.getTargetLine(1U, target1);
    TEST_ASSERT_EQUAL_STRING("Hello World!    ", target0);
    TEST_ASSERT_EQUAL_STRING("LineTwo         ", target1);
    TEST_ASSERT_TRUE(shadow.hasDirtyCells());

    // Fail the very first cell write; shadow must NOT mark cell 0 clean.
    display.failNextCount = 1U;
    uint8_t written = 99U;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::HardwareFault),
        static_cast<uint8_t>(shadow.flushSlice(display, 2U, &written)));
    TEST_ASSERT_EQUAL_UINT8(0U, written);
    TEST_ASSERT_EQUAL_CHAR('?', display.cells[0][0]);

    // Next slice retries cell 0 and advances to cell 1 (capped to 2 chars).
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(shadow.flushSlice(display, 2U, &written)));
    TEST_ASSERT_EQUAL_UINT8(2U, written);
    TEST_ASSERT_EQUAL_CHAR('H', display.cells[0][0]);
    TEST_ASSERT_EQUAL_CHAR('e', display.cells[0][1]);
    TEST_ASSERT_EQUAL_CHAR('?', display.cells[0][2]);

    // Flush remaining 30 cells in 15 slices of 2.
    for (uint8_t i = 0U; i < 15U; ++i) {
        TEST_ASSERT_EQUAL_UINT8(
            static_cast<uint8_t>(tt::ErrorCode::Ok),
            static_cast<uint8_t>(shadow.flushSlice(display, 2U, &written)));
        TEST_ASSERT_EQUAL_UINT8(2U, written);
    }
    TEST_ASSERT_FALSE(shadow.hasDirtyCells());

    char row0[17]{};
    char row1[17]{};
    display.readRow(0U, row0);
    display.readRow(1U, row1);
    TEST_ASSERT_EQUAL_STRING("Hello World!    ", row0);
    TEST_ASSERT_EQUAL_STRING("LineTwo         ", row1);

    // Extra flush when clean emits zero I2C writes.
    const uint32_t prevCalls = display.totalCalls;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(shadow.flushSlice(display, 2U, &written)));
    TEST_ASSERT_EQUAL_UINT8(0U, written);
    TEST_ASSERT_EQUAL_UINT32(prevCalls, display.totalCalls);
}

void test_menu_navigation_quick_setup_and_global_estop(void) {
    tt::MenuController menu{};
    tt::CommandBus bus{};
    tt::UiSnapshot snap{};
    initDefaultSnapshot(snap);

    // Rotate CW from Start Drill (0) -> Quick Setup (1), then enter.
    menu.handleEvent({tt::InputEventType::RotateCw, 100U}, snap, bus);
    TEST_ASSERT_EQUAL_UINT8(1U, menu.getCursor());
    menu.handleEvent({tt::InputEventType::ShortPress, 120U}, snap, bus);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::MenuScreen::QuickSetup),
        static_cast<uint8_t>(menu.getEffectiveScreen(snap)));

    // Move to Spin (cursor 2), enter edit mode, rotate CW -> Backspin.
    menu.handleEvent({tt::InputEventType::RotateCw, 130U}, snap, bus);
    menu.handleEvent({tt::InputEventType::RotateCw, 140U}, snap, bus);
    menu.handleEvent({tt::InputEventType::ShortPress, 150U}, snap, bus);
    TEST_ASSERT_TRUE(menu.isEditing());
    menu.handleEvent({tt::InputEventType::RotateCw, 160U}, snap, bus);

    tt::Command cmd{};
    TEST_ASSERT_TRUE(bus.poll(cmd));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CommandType::SetSpinMode),
        static_cast<uint8_t>(cmd.type));
    TEST_ASSERT_EQUAL_INT16(static_cast<int16_t>(tt::SpinMode::Backspin), cmd.arg0);

    // Global 1.5 s Soft E-Stop must fire even while editing deep in QuickSetup.
    menu.handleEvent({tt::InputEventType::LongPressEStop, 2000U}, snap, bus);
    TEST_ASSERT_FALSE(menu.isEditing());
    TEST_ASSERT_TRUE(bus.poll(cmd));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CommandType::EmergencyStop),
        static_cast<uint8_t>(cmd.type));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CommandSource::UiMenu),
        static_cast<uint8_t>(cmd.source));

    // In FaultOverlay, ShortPress emits ClearFault.
    snap.systemState = tt::SystemState::EmergencyStop;
    snap.faultCode = tt::FaultCode::EmergencyStop;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::MenuScreen::FaultOverlay),
        static_cast<uint8_t>(menu.getEffectiveScreen(snap)));
    menu.handleEvent({tt::InputEventType::ShortPress, 2500U}, snap, bus);
    TEST_ASSERT_TRUE(bus.poll(cmd));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CommandType::ClearFault),
        static_cast<uint8_t>(cmd.type));
}

void test_robot_app_boot_cal_cli_save_and_reload(void) {
    AppRig rig{};
    tt::RobotApp::AppHal hal{};
    rig.makeHal(hal);
    rig.safety.initialize(false);

    // Blank storage falls back to factory defaults safely in Idle.
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::StorageCorrupt),
        static_cast<uint8_t>(rig.app.initialize(100U, hal)));
    TEST_ASSERT_TRUE(rig.app.isUsingDefaultCalibration());
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::SystemState::Idle),
        static_cast<uint8_t>(rig.safety.getState()));
    TEST_ASSERT_TRUE(rig.pwm.outputEnabled);
    TEST_ASSERT_EQUAL_UINT16(tt::board::ESC_NEUTRAL_US, rig.pwm.pulses[tt::board::PCA_CH_ESC_TOP]);
    TEST_ASSERT_EQUAL_UINT16(tt::board::ESC_NEUTRAL_US, rig.pwm.pulses[tt::board::PCA_CH_ESC_BOT]);
    TEST_ASSERT_EQUAL_UINT16(
        tt::board::AXIS_FEED_DEFAULT.minUs,
        rig.pwm.pulses[tt::board::PCA_CH_SERVO_FEED]);
    TEST_ASSERT_EQUAL_UINT16(
        tt::board::AXIS_PAN_DEFAULT.centerUs,
        rig.pwm.pulses[tt::board::PCA_CH_SERVO_PAN]);

    // Jog pan axis via Serial CLI, update center, and commit to Data Flash.
    sendCliLine(rig.app, "cal jog pan 1525", 200U);
    sendCliLine(rig.app, "cal setcenter pan 1525", 210U);
    sendCliLine(rig.app, "cal save", 220U);
    rig.app.tick(250U, false, false, false, hal);
    rig.app.tick(1000U, false, false, false, hal); // Allow Pan slew to reach 1525 us.

    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(rig.app.getLastCommandStatus()));
    TEST_ASSERT_FALSE(rig.app.isUsingDefaultCalibration());
    TEST_ASSERT_EQUAL_UINT32(1U, rig.storage.writeCount);
    TEST_ASSERT_EQUAL_UINT16(1525U, rig.app.getCalibration().axes[static_cast<std::size_t>(tt::AxisId::Pan)].centerUs);

    // Reboot into a fresh RobotApp sharing the same mock storage and confirm reload.
    tt::SafetySupervisor safety2{};
    safety2.initialize(false);
    MockPwm pwm2{};
    MockStepper stepper2{};
    MockDisplay display2{};
    tt::RobotApp app2{};
    tt::RobotApp::AppHal hal2{&safety2, &pwm2, &stepper2, &rig.storage, &display2};

    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(app2.initialize(0U, hal2)));
    TEST_ASSERT_FALSE(app2.isUsingDefaultCalibration());
    TEST_ASSERT_EQUAL_UINT32(1U, app2.getConfigStore().getActiveSequence());
    TEST_ASSERT_EQUAL_UINT16(1525U, app2.getCalibration().axes[static_cast<std::size_t>(tt::AxisId::Pan)].centerUs);
    TEST_ASSERT_EQUAL_UINT16(1525U, pwm2.pulses[tt::board::PCA_CH_SERVO_PAN]);
}

void test_robot_app_dry_run_drill_estop_and_fault_clear(void) {
    AppRig rig{};
    tt::RobotApp::AppHal hal{};
    rig.makeHal(hal);
    rig.safety.initialize(false);
    (void)rig.app.initialize(0U, hal);

    // Configure dry-run mode at 60 BPM and start drill via CLI.
    sendCliLine(rig.app, "dryrun 1", 100U);
    sendCliLine(rig.app, "bpm 60", 105U);
    sendCliLine(rig.app, "start", 110U);

    rig.app.tick(120U, false, false, false, hal);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::SystemState::Arming),
        static_cast<uint8_t>(rig.safety.getState()));

    // Advance past 2000 ms ESC arming dwell -> Running with ESCs locked at neutral.
    rig.app.tick(2200U, false, false, false, hal);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::SystemState::Running),
        static_cast<uint8_t>(rig.safety.getState()));
    TEST_ASSERT_EQUAL_UINT16(tt::board::ESC_NEUTRAL_US, rig.pwm.pulses[tt::board::PCA_CH_ESC_TOP]);
    TEST_ASSERT_EQUAL_UINT16(tt::board::ESC_NEUTRAL_US, rig.pwm.pulses[tt::board::PCA_CH_ESC_BOT]);

    // Trigger global 1.5 s Soft E-Stop via rotary encoder while Running.
    rig.app.onInputEvent({tt::InputEventType::LongPressEStop, 2300U}, 2300U, hal);
    rig.app.tick(2310U, false, false, false, hal);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::SystemState::EmergencyStop),
        static_cast<uint8_t>(rig.safety.getState()));
    TEST_ASSERT_FALSE(rig.pwm.outputEnabled);
    TEST_ASSERT_FALSE(rig.stepper.isEnabled());

    // Blocked clear while external E-Stop line is still asserted.
    sendCliLine(rig.app, "clear", 2400U);
    rig.app.tick(2410U, false, true, false, hal);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::SystemState::EmergencyStop),
        static_cast<uint8_t>(rig.safety.getState()));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::SafetyInterlock),
        static_cast<uint8_t>(rig.app.getLastCommandStatus()));

    // Release E-Stop line and clear via ShortPress on FaultOverlay.
    rig.app.onInputEvent({tt::InputEventType::ShortPress, 2500U}, 2500U, hal);
    rig.app.tick(2510U, false, false, false, hal);
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::SystemState::Idle),
        static_cast<uint8_t>(rig.safety.getState()));
    TEST_ASSERT_TRUE(rig.pwm.outputEnabled);
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_lcd_shadow_buffer_dirty_slicing_and_retry);
    RUN_TEST(test_menu_navigation_quick_setup_and_global_estop);
    RUN_TEST(test_robot_app_boot_cal_cli_save_and_reload);
    RUN_TEST(test_robot_app_dry_run_drill_estop_and_fault_clear);
    return UNITY_END();
}
