/**
 * @file menu_controller.cpp
 * @brief Implementation of the zero-heap 16x2 LCD menu controller.
 */

#include "menu_controller.h"

#include <cstdio>
#include <string_view>

#include "drill_catalog.h"

namespace tt {

namespace {

constexpr uint8_t MAIN_ITEM_COUNT = 6U;
constexpr uint8_t QUICK_ITEM_COUNT = 5U;
constexpr uint8_t CAL_ITEM_COUNT = 6U;
constexpr uint8_t DIAG_PAGE_COUNT = 3U;
constexpr int16_t CAL_JOG_STEP_US = 10;
constexpr uint16_t MIN_BPM = 25U;
constexpr uint16_t MAX_BPM = 100U;
constexpr uint16_t BPM_STEP = 5U;

const char* drillModeShortName(DrillMode mode) noexcept {
    switch (mode) {
        case DrillMode::Fixed:
            return "Fixed";
        case DrillMode::Random:
            return "Random";
        case DrillMode::TwoPoint:
            return "2-Point";
        case DrillMode::Preset:
            return "Preset";
        case DrillMode::CustomSequence:
            return "Custom";
        default:
            return "?";
    }
}

const char* spinShortName(SpinMode spin) noexcept {
    switch (spin) {
        case SpinMode::NoSpin:
            return "None";
        case SpinMode::Topspin:
            return "Top";
        case SpinMode::Backspin:
            return "Back";
        case SpinMode::LeftSide:
            return "Left";
        case SpinMode::LeftTopspin:
            return "L-Top";
        case SpinMode::LeftBackspin:
            return "L-Back";
        case SpinMode::RightSide:
            return "Right";
        case SpinMode::RightTopspin:
            return "R-Top";
        case SpinMode::RightBackspin:
            return "R-Back";
        default:
            return "?";
    }
}

const char* speedShortName(SpeedTier tier) noexcept {
    switch (tier) {
        case SpeedTier::Low:
            return "Low";
        case SpeedTier::Medium:
            return "Med";
        case SpeedTier::High:
            return "High";
        case SpeedTier::ExtraHigh:
            return "XHigh";
        case SpeedTier::Custom:
            return "Cust";
        default:
            return "?";
    }
}

const char* axisShortName(uint8_t axisIdx) noexcept {
    switch (static_cast<AxisId>(axisIdx)) {
        case AxisId::Feed:
            return "Feed";
        case AxisId::Pan:
            return "Pan";
        case AxisId::Tilt:
            return "Tilt";
        case AxisId::Roll:
            return "Roll";
        default:
            return "?";
    }
}

const char* faultShortName(FaultCode fault) noexcept {
    switch (fault) {
        case FaultCode::None:
            return "None";
        case FaultCode::WatchdogReset:
            return "WDT Reset";
        case FaultCode::EmergencyStop:
            return "E-Stop";
        case FaultCode::I2cBusError:
            return "I2C Bus Err";
        case FaultCode::JamOrEmpty:
            return "Jam / Empty";
        case FaultCode::OpticalStuck:
            return "IR Stuck";
        case FaultCode::CalibrationCorrupt:
            return "Cal Corrupt";
        case FaultCode::ActuatorLimit:
            return "Axis Limit";
        default:
            return "Unknown";
    }
}

void writeFormattedLine(LcdShadowBuffer& lcd, uint8_t row, const char* text) noexcept {
    lcd.setLine(row, std::string_view(text));
}

} // namespace

void MenuController::reset() noexcept {
    screen_ = MenuScreen::Main;
    cursor_ = 0U;
    selectedCalAxis_ = 0U;
    isEditing_ = false;
}

void MenuController::postCmd(
    CommandBus& bus,
    CommandType type,
    uint32_t nowMs,
    uint8_t targetIndex,
    uint8_t flags,
    int16_t arg0,
    int16_t arg1) noexcept {
    Command cmd{};
    cmd.type = type;
    cmd.source = CommandSource::UiMenu;
    cmd.targetIndex = targetIndex;
    cmd.flags = flags;
    cmd.arg0 = arg0;
    cmd.arg1 = arg1;
    cmd.timestampMs = nowMs;
    (void)bus.post(cmd);
}

uint8_t MenuController::wrapIndex(uint8_t current, uint8_t count, bool isCw) noexcept {
    if (count == 0U) {
        return 0U;
    }
    if (isCw) {
        return static_cast<uint8_t>((current + 1U) % count);
    }
    return static_cast<uint8_t>((current + count - 1U) % count);
}

MenuScreen MenuController::getEffectiveScreen(const UiSnapshot& snap) const noexcept {
    if ((snap.systemState == SystemState::Fault) ||
        (snap.systemState == SystemState::EmergencyStop)) {
        return MenuScreen::FaultOverlay;
    }
    if ((snap.systemState == SystemState::Arming) ||
        (snap.systemState == SystemState::Running) ||
        (snap.systemState == SystemState::Paused)) {
        return MenuScreen::LiveRun;
    }
    return screen_;
}

uint8_t MenuController::getCursor() const noexcept {
    return cursor_;
}

bool MenuController::isEditing() const noexcept {
    return isEditing_;
}

uint8_t MenuController::getSelectedCalAxis() const noexcept {
    return selectedCalAxis_;
}

void MenuController::handleEvent(
    const InputEvent& ev,
    const UiSnapshot& snap,
    CommandBus& bus) noexcept {
    if (ev.type == InputEventType::None) {
        return;
    }

    // Priority 0: 1.5 s hold always triggers global Soft E-Stop from any screen.
    if (ev.type == InputEventType::LongPressEStop) {
        postCmd(bus, CommandType::EmergencyStop, ev.timestampMs);
        isEditing_ = false;
        return;
    }

    const MenuScreen active = getEffectiveScreen(snap);
    if (active == MenuScreen::FaultOverlay) {
        if (ev.type == InputEventType::ShortPress) {
            postCmd(bus, CommandType::ClearFault, ev.timestampMs);
        }
        return;
    }

    if (active == MenuScreen::LiveRun) {
        if (ev.type == InputEventType::ShortPress) {
            const CommandType nextAction =
                (snap.systemState == SystemState::Paused)
                    ? CommandType::ResumeDrill
                    : CommandType::PauseDrill;
            postCmd(bus, nextAction, ev.timestampMs);
        } else if (ev.type == InputEventType::LongPressBack) {
            postCmd(bus, CommandType::StopDrill, ev.timestampMs);
        }
        return;
    }

    switch (screen_) {
        case MenuScreen::Main:
            handleMainEvent(ev, snap, bus);
            break;
        case MenuScreen::QuickSetup:
            handleQuickSetupEvent(ev, snap, bus);
            break;
        case MenuScreen::PresetSelect:
            handlePresetEvent(ev, bus);
            break;
        case MenuScreen::Calibrate:
            handleCalibrateEvent(ev, snap, bus);
            break;
        case MenuScreen::Diagnostics:
            handleDiagnosticsEvent(ev, bus);
            break;
        case MenuScreen::LiveRun:
        case MenuScreen::FaultOverlay:
        default:
            break;
    }
}

void MenuController::handleMainEvent(
    const InputEvent& ev,
    const UiSnapshot& snap,
    CommandBus& bus) noexcept {
    if ((ev.type == InputEventType::RotateCw) || (ev.type == InputEventType::RotateCcw)) {
        cursor_ = wrapIndex(cursor_, MAIN_ITEM_COUNT, ev.type == InputEventType::RotateCw);
        return;
    }
    if (ev.type != InputEventType::ShortPress) {
        return;
    }

    switch (cursor_) {
        case 0U:
            postCmd(bus, CommandType::StartDrill, ev.timestampMs);
            break;
        case 1U:
            screen_ = MenuScreen::QuickSetup;
            cursor_ = 0U;
            isEditing_ = false;
            break;
        case 2U: {
            screen_ = MenuScreen::PresetSelect;
            const uint8_t count = getPresetDrillCount();
            cursor_ = (count > 0U) ? static_cast<uint8_t>(snap.presetIndex % count) : 0U;
            isEditing_ = false;
            break;
        }
        case 3U:
            screen_ = MenuScreen::Calibrate;
            cursor_ = 0U;
            selectedCalAxis_ = (snap.activeCalAxis < 4U) ? snap.activeCalAxis : 0U;
            isEditing_ = false;
            break;
        case 4U:
            postCmd(bus, CommandType::SetDryRun, ev.timestampMs, 0U, 0U, snap.isDryRun ? 0 : 1);
            break;
        case 5U:
            screen_ = MenuScreen::Diagnostics;
            cursor_ = 0U;
            isEditing_ = false;
            break;
        default:
            cursor_ = 0U;
            break;
    }
}

void MenuController::handleQuickSetupEvent(
    const InputEvent& ev,
    const UiSnapshot& snap,
    CommandBus& bus) noexcept {
    if (ev.type == InputEventType::LongPressBack) {
        if (isEditing_) {
            isEditing_ = false;
        } else {
            screen_ = MenuScreen::Main;
            cursor_ = 1U;
        }
        return;
    }
    if (ev.type == InputEventType::ShortPress) {
        isEditing_ = !isEditing_;
        return;
    }
    if ((ev.type != InputEventType::RotateCw) && (ev.type != InputEventType::RotateCcw)) {
        return;
    }

    const bool isCw = (ev.type == InputEventType::RotateCw);
    if (!isEditing_) {
        cursor_ = wrapIndex(cursor_, QUICK_ITEM_COUNT, isCw);
        return;
    }

    switch (cursor_) {
        case 0U: { // Mode: Fixed / Random / TwoPoint / Preset
            const uint8_t nextMode = wrapIndex(static_cast<uint8_t>(snap.drillMode), 4U, isCw);
            const int16_t subArg =
                (nextMode == static_cast<uint8_t>(DrillMode::Preset))
                    ? static_cast<int16_t>(snap.presetIndex)
                    : static_cast<int16_t>(snap.laneIndex);
            postCmd(bus, CommandType::SetDrillMode, ev.timestampMs, 0U, 0U, static_cast<int16_t>(nextMode), subArg);
            break;
        }
        case 1U: { // Lane (1..laneCount)
            const uint8_t laneCount = (snap.laneCount > 0U) ? snap.laneCount : 5U;
            const uint8_t nextLane = wrapIndex(
                static_cast<uint8_t>(snap.laneIndex % laneCount),
                laneCount,
                isCw);
            const int16_t modeArg =
                (snap.drillMode == DrillMode::Preset)
                    ? static_cast<int16_t>(DrillMode::Fixed)
                    : static_cast<int16_t>(snap.drillMode);
            postCmd(bus, CommandType::SetDrillMode, ev.timestampMs, 0U, 0U, modeArg, static_cast<int16_t>(nextLane));
            break;
        }
        case 2U: { // Spin preset (0..8)
            const uint8_t nextSpin = wrapIndex(
                static_cast<uint8_t>(snap.spinMode),
                static_cast<uint8_t>(SpinMode::Count),
                isCw);
            postCmd(
                bus,
                CommandType::SetSpinMode,
                ev.timestampMs,
                0U,
                0U,
                static_cast<int16_t>(nextSpin),
                static_cast<int16_t>(snap.spinIntensity));
            break;
        }
        case 3U: { // Speed tier (Low..ExtraHigh)
            const uint8_t nextTier = wrapIndex(static_cast<uint8_t>(snap.speedTier), 4U, isCw);
            postCmd(bus, CommandType::SetSpeedTier, ev.timestampMs, 0U, 0U, static_cast<int16_t>(nextTier));
            break;
        }
        case 4U: { // Cadence BPM (25..100 step 5)
            int32_t nextBpm = static_cast<int32_t>(snap.cadenceBpm) + (isCw ? BPM_STEP : -static_cast<int32_t>(BPM_STEP));
            if (nextBpm < static_cast<int32_t>(MIN_BPM)) {
                nextBpm = static_cast<int32_t>(MIN_BPM);
            } else if (nextBpm > static_cast<int32_t>(MAX_BPM)) {
                nextBpm = static_cast<int32_t>(MAX_BPM);
            }
            postCmd(bus, CommandType::SetCadenceBpm, ev.timestampMs, 0U, 0U, static_cast<int16_t>(nextBpm));
            break;
        }
        default:
            break;
    }
}

void MenuController::handlePresetEvent(const InputEvent& ev, CommandBus& bus) noexcept {
    if (ev.type == InputEventType::LongPressBack) {
        screen_ = MenuScreen::Main;
        cursor_ = 2U;
        return;
    }
    const uint8_t count = getPresetDrillCount();
    if (count == 0U) {
        return;
    }
    if ((ev.type == InputEventType::RotateCw) || (ev.type == InputEventType::RotateCcw)) {
        cursor_ = wrapIndex(cursor_, count, ev.type == InputEventType::RotateCw);
        return;
    }
    if (ev.type == InputEventType::ShortPress) {
        postCmd(
            bus,
            CommandType::SetDrillMode,
            ev.timestampMs,
            0U,
            0U,
            static_cast<int16_t>(DrillMode::Preset),
            static_cast<int16_t>(cursor_));
        postCmd(bus, CommandType::StartDrill, ev.timestampMs);
    }
}

void MenuController::handleCalibrateEvent(
    const InputEvent& ev,
    const UiSnapshot& snap,
    CommandBus& bus) noexcept {
    if (ev.type == InputEventType::LongPressBack) {
        if (isEditing_) {
            isEditing_ = false;
        } else {
            screen_ = MenuScreen::Main;
            cursor_ = 3U;
        }
        return;
    }

    if ((ev.type == InputEventType::RotateCw) || (ev.type == InputEventType::RotateCcw)) {
        const bool isCw = (ev.type == InputEventType::RotateCw);
        if (!isEditing_) {
            cursor_ = wrapIndex(cursor_, CAL_ITEM_COUNT, isCw);
            return;
        }
        if (cursor_ == 0U) {
            selectedCalAxis_ = wrapIndex(selectedCalAxis_, 4U, isCw);
        } else if (cursor_ == 1U) {
            // flags = 1 requests relative pulse jog in RobotApp.
            postCmd(
                bus,
                CommandType::ManualJogAxis,
                ev.timestampMs,
                selectedCalAxis_,
                1U,
                isCw ? CAL_JOG_STEP_US : static_cast<int16_t>(-CAL_JOG_STEP_US));
        }
        return;
    }

    if (ev.type != InputEventType::ShortPress) {
        return;
    }

    switch (cursor_) {
        case 0U:
        case 1U:
            isEditing_ = !isEditing_;
            break;
        case 2U:
            postCmd(
                bus,
                CommandType::CalibrateSetMin,
                ev.timestampMs,
                selectedCalAxis_,
                0U,
                static_cast<int16_t>(snap.activeCalPulseUs));
            break;
        case 3U:
            postCmd(
                bus,
                CommandType::CalibrateSetCenter,
                ev.timestampMs,
                selectedCalAxis_,
                0U,
                static_cast<int16_t>(snap.activeCalPulseUs));
            break;
        case 4U:
            postCmd(
                bus,
                CommandType::CalibrateSetMax,
                ev.timestampMs,
                selectedCalAxis_,
                0U,
                static_cast<int16_t>(snap.activeCalPulseUs));
            break;
        case 5U:
            postCmd(bus, CommandType::CalibrateCommit, ev.timestampMs);
            break;
        default:
            break;
    }
}

void MenuController::handleDiagnosticsEvent(const InputEvent& ev, CommandBus& bus) noexcept {
    if (ev.type == InputEventType::LongPressBack) {
        screen_ = MenuScreen::Main;
        cursor_ = 5U;
        return;
    }
    if ((ev.type == InputEventType::RotateCw) || (ev.type == InputEventType::RotateCcw)) {
        cursor_ = wrapIndex(cursor_, DIAG_PAGE_COUNT, ev.type == InputEventType::RotateCw);
        return;
    }
    if (ev.type == InputEventType::ShortPress) {
        // Maps LCD page 0->timing(1), 1->i2c(2), 2->cal(3) on SerialCli.
        const int16_t topic = static_cast<int16_t>(cursor_ + 1U);
        postCmd(bus, CommandType::RequestDiagnostics, ev.timestampMs, 0U, 0U, topic);
    }
}

void MenuController::render(const UiSnapshot& snap, LcdShadowBuffer& lcd) const noexcept {
    char line0[20]{};
    char line1[20]{};
    const MenuScreen active = getEffectiveScreen(snap);

    switch (active) {
        case MenuScreen::FaultOverlay: {
            const char* header =
                (snap.systemState == SystemState::EmergencyStop) ? "! E-STOP ACTIVE" : "! FAULT LATCHED";
            std::snprintf(line0, sizeof(line0), "%s", header);
            std::snprintf(line1, sizeof(line1), "%s", faultShortName(snap.faultCode));
            break;
        }
        case MenuScreen::LiveRun: {
            const char* stateLabel = "RUN";
            if (snap.systemState == SystemState::Arming) {
                stateLabel = "ARM";
            } else if (snap.systemState == SystemState::Paused) {
                stateLabel = "PAU";
            }
            std::snprintf(
                line0,
                sizeof(line0),
                "%s%s L%u %s",
                stateLabel,
                snap.isDryRun ? "*" : " ",
                static_cast<unsigned int>(snap.laneIndex + 1U),
                spinShortName(snap.spinMode));
            std::snprintf(
                line1,
                sizeof(line1),
                "S:%lu %ubpm M:%u",
                static_cast<unsigned long>(snap.shotsFired),
                static_cast<unsigned int>(snap.cadenceBpm),
                static_cast<unsigned int>(snap.consecutiveMisses));
            break;
        }
        case MenuScreen::Main: {
            static constexpr const char* MAIN_ITEMS[MAIN_ITEM_COUNT] = {
                "Start Drill",
                "Quick Setup",
                "Presets",
                "Calibrate",
                "Dry Run",
                "Diagnostics"};
            const uint8_t idx = (cursor_ < MAIN_ITEM_COUNT) ? cursor_ : 0U;
            const uint8_t nextIdx = static_cast<uint8_t>((idx + 1U) % MAIN_ITEM_COUNT);
            if (idx == 4U) {
                std::snprintf(line0, sizeof(line0), ">Dry Run: %s", snap.isDryRun ? "ON" : "OFF");
            } else {
                std::snprintf(line0, sizeof(line0), ">%s", MAIN_ITEMS[idx]);
            }
            if (nextIdx == 4U) {
                std::snprintf(line1, sizeof(line1), " Dry Run: %s", snap.isDryRun ? "ON" : "OFF");
            } else {
                std::snprintf(line1, sizeof(line1), " %s", MAIN_ITEMS[nextIdx]);
            }
            break;
        }
        case MenuScreen::QuickSetup: {
            std::snprintf(line0, sizeof(line0), "Quick Setup %s", isEditing_ ? "[E]" : "   ");
            const char prefix = isEditing_ ? '*' : '>';
            switch (cursor_) {
                case 0U:
                    std::snprintf(line1, sizeof(line1), "%cMode: %s", prefix, drillModeShortName(snap.drillMode));
                    break;
                case 1U:
                    std::snprintf(
                        line1,
                        sizeof(line1),
                        "%cLane: %u/%u",
                        prefix,
                        static_cast<unsigned int>(snap.laneIndex + 1U),
                        static_cast<unsigned int>(snap.laneCount));
                    break;
                case 2U:
                    std::snprintf(line1, sizeof(line1), "%cSpin: %s", prefix, spinShortName(snap.spinMode));
                    break;
                case 3U:
                    std::snprintf(line1, sizeof(line1), "%cSpd: %s", prefix, speedShortName(snap.speedTier));
                    break;
                case 4U:
                default:
                    std::snprintf(
                        line1,
                        sizeof(line1),
                        "%cBPM: %u",
                        prefix,
                        static_cast<unsigned int>(snap.cadenceBpm));
                    break;
            }
            break;
        }
        case MenuScreen::PresetSelect: {
            DrillDescriptor desc{};
            std::snprintf(line0, sizeof(line0), "Select Preset");
            if (getPresetDrill(cursor_, desc)) {
                std::snprintf(line1, sizeof(line1), ">%u:%s", static_cast<unsigned int>(cursor_ + 1U), desc.name);
            } else {
                std::snprintf(line1, sizeof(line1), ">None");
            }
            break;
        }
        case MenuScreen::Calibrate: {
            std::snprintf(
                line0,
                sizeof(line0),
                "Cal %s %uus",
                axisShortName(selectedCalAxis_),
                static_cast<unsigned int>(snap.activeCalPulseUs));
            const char prefix = isEditing_ ? '*' : '>';
            switch (cursor_) {
                case 0U:
                    std::snprintf(line1, sizeof(line1), "%cAxis: %s", prefix, axisShortName(selectedCalAxis_));
                    break;
                case 1U:
                    std::snprintf(line1, sizeof(line1), "%cJog +/-10us", prefix);
                    break;
                case 2U:
                    std::snprintf(line1, sizeof(line1), ">Set Min");
                    break;
                case 3U:
                    std::snprintf(line1, sizeof(line1), ">Set Center");
                    break;
                case 4U:
                    std::snprintf(line1, sizeof(line1), ">Set Max");
                    break;
                case 5U:
                default:
                    std::snprintf(line1, sizeof(line1), ">Save Flash");
                    break;
            }
            break;
        }
        case MenuScreen::Diagnostics:
        default: {
            if (cursor_ == 0U) {
                std::snprintf(line0, sizeof(line0), "Diag Timing");
                std::snprintf(
                    line1,
                    sizeof(line1),
                    "L:%lu-%luus",
                    static_cast<unsigned long>(snap.minLoopUs),
                    static_cast<unsigned long>(snap.maxLoopUs));
            } else if (cursor_ == 1U) {
                std::snprintf(line0, sizeof(line0), "Diag I2C Health");
                std::snprintf(
                    line1,
                    sizeof(line1),
                    "Err:%lu Rec:%lu",
                    static_cast<unsigned long>(snap.i2cErrors),
                    static_cast<unsigned long>(snap.i2cRecoveries));
            } else {
                std::snprintf(line0, sizeof(line0), "Diag Cal Flash");
                std::snprintf(
                    line1,
                    sizeof(line1),
                    "Seq:%lu %s",
                    static_cast<unsigned long>(snap.calSeq),
                    snap.isDryRun ? "DRY" : "LIVE");
            }
            break;
        }
    }

    writeFormattedLine(lcd, 0U, line0);
    writeFormattedLine(lcd, 1U, line1);
}

} // namespace tt
