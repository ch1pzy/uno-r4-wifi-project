#pragma once

/**
 * @file menu_controller.h
 * @brief Table-driven 16x2 LCD menu state machine with global 1.5 s Soft E-Stop.
 *
 * Pure C++17 with zero Arduino.h dependencies and zero dynamic allocation.
 * Emits all state changes exclusively through `tt::CommandBus`.
 */

#include <cstdint>

#include "command_bus.h"
#include "lcd_shadow_buffer.h"
#include "tt_types.h"

namespace tt {

/** @brief Active UI screen rendered onto the 16x2 character display. */
enum class MenuScreen : uint8_t {
    Main = 0U,    /**< Top-level menu (Start, Quick Setup, Presets, Cal, Dry Run, Diag). */
    QuickSetup,   /**< Inline editor for Mode, Lane, Spin, Speed, and BPM. */
    PresetSelect, /**< Selector for Flash-resident preset drills. */
    Calibrate,    /**< Axis jog (+/-10 us), Min/Ctr/Max capture, and Data Flash save. */
    Diagnostics,  /**< Read-only loop timing, I2C health, and calibration summary pages. */
    LiveRun,      /**< Active Arming/Running/Paused telemetry and pause/stop controls. */
    FaultOverlay  /**< Latched Fault / E-Stop alert requiring explicit acknowledgement. */
};

/** @brief Read-only view of robot state passed into `MenuController` each frame. */
struct UiSnapshot {
    SystemState systemState;   /**< Top-level safety state. */
    FaultCode faultCode;       /**< Active latched fault code. */
    DrillMode drillMode;       /**< Selected drill execution mode. */
    uint8_t laneIndex;         /**< Active or fixed landing lane index. */
    uint8_t laneCount;         /**< Total configured lanes across table width. */
    SpinMode spinMode;         /**< Selected spin preset. */
    uint8_t spinIntensity;     /**< Selected spin intensity (`0..3`). */
    SpeedTier speedTier;       /**< Selected speed tier. */
    uint16_t cadenceBpm;       /**< Target firing rate in balls/minute. */
    uint8_t presetIndex;       /**< Selected built-in preset drill index. */
    bool isDryRun;             /**< True when ESCs are locked at neutral. */
    uint32_t shotsFired;       /**< Shots confirmed during active/last session. */
    uint8_t consecutiveMisses; /**< Consecutive missed optical confirmations. */
    uint8_t activeCalAxis;     /**< Selected calibration axis index (`0..3`). */
    uint16_t activeCalPulseUs; /**< Current commanded pulse width of calibration axis (us). */
    uint32_t minLoopUs;        /**< Minimum observed superloop duration (us). */
    uint32_t maxLoopUs;        /**< Maximum observed superloop duration (us). */
    uint32_t i2cErrors;        /**< Cumulative I2C transaction errors. */
    uint32_t i2cRecoveries;    /**< Cumulative I2C 9-clock recovery attempts. */
    uint32_t calSeq;           /**< Active persisted Data Flash sequence number. */
};

/**
 * @brief Handles rotary encoder navigation and renders compact 16x2 menu screens.
 */
class MenuController {
  public:
    /** @brief Constructs menu positioned at the top of `MenuScreen::Main`. */
    constexpr MenuController() noexcept = default;

    /** @brief Resets menu navigation back to `MenuScreen::Main` cursor 0. */
    void reset() noexcept;

    /**
     * @brief Processes one debounced rotary encoder event and posts resulting commands.
     *
     * Priority 0 safety invariant: `InputEventType::LongPressEStop` ALWAYS posts
     * `CommandType::EmergencyStop` regardless of active screen or edit state.
     *
     * @param ev Debounced input event from encoder sampler.
     * @param snap Current read-only robot telemetry snapshot.
     * @param bus Target `CommandBus` receiving emitted UI commands.
     */
    void handleEvent(const InputEvent& ev, const UiSnapshot& snap, CommandBus& bus) noexcept;

    /**
     * @brief Formats the active screen into the 16x2 `LcdShadowBuffer`.
     *
     * @param snap Current read-only robot telemetry snapshot.
     * @param lcd Destination shadow buffer.
     */
    void render(const UiSnapshot& snap, LcdShadowBuffer& lcd) const noexcept;

    /**
     * @brief Returns the effective displayed screen (accounting for Fault/Live overrides).
     *
     * @param snap Current read-only robot telemetry snapshot.
     * @return Screen that is currently active on the LCD.
     */
    MenuScreen getEffectiveScreen(const UiSnapshot& snap) const noexcept;

    /** @brief Returns the active item cursor index on the current screen. */
    uint8_t getCursor() const noexcept;

    /** @brief Returns true when inline editing/jogging a parameter value. */
    bool isEditing() const noexcept;

    /** @brief Returns the calibration axis index currently selected in `Calibrate`. */
    uint8_t getSelectedCalAxis() const noexcept;

  private:
    static void postCmd(
        CommandBus& bus,
        CommandType type,
        uint32_t nowMs,
        uint8_t targetIndex = 0U,
        uint8_t flags = 0U,
        int16_t arg0 = 0,
        int16_t arg1 = 0) noexcept;

    static uint8_t wrapIndex(uint8_t current, uint8_t count, bool isCw) noexcept;

    void handleMainEvent(const InputEvent& ev, const UiSnapshot& snap, CommandBus& bus) noexcept;
    void handleQuickSetupEvent(const InputEvent& ev, const UiSnapshot& snap, CommandBus& bus) noexcept;
    void handlePresetEvent(const InputEvent& ev, CommandBus& bus) noexcept;
    void handleCalibrateEvent(const InputEvent& ev, const UiSnapshot& snap, CommandBus& bus) noexcept;
    void handleDiagnosticsEvent(const InputEvent& ev, CommandBus& bus) noexcept;

    MenuScreen screen_{MenuScreen::Main};
    uint8_t cursor_{0U};
    uint8_t selectedCalAxis_{0U};
    bool isEditing_{false};
};

} // namespace tt
