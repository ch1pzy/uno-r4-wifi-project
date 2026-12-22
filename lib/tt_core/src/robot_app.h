#pragma once

/**
 * @file robot_app.h
 * @brief Top-level portable application orchestrator uniting safety, actuators,
 *        persistence, drill sequencing, CommandBus, menu, and LCD shadow buffer.
 *
 * Pure C++17 with zero Arduino.h dependencies and zero dynamic allocation.
 * Allows end-to-end native integration testing of boot, CLI calibration,
 * dry-run/live drills, E-Stop, and fault recovery.
 */

#include <array>
#include <cstdint>

#include "command_bus.h"
#include "config_schema.h"
#include "drill_sequencer.h"
#include "esc_controller.h"
#include "hal_interfaces.h"
#include "lcd_shadow_buffer.h"
#include "menu_controller.h"
#include "safety_supervisor.h"
#include "servo_axis.h"
#include "tt_types.h"

namespace tt {

/**
 * @brief Pure C++17 master controller invoked by the RA4M1 superloop (or native tests).
 */
class RobotApp {
  public:
    /** @brief Maximum commands drained from `CommandBus` per `tick()`. */
    static constexpr uint8_t MAX_COMMANDS_PER_TICK = 4U;

    /** @brief Periodic LCD shadow re-render interval in milliseconds. */
    static constexpr uint32_t LCD_RENDER_PERIOD_MS = 100U;

    /** @brief Maximum dirty LCD characters pushed to I2C per `tick()`. */
    static constexpr uint8_t LCD_CHARS_PER_TICK = 2U;

    /** @brief Non-owning hardware/HAL interface bundle injected into `RobotApp`. */
    struct AppHal {
        SafetySupervisor* safety;     /**< Safety state machine. */
        hal::IPwmDriver* pwm;         /**< PCA9685 PWM driver interface. */
        hal::IStepperDriver* stepper; /**< A4988 agitator stepper driver interface. */
        hal::IStorageBlock* storage;  /**< RA4M1 Data Flash block store interface. */
        hal::ICharDisplay* display;   /**< 16x2 PCF8574 character display interface. */
    };

    /** @brief Constructs an uninitialized `RobotApp`. */
    constexpr RobotApp() noexcept = default;

    /**
     * @brief Loads calibration, configures all actuators safely, parks head/feeder,
     *        disarms ESCs to neutral, and renders the initial LCD frame.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param hal Non-owning bundle of HAL interfaces.
     * @return ErrorCode::Ok, InvalidArgument, or StorageCorrupt (when defaults loaded).
     */
    [[nodiscard]] ErrorCode initialize(uint32_t nowMs, const AppHal& hal) noexcept;

    /**
     * @brief Routes a debounced rotary encoder event into `MenuController`.
     *
     * @param ev Input event popped from encoder queue.
     * @param nowMs Current monotonic millisecond timestamp (reserved for timing hooks).
     * @param hal Optional safety/state context used for building the current snapshot.
     */
    void onInputEvent(const InputEvent& ev, uint32_t nowMs, const AppHal& hal) noexcept;

    /**
     * @brief Executes one non-blocking cooperative application pass.
     *
     * Evaluates hardware E-Stop/optical-stuck interlocks, drains up to
     * `MAX_COMMANDS_PER_TICK` commands, updates actuators/sequencer, re-renders
     * the LCD snapshot every `100 ms` (or on change), and flushes `<= 2` dirty cells.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param hasOpticalTrigger True if a validated pre-wheel IR event arrived this pass.
     * @param isExtEStopActive True if external hardware E-Stop input is asserted.
     * @param isOpticalStuck True if pre-wheel IR beam is stuck occluded.
     * @param hal Non-owning bundle of HAL interfaces.
     */
    void tick(
        uint32_t nowMs,
        bool hasOpticalTrigger,
        bool isExtEStopActive,
        bool isOpticalStuck,
        const AppHal& hal) noexcept;

    /** @brief Updates displayed loop timing stats (called by `main.cpp` superloop). */
    void setTimingStats(uint32_t minLoopUs, uint32_t maxLoopUs) noexcept;

    /** @brief Updates displayed I2C health counters (called by `main.cpp` superloop). */
    void setI2cStats(uint32_t errors, uint32_t recoveries) noexcept;

    /**
     * @brief Consumes a pending diagnostic report topic requested via CLI or LCD.
     *
     * @param outTopic Populated with topic ID (`0`=mem, `1`=timing, `2`=i2c, `3`=cal).
     * @return True if a request was pending and consumed; false otherwise.
     */
    [[nodiscard]] bool consumeDiagnosticRequest(int16_t& outTopic) noexcept;

    /**
     * @brief Populates a read-only `UiSnapshot` from active robot telemetry.
     *
     * @param hal HAL bundle supplying `safety`.
     * @param outSnap Destination snapshot record.
     */
    void buildSnapshot(const AppHal& hal, UiSnapshot& outSnap) const noexcept;

    /** @brief Returns mutable reference to the shared transport-agnostic `CommandBus`. */
    CommandBus& getCommandBus() noexcept;

    /** @brief Returns const reference to the active calibration record in RAM. */
    const CalibrationRecord& getCalibration() const noexcept;

    /** @brief Returns const reference to the A/B Data Flash `ConfigStore`. */
    const ConfigStore& getConfigStore() const noexcept;

    /** @brief Returns const reference to the `DrillSequencer`. */
    const DrillSequencer& getSequencer() const noexcept;

    /** @brief Returns const reference to the dual 3D `EscController`. */
    const EscController& getEsc() const noexcept;

    /** @brief Returns const reference to a configured servo axis. */
    const ServoAxis& getAxis(AxisId id) const noexcept;

    /** @brief Returns const reference to the LCD `MenuController`. */
    const MenuController& getMenu() const noexcept;

    /** @brief Returns const reference to the `LcdShadowBuffer`. */
    const LcdShadowBuffer& getLcdShadow() const noexcept;

    /** @brief Returns the result code of the most recently executed command. */
    ErrorCode getLastCommandStatus() const noexcept;

    /** @brief Returns true if boot fell back to factory calibration defaults. */
    bool isUsingDefaultCalibration() const noexcept;

  private:
    static bool isHalValid(const AppHal& hal) noexcept;
    void applyCalibrationToModules() noexcept;
    void stopOutputsSafe(uint32_t nowMs, const AppHal& hal, bool latchEscFault) noexcept;
    void dispatchCommand(
        const Command& cmd,
        uint32_t nowMs,
        bool isExtEStopActive,
        bool isOpticalStuck,
        const AppHal& hal) noexcept;
    void handleCalEndpoint(
        AxisId axisId,
        uint8_t endpointKind,
        uint16_t pulseUs,
        const AppHal& hal) noexcept;
    void buildSequencerContext(const AppHal& hal, DrillSequencer::HardwareContext& outHw) noexcept;

    CalibrationRecord cal_{};
    ConfigStore configStore_{};
    CommandBus commandBus_{};
    EscController esc_{};
    std::array<ServoAxis, 4U> axes_{};
    DrillSequencer sequencer_{};
    MenuController menu_{};
    LcdShadowBuffer lcdShadow_{};

    DrillSequencer::SessionConfig session_{
        DrillMode::Fixed,
        2U,
        0U,
        4U,
        5U,
        0U,
        ShotDepth::Mid,
        SpinMode::Topspin,
        2U,
        SpeedTier::Medium,
        500,
        500,
        40U,
        false};

    bool isInitialized_{false};
    bool isUsingDefaultCal_{false};
    bool needsLcdRender_{true};
    bool hasPendingDiag_{false};
    int16_t pendingDiagTopic_{0};
    ErrorCode lastCommandStatus_{ErrorCode::Ok};

    uint32_t lastLcdRenderMs_{0U};
    uint32_t minLoopUs_{0U};
    uint32_t maxLoopUs_{0U};
    uint32_t i2cErrors_{0U};
    uint32_t i2cRecoveries_{0U};
};

} // namespace tt
