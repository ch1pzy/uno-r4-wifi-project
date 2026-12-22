#pragma once

/**
 * @file drill_sequencer.h
 * @brief Non-blocking master drill sequencer orchestrating ESC arming, kinematics,
 *        pipelined feeder/head overlap, pause/resume, and jam fault escalation.
 *
 * Pure C++17 with zero Arduino.h dependencies and zero dynamic allocation.
 */

#include <cstdint>

#include "config_schema.h"
#include "drill_catalog.h"
#include "esc_controller.h"
#include "feeder_fsm.h"
#include "hal_interfaces.h"
#include "safety_supervisor.h"
#include "servo_axis.h"
#include "shot_kinematics.h"
#include "tt_types.h"

namespace tt {

/** @brief High-level phase of the drill execution sequencer. */
enum class SeqPhase : uint8_t {
    Stopped = 0U,    /**< Idle; ESCs disarmed to neutral, stepper disabled. */
    ArmingEsc,       /**< Holding neutral dwell while pre-positioning head. */
    PositionAndSpool, /**< Waiting for head settle, ESC spool, and BPM cadence. */
    Firing,          /**< Feeder stroke active; overlaps next-shot slew on retract. */
    Paused,          /**< Feeder halted, ESCs idled at neutral, step retained. */
    Faulted          /**< Latched fault (jam, I2C, or external safety trip). */
};

/**
 * @brief Orchestrates Fixed, Random, Two-Point, and Preset multi-step drills.
 */
class DrillSequencer {
  public:
    /** @brief User-selected drill and shot parameters for a run session. */
    struct SessionConfig {
        DrillMode drillMode;       /**< Fixed, Random, TwoPoint, or Preset. */
        uint8_t fixedLaneIndex;    /**< Target lane for Fixed mode. */
        uint8_t twoPointLeftLane;  /**< Left lane for TwoPoint mode. */
        uint8_t twoPointRightLane; /**< Right lane for TwoPoint mode. */
        uint8_t laneCount;         /**< Total lanes across table width (`1..7`). */
        uint8_t presetIndex;       /**< Built-in Flash preset index (`Preset` mode). */
        ShotDepth depth;           /**< Depth for Fixed/Random/TwoPoint modes. */
        SpinMode spinMode;         /**< Spin preset for Fixed/Random/TwoPoint modes. */
        uint8_t spinIntensity;     /**< Spin intensity (`0..3`). */
        SpeedTier speedTier;       /**< Speed tier for Fixed/Random/TwoPoint modes. */
        int16_t customTopPermille; /**< Custom top wheel permille (`SpeedTier::Custom`). */
        int16_t customBotPermille; /**< Custom bottom wheel permille (`SpeedTier::Custom`). */
        uint16_t cadenceBpm;       /**< Target firing cadence in balls/min (`25..100`). */
        bool isDryRun;             /**< True to lock ESCs at neutral while cycling head/feeder. */
    };

    /** @brief Bundled non-owning hardware references injected by the superloop. */
    struct HardwareContext {
        SafetySupervisor* safety;     /**< Top-level safety FSM. */
        EscController* esc;           /**< Dual 3D BLHeli ESC controller. */
        ServoAxis* feedAxis;          /**< HS-5955TG ball feeder servo axis. */
        ServoAxis* panAxis;           /**< Horizontal pan servo axis. */
        ServoAxis* tiltAxis;          /**< Vertical tilt servo axis. */
        ServoAxis* rollAxis;          /**< Head rotation / spin roll servo axis. */
        hal::IPwmDriver* pwm;         /**< PCA9685 PWM driver interface. */
        hal::IStepperDriver* stepper; /**< A4988 agitator stepper interface. */
        const CalibrationRecord* cal; /**< Active validated calibration record. */
    };

    /** @brief Constructs a stopped DrillSequencer with sensible V1 defaults. */
    constexpr DrillSequencer() noexcept = default;

    /**
     * @brief Validates and applies session drill settings.
     *
     * @param cfg Desired drill mode, lane, spin, speed, cadence, and dry-run flag.
     */
    void configureSession(const SessionConfig& cfg) noexcept;

    /**
     * @brief Applies timing, jam threshold, and stepper parameters to the FeederFsm.
     *
     * @param cfg Feeder configuration parameters.
     */
    void configureFeeder(const FeederFsm::Config& cfg) noexcept;

    /**
     * @brief Seeds the deterministic xorshift32 PRNG used for Random mode.
     *
     * @param seed Seed value (`0` is remapped to a non-zero default constant).
     */
    void seedRandom(uint32_t seed) noexcept;

    /**
     * @brief Starts ESC arming, pre-positions the head, and begins a drill session.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param hw Bundled hardware/state references.
     * @return ErrorCode::Ok, InvalidArgument, SafetyInterlock, or PWM error.
     */
    [[nodiscard]] ErrorCode start(uint32_t nowMs, const HardwareContext& hw) noexcept;

    /**
     * @brief Pauses feeding while retaining current drill step and shot counters.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param hw Bundled hardware/state references.
     * @return ErrorCode::Ok, InvalidArgument, or NotReady.
     */
    [[nodiscard]] ErrorCode pause(uint32_t nowMs, const HardwareContext& hw) noexcept;

    /**
     * @brief Resumes a paused drill session from the retained step.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param hw Bundled hardware/state references.
     * @return ErrorCode::Ok, InvalidArgument, NotReady, or SafetyInterlock.
     */
    [[nodiscard]] ErrorCode resume(uint32_t nowMs, const HardwareContext& hw) noexcept;

    /**
     * @brief Stops the active drill, disables stepper, disarms ESCs to neutral, and centers head.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param hw Bundled hardware/state references.
     */
    void stop(uint32_t nowMs, const HardwareContext& hw) noexcept;

    /**
     * @brief Advances arming, actuator updates, feeder cycles, and pipelined next-shot slew.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param hasOpticalTrigger True if a validated pre-wheel IR event fired this tick.
     * @param hw Bundled hardware/state references.
     */
    void update(uint32_t nowMs, bool hasOpticalTrigger, const HardwareContext& hw) noexcept;

    /** @brief Returns the active sequencer phase. */
    SeqPhase getPhase() const noexcept;

    /** @brief Returns cumulative confirmed (or dry-run/open-loop) shots fired this session. */
    uint32_t getShotsFired() const noexcept;

    /** @brief Returns the active lane index being targeted. */
    uint8_t getCurrentLane() const noexcept;

    /** @brief Returns the active step index (0 for non-preset modes). */
    uint8_t getCurrentStepIndex() const noexcept;

    /** @brief Returns the effective inter-ball period in milliseconds. */
    uint32_t getActiveCadenceMs() const noexcept;

    /** @brief Returns the underlying `FeederFsm` state. */
    FeederState getFeederState() const noexcept;

    /** @brief Returns consecutive missed optical shot triggers. */
    uint8_t getConsecutiveMisses() const noexcept;

  private:
    static bool isContextValid(const HardwareContext& hw) noexcept;
    uint8_t nextRandomLane(uint8_t laneCount) noexcept;
    void buildCurrentShotRequest(ShotKinematics::ShotRequest& outReq, uint32_t& outCadenceMs) const noexcept;
    void advanceStep() noexcept;
    [[nodiscard]] ErrorCode applyCurrentShot(
        uint32_t nowMs,
        const HardwareContext& hw,
        bool commandEsc) noexcept;
    void enterFault(uint32_t nowMs, FaultCode fault, const HardwareContext& hw) noexcept;
    [[nodiscard]] ErrorCode updateAllActuators(uint32_t nowMs, const HardwareContext& hw) noexcept;

    SessionConfig session_{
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

    FeederFsm feeder_{};
    SeqPhase phase_{SeqPhase::Stopped};

    uint32_t prngState_{0xA5A53C3CUL};
    uint32_t shotsFired_{0U};
    uint32_t lastShotStartMs_{0U};
    uint32_t activeCadenceMs_{1500U};

    uint8_t stepIndex_{0U};
    uint8_t stepRepeatRemaining_{1U};
    uint8_t currentLane_{2U};
    bool twoPointUseRight_{false};
    bool hasFiredFirstShot_{false};
    bool hasPipelinedNextShot_{false};
};

} // namespace tt
