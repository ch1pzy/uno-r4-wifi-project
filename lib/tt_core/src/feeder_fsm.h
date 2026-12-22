#pragma once

/**
 * @file feeder_fsm.h
 * @brief Pipelined ball-feeder and A4988 agitator state machine.
 *
 * Pure C++17 with zero Arduino.h dependencies and zero dynamic allocation.
 * Synchronizes the HS-5955TG launch-tube push cycle with pre-wheel IR shot
 * detection, allowing head slew & ESC spooling to overlap retraction/dwell.
 */

#include <cstdint>

#include "hal_interfaces.h"
#include "servo_axis.h"
#include "tt_types.h"

namespace tt {

/** @brief Discrete states of one ball-feeder stroke cycle. */
enum class FeederState : uint8_t {
    Idle = 0U,       /**< Feeder resting at Min; stepper disabled. */
    PushStroke,      /**< Pushing launch-tube stack toward Max; awaiting IR trigger. */
    LaunchClearance, /**< Post-IR hold so ball clears launch wheels before head slew. */
    Retracting,      /**< Returning feeder to Min (safe to slew head concurrently). */
    MinDwell,        /**< Dwelling at Min so next loose ball drops into cup. */
    CycleComplete,   /**< Reload finished; ready for next `startCycle()`. */
    JamFault         /**< Latched jam/empty hopper fault after consecutive misses. */
};

/**
 * @brief Converts agitator speed in 0.1 RPM units to microsteps/second.
 *
 * @param rpmX10 Desired speed in tenths of RPM (e.g., `250` = `25.0 RPM`).
 * @param fullStepsPerRev Full steps per revolution (default `200`).
 * @param microsteps A4988 microstepping factor (default `16`).
 * @return Rounded microstep frequency in Hz clamped to `uint16_t`.
 */
constexpr uint16_t rpmX10ToStepRateHz(
    uint16_t rpmX10,
    uint16_t fullStepsPerRev = 200U,
    uint16_t microsteps = 16U) noexcept {
    const uint64_t numerator =
        (static_cast<uint64_t>(rpmX10) *
         static_cast<uint64_t>(fullStepsPerRev) *
         static_cast<uint64_t>(microsteps)) +
        300ULL;
    const uint64_t hz = numerator / 600ULL;
    return (hz > 65535ULL) ? static_cast<uint16_t>(65535U) : static_cast<uint16_t>(hz);
}

/**
 * @brief Synchronizes feeder servo strokes, A4988 agitator, and optical confirmation.
 */
class FeederFsm {
  public:
    /** @brief Timing, jam-detection, and agitator parameters. */
    struct Config {
        uint16_t minDwellMs;       /**< Dwell at Min for loose ball cup loading (ms). */
        uint16_t maxDwellMs;       /**< Dwell at Max in open-loop/dry-run mode (ms). */
        uint16_t launchClearanceMs; /**< Hold after pre-wheel IR edge before slew (ms). */
        uint16_t pushTimeoutMs;    /**< Max wait for IR trigger during PushStroke (ms). */
        uint8_t jamMissThreshold;  /**< Consecutive misses latching `JamFault`. */
        uint16_t stepperStepRateHz; /**< Agitator speed in microsteps/s. */
        bool isStepperClockwise;   /**< Constant agitator DIR polarity. */
        bool isOpenLoopFallback;   /**< True to bypass optical wait if sensor omitted. */
    };

    /** @brief Constructs an idle feeder FSM with safe defaults. */
    constexpr FeederFsm() noexcept = default;

    /**
     * @brief Applies new feeder and agitator configuration.
     *
     * @param cfg Timing, jam threshold, and stepper parameters.
     */
    void configure(const Config& cfg) noexcept;

    /**
     * @brief Starts a single ball-feed push cycle if all interlocks pass.
     *
     * @param isEscReady True when ESCs have completed arming dwell.
     * @param isEscSpooledUp True when ESCs have settled at target speed (or dry-run).
     * @param isDryRun True to run stroke timing without requiring optical ball edges.
     * @param nowMs Current monotonic millisecond timestamp.
     * @param feedAxis Configured HS-5955TG feeder servo axis.
     * @param stepper A4988 agitator stepper driver interface.
     * @return ErrorCode::Ok, SafetyInterlock, or NotReady.
     */
    [[nodiscard]] ErrorCode startCycle(
        bool isEscReady,
        bool isEscSpooledUp,
        bool isDryRun,
        uint32_t nowMs,
        ServoAxis& feedAxis,
        hal::IStepperDriver& stepper) noexcept;

    /**
     * @brief Advances the active feeder stroke state machine.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param hasOpticalTrigger True if a validated IR shot event arrived this loop.
     * @param feedAxis Configured feeder servo axis.
     * @param stepper A4988 agitator stepper driver interface.
     */
    void update(
        uint32_t nowMs,
        bool hasOpticalTrigger,
        ServoAxis& feedAxis,
        hal::IStepperDriver& stepper) noexcept;

    /**
     * @brief Halts the agitator and commands the feeder safely back to `Min`.
     *
     * @param nowMs Current monotonic millisecond timestamp.
     * @param feedAxis Feeder servo axis (retracted if configured).
     * @param stepper A4988 stepper driver (immediately disabled).
     * @param clearFaultState If true, clears any latched `JamFault` back to `Idle`.
     */
    void stop(
        uint32_t nowMs,
        ServoAxis& feedAxis,
        hal::IStepperDriver& stepper,
        bool clearFaultState = true) noexcept;

    /** @brief Returns the active feeder state. */
    FeederState getState() const noexcept;

    /** @brief Returns true when head slew/ESC change will not disturb the firing ball. */
    bool canSlewHeadNow() const noexcept;

    /** @brief Returns true when a full push/retract/dwell reload cycle completed. */
    bool isCycleComplete() const noexcept;

    /** @brief Returns true when latched in `FeederState::JamFault`. */
    bool isJamFault() const noexcept;

    /** @brief Returns true if the most recent push cycle timed out without IR trigger. */
    bool didLastCycleMiss() const noexcept;

    /** @brief Returns cumulative confirmed (or open-loop completed) shots. */
    uint32_t getShotsConfirmed() const noexcept;

    /** @brief Returns consecutive missed optical triggers in current run. */
    uint8_t getConsecutiveMisses() const noexcept;

  private:
    static void commandFeedMin(uint32_t nowMs, ServoAxis& feedAxis) noexcept;
    static void commandFeedMax(uint32_t nowMs, ServoAxis& feedAxis) noexcept;

    Config cfg_{250U, 75U, 50U, 1500U, 3U, 1333U, true, false};
    FeederState state_{FeederState::Idle};

    bool isDryRunCycle_{false};
    bool hasSettledAtMax_{false};
    bool lastCycleMissed_{false};

    uint32_t pushStartMs_{0U};
    uint32_t maxArrivedMs_{0U};
    uint32_t clearanceStartMs_{0U};
    uint32_t dwellStartMs_{0U};

    uint32_t shotsConfirmed_{0U};
    uint8_t consecutiveMisses_{0U};
};

} // namespace tt
