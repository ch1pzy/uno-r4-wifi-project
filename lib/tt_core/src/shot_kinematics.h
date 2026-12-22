#pragma once

/**
 * @file shot_kinematics.h
 * @brief Stateless pure-integer shot solver translating table-normalized targets,
 *        9 spin presets, speed tiers, and Magnus trim LUTs into actuator setpoints.
 *
 * Pure C++17 with zero Arduino.h dependencies and zero dynamic allocation.
 * Keeps head rotation strictly within `[-90 deg, +90 deg]` via bidirectional
 * differential 3D ESC wheel control.
 */

#include <cstdint>

#include "config_schema.h"
#include "tt_types.h"

namespace tt {

/**
 * @brief Pure-functional kinematic solver for table tennis ball launch geometry.
 */
class ShotKinematics {
  public:
    /** @brief Minimum sum of `(top + bot)` permille to prevent barrel ball stalls. */
    static constexpr int16_t MIN_EJECT_SUM = 300;

    /** @brief Maximum configurable table landing lanes across horizontal span. */
    static constexpr uint8_t MAX_LANE_COUNT = 7U;

    /** @brief Maximum spin intensity level (`0..3`). */
    static constexpr uint8_t MAX_SPIN_INTENSITY = 3U;

    /** @brief Normalized shot request independent of servo microsecond calibration. */
    struct ShotRequest {
        uint8_t laneIndex;        /**< Zero-based lane index (`0 .. laneCount - 1`). */
        uint8_t laneCount;        /**< Total lanes across table width (`1..7`, typ. 5 or 7). */
        ShotDepth depth;          /**< Short / Mid / Long depth target. */
        SpinMode spinMode;        /**< One of the 9 spin presets. */
        uint8_t spinIntensity;    /**< Spin strength (`0..3`; ignored for NoSpin). */
        SpeedTier speedTier;      /**< Low / Medium / High / ExtraHigh / Custom. */
        int16_t customTopPermille; /**< Custom top wheel permille (used when `SpeedTier::Custom`). */
        int16_t customBotPermille; /**< Custom bottom wheel permille (used when `SpeedTier::Custom`). */
    };

    /** @brief Solved actuator commands in signed wheel permille and decidegrees. */
    struct ActuatorTarget {
        int16_t topEscPermille; /**< Top wheel target in `[-1000, +1000]`. */
        int16_t botEscPermille; /**< Bottom wheel target in `[-1000, +1000]`. */
        int16_t panDeciDeg;     /**< Horizontal pan angle clamped to calibrated span. */
        int16_t tiltDeciDeg;    /**< Vertical tilt angle clamped to calibrated span. */
        int16_t rollDeciDeg;    /**< Head roll angle clamped to calibrated span (`±900`). */
        bool wasSpeedCapped;    /**< True if `ExtraHigh` was capped due to insufficient topspin. */
    };

    /**
     * @brief Solves a normalized shot request against the active calibration record.
     *
     * Guarantees on `ErrorCode::Ok`:
     * - `topEscPermille + botEscPermille >= MIN_EJECT_SUM`
     * - `rollDeciDeg` within calibrated bounds and `[-900, +900]`
     * - `panDeciDeg` and `tiltDeciDeg` within calibrated axis bounds
     *
     * @param req Desired table target, spin, and speed tier.
     * @param cal Active calibration record (endpoints + Magnus trim LUT).
     * @param outTarget Destination actuator setpoints (written only on `Ok`).
     * @return ErrorCode::Ok, OutOfRange, or InvalidArgument.
     */
    [[nodiscard]] static ErrorCode solve(
        const ShotRequest& req,
        const CalibrationRecord& cal,
        ActuatorTarget& outTarget) noexcept;
};

} // namespace tt
