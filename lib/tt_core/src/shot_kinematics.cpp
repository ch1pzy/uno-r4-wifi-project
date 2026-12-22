/**
 * @file shot_kinematics.cpp
 * @brief Implementation of the stateless 9-spin, 5/7-lane ShotKinematics solver.
 */

#include "shot_kinematics.h"

namespace tt {

namespace {

constexpr int16_t SPEED_BASE_PERMILLE[4] = {320, 500, 680, 820};
constexpr int16_t SPIN_HALF_DIFF_PERMILLE[4] = {0, 120, 220, 340};
constexpr int32_t DEPTH_TILT_FRAC[3] = {300, 550, 780};     // Short / Mid / Long in [0..1000].
constexpr int32_t SPEED_TILT_OFFSET[4] = {80, 0, -90, -150}; // Higher speed aims lower.

struct SpinProfile {
    int16_t rollDeciDeg;
    int8_t diffSign;
    int16_t baseLiftOffset;
    bool unlocksExtraHigh;
};

// All 9 spin modes operate strictly within ±90.0 deg by using negative wheel
// differential (bot > top) for backspin and side-backspin modes.
constexpr SpinProfile SPIN_PROFILES[9] = {
    {0, 0, 0, false},       // NoSpin
    {0, 1, 35, true},       // Topspin
    {0, -1, -45, false},    // Backspin
    {-900, 1, 0, false},    // LeftSide
    {-450, 1, 20, true},    // LeftTopspin
    {450, -1, -25, false},  // LeftBackspin (bottom wheel at -45 deg = left + back)
    {900, 1, 0, false},     // RightSide
    {450, 1, 20, true},     // RightTopspin
    {-450, -1, -25, false}  // RightBackspin (bottom wheel at +45 deg = right + back)
};

int16_t clampI16(int32_t value, int16_t minVal, int16_t maxVal) noexcept {
    if (value < static_cast<int32_t>(minVal)) {
        return minVal;
    }
    if (value > static_cast<int32_t>(maxVal)) {
        return maxVal;
    }
    return static_cast<int16_t>(value);
}

std::size_t closestSpeedIndex(int32_t avgPermille) noexcept {
    if (avgPermille < 410) {
        return 0U;
    }
    if (avgPermille < 590) {
        return 1U;
    }
    if (avgPermille < 750) {
        return 2U;
    }
    return 3U;
}

} // namespace

ErrorCode ShotKinematics::solve(
    const ShotRequest& req,
    const CalibrationRecord& cal,
    ActuatorTarget& outTarget) noexcept {
    if ((req.laneCount == 0U) || (req.laneCount > MAX_LANE_COUNT) || (req.laneIndex >= req.laneCount)) {
        return ErrorCode::OutOfRange;
    }
    if ((static_cast<uint8_t>(req.depth) >= static_cast<uint8_t>(ShotDepth::Count)) ||
        (static_cast<uint8_t>(req.spinMode) >= static_cast<uint8_t>(SpinMode::Count)) ||
        (req.spinIntensity > MAX_SPIN_INTENSITY) ||
        (static_cast<uint8_t>(req.speedTier) >= static_cast<uint8_t>(SpeedTier::Count))) {
        return ErrorCode::OutOfRange;
    }
    if (!validateCalibrationFields(cal)) {
        return ErrorCode::InvalidArgument;
    }

    const std::size_t spinIdx = static_cast<std::size_t>(req.spinMode);
    const SpinProfile& profile = SPIN_PROFILES[spinIdx];
    const uint8_t effectiveIntensity = (req.spinMode == SpinMode::NoSpin) ? 0U : req.spinIntensity;

    bool wasSpeedCapped = false;
    int32_t top = 0;
    int32_t bot = 0;
    std::size_t speedIdx = 1U;

    if (req.speedTier == SpeedTier::Custom) {
        top = clampI16(req.customTopPermille, -1000, 1000);
        bot = clampI16(req.customBotPermille, -1000, 1000);
        speedIdx = closestSpeedIndex((top + bot) / 2);
    } else {
        speedIdx = static_cast<std::size_t>(req.speedTier);
        int32_t baseAvg = static_cast<int32_t>(SPEED_BASE_PERMILLE[speedIdx]);
        if ((req.speedTier == SpeedTier::ExtraHigh) &&
            !(profile.unlocksExtraHigh && (effectiveIntensity >= 2U))) {
            baseAvg = static_cast<int32_t>(SPEED_BASE_PERMILLE[static_cast<std::size_t>(SpeedTier::High)]);
            wasSpeedCapped = true;
            speedIdx = static_cast<std::size_t>(SpeedTier::High);
        }

        const int32_t halfDiff = static_cast<int32_t>(SPIN_HALF_DIFF_PERMILLE[effectiveIntensity]);
        top = baseAvg + (static_cast<int32_t>(profile.diffSign) * halfDiff);
        bot = baseAvg - (static_cast<int32_t>(profile.diffSign) * halfDiff);
        top = clampI16(top, -1000, 1000);
        bot = clampI16(bot, -1000, 1000);
    }

    // Enforce anti-jam ejection floor so a ball never stalls between the wheels.
    const int32_t sum = top + bot;
    if (sum < static_cast<int32_t>(MIN_EJECT_SUM)) {
        const int32_t boost = (static_cast<int32_t>(MIN_EJECT_SUM) - sum + 1) / 2;
        top = clampI16(top + boost, -1000, 1000);
        bot = clampI16(bot + boost, -1000, 1000);
    }

    const AxisCalibration& panCal = cal.axes[static_cast<std::size_t>(AxisId::Pan)];
    const AxisCalibration& tiltCal = cal.axes[static_cast<std::size_t>(AxisId::Tilt)];
    const AxisCalibration& rollCal = cal.axes[static_cast<std::size_t>(AxisId::Roll)];
    const MagnusTrimEntry& trim = cal.magnusTrim[spinIdx][speedIdx];

    int32_t basePan = (static_cast<int32_t>(panCal.minDeciDeg) + static_cast<int32_t>(panCal.maxDeciDeg)) / 2;
    if (req.laneCount > 1U) {
        const int32_t spanPan = static_cast<int32_t>(panCal.maxDeciDeg) - static_cast<int32_t>(panCal.minDeciDeg);
        const int32_t denom = static_cast<int32_t>(req.laneCount - 1U);
        basePan = static_cast<int32_t>(panCal.minDeciDeg) +
                  ((static_cast<int32_t>(req.laneIndex) * spanPan) + (denom / 2)) / denom;
    }
    const int16_t panDeciDeg = clampI16(
        basePan + static_cast<int32_t>(trim.yawOffsetDeciDeg),
        panCal.minDeciDeg,
        panCal.maxDeciDeg);

    const std::size_t depthIdx = static_cast<std::size_t>(req.depth);
    const int32_t spinLift = (static_cast<int32_t>(profile.baseLiftOffset) * static_cast<int32_t>(effectiveIntensity)) / 2;
    int32_t tiltFrac = DEPTH_TILT_FRAC[depthIdx] + SPEED_TILT_OFFSET[speedIdx] + spinLift;
    if (tiltFrac < 0) {
        tiltFrac = 0;
    } else if (tiltFrac > 1000) {
        tiltFrac = 1000;
    }

    const int32_t spanTilt = static_cast<int32_t>(tiltCal.maxDeciDeg) - static_cast<int32_t>(tiltCal.minDeciDeg);
    const int32_t baseTilt = static_cast<int32_t>(tiltCal.minDeciDeg) +
                             ((tiltFrac * spanTilt) + 500) / 1000;
    const int16_t tiltDeciDeg = clampI16(
        baseTilt + static_cast<int32_t>(trim.pitchOffsetDeciDeg),
        tiltCal.minDeciDeg,
        tiltCal.maxDeciDeg);

    const int16_t rollMin = (rollCal.minDeciDeg < -900) ? static_cast<int16_t>(-900) : rollCal.minDeciDeg;
    const int16_t rollMax = (rollCal.maxDeciDeg > 900) ? static_cast<int16_t>(900) : rollCal.maxDeciDeg;
    const int16_t rollDeciDeg = clampI16(profile.rollDeciDeg, rollMin, rollMax);

    outTarget.topEscPermille = static_cast<int16_t>(top);
    outTarget.botEscPermille = static_cast<int16_t>(bot);
    outTarget.panDeciDeg = panDeciDeg;
    outTarget.tiltDeciDeg = tiltDeciDeg;
    outTarget.rollDeciDeg = rollDeciDeg;
    outTarget.wasSpeedCapped = wasSpeedCapped;
    return ErrorCode::Ok;
}

} // namespace tt
