/**
 * @file test_stage4.cpp
 * @brief Native Unity unit tests validating ShotKinematics table geometry,
 *        9 spin presets within ±90 deg, ExtraHigh safety cap, anti-jam guard,
 *        Magnus LUT offsets, and exhaustive boundary sweep.
 */

#include <cstdint>
#include <unity.h>

#include "config_schema.h"
#include "shot_kinematics.h"
#include "tt_types.h"

void setUp() {}
void tearDown() {}

namespace {

void initBaseRequest(tt::ShotKinematics::ShotRequest& req) {
    req.laneIndex = 2U;
    req.laneCount = 5U;
    req.depth = tt::ShotDepth::Mid;
    req.spinMode = tt::SpinMode::NoSpin;
    req.spinIntensity = 2U;
    req.speedTier = tt::SpeedTier::Medium;
    req.customTopPermille = 0;
    req.customBotPermille = 0;
}

} // namespace

void test_kinematics_5_and_7_lane_geometry() {
    tt::CalibrationRecord cal{};
    tt::initDefaultCalibration(cal);
    tt::ShotKinematics::ShotRequest req{};
    tt::ShotKinematics::ActuatorTarget out{};
    initBaseRequest(req);

    // 5-lane mode across 0.0..45.0 deg -> 0, 11.3, 22.5, 33.8, 45.0 deg.
    req.laneCount = 5U;
    req.laneIndex = 0U;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
    TEST_ASSERT_EQUAL_INT16(0, out.panDeciDeg);

    req.laneIndex = 2U;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
    TEST_ASSERT_EQUAL_INT16(225, out.panDeciDeg);

    req.laneIndex = 4U;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
    TEST_ASSERT_EQUAL_INT16(450, out.panDeciDeg);

    // 7-lane mode -> exact 7.5 deg (75 decideg) spacing.
    req.laneCount = 7U;
    for (uint8_t lane = 0U; lane < 7U; ++lane) {
        req.laneIndex = lane;
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
        TEST_ASSERT_EQUAL_INT16(static_cast<int16_t>(lane * 75), out.panDeciDeg);
    }

    // Out-of-bounds lane index rejected.
    req.laneIndex = 7U;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::OutOfRange), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
}

void test_kinematics_all_9_spin_modes_within_90_deg() {
    tt::CalibrationRecord cal{};
    tt::initDefaultCalibration(cal);
    tt::ShotKinematics::ShotRequest req{};
    tt::ShotKinematics::ActuatorTarget out{};
    initBaseRequest(req);
    req.spinIntensity = 2U;

    // NoSpin: equal wheels, upright head.
    req.spinMode = tt::SpinMode::NoSpin;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
    TEST_ASSERT_EQUAL_INT16(out.topEscPermille, out.botEscPermille);
    TEST_ASSERT_EQUAL_INT16(0, out.rollDeciDeg);

    // Topspin: top > bot, upright.
    req.spinMode = tt::SpinMode::Topspin;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
    TEST_ASSERT_TRUE(out.topEscPermille > out.botEscPermille);
    TEST_ASSERT_EQUAL_INT16(0, out.rollDeciDeg);

    // Backspin: bot > top, upright (no 180 deg flip needed!).
    req.spinMode = tt::SpinMode::Backspin;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
    TEST_ASSERT_TRUE(out.botEscPermille > out.topEscPermille);
    TEST_ASSERT_EQUAL_INT16(0, out.rollDeciDeg);

    // Verify all 9 modes remain strictly inside [-900, +900] decidegrees.
    for (uint8_t mode = 0U; mode < static_cast<uint8_t>(tt::SpinMode::Count); ++mode) {
        req.spinMode = static_cast<tt::SpinMode>(mode);
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
        TEST_ASSERT_TRUE(out.rollDeciDeg >= -900);
        TEST_ASSERT_TRUE(out.rollDeciDeg <= 900);
    }
}

void test_kinematics_extra_high_unlock_and_anti_jam_clamp() {
    tt::CalibrationRecord cal{};
    tt::initDefaultCalibration(cal);
    tt::ShotKinematics::ShotRequest req{};
    tt::ShotKinematics::ActuatorTarget out{};
    initBaseRequest(req);

    // ExtraHigh with NoSpin -> capped to High (680).
    req.speedTier = tt::SpeedTier::ExtraHigh;
    req.spinMode = tt::SpinMode::NoSpin;
    req.spinIntensity = 3U;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
    TEST_ASSERT_TRUE(out.wasSpeedCapped);
    TEST_ASSERT_EQUAL_INT16(680, out.topEscPermille);

    // ExtraHigh with Topspin intensity 1 -> still capped.
    req.spinMode = tt::SpinMode::Topspin;
    req.spinIntensity = 1U;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
    TEST_ASSERT_TRUE(out.wasSpeedCapped);

    // ExtraHigh with Topspin intensity 2 -> unlocked (820±220 -> top clamped 1000, bot 600).
    req.spinIntensity = 2U;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
    TEST_ASSERT_FALSE(out.wasSpeedCapped);
    TEST_ASSERT_EQUAL_INT16(1000, out.topEscPermille);
    TEST_ASSERT_EQUAL_INT16(600, out.botEscPermille);
    TEST_ASSERT_EQUAL_INT16(1600, static_cast<int16_t>(out.topEscPermille + out.botEscPermille));

    // Custom throttle below MIN_EJECT_SUM gets lifted cleanly.
    req.speedTier = tt::SpeedTier::Custom;
    req.customTopPermille = 50;
    req.customBotPermille = 50;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
    TEST_ASSERT_TRUE((out.topEscPermille + out.botEscPermille) >= tt::ShotKinematics::MIN_EJECT_SUM);
}

void test_kinematics_depth_speed_and_magnus_trim_lut() {
    tt::CalibrationRecord cal{};
    tt::initDefaultCalibration(cal);
    tt::ShotKinematics::ShotRequest req{};
    tt::ShotKinematics::ActuatorTarget shortOut{};
    tt::ShotKinematics::ActuatorTarget longOut{};
    tt::ShotKinematics::ActuatorTarget trimmedOut{};
    initBaseRequest(req);

    // Deeper shot requires higher tilt angle.
    req.depth = tt::ShotDepth::Short;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, shortOut)));
    req.depth = tt::ShotDepth::Long;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, longOut)));
    TEST_ASSERT_TRUE(longOut.tiltDeciDeg > shortOut.tiltDeciDeg);

    // Higher speed aims lower than low speed at the same depth.
    tt::ShotKinematics::ActuatorTarget lowOut{};
    tt::ShotKinematics::ActuatorTarget highOut{};
    req.depth = tt::ShotDepth::Mid;
    req.speedTier = tt::SpeedTier::Low;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, lowOut)));
    req.speedTier = tt::SpeedTier::High;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, highOut)));
    TEST_ASSERT_TRUE(highOut.tiltDeciDeg < lowOut.tiltDeciDeg);

    // Magnus trim LUT offset applies directly on top of solved pan/tilt.
    req.spinMode = tt::SpinMode::LeftTopspin;
    req.speedTier = tt::SpeedTier::Medium;
    const std::size_t sIdx = static_cast<std::size_t>(req.spinMode);
    const std::size_t vIdx = static_cast<std::size_t>(req.speedTier);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, longOut)));

    cal.magnusTrim[sIdx][vIdx].pitchOffsetDeciDeg = 25;
    cal.magnusTrim[sIdx][vIdx].yawOffsetDeciDeg = -30;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::ErrorCode::Ok), static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, trimmedOut)));
    TEST_ASSERT_EQUAL_INT16(static_cast<int16_t>(longOut.tiltDeciDeg + 25), trimmedOut.tiltDeciDeg);
    TEST_ASSERT_EQUAL_INT16(static_cast<int16_t>(longOut.panDeciDeg - 30), trimmedOut.panDeciDeg);
}

void test_kinematics_exhaustive_sweep_invariants() {
    tt::CalibrationRecord cal{};
    tt::initDefaultCalibration(cal);
    tt::ShotKinematics::ShotRequest req{};
    tt::ShotKinematics::ActuatorTarget out{};
    req.laneCount = 7U;

    uint32_t tested = 0U;
    for (uint8_t spin = 0U; spin < static_cast<uint8_t>(tt::SpinMode::Count); ++spin) {
        for (uint8_t intensity = 0U; intensity <= tt::ShotKinematics::MAX_SPIN_INTENSITY; ++intensity) {
            for (uint8_t speed = 0U; speed < 4U; ++speed) {
                for (uint8_t lane = 0U; lane < 7U; ++lane) {
                    for (uint8_t depth = 0U; depth < static_cast<uint8_t>(tt::ShotDepth::Count); ++depth) {
                        req.spinMode = static_cast<tt::SpinMode>(spin);
                        req.spinIntensity = intensity;
                        req.speedTier = static_cast<tt::SpeedTier>(speed);
                        req.laneIndex = lane;
                        req.depth = static_cast<tt::ShotDepth>(depth);

                        TEST_ASSERT_EQUAL_UINT8(
                            static_cast<uint8_t>(tt::ErrorCode::Ok),
                            static_cast<uint8_t>(tt::ShotKinematics::solve(req, cal, out)));
                        TEST_ASSERT_TRUE((out.topEscPermille + out.botEscPermille) >= tt::ShotKinematics::MIN_EJECT_SUM);
                        TEST_ASSERT_TRUE(out.topEscPermille >= -1000 && out.topEscPermille <= 1000);
                        TEST_ASSERT_TRUE(out.botEscPermille >= -1000 && out.botEscPermille <= 1000);
                        TEST_ASSERT_TRUE(out.panDeciDeg >= 0 && out.panDeciDeg <= 450);
                        TEST_ASSERT_TRUE(out.tiltDeciDeg >= 0 && out.tiltDeciDeg <= 420);
                        TEST_ASSERT_TRUE(out.rollDeciDeg >= -900 && out.rollDeciDeg <= 900);
                        ++tested;
                    }
                }
            }
        }
    }
    TEST_ASSERT_EQUAL_UINT32(3024U, tested);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_kinematics_5_and_7_lane_geometry);
    RUN_TEST(test_kinematics_all_9_spin_modes_within_90_deg);
    RUN_TEST(test_kinematics_extra_high_unlock_and_anti_jam_clamp);
    RUN_TEST(test_kinematics_depth_speed_and_magnus_trim_lut);
    RUN_TEST(test_kinematics_exhaustive_sweep_invariants);
    return UNITY_END();
}
