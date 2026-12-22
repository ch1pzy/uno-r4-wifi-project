#pragma once

/**
 * @file drill_catalog.h
 * @brief Flash-resident (`constexpr`) drill sequence descriptor model and starter presets.
 *
 * Pure C++17 with zero Arduino.h dependencies and zero SRAM usage for presets.
 * Provides drop-in storage for V2's 26 Power Pong drills without altering the
 * `DrillSequencer` state machine.
 */

#include <cstdint>
#include <type_traits>

#include "tt_types.h"

namespace tt {

/** @brief Sentinel lane index requesting a pseudo-random landing lane. */
constexpr uint8_t RANDOM_LANE_SENTINEL = 0xFFU;

/** @brief Compact single-shot step inside a multi-ball drill sequence (`<= 8 B`). */
struct ShotStep {
    uint8_t laneIndex;         /**< Zero-based lane index, or `RANDOM_LANE_SENTINEL`. */
    ShotDepth depth;           /**< Short / Mid / Long depth target. */
    SpinMode spinMode;         /**< One of the 9 spin presets. */
    uint8_t spinIntensity;     /**< Spin strength (`0..3`). */
    SpeedTier speedTier;       /**< Speed tier for this step. */
    uint8_t repeatCount;       /**< Number of consecutive balls on this step (>= 1). */
    uint16_t cadenceOverrideMs; /**< Optional inter-ball period in ms (0 = session BPM). */
};

static_assert(sizeof(ShotStep) <= 8U, "ShotStep must remain compact (<= 8 bytes)");
static_assert(std::is_trivially_copyable_v<ShotStep>, "ShotStep must be trivially copyable");

/** @brief Metadata header describing a Flash-resident drill sequence. */
struct DrillDescriptor {
    const char* name;      /**< Null-terminated short display label (`<= 16` chars). */
    const ShotStep* steps; /**< Pointer to Flash `constexpr` ShotStep array. */
    uint8_t stepCount;     /**< Number of entries in `steps`. */
    uint8_t laneCount;     /**< Table lane subdivision (typically 5 or 7). */
};

namespace catalog {

constexpr ShotStep PRESET_0_STEPS[1] = {
    {0U, ShotDepth::Mid, SpinMode::Topspin, 2U, SpeedTier::Medium, 1U, 0U}};

constexpr ShotStep PRESET_1_STEPS[2] = {
    {4U, ShotDepth::Mid, SpinMode::Topspin, 2U, SpeedTier::Medium, 2U, 0U},
    {0U, ShotDepth::Mid, SpinMode::Topspin, 2U, SpeedTier::Medium, 1U, 0U}};

constexpr ShotStep PRESET_2_STEPS[3] = {
    {4U, ShotDepth::Mid, SpinMode::Topspin, 2U, SpeedTier::Medium, 1U, 0U},
    {2U, ShotDepth::Mid, SpinMode::Topspin, 2U, SpeedTier::Medium, 1U, 0U},
    {0U, ShotDepth::Mid, SpinMode::Topspin, 2U, SpeedTier::Medium, 1U, 0U}};

constexpr ShotStep PRESET_3_STEPS[2] = {
    {4U, ShotDepth::Short, SpinMode::Backspin, 2U, SpeedTier::Low, 1U, 0U},
    {0U, ShotDepth::Long, SpinMode::Topspin, 2U, SpeedTier::High, 1U, 0U}};

/** @brief Starter Flash preset table (extensible to all 26 Power Pong drills in V2). */
constexpr DrillDescriptor PRESET_DRILLS[4] = {
    {"FH Topspin", PRESET_0_STEPS, 1U, 5U},
    {"BH/FH 2-1", PRESET_1_STEPS, 2U, 5U},
    {"3-Pt Sweep", PRESET_2_STEPS, 3U, 5U},
    {"Mix Back/Top", PRESET_3_STEPS, 2U, 5U}};

} // namespace catalog

/** @brief Returns the number of built-in Flash preset drills. */
constexpr uint8_t getPresetDrillCount() noexcept {
    return static_cast<uint8_t>(sizeof(catalog::PRESET_DRILLS) / sizeof(catalog::PRESET_DRILLS[0]));
}

/**
 * @brief Retrieves a built-in Flash preset descriptor via out-parameter.
 *
 * Uses an out-parameter to satisfy `-Waggregate-return`.
 *
 * @param index Zero-based preset index (`< getPresetDrillCount()`).
 * @param outDesc Destination descriptor populated only when returning true.
 * @return True if index was valid; false otherwise.
 */
[[nodiscard]] inline bool getPresetDrill(uint8_t index, DrillDescriptor& outDesc) noexcept {
    if (index >= getPresetDrillCount()) {
        return false;
    }
    outDesc = catalog::PRESET_DRILLS[index];
    return true;
}

} // namespace tt
