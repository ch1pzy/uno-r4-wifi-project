#pragma once

/**
 * @file config_schema.h
 * @brief Versioned calibration schema and A/B ping-pong persistence store.
 *
 * Pure C++17 with zero Arduino.h dependencies and zero dynamic allocation.
 * Protects against torn writes, power loss during flash erase, and corrupt CRC.
 */

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "hal_interfaces.h"
#include "tt_types.h"

namespace tt {

/** @brief Magic identifier stamped at offset 0 of every CalibrationRecord (`"TTR1"`). */
constexpr uint32_t CONFIG_MAGIC = 0x54545231UL;

/** @brief Active binary schema version (increment on incompatible layout changes). */
constexpr uint16_t CONFIG_SCHEMA_VERSION = 1U;

/** @brief Primary Data Flash block index for A/B calibration ping-pong. */
constexpr uint8_t CONFIG_BLOCK_A = 0U;

/** @brief Secondary Data Flash block index for A/B calibration ping-pong. */
constexpr uint8_t CONFIG_BLOCK_B = 1U;

/** @brief Logical erase/program block size in bytes (matches RA4M1 Data Flash). */
constexpr std::size_t CONFIG_BLOCK_SIZE = 1024U;

/** @brief Number of spin presets indexed in the Magnus trim lookup table. */
constexpr std::size_t MAGNUS_SPIN_COUNT = 9U;

/** @brief Number of non-custom speed tiers indexed in the Magnus trim lookup table. */
constexpr std::size_t MAGNUS_SPEED_COUNT = 4U;

/** @brief Bitflag: invert top wheel ESC polarity in software. */
constexpr uint8_t ESC_FLAG_TOP_INVERT = 0x01U;

/** @brief Bitflag: invert bottom wheel ESC polarity in software. */
constexpr uint8_t ESC_FLAG_BOT_INVERT = 0x02U;

/** @brief Bitflag: IR break-beam sensor pulls pin LOW when occluded (NPN). */
constexpr uint8_t SENSOR_FLAG_IR_ACTIVE_LOW = 0x01U;

/** @brief Bitflag: bypass optical wait and use timed open-loop shot pacing. */
constexpr uint8_t SENSOR_FLAG_OPEN_LOOP_FALLBACK = 0x02U;

/** @brief Bitflag: agitator stepper DIR polarity (1 = CW HIGH). */
constexpr uint8_t SENSOR_FLAG_STEPPER_DIR_CW = 0x04U;

/** @brief Persisted pulse endpoints and geometric span for a single servo axis. */
struct AxisCalibration {
    uint16_t minUs;     /**< Pulse width at minimum mechanical travel (us). */
    uint16_t centerUs;  /**< Pulse width at geometric center/neutral (us). */
    uint16_t maxUs;     /**< Pulse width at maximum mechanical travel (us). */
    int16_t minDeciDeg; /**< Geometric angle at `minUs` (0.1 deg units). */
    int16_t maxDeciDeg; /**< Geometric angle at `maxUs` (0.1 deg units). */
};

/** @brief Per-(spin, speed) Magnus trajectory compensation offset in 0.1 deg units. */
struct MagnusTrimEntry {
    int16_t pitchOffsetDeciDeg; /**< Vertical tilt offset for spin/speed compensation. */
    int16_t yawOffsetDeciDeg;   /**< Horizontal pan offset for sidespin curve compensation. */
};

/**
 * @brief Complete non-volatile calibration record stored in Data Flash A/B blocks.
 */
struct CalibrationRecord {
    uint32_t magic;          /**< Must equal `CONFIG_MAGIC`. */
    uint16_t schemaVersion;  /**< Must equal `CONFIG_SCHEMA_VERSION`. */
    uint16_t payloadSize;    /**< Must equal `sizeof(CalibrationRecord)`. */
    uint32_t sequenceNumber; /**< Monotonic counter incremented on each valid commit. */
    uint32_t pcaOscFreqHz;   /**< Measured PCA9685 internal oscillator frequency (Hz). */

    uint16_t escMinUs;          /**< Calibrated full-reverse BLHeli 3D pulse (us). */
    uint16_t escNeutralUs;      /**< Zero-thrust neutral pulse (us). */
    uint16_t escMaxUs;          /**< Calibrated full-forward BLHeli 3D pulse (us). */
    uint16_t escDeadbandHalfUs; /**< Half-width of neutral deadband (us). */

    uint8_t escInvertFlags; /**< Bitmask of `ESC_FLAG_*`. */
    uint8_t sensorFlags;    /**< Bitmask of `SENSOR_FLAG_*`. */

    uint16_t feedMinDwellMs;    /**< Feeder dwell at Min cup-loading stop (ms). */
    uint16_t feedMaxDwellMs;    /**< Feeder dwell at Max retainer stop (ms). */
    uint16_t launchClearanceMs; /**< Delay after pre-wheel IR edge before head slew (ms). */
    uint16_t stepperRpmX10;     /**< Agitator speed in 0.1 RPM units (250 = 25.0 RPM). */

    std::array<AxisCalibration, 4U> axes; /**< Indexed by `AxisId` (Feed/Pan/Tilt/Roll). */
    std::array<std::array<MagnusTrimEntry, MAGNUS_SPEED_COUNT>, MAGNUS_SPIN_COUNT> magnusTrim;

    uint32_t crc32; /**< IEEE 802.3 CRC32 over bytes `[0, offsetof(crc32))`. */
};

static_assert(std::is_trivially_copyable_v<CalibrationRecord>, "CalibrationRecord must be trivially copyable");
static_assert(sizeof(CalibrationRecord) <= CONFIG_BLOCK_SIZE, "CalibrationRecord must fit inside one 1 KiB block");

/**
 * @brief Populates `outRec` with safe factory calibration defaults and valid CRC32.
 *
 * @param outRec Destination record overwritten completely.
 */
void initDefaultCalibration(CalibrationRecord& outRec) noexcept;

/**
 * @brief Computes IEEE 802.3 CRC32 over the payload preceding `rec.crc32`.
 *
 * @param rec Record to hash.
 * @return Calculated 32-bit CRC checksum.
 */
uint32_t computeCalibrationCrc(const CalibrationRecord& rec) noexcept;

/**
 * @brief Validates physical safety bounds of all calibration parameters.
 *
 * Does not check magic/version/CRC (safe to call before stamping a save).
 *
 * @param rec Record to inspect.
 * @return True if every axis, ESC limit, and oscillator frequency is safe.
 */
[[nodiscard]] bool validateCalibrationFields(const CalibrationRecord& rec) noexcept;

/**
 * @brief Performs full header, CRC32, and physical safety validation on a record.
 *
 * @param rec Record read from non-volatile storage.
 * @return True if record is intact and safe to apply.
 */
[[nodiscard]] bool validateCalibrationRecord(const CalibrationRecord& rec) noexcept;

/**
 * @brief Transactional A/B ping-pong calibration store backed by `IStorageBlock`.
 *
 * Owns a single static/inline `1024 B` scratch buffer so zero runtime heap
 * allocation occurs (unlike Arduino's `veeprom::read_block()`).
 */
class ConfigStore {
  public:
    /** @brief Constructs an uninitialized ConfigStore targeting Block A on first save. */
    constexpr ConfigStore() noexcept = default;

    /**
     * @brief Loads the newest valid calibration record from Blocks A and B.
     *
     * - Both valid: loads higher `sequenceNumber`, returns `ErrorCode::Ok`.
     * - One valid: recovers valid sibling, sets `hasRecoveredFromSibling()`, returns `Ok`.
     * - Neither valid: populates factory defaults, sets `isUsingDefaults()`, returns `StorageCorrupt`.
     *
     * @param storage Non-volatile block storage interface.
     * @param outRec Destination record populated in all outcomes (defaults on total failure).
     * @return ErrorCode::Ok, StorageCorrupt, or InvalidArgument.
     */
    [[nodiscard]] ErrorCode load(const hal::IStorageBlock& storage, CalibrationRecord& outRec) noexcept;

    /**
     * @brief Persists `rec` into the alternate ping-pong block with read-back verify.
     *
     * Writes are strictly gated to `SystemState::Idle` and `SystemState::Calibrating`
     * to prevent internal Data Flash erase stalls during active ball launching.
     *
     * @param storage Non-volatile block storage interface.
     * @param rec Record to stamp (`magic`, `version`, `seq`, `crc32`) and persist.
     * @param currentState Current top-level system state.
     * @return ErrorCode::Ok, SafetyInterlock, OutOfRange, InvalidArgument, or HardwareFault.
     */
    [[nodiscard]] ErrorCode save(
        hal::IStorageBlock& storage,
        CalibrationRecord& rec,
        SystemState currentState) noexcept;

    /** @brief Returns the block index holding the newest valid record (0 or 1). */
    uint8_t getActiveBlock() const noexcept;

    /** @brief Returns the sequence number of the newest valid committed record. */
    uint32_t getActiveSequence() const noexcept;

    /** @brief Returns true if the last `load()` recovered from a single corrupt sibling block. */
    bool hasRecoveredFromSibling() const noexcept;

    /** @brief Returns true if both blocks were corrupt/blank and defaults are active. */
    bool isUsingDefaults() const noexcept;

  private:
    [[nodiscard]] bool readAndValidate(
        const hal::IStorageBlock& storage,
        uint8_t blockIndex,
        CalibrationRecord& outRec) noexcept;

    alignas(4) std::array<uint8_t, CONFIG_BLOCK_SIZE> blockBuf_{};
    uint8_t activeBlock_{CONFIG_BLOCK_B};
    uint32_t activeSequence_{0U};
    bool hasLoadedValid_{false};
    bool hasRecoveredFromSibling_{false};
    bool isUsingDefaults_{false};
};

} // namespace tt
