/**
 * @file config_schema.cpp
 * @brief Implementation of factory defaults, validation, and A/B ConfigStore.
 */

#include "config_schema.h"

#include <cstring>

#include "crc32.h"

namespace tt {

namespace {

constexpr uint32_t PCA_OSC_MIN_HZ = 15000000UL;
constexpr uint32_t PCA_OSC_MAX_HZ = 35000000UL;
constexpr uint16_t SERVO_HARD_MIN_US = 600U;
constexpr uint16_t SERVO_HARD_MAX_US = 2400U;
constexpr uint16_t ESC_HARD_MIN_US = 1000U;
constexpr uint16_t ESC_HARD_MAX_US = 2000U;
constexpr uint16_t MIN_AXIS_SPAN_US = 50U;

bool isAxisCalValid(const AxisCalibration& axis) noexcept {
    return (axis.minUs >= SERVO_HARD_MIN_US) &&
           (axis.maxUs <= SERVO_HARD_MAX_US) &&
           ((axis.minUs + MIN_AXIS_SPAN_US) < axis.maxUs) &&
           (axis.centerUs >= axis.minUs) &&
           (axis.centerUs <= axis.maxUs) &&
           (axis.minDeciDeg < axis.maxDeciDeg);
}

} // namespace

uint32_t computeCalibrationCrc(const CalibrationRecord& rec) noexcept {
    const uint8_t* raw = reinterpret_cast<const uint8_t*>(&rec);
    const std::size_t crcOffset = offsetof(CalibrationRecord, crc32);
    return crc::computeCrc32(raw, crcOffset);
}

void initDefaultCalibration(CalibrationRecord& outRec) noexcept {
    std::memset(&outRec, 0, sizeof(CalibrationRecord));
    outRec.magic = CONFIG_MAGIC;
    outRec.schemaVersion = CONFIG_SCHEMA_VERSION;
    outRec.payloadSize = static_cast<uint16_t>(sizeof(CalibrationRecord));
    outRec.sequenceNumber = 0U;
    outRec.pcaOscFreqHz = 25000000UL;

    outRec.escMinUs = 1040U;
    outRec.escNeutralUs = 1500U;
    outRec.escMaxUs = 1968U;
    outRec.escDeadbandHalfUs = 30U;
    outRec.escInvertFlags = 0U;
    outRec.sensorFlags = static_cast<uint8_t>(SENSOR_FLAG_IR_ACTIVE_LOW | SENSOR_FLAG_STEPPER_DIR_CW);

    outRec.feedMinDwellMs = 250U;
    outRec.feedMaxDwellMs = 75U;
    outRec.launchClearanceMs = 50U;
    outRec.stepperRpmX10 = 250U; // 25.0 RPM at 1/16 microstep.

    outRec.axes[static_cast<std::size_t>(AxisId::Feed)] = {1000U, 1500U, 2000U, 0, 1800};
    outRec.axes[static_cast<std::size_t>(AxisId::Pan)] = {1000U, 1475U, 1875U, 0, 450};
    outRec.axes[static_cast<std::size_t>(AxisId::Tilt)] = {1291U, 1512U, 1807U, 0, 420};
    outRec.axes[static_cast<std::size_t>(AxisId::Roll)] = {1000U, 1480U, 1969U, -900, 900};

    outRec.crc32 = computeCalibrationCrc(outRec);
}

bool validateCalibrationFields(const CalibrationRecord& rec) noexcept {
    if ((rec.pcaOscFreqHz < PCA_OSC_MIN_HZ) || (rec.pcaOscFreqHz > PCA_OSC_MAX_HZ)) {
        return false;
    }
    if ((rec.escMinUs < ESC_HARD_MIN_US) || (rec.escMaxUs > ESC_HARD_MAX_US)) {
        return false;
    }
    if (rec.escDeadbandHalfUs >= rec.escNeutralUs) {
        return false;
    }
    const uint16_t revEdge = static_cast<uint16_t>(rec.escNeutralUs - rec.escDeadbandHalfUs);
    const uint16_t fwdEdge = static_cast<uint16_t>(rec.escNeutralUs + rec.escDeadbandHalfUs);
    if ((rec.escMinUs >= revEdge) || (fwdEdge >= rec.escMaxUs)) {
        return false;
    }
    for (std::size_t i = 0U; i < rec.axes.size(); ++i) {
        if (!isAxisCalValid(rec.axes[i])) {
            return false;
        }
    }
    return true;
}

bool validateCalibrationRecord(const CalibrationRecord& rec) noexcept {
    if (rec.magic != CONFIG_MAGIC) {
        return false;
    }
    if (rec.schemaVersion != CONFIG_SCHEMA_VERSION) {
        return false;
    }
    if (rec.payloadSize != static_cast<uint16_t>(sizeof(CalibrationRecord))) {
        return false;
    }
    if (rec.crc32 != computeCalibrationCrc(rec)) {
        return false;
    }
    return validateCalibrationFields(rec);
}

bool ConfigStore::readAndValidate(
    const hal::IStorageBlock& storage,
    uint8_t blockIndex,
    CalibrationRecord& outRec) noexcept {
    const ErrorCode err = storage.readBlock(blockIndex, blockBuf_.data(), sizeof(CalibrationRecord));
    if (err != ErrorCode::Ok) {
        return false;
    }
    std::memcpy(&outRec, blockBuf_.data(), sizeof(CalibrationRecord));
    return validateCalibrationRecord(outRec);
}

ErrorCode ConfigStore::load(const hal::IStorageBlock& storage, CalibrationRecord& outRec) noexcept {
    if ((storage.getBlockSize() < sizeof(CalibrationRecord)) || (storage.getBlockCount() < 2U)) {
        initDefaultCalibration(outRec);
        hasLoadedValid_ = false;
        hasRecoveredFromSibling_ = false;
        isUsingDefaults_ = true;
        return ErrorCode::InvalidArgument;
    }

    CalibrationRecord recA{};
    CalibrationRecord recB{};
    const bool isAValid = readAndValidate(storage, CONFIG_BLOCK_A, recA);
    const bool isBValid = readAndValidate(storage, CONFIG_BLOCK_B, recB);

    if (isAValid && isBValid) {
        const int32_t seqDelta = static_cast<int32_t>(recA.sequenceNumber - recB.sequenceNumber);
        if (seqDelta >= 0) {
            outRec = recA;
            activeBlock_ = CONFIG_BLOCK_A;
            activeSequence_ = recA.sequenceNumber;
        } else {
            outRec = recB;
            activeBlock_ = CONFIG_BLOCK_B;
            activeSequence_ = recB.sequenceNumber;
        }
        hasLoadedValid_ = true;
        hasRecoveredFromSibling_ = false;
        isUsingDefaults_ = false;
        return ErrorCode::Ok;
    }

    if (isAValid) {
        outRec = recA;
        activeBlock_ = CONFIG_BLOCK_A;
        activeSequence_ = recA.sequenceNumber;
        hasLoadedValid_ = true;
        hasRecoveredFromSibling_ = true;
        isUsingDefaults_ = false;
        return ErrorCode::Ok;
    }

    if (isBValid) {
        outRec = recB;
        activeBlock_ = CONFIG_BLOCK_B;
        activeSequence_ = recB.sequenceNumber;
        hasLoadedValid_ = true;
        hasRecoveredFromSibling_ = true;
        isUsingDefaults_ = false;
        return ErrorCode::Ok;
    }

    initDefaultCalibration(outRec);
    activeBlock_ = CONFIG_BLOCK_B;
    activeSequence_ = 0U;
    hasLoadedValid_ = false;
    hasRecoveredFromSibling_ = false;
    isUsingDefaults_ = true;
    return ErrorCode::StorageCorrupt;
}

ErrorCode ConfigStore::save(
    hal::IStorageBlock& storage,
    CalibrationRecord& rec,
    SystemState currentState) noexcept {
    if ((currentState != SystemState::Idle) && (currentState != SystemState::Calibrating)) {
        return ErrorCode::SafetyInterlock;
    }
    if ((storage.getBlockSize() < sizeof(CalibrationRecord)) ||
        (storage.getBlockSize() > CONFIG_BLOCK_SIZE) ||
        (storage.getBlockCount() < 2U)) {
        return ErrorCode::InvalidArgument;
    }
    if (!validateCalibrationFields(rec)) {
        return ErrorCode::OutOfRange;
    }

    const uint8_t nextBlock =
        hasLoadedValid_
            ? ((activeBlock_ == CONFIG_BLOCK_A) ? CONFIG_BLOCK_B : CONFIG_BLOCK_A)
            : CONFIG_BLOCK_A;

    rec.magic = CONFIG_MAGIC;
    rec.schemaVersion = CONFIG_SCHEMA_VERSION;
    rec.payloadSize = static_cast<uint16_t>(sizeof(CalibrationRecord));
    rec.sequenceNumber = activeSequence_ + 1U;
    rec.crc32 = computeCalibrationCrc(rec);

    std::memset(blockBuf_.data(), 0xFF, CONFIG_BLOCK_SIZE);
    std::memcpy(blockBuf_.data(), &rec, sizeof(CalibrationRecord));

    const ErrorCode writeErr = storage.writeBlock(nextBlock, blockBuf_.data(), storage.getBlockSize());
    if (writeErr != ErrorCode::Ok) {
        return writeErr;
    }

    // Read-back verification into scratch buffer to detect flash write faults.
    std::memset(blockBuf_.data(), 0, sizeof(CalibrationRecord));
    const ErrorCode readErr = storage.readBlock(nextBlock, blockBuf_.data(), sizeof(CalibrationRecord));
    if (readErr != ErrorCode::Ok) {
        return readErr;
    }
    if (std::memcmp(blockBuf_.data(), &rec, sizeof(CalibrationRecord)) != 0) {
        return ErrorCode::HardwareFault;
    }

    activeBlock_ = nextBlock;
    activeSequence_ = rec.sequenceNumber;
    hasLoadedValid_ = true;
    hasRecoveredFromSibling_ = false;
    isUsingDefaults_ = false;
    return ErrorCode::Ok;
}

uint8_t ConfigStore::getActiveBlock() const noexcept {
    return activeBlock_;
}

uint32_t ConfigStore::getActiveSequence() const noexcept {
    return activeSequence_;
}

bool ConfigStore::hasRecoveredFromSibling() const noexcept {
    return hasRecoveredFromSibling_;
}

bool ConfigStore::isUsingDefaults() const noexcept {
    return isUsingDefaults_;
}

} // namespace tt
