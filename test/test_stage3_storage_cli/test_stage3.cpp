/**
 * @file test_stage3.cpp
 * @brief Native Unity unit tests validating Stage 3 CRC32, ConfigStore A/B
 *        persistence, CliParser, and LogRingBuffer.
 */

#include <array>
#include <cstdint>
#include <cstring>
#include <string_view>
#include <unity.h>

#include "cli_parser.h"
#include "command_bus.h"
#include "config_schema.h"
#include "crc32.h"
#include "hal_interfaces.h"
#include "log_ring_buffer.h"
#include "tt_types.h"

void setUp() {}
void tearDown() {}

namespace {

class MockStorageBlock : public tt::hal::IStorageBlock {
  public:
    MockStorageBlock() {
        for (auto& blk : blocks) {
            blk.fill(0xFFU);
        }
    }

    tt::ErrorCode readBlock(uint8_t blockIndex, uint8_t* outBuffer, std::size_t length) const override {
        if ((outBuffer == nullptr) || (length == 0U)) {
            return tt::ErrorCode::InvalidArgument;
        }
        if ((blockIndex >= blocks.size()) || (length > tt::CONFIG_BLOCK_SIZE)) {
            return tt::ErrorCode::OutOfRange;
        }
        std::memcpy(outBuffer, blocks[blockIndex].data(), length);
        return tt::ErrorCode::Ok;
    }

    tt::ErrorCode writeBlock(uint8_t blockIndex, const uint8_t* data, std::size_t length) override {
        if ((data == nullptr) || (length == 0U)) {
            return tt::ErrorCode::InvalidArgument;
        }
        if ((blockIndex >= blocks.size()) || (length > tt::CONFIG_BLOCK_SIZE)) {
            return tt::ErrorCode::OutOfRange;
        }
        blocks[blockIndex].fill(0xFFU);
        std::memcpy(blocks[blockIndex].data(), data, length);
        if (corruptNextWriteByte) {
            blocks[blockIndex][4] ^= 0xFFU;
            corruptNextWriteByte = false;
        }
        ++writeCounts[blockIndex];
        return tt::ErrorCode::Ok;
    }

    std::size_t getBlockSize() const override {
        return tt::CONFIG_BLOCK_SIZE;
    }

    uint8_t getBlockCount() const override {
        return 2U;
    }

    std::array<std::array<uint8_t, tt::CONFIG_BLOCK_SIZE>, 2U> blocks{};
    std::array<uint32_t, 2U> writeCounts{};
    bool corruptNextWriteByte{false};
};

} // namespace

void test_crc32_known_ieee_vector() {
    const uint8_t sample[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926UL, tt::crc::computeCrc32(sample, sizeof(sample)));
    TEST_ASSERT_EQUAL_HEX32(0x00000000UL, tt::crc::computeCrc32(sample, 0U));
    TEST_ASSERT_EQUAL_HEX32(0x00000000UL, tt::crc::computeCrc32(nullptr, 4U));
}

void test_config_store_fresh_defaults_and_save_load() {
    MockStorageBlock storage;
    tt::ConfigStore store;
    tt::CalibrationRecord rec{};

    // Blank storage loads defaults and reports StorageCorrupt.
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::StorageCorrupt),
        static_cast<uint8_t>(store.load(storage, rec)));
    TEST_ASSERT_TRUE(store.isUsingDefaults());
    TEST_ASSERT_EQUAL_UINT16(1475U, rec.axes[static_cast<std::size_t>(tt::AxisId::Pan)].centerUs);

    // Mutate and save in Idle -> writes Block A (seq 1).
    rec.pcaOscFreqHz = 25123456UL;
    rec.axes[static_cast<std::size_t>(tt::AxisId::Pan)].centerUs = 1490U;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(store.save(storage, rec, tt::SystemState::Idle)));
    TEST_ASSERT_EQUAL_UINT8(tt::CONFIG_BLOCK_A, store.getActiveBlock());
    TEST_ASSERT_EQUAL_UINT32(1U, store.getActiveSequence());
    TEST_ASSERT_FALSE(store.isUsingDefaults());

    // Reload into a fresh ConfigStore instance (only Block A written; Block B still blank).
    tt::ConfigStore reloaded;
    tt::CalibrationRecord out{};
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(reloaded.load(storage, out)));
    TEST_ASSERT_FALSE(reloaded.isUsingDefaults());
    TEST_ASSERT_TRUE(reloaded.hasRecoveredFromSibling());
    TEST_ASSERT_EQUAL_UINT32(25123456UL, out.pcaOscFreqHz);
    TEST_ASSERT_EQUAL_UINT16(1490U, out.axes[static_cast<std::size_t>(tt::AxisId::Pan)].centerUs);

    // Second save populates Block B so reload sees both siblings valid.
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(reloaded.save(storage, out, tt::SystemState::Idle)));
    tt::ConfigStore reloadedBoth;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(reloadedBoth.load(storage, out)));
    TEST_ASSERT_FALSE(reloadedBoth.hasRecoveredFromSibling());
    TEST_ASSERT_EQUAL_UINT8(tt::CONFIG_BLOCK_B, reloadedBoth.getActiveBlock());
}

void test_config_store_ab_pingpong_and_single_corrupt_recovery() {
    MockStorageBlock storage;
    tt::ConfigStore store;
    tt::CalibrationRecord rec{};
    tt::initDefaultCalibration(rec);

    // Save #1 -> Block A (seq 1).
    rec.feedMinDwellMs = 260U;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(store.save(storage, rec, tt::SystemState::Calibrating)));
    TEST_ASSERT_EQUAL_UINT8(tt::CONFIG_BLOCK_A, store.getActiveBlock());

    // Save #2 -> Block B (seq 2).
    rec.feedMinDwellMs = 310U;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(store.save(storage, rec, tt::SystemState::Idle)));
    TEST_ASSERT_EQUAL_UINT8(tt::CONFIG_BLOCK_B, store.getActiveBlock());
    TEST_ASSERT_EQUAL_UINT32(2U, store.getActiveSequence());

    // Corrupt Block B (newer) -> must recover Block A (seq 1) cleanly.
    storage.blocks[tt::CONFIG_BLOCK_B][20] ^= 0x5AU;
    tt::ConfigStore recovered;
    tt::CalibrationRecord out{};
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(recovered.load(storage, out)));
    TEST_ASSERT_TRUE(recovered.hasRecoveredFromSibling());
    TEST_ASSERT_EQUAL_UINT8(tt::CONFIG_BLOCK_A, recovered.getActiveBlock());
    TEST_ASSERT_EQUAL_UINT16(260U, out.feedMinDwellMs);

    // Read-back verify failure detection.
    storage.corruptNextWriteByte = true;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::HardwareFault),
        static_cast<uint8_t>(recovered.save(storage, out, tt::SystemState::Idle)));
}

void test_config_store_dual_corrupt_and_state_interlock() {
    MockStorageBlock storage;
    tt::ConfigStore store;
    tt::CalibrationRecord rec{};
    tt::initDefaultCalibration(rec);

    // Writes blocked while Running, Arming, or Fault.
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::SafetyInterlock),
        static_cast<uint8_t>(store.save(storage, rec, tt::SystemState::Running)));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::SafetyInterlock),
        static_cast<uint8_t>(store.save(storage, rec, tt::SystemState::Arming)));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::SafetyInterlock),
        static_cast<uint8_t>(store.save(storage, rec, tt::SystemState::Fault)));

    // Out-of-range calibration field rejected.
    rec.axes[0].minUs = 1500U;
    rec.axes[0].maxUs = 1520U;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::OutOfRange),
        static_cast<uint8_t>(store.save(storage, rec, tt::SystemState::Idle)));
    TEST_ASSERT_EQUAL_UINT32(0U, storage.writeCounts[0]);

    // Corrupt both blocks -> loads defaults and flags StorageCorrupt.
    storage.blocks[0][0] = 0xDEU;
    storage.blocks[1][0] = 0xADU;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::StorageCorrupt),
        static_cast<uint8_t>(store.load(storage, rec)));
    TEST_ASSERT_TRUE(store.isUsingDefaults());
    TEST_ASSERT_EQUAL_UINT32(25000000UL, rec.pcaOscFreqHz);
}

void test_cli_parser_control_and_calibration_commands() {
    tt::CliParser parser;
    tt::CommandBus bus;
    tt::Command out{};

    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::Dispatched),
        static_cast<uint8_t>(parser.parseLine("cal jog pan 1480", 123U, bus)));
    TEST_ASSERT_TRUE(bus.poll(out));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CommandType::ManualJogAxis), static_cast<uint8_t>(out.type));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::AxisId::Pan), out.targetIndex);
    TEST_ASSERT_EQUAL_INT16(1480, out.arg0);
    TEST_ASSERT_EQUAL_UINT32(123U, out.timestampMs);

    // Case-insensitive ESC and E-Stop commands via pushChar.
    const std::string_view streamLine = "ESC BOT -45\r";
    tt::CliParser::FeedResult res = tt::CliParser::FeedResult::Buffering;
    for (std::size_t i = 0U; i < streamLine.size(); ++i) {
        res = parser.pushChar(streamLine[i], 456U, bus);
    }
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CliParser::FeedResult::Dispatched), static_cast<uint8_t>(res));
    TEST_ASSERT_TRUE(bus.poll(out));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CommandType::ManualSetEscPct), static_cast<uint8_t>(out.type));
    TEST_ASSERT_EQUAL_UINT8(1U, out.targetIndex);
    TEST_ASSERT_EQUAL_INT16(-45, out.arg0);

    // Shorthand E-Stop `!` and `cal save`.
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::Dispatched),
        static_cast<uint8_t>(parser.parseLine("!", 789U, bus)));
    TEST_ASSERT_TRUE(bus.poll(out));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CommandType::EmergencyStop), static_cast<uint8_t>(out.type));

    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::Dispatched),
        static_cast<uint8_t>(parser.parseLine("cal save", 999U, bus)));
    TEST_ASSERT_TRUE(bus.poll(out));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CommandType::CalibrateCommit), static_cast<uint8_t>(out.type));

    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::Dispatched),
        static_cast<uint8_t>(parser.parseLine("spin 4 3", 1000U, bus)));
    TEST_ASSERT_TRUE(bus.poll(out));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CommandType::SetSpinMode), static_cast<uint8_t>(out.type));
    TEST_ASSERT_EQUAL_INT16(4, out.arg0);
    TEST_ASSERT_EQUAL_INT16(3, out.arg1);
}

void test_cli_parser_overflow_fuzz_and_syntax_errors() {
    tt::CliParser parser;
    tt::CommandBus bus;

    // 200-char overlong line must return RangeError without overflowing buffer.
    for (int i = 0; i < 200; ++i) {
        TEST_ASSERT_EQUAL_UINT8(
            static_cast<uint8_t>(tt::CliParser::FeedResult::Buffering),
            static_cast<uint8_t>(parser.pushChar('A', 1U, bus)));
    }
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::RangeError),
        static_cast<uint8_t>(parser.pushChar('\n', 1U, bus)));

    // Backspace edits work cleanly after overflow reset.
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CliParser::FeedResult::Buffering), static_cast<uint8_t>(parser.pushChar('s', 2U, bus)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CliParser::FeedResult::Buffering), static_cast<uint8_t>(parser.pushChar('t', 2U, bus)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CliParser::FeedResult::Buffering), static_cast<uint8_t>(parser.pushChar('a', 2U, bus)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CliParser::FeedResult::Buffering), static_cast<uint8_t>(parser.pushChar('x', 2U, bus)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CliParser::FeedResult::Buffering), static_cast<uint8_t>(parser.pushChar('\b', 2U, bus)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CliParser::FeedResult::Buffering), static_cast<uint8_t>(parser.pushChar('r', 2U, bus)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CliParser::FeedResult::Buffering), static_cast<uint8_t>(parser.pushChar('t', 2U, bus)));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CliParser::FeedResult::Dispatched), static_cast<uint8_t>(parser.pushChar('\n', 2U, bus)));

    // Out-of-range and malformed syntax checks.
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::RangeError),
        static_cast<uint8_t>(parser.parseLine("cal jog pan 500", 3U, bus)));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::RangeError),
        static_cast<uint8_t>(parser.parseLine("bpm 150", 3U, bus)));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::SyntaxError),
        static_cast<uint8_t>(parser.parseLine("start extra", 3U, bus)));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::SyntaxError),
        static_cast<uint8_t>(parser.parseLine("unknowncmd 123", 3U, bus)));
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::CliParser::FeedResult::EmptyLine),
        static_cast<uint8_t>(parser.parseLine("   \t  ", 3U, bus)));
}

void test_log_ring_buffer_formatting_drain_and_overflow() {
    tt::LogRingBuffer log;
    char out[64]{};

    log.appendLine("CLI", "OK");
    TEST_ASSERT_EQUAL_UINT32(10U, static_cast<uint32_t>(log.getPendingBytes())); // "[CLI] OK\r\n"

    const std::size_t n = log.popChunk(out, sizeof(out));
    TEST_ASSERT_EQUAL_UINT32(10U, static_cast<uint32_t>(n));
    TEST_ASSERT_EQUAL_MEMORY("[CLI] OK\r\n", out, 10U);
    TEST_ASSERT_TRUE(log.isEmpty());

    // Overflow accounting across 600 bytes into 511-byte usable ring.
    std::array<char, 600U> flood{};
    flood.fill('Z');
    log.append(std::string_view(flood.data(), flood.size()));
    TEST_ASSERT_EQUAL_UINT32(511U, static_cast<uint32_t>(log.getPendingBytes()));
    TEST_ASSERT_EQUAL_UINT32(89U, static_cast<uint32_t>(log.getDroppedBytes()));

    log.reset();
    TEST_ASSERT_TRUE(log.isEmpty());
    TEST_ASSERT_EQUAL_UINT32(0U, static_cast<uint32_t>(log.getDroppedBytes()));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_crc32_known_ieee_vector);
    RUN_TEST(test_config_store_fresh_defaults_and_save_load);
    RUN_TEST(test_config_store_ab_pingpong_and_single_corrupt_recovery);
    RUN_TEST(test_config_store_dual_corrupt_and_state_interlock);
    RUN_TEST(test_cli_parser_control_and_calibration_commands);
    RUN_TEST(test_cli_parser_overflow_fuzz_and_syntax_errors);
    RUN_TEST(test_log_ring_buffer_formatting_drain_and_overflow);
    return UNITY_END();
}
