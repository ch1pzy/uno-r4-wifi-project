/**
 * @file test_stage0.cpp
 * @brief Native Unity unit tests validating Stage 0 board invariants,
 *        SpscRingBuffer behavior, HAL interface compilation, and CommandBus.
 */

#include <cstdint>
#include <unity.h>

#include "board_config.h"
#include "command_bus.h"
#include "hal_interfaces.h"
#include "spsc_ring_buffer.h"
#include "tt_types.h"

void setUp() {}
void tearDown() {}

void test_board_config_bounds() {
    using namespace tt::board;

    TEST_ASSERT_EQUAL_UINT16(1500U, ESC_NEUTRAL_US);
    TEST_ASSERT_EQUAL_UINT16(1470U, static_cast<uint16_t>(ESC_NEUTRAL_US - ESC_DEADBAND_HALF_US));
    TEST_ASSERT_EQUAL_UINT16(1530U, static_cast<uint16_t>(ESC_NEUTRAL_US + ESC_DEADBAND_HALF_US));
    TEST_ASSERT_TRUE(ESC_ABS_MIN_US <= ESC_CAL_MIN_US);
    TEST_ASSERT_TRUE(ESC_CAL_MAX_US <= ESC_ABS_MAX_US);

    TEST_ASSERT_TRUE(isAxisConfigValid(AXIS_FEED_DEFAULT));
    TEST_ASSERT_TRUE(isAxisConfigValid(AXIS_PAN_DEFAULT));
    TEST_ASSERT_TRUE(isAxisConfigValid(AXIS_TILT_DEFAULT));
    TEST_ASSERT_TRUE(isAxisConfigValid(AXIS_ROLL_DEFAULT));

    TEST_ASSERT_EQUAL_INT16(0, AXIS_PAN_DEFAULT.minDeciDeg);
    TEST_ASSERT_EQUAL_INT16(450, AXIS_PAN_DEFAULT.maxDeciDeg);
    TEST_ASSERT_EQUAL_INT16(0, AXIS_TILT_DEFAULT.minDeciDeg);
    TEST_ASSERT_EQUAL_INT16(420, AXIS_TILT_DEFAULT.maxDeciDeg);
    TEST_ASSERT_EQUAL_INT16(-900, AXIS_ROLL_DEFAULT.minDeciDeg);
    TEST_ASSERT_EQUAL_INT16(900, AXIS_ROLL_DEFAULT.maxDeciDeg);

    TEST_ASSERT_EQUAL_UINT8(4U, PIN_PCA_OE);
    TEST_ASSERT_EQUAL_UINT8(5U, PIN_STEPPER_EN);
    TEST_ASSERT_EQUAL_UINT8(8U, PIN_IR_TRIGGER);
}

void test_spsc_empty_and_single_push_pop() {
    tt::SpscRingBuffer<uint32_t, 8U> ring;
    uint32_t value = 99U;

    TEST_ASSERT_TRUE(ring.isEmpty());
    TEST_ASSERT_FALSE(ring.isFull());
    TEST_ASSERT_EQUAL_UINT32(0U, static_cast<uint32_t>(ring.getSize()));
    TEST_ASSERT_EQUAL_UINT32(7U, static_cast<uint32_t>(ring.getCapacity()));
    TEST_ASSERT_FALSE(ring.peek(value));
    TEST_ASSERT_FALSE(ring.pop(value));
    TEST_ASSERT_EQUAL_UINT32(99U, value);

    TEST_ASSERT_TRUE(ring.push(42U));
    TEST_ASSERT_FALSE(ring.isEmpty());
    TEST_ASSERT_EQUAL_UINT32(1U, static_cast<uint32_t>(ring.getSize()));

    TEST_ASSERT_TRUE(ring.peek(value));
    TEST_ASSERT_EQUAL_UINT32(42U, value);
    TEST_ASSERT_EQUAL_UINT32(1U, static_cast<uint32_t>(ring.getSize()));

    value = 0U;
    TEST_ASSERT_TRUE(ring.pop(value));
    TEST_ASSERT_EQUAL_UINT32(42U, value);
    TEST_ASSERT_TRUE(ring.isEmpty());
    TEST_ASSERT_EQUAL_UINT32(0U, static_cast<uint32_t>(ring.getDroppedCount()));
}

void test_spsc_full_overflow_and_drop_count() {
    tt::SpscRingBuffer<uint16_t, 8U> ring;
    const std::size_t usable = ring.getCapacity();
    TEST_ASSERT_EQUAL_UINT32(7U, static_cast<uint32_t>(usable));

    for (uint16_t i = 0U; i < static_cast<uint16_t>(usable); ++i) {
        TEST_ASSERT_TRUE(ring.push(static_cast<uint16_t>(100U + i)));
    }

    TEST_ASSERT_TRUE(ring.isFull());
    TEST_ASSERT_EQUAL_UINT32(7U, static_cast<uint32_t>(ring.getSize()));
    TEST_ASSERT_FALSE(ring.push(999U));
    TEST_ASSERT_FALSE(ring.push(1000U));
    TEST_ASSERT_EQUAL_UINT32(2U, static_cast<uint32_t>(ring.getDroppedCount()));

    uint16_t out = 0U;
    for (uint16_t i = 0U; i < static_cast<uint16_t>(usable); ++i) {
        TEST_ASSERT_TRUE(ring.pop(out));
        TEST_ASSERT_EQUAL_UINT16(static_cast<uint16_t>(100U + i), out);
    }

    TEST_ASSERT_TRUE(ring.isEmpty());
    TEST_ASSERT_EQUAL_UINT32(2U, static_cast<uint32_t>(ring.getDroppedCount()));
}

void test_spsc_wraparound_stress() {
    tt::SpscRingBuffer<uint32_t, 8U> ring;
    uint32_t out = 0U;

    for (uint32_t i = 0U; i < 1000U; ++i) {
        TEST_ASSERT_TRUE(ring.push(i));
        TEST_ASSERT_TRUE(ring.pop(out));
        TEST_ASSERT_EQUAL_UINT32(i, out);
    }

    TEST_ASSERT_TRUE(ring.isEmpty());
    TEST_ASSERT_EQUAL_UINT32(0U, static_cast<uint32_t>(ring.getDroppedCount()));

    TEST_ASSERT_TRUE(ring.push(12345U));
    ring.reset();
    TEST_ASSERT_TRUE(ring.isEmpty());
    TEST_ASSERT_EQUAL_UINT32(0U, static_cast<uint32_t>(ring.getSize()));
    TEST_ASSERT_EQUAL_UINT32(0U, static_cast<uint32_t>(ring.getDroppedCount()));
}

void test_command_bus_post_poll_and_validation() {
    tt::CommandBus bus;
    tt::Command cmd{};
    tt::Command out{};

    TEST_ASSERT_FALSE(bus.hasPending());
    TEST_ASSERT_FALSE(bus.poll(out));

    // Sentinel CommandType::None must be rejected.
    cmd.type = tt::CommandType::None;
    cmd.source = tt::CommandSource::UiMenu;
    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::InvalidArgument),
        static_cast<uint8_t>(bus.post(cmd)));
    TEST_ASSERT_FALSE(bus.hasPending());

    // Valid command preserves payload fields.
    cmd.type = tt::CommandType::SetSpinMode;
    cmd.source = tt::CommandSource::SerialCli;
    cmd.targetIndex = 1U;
    cmd.flags = 0x02U;
    cmd.arg0 = static_cast<int16_t>(tt::SpinMode::LeftTopspin);
    cmd.arg1 = 3;
    cmd.timestampMs = 54321U;

    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::Ok),
        static_cast<uint8_t>(bus.post(cmd)));
    TEST_ASSERT_TRUE(bus.hasPending());
    TEST_ASSERT_EQUAL_UINT32(1U, static_cast<uint32_t>(bus.getPendingCount()));

    TEST_ASSERT_TRUE(bus.poll(out));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CommandType::SetSpinMode), static_cast<uint8_t>(out.type));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(tt::CommandSource::SerialCli), static_cast<uint8_t>(out.source));
    TEST_ASSERT_EQUAL_UINT8(1U, out.targetIndex);
    TEST_ASSERT_EQUAL_UINT8(0x02U, out.flags);
    TEST_ASSERT_EQUAL_INT16(static_cast<int16_t>(tt::SpinMode::LeftTopspin), out.arg0);
    TEST_ASSERT_EQUAL_INT16(3, out.arg1);
    TEST_ASSERT_EQUAL_UINT32(54321U, out.timestampMs);

    // Fill queue to capacity (15 usable commands) and verify QueueFull handling.
    cmd.type = tt::CommandType::ManualJogAxis;
    cmd.source = tt::CommandSource::RemoteApp;
    for (std::size_t i = 0U; i < (tt::CommandBus::STORAGE_CAPACITY - 1U); ++i) {
        cmd.arg0 = static_cast<int16_t>(1000 + static_cast<int>(i));
        TEST_ASSERT_EQUAL_UINT8(
            static_cast<uint8_t>(tt::ErrorCode::Ok),
            static_cast<uint8_t>(bus.post(cmd)));
    }

    TEST_ASSERT_EQUAL_UINT8(
        static_cast<uint8_t>(tt::ErrorCode::QueueFull),
        static_cast<uint8_t>(bus.post(cmd)));
    TEST_ASSERT_EQUAL_UINT32(1U, static_cast<uint32_t>(bus.getDroppedCount()));

    bus.clear();
    TEST_ASSERT_FALSE(bus.hasPending());
    TEST_ASSERT_EQUAL_UINT32(0U, static_cast<uint32_t>(bus.getDroppedCount()));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_board_config_bounds);
    RUN_TEST(test_spsc_empty_and_single_push_pop);
    RUN_TEST(test_spsc_full_overflow_and_drop_count);
    RUN_TEST(test_spsc_wraparound_stress);
    RUN_TEST(test_command_bus_post_poll_and_validation);
    return UNITY_END();
}
