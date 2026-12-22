#pragma once

/**
 * @file command_bus.h
 * @brief Transport-agnostic command queue decoupling UI Menu, Serial CLI,
 *        SafetySupervisor, and future ESP32-S3 WiFi/BLE mobile app transports.
 *
 * Pure C++17 with zero Arduino.h dependencies and zero dynamic allocation.
 */

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "spsc_ring_buffer.h"
#include "tt_types.h"

namespace tt {

/** @brief Originating transport or subsystem that submitted a command. */
enum class CommandSource : uint8_t {
    UiMenu = 0U,      /**< Local 16x2 LCD + rotary encoder menu. */
    SerialCli,        /**< USB Serial diagnostic/calibration CLI (115200 baud). */
    RemoteApp,        /**< Future ESP32-S3 WiFi/BLE mobile application bridge. */
    SafetySupervisor  /**< Internal watchdog, E-Stop, or fault monitor. */
};

/** @brief High-level semantic robot control and calibration commands. */
enum class CommandType : uint8_t {
    None = 0U,          /**< Invalid sentinel; rejected by CommandBus::post(). */
    EmergencyStop,      /**< Immediately engage E-Stop, disable /OE, neutral ESCs. */
    ClearFault,         /**< Acknowledge and clear latched fault/E-Stop in Idle. */
    StartDrill,         /**< Begin arming and executing selected drill mode. */
    PauseDrill,         /**< Pause ball feeding while retaining drill step. */
    ResumeDrill,        /**< Resume paused drill execution. */
    StopDrill,          /**< Stop drill and ramp ESCs to neutral. */
    SetSpinMode,        /**< arg0 = SpinMode enum value, arg1 = intensity (0..3). */
    SetSpeedTier,       /**< arg0 = SpeedTier enum value. */
    SetCustomThrottle,  /**< arg0 = top wheel permille, arg1 = bottom permille. */
    SetDrillMode,       /**< arg0 = DrillMode enum value, arg1 = lane/preset ID. */
    SetCadenceBpm,      /**< arg0 = target feeder rate in balls per minute. */
    SetDryRun,          /**< arg0 = 1 to lock ESCs at neutral, 0 for live firing. */
    ManualJogAxis,      /**< targetIndex = AxisId, arg0 = pulse width (us) or delta. */
    ManualSetEscPct,    /**< targetIndex = 0 top / 1 bot / 2 both, arg0 = pct. */
    CalibrateSetMin,    /**< targetIndex = AxisId, arg0 = pulse width (us). */
    CalibrateSetCenter, /**< targetIndex = AxisId, arg0 = pulse width (us). */
    CalibrateSetMax,    /**< targetIndex = AxisId, arg0 = pulse width (us). */
    CalibrateCommit,    /**< Persist active calibration block to Data Flash. */
    CalibrateReset,     /**< Restore factory default calibration in RAM. */
    RequestDiagnostics  /**< arg0 = diagnostic category (mem/timing/i2c/cal). */
};

/**
 * @brief Fixed-size POD command message routed through CommandBus.
 *
 * Kept compact (`<= 16 B`) and trivially copyable for lock-free queueing and
 * low RAM overhead on 32 KiB SRAM targets.
 */
struct Command {
    CommandType type;     /**< Semantic action requested. */
    CommandSource source; /**< Originating transport or subsystem. */
    uint8_t targetIndex;  /**< Optional axis, ESC, lane, or preset index. */
    uint8_t flags;        /**< Command-specific bitflags (e.g., relative vs absolute jog). */
    int16_t arg0;         /**< Primary signed integer argument. */
    int16_t arg1;         /**< Secondary signed integer argument. */
    uint32_t timestampMs; /**< Producer capture timestamp in milliseconds. */
};

static_assert(sizeof(Command) <= 16U, "Command payload must remain compact (<= 16 bytes)");
static_assert(std::is_trivially_copyable_v<Command>, "Command must be trivially copyable");

/**
 * @brief Bounded lock-free queue decoupling command producers from the core FSM.
 */
class CommandBus {
  public:
    /** @brief Internal ring buffer storage size (15 usable queued commands). */
    static constexpr std::size_t STORAGE_CAPACITY = 16U;

    /** @brief Constructs an empty command bus. */
    constexpr CommandBus() noexcept = default;

    /**
     * @brief Enqueues a validated command onto the bus.
     *
     * Note: SPSC semantics apply; if multiple foreground transports exist,
     * callers execute on the single superloop thread.
     *
     * @param cmd Command record to enqueue (`cmd.type` must not be `CommandType::None`).
     * @return ErrorCode::Ok, ErrorCode::InvalidArgument, or ErrorCode::QueueFull.
     */
    [[nodiscard]] ErrorCode post(const Command& cmd) noexcept {
        if (cmd.type == CommandType::None) {
            return ErrorCode::InvalidArgument;
        }
        return queue_.push(cmd) ? ErrorCode::Ok : ErrorCode::QueueFull;
    }

    /**
     * @brief Dequeues the oldest pending command if available.
     *
     * @param outCmd Destination reference populated only when returning true.
     * @return True if a command was dequeued; false if empty.
     */
    [[nodiscard]] bool poll(Command& outCmd) noexcept {
        return queue_.pop(outCmd);
    }

    /** @brief Returns true if at least one command awaits dispatch. */
    bool hasPending() const noexcept {
        return !queue_.isEmpty();
    }

    /** @brief Returns current count of queued commands. */
    std::size_t getPendingCount() const noexcept {
        return queue_.getSize();
    }

    /** @brief Returns cumulative number of commands dropped due to full queue. */
    std::size_t getDroppedCount() const noexcept {
        return queue_.getDroppedCount();
    }

    /** @brief Empties all pending commands and resets dropped statistics. */
    void clear() noexcept {
        queue_.reset();
    }

  private:
    SpscRingBuffer<Command, STORAGE_CAPACITY> queue_{};
};

} // namespace tt
