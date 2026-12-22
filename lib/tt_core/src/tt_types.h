#pragma once

/**
 * @file tt_types.h
 * @brief Shared domain enums, error codes, and ISR-safe POD event structures.
 *
 * Pure C++17 with zero Arduino.h dependencies.
 */

#include <cstdint>
#include <type_traits>

namespace tt {

/** @brief Lightweight error codes returned by fallible APIs (exceptions disabled). */
enum class ErrorCode : uint8_t {
    Ok = 0U,         /**< Operation completed successfully. */
    InvalidArgument, /**< Null pointer, zero length, or invalid enum/ID argument. */
    OutOfRange,      /**< Value outside calibrated or hard safety limits. */
    QueueFull,       /**< Target ring buffer has no free slot available. */
    QueueEmpty,      /**< Source ring buffer contains no elements. */
    NotReady,        /**< Subsystem not yet initialized, armed, or settled. */
    SafetyInterlock, /**< Blocked by active safety interlock (e.g., wheels stopped). */
    HardwareFault,   /**< I2C NACK/abort or underlying peripheral driver failure. */
    StorageCorrupt,  /**< Non-volatile block failed magic/version/CRC validation. */
    Timeout          /**< Operation exceeded bounded execution timeout. */
};

/** @brief Top-level cooperative firmware state machine states. */
enum class SystemState : uint8_t {
    Boot = 0U,     /**< Hardware initialization and safe-neutral setup. */
    Idle,          /**< Outputs safe/neutral; menu, CLI, and calibration allowed. */
    Arming,        /**< Holding ESCs at neutral dwell prior to wheel spin-up. */
    Running,       /**< Executing active drill or manual firing session. */
    Paused,        /**< Feeder halted with drill step retained. */
    Calibrating,   /**< Manual axis jog / endpoint capture mode. */
    Fault,         /**< Latched fault state; outputs safe until operator clear. */
    EmergencyStop  /**< Hard/soft E-Stop latch; /OE disabled and ESCs neutral. */
};

/** @brief Latched fault reason reported by SafetySupervisor and diagnostics. */
enum class FaultCode : uint8_t {
    None = 0U,          /**< No active fault. */
    WatchdogReset,      /**< Boot followed an RA4M1 hardware WDT reset. */
    EmergencyStop,      /**< Operator triggered hardware or 1.5 s soft E-Stop. */
    I2cBusError,        /**< Unrecoverable I2C bus timeout or PCA9685 failure. */
    JamOrEmpty,         /**< Consecutive feeder strokes missed optical trigger. */
    OpticalStuck,       /**< IR break-beam sensor remained continuously occluded. */
    CalibrationCorrupt, /**< Both A/B Data Flash calibration blocks invalid. */
    ActuatorLimit       /**< Commanded pulse/parameter violated hard limits. */
};

/** @brief Logical servo axis identifiers mapped onto PCA9685 channels. */
enum class AxisId : uint8_t {
    Feed = 0U, /**< Ball feeder servo (HS-5955TG). */
    Pan = 1U,  /**< Horizontal head pan servo. */
    Tilt = 2U, /**< Vertical head tilt servo. */
    Roll = 3U, /**< Head rotation / sidespin roll servo. */
    Count = 4U /**< Total number of servo axes. */
};

/** @brief Nine supported spin presets matching the brainstorm specification. */
enum class SpinMode : uint8_t {
    NoSpin = 0U,   /**< Straight ball with matched wheel speeds. */
    Topspin,       /**< Forward topspin. */
    Backspin,      /**< Underspin / chop. */
    LeftSide,      /**< Pure left sidespin. */
    LeftTopspin,   /**< Combined left sidespin and topspin. */
    LeftBackspin,  /**< Combined left sidespin and backspin. */
    RightSide,     /**< Pure right sidespin. */
    RightTopspin,  /**< Combined right sidespin and topspin. */
    RightBackspin, /**< Combined right sidespin and backspin. */
    Count = 9U     /**< Total number of spin presets. */
};

/** @brief Discrete ball-speed tiers plus manual custom speed mode. */
enum class SpeedTier : uint8_t {
    Low = 0U,  /**< Slow / touch drill speed. */
    Medium,    /**< Standard rally speed. */
    High,      /**< Fast drive speed. */
    ExtraHigh, /**< High-spin unlocked / smash speed tier. */
    Custom,    /**< User-defined custom wheel throttle. */
    Count = 5U /**< Total number of speed tiers. */
};

/** @brief Normalized table depth zones from net (short) to baseline (long). */
enum class ShotDepth : uint8_t {
    Short = 0U, /**< Near net / short serve landing zone. */
    Mid,        /**< Mid-table landing zone. */
    Long,       /**< Deep near-baseline landing zone. */
    Count = 3U  /**< Total number of depth zones. */
};

/** @brief Drill execution modes (V1 core + V2 sequence slots). */
enum class DrillMode : uint8_t {
    Fixed = 0U,     /**< Continuous single landing lane (1..5/7). */
    Random,         /**< Pseudo-random landing lanes across table width. */
    TwoPoint,       /**< Alternating left/right two-point footwork drill. */
    Preset,         /**< V2: Built-in Flash preset drill catalog (26 drills). */
    CustomSequence, /**< V2: User-programmed Data Flash sequence slot. */
    Count = 5U      /**< Total number of drill modes. */
};

/** @brief Debounced UI input events emitted by the 1 kHz encoder sampler ISR. */
enum class InputEventType : uint8_t {
    None = 0U,     /**< No event. */
    RotateCw,      /**< Single clockwise quadrature detent. */
    RotateCcw,     /**< Single counter-clockwise quadrature detent. */
    ShortPress,    /**< Momentary push-button release. */
    LongPressBack, /**< Push-button held past BACK_HOLD_MS (800 ms). */
    LongPressEStop /**< Push-button held past SOFT_ESTOP_HOLD_MS (1500 ms). */
};

/** @brief POD event record pushed from encoder timer ISR to main loop. */
struct InputEvent {
    InputEventType type;  /**< Event classification. */
    uint32_t timestampMs; /**< Monotonic millisecond capture timestamp. */
};

/** @brief POD event record pushed from pre-wheel optical IRQ9 to main loop. */
struct OpticalShotEvent {
    uint32_t triggerMicros;    /**< Edge timestamp in microseconds. */
    uint32_t pulseWidthMicros; /**< Measured occlusion pulse duration in us. */
};

static_assert(std::is_trivially_copyable_v<InputEvent>, "InputEvent must be trivially copyable for SPSC queue");
static_assert(std::is_trivially_copyable_v<OpticalShotEvent>, "OpticalShotEvent must be trivially copyable for SPSC queue");

} // namespace tt
