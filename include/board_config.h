#pragma once

/**
 * @file board_config.h
 * @brief Single source of truth for Arduino UNO R4 WiFi pinout, bus addresses,
 *        PCA9685 channel map, calibrated actuator defaults, and compile-time
 *        hardware safety invariants.
 *
 * Pure C++17 header with zero Arduino.h dependencies so host native tests can
 * validate board constants and calibration invariants directly.
 */

#include <cstddef>
#include <cstdint>

namespace tt::board {

// ============================================================================
// System, Bus & Timing Constants
// ============================================================================

/** @brief Renesas RA4M1 core clock frequency in Hz. */
constexpr uint32_t CPU_FREQ_HZ = 48000000UL;

/** @brief Non-blocking diagnostic/CLI UART baud rate. */
constexpr uint32_t SERIAL_BAUD = 115200UL;

/** @brief Shared I2C bus clock (100 kHz Standard Mode per PCF8574 limit). */
constexpr uint32_t I2C_CLOCK_HZ = 100000UL;

/** @brief Hardware watchdog timeout in milliseconds (RA4M1 WDT max ~5592 ms). */
constexpr uint32_t WDT_TIMEOUT_MS = 2000U;

/** @brief Deterministic FspTimer ISR tick rate in Hz (250 us period). */
constexpr uint32_t FSP_TIMER_FREQ_HZ = 4000U;

/** @brief Divider applied inside FspTimer ISR to sample encoder at 1 kHz. */
constexpr uint32_t ENCODER_DECIMATION = 4U;

/** @brief 7-bit I2C address of the 16x2 PCF8574 character LCD backpack. */
constexpr uint8_t LCD_I2C_ADDR = 0x24U;

/** @brief 7-bit I2C address of the Adafruit PCA9685 16-channel PWM driver. */
constexpr uint8_t PCA9685_I2C_ADDR = 0x40U;

/** @brief Character LCD column count. */
constexpr uint8_t LCD_COLS = 16U;

/** @brief Character LCD row count. */
constexpr uint8_t LCD_ROWS = 2U;

// ============================================================================
// Locked UNO R4 WiFi GPIO Pin Assignments
// ============================================================================
// NOTE: D12 and D13 (LED_BUILTIN, driven as PWM by the bootloader before
// initVariant()) are intentionally UNASSIGNED to eliminate boot ESC hazards.

/** @brief Optional hardware E-Stop input (D2 / P104, IRQ1, active-LOW). */
constexpr uint8_t PIN_EXT_ESTOP = 2U;

/** @brief Set true once an active-LOW hardware E-Stop switch is wired to D2. */
constexpr bool ENABLE_EXT_ESTOP_PIN = false;

/** @brief PCA9685 /OE kill pin (D4 / P106, active-LOW, ext 10k pull-up to 5V). */
constexpr uint8_t PIN_PCA_OE = 4U;

/** @brief A4988 /EN pin (D5 / P107, active-LOW, ext 10k pull-up to 5V). */
constexpr uint8_t PIN_STEPPER_EN = 5U;

/** @brief A4988 STEP pulse output (D6 / P111, driven via R_PORT1->PCNTR3). */
constexpr uint8_t PIN_STEPPER_STEP = 6U;

/** @brief A4988 DIR direction output (D7 / P112). */
constexpr uint8_t PIN_STEPPER_DIR = 7U;

/** @brief Pre-wheel NPN IR break-beam sensor input (D8 / P304, IRQ9). */
constexpr uint8_t PIN_IR_TRIGGER = 8U;

/** @brief Rotary encoder channel A (D9 / P303, timer-polled at 1 kHz). */
constexpr uint8_t PIN_ENC_A = 9U;

/** @brief Rotary encoder channel B (D10 / P103, timer-polled at 1 kHz). */
constexpr uint8_t PIN_ENC_B = 10U;

/** @brief Rotary encoder push switch (D11 / P411, timer-polled at 1 kHz). */
constexpr uint8_t PIN_ENC_SW = 11U;

/** @brief Hardware I2C0 SDA pin (A4 / P101). */
constexpr uint8_t PIN_I2C_SDA = 18U;

/** @brief Hardware I2C0 SCL pin (A5 / P100). */
constexpr uint8_t PIN_I2C_SCL = 19U;

// ============================================================================
// PCA9685 Channel Map (50 Hz Servo / ESC Frame)
// ============================================================================

/** @brief PWM update frequency in Hz for analog/digital servos and 3D ESCs. */
constexpr uint16_t PCA_PWM_FREQ_HZ = 50U;

/** @brief Nominal internal PCA9685 oscillator frequency in Hz. */
constexpr uint32_t PCA_DEFAULT_OSC_HZ = 25000000UL;

/** @brief PCA9685 channel for top BLHeli 3D launch wheel ESC. */
constexpr uint8_t PCA_CH_ESC_TOP = 0U;

/** @brief PCA9685 channel for bottom BLHeli 3D launch wheel ESC (phase-swapped). */
constexpr uint8_t PCA_CH_ESC_BOT = 1U;

/** @brief PCA9685 channel for horizontal pan servo (0..45 deg). */
constexpr uint8_t PCA_CH_SERVO_PAN = 2U;

/** @brief PCA9685 channel for vertical tilt servo (0..42 deg). */
constexpr uint8_t PCA_CH_SERVO_TILT = 3U;

/** @brief PCA9685 channel for head rotation / spin roll servo (-90..+90 deg). */
constexpr uint8_t PCA_CH_SERVO_ROLL = 4U;

/** @brief PCA9685 channel for Hitec HS-5955TG ball feeder servo (0..180 deg). */
constexpr uint8_t PCA_CH_SERVO_FEED = 5U;

// ============================================================================
// Hard Safety Pulse Limits (Microseconds)
// ============================================================================

/** @brief Absolute hard lower clamp for any servo output pulse in us. */
constexpr uint16_t SERVO_ABS_MIN_US = 600U;

/** @brief Absolute hard upper clamp for any servo output pulse in us. */
constexpr uint16_t SERVO_ABS_MAX_US = 2400U;

/** @brief Absolute hard lower clamp for any 3D ESC output pulse in us. */
constexpr uint16_t ESC_ABS_MIN_US = 1000U;

/** @brief Absolute hard upper clamp for any 3D ESC output pulse in us. */
constexpr uint16_t ESC_ABS_MAX_US = 2000U;

/** @brief Calibrated full-reverse endpoint for BLHeli 3D ESCs in us. */
constexpr uint16_t ESC_CAL_MIN_US = 1040U;

/** @brief Calibrated full-forward endpoint for BLHeli 3D ESCs in us. */
constexpr uint16_t ESC_CAL_MAX_US = 1968U;

/** @brief Zero-thrust neutral pulse width for BLHeli 3D ESCs in us. */
constexpr uint16_t ESC_NEUTRAL_US = 1500U;

/** @brief Half-width of the BLHeli 3D neutral deadband in us (1470..1530 us). */
constexpr uint16_t ESC_DEADBAND_HALF_US = 30U;

/** @brief Minimum neutral dwell time required to arm BLHeli 3D ESCs in ms. */
constexpr uint32_t ESC_ARM_DWELL_MS = 2000U;

// ============================================================================
// Factory Calibrated Servo Defaults
// ============================================================================

/**
 * @brief Default calibrated microsecond endpoints and geometric span for a
 *        single servo axis.
 *
 * All angular bounds are stored in decidegrees (0.1 deg per LSB) to avoid
 * floating-point math in deterministic embedded paths.
 */
struct AxisDefaultConfig {
    uint8_t channel;    /**< PCA9685 channel index (0..15). */
    uint16_t minUs;     /**< Pulse width at minimum mechanical travel (us). */
    uint16_t centerUs;  /**< Pulse width at geometric neutral/center (us). */
    uint16_t maxUs;     /**< Pulse width at maximum mechanical travel (us). */
    int16_t minDeciDeg; /**< Minimum geometric angle in 0.1 deg units. */
    int16_t maxDeciDeg; /**< Maximum geometric angle in 0.1 deg units. */
};

/** @brief Default calibration for the HS-5955TG ball feeder (0.0..180.0 deg). */
constexpr AxisDefaultConfig AXIS_FEED_DEFAULT = {
    PCA_CH_SERVO_FEED, 1000U, 1500U, 2000U, 0, 1800};

/** @brief Default calibration for horizontal pan (0.0..45.0 deg, center 22.5 deg). */
constexpr AxisDefaultConfig AXIS_PAN_DEFAULT = {
    PCA_CH_SERVO_PAN, 1000U, 1475U, 1875U, 0, 450};

/** @brief Default calibration for vertical tilt (0.0..42.0 deg). */
constexpr AxisDefaultConfig AXIS_TILT_DEFAULT = {
    PCA_CH_SERVO_TILT, 1291U, 1512U, 1807U, 0, 420};

/** @brief Default calibration for head roll (-90.0..+90.0 deg, center 0.0 deg). */
constexpr AxisDefaultConfig AXIS_ROLL_DEFAULT = {
    PCA_CH_SERVO_ROLL, 1000U, 1480U, 1969U, -900, 900};

// ============================================================================
// Feeder, Optical Trigger, Stepper & UI Timing Defaults
// ============================================================================

/** @brief Default dwell at feeder Min so a loose ball seats into the cup (ms). */
constexpr uint16_t FEED_MIN_DWELL_MS = 250U;

/** @brief Default dwell at feeder Max past upper launch-tube retainer (ms). */
constexpr uint16_t FEED_MAX_DWELL_MS = 75U;

/** @brief Delay after pre-wheel IR trigger before head slew begins (ms). */
constexpr uint16_t LAUNCH_CLEARANCE_MS = 50U;

/** @brief Minimum valid IR break-beam occlusion width to reject EMI spikes (us). */
constexpr uint32_t IR_MIN_PULSE_US = 400U;

/** @brief Post-trigger optical re-arm lockout period in ms. */
constexpr uint32_t IR_LOCKOUT_MS = 150U;

/** @brief Consecutive feeder strokes without IR confirmation before jam fault. */
constexpr uint8_t JAM_MISS_THRESHOLD = 3U;

/** @brief A4988 hardware microstepping divider setting. */
constexpr uint16_t STEPPER_MICROSTEPS = 16U;

/** @brief Full steps per revolution for the agitator stepper motor. */
constexpr uint16_t STEPPER_FULL_STEPS_PER_REV = 200U;

/** @brief Minimum wake delay after asserting A4988 /EN LOW before stepping (ms). */
constexpr uint16_t STEPPER_WAKE_MS = 2U;

/** @brief Encoder button hold duration for BACK action (ms). */
constexpr uint16_t BACK_HOLD_MS = 800U;

/** @brief Encoder button hold duration for global Soft E-Stop (ms). */
constexpr uint16_t SOFT_ESTOP_HOLD_MS = 1500U;

// ============================================================================
// NVIC Interrupt Priorities (Lower Numeric Value = Higher Priority on Cortex-M4)
// ============================================================================

/** @brief NVIC priority for pre-wheel optical trigger (IRQ9). */
constexpr uint8_t IRQ_PRIO_OPTICAL = 6U;

/** @brief NVIC priority for 4 kHz FspTimer ISR (stepper + encoder sampling). */
constexpr uint8_t IRQ_PRIO_TIMER = 8U;

// ============================================================================
// Compile-Time Safety Invariants
// ============================================================================

/**
 * @brief Returns true if every element in the fixed array is pairwise unique.
 *
 * @tparam N Number of elements to inspect.
 * @param values Fixed array of unsigned byte identifiers (pins or channels).
 * @return True if no duplicates exist; false otherwise.
 */
template <std::size_t N>
constexpr bool hasUniqueValues(const uint8_t (&values)[N]) noexcept {
    for (std::size_t i = 0U; i < N; ++i) {
        for (std::size_t j = i + 1U; j < N; ++j) {
            if (values[i] == values[j]) {
                return false;
            }
        }
    }
    return true;
}

/**
 * @brief Validates that a servo axis default config stays inside hard safety limits.
 *
 * @param cfg Axis configuration to validate.
 * @return True if pulse ordering, absolute clamps, and angle span are valid.
 */
constexpr bool isAxisConfigValid(const AxisDefaultConfig& cfg) noexcept {
    return (cfg.channel < 16U) &&
           (cfg.minUs >= SERVO_ABS_MIN_US) &&
           (cfg.minUs < cfg.centerUs) &&
           (cfg.centerUs < cfg.maxUs) &&
           (cfg.maxUs <= SERVO_ABS_MAX_US) &&
           (cfg.minDeciDeg < cfg.maxDeciDeg);
}

constexpr uint8_t ALL_USED_GPIO_PINS[] = {
    PIN_EXT_ESTOP,
    PIN_PCA_OE,
    PIN_STEPPER_EN,
    PIN_STEPPER_STEP,
    PIN_STEPPER_DIR,
    PIN_IR_TRIGGER,
    PIN_ENC_A,
    PIN_ENC_B,
    PIN_ENC_SW,
    PIN_I2C_SDA,
    PIN_I2C_SCL};

constexpr uint8_t ALL_USED_PCA_CHANNELS[] = {
    PCA_CH_ESC_TOP,
    PCA_CH_ESC_BOT,
    PCA_CH_SERVO_PAN,
    PCA_CH_SERVO_TILT,
    PCA_CH_SERVO_ROLL,
    PCA_CH_SERVO_FEED};

static_assert(hasUniqueValues(ALL_USED_GPIO_PINS), "Duplicate GPIO pin assignment detected");
static_assert(hasUniqueValues(ALL_USED_PCA_CHANNELS), "Duplicate PCA9685 channel assignment detected");

static_assert(ESC_ABS_MIN_US <= ESC_CAL_MIN_US, "ESC_CAL_MIN_US below hard lower bound");
static_assert(ESC_CAL_MIN_US < (ESC_NEUTRAL_US - ESC_DEADBAND_HALF_US), "ESC reverse band invalid");
static_assert((ESC_NEUTRAL_US - ESC_DEADBAND_HALF_US) < (ESC_NEUTRAL_US + ESC_DEADBAND_HALF_US), "ESC deadband invalid");
static_assert((ESC_NEUTRAL_US + ESC_DEADBAND_HALF_US) < ESC_CAL_MAX_US, "ESC forward band invalid");
static_assert(ESC_CAL_MAX_US <= ESC_ABS_MAX_US, "ESC_CAL_MAX_US exceeds hard upper bound");

static_assert(isAxisConfigValid(AXIS_FEED_DEFAULT), "AXIS_FEED_DEFAULT failed safety validation");
static_assert(isAxisConfigValid(AXIS_PAN_DEFAULT), "AXIS_PAN_DEFAULT failed safety validation");
static_assert(isAxisConfigValid(AXIS_TILT_DEFAULT), "AXIS_TILT_DEFAULT failed safety validation");
static_assert(isAxisConfigValid(AXIS_ROLL_DEFAULT), "AXIS_ROLL_DEFAULT failed safety validation");

static_assert(IRQ_PRIO_OPTICAL < IRQ_PRIO_TIMER, "Optical IRQ must preempt timer ISR");
static_assert((FSP_TIMER_FREQ_HZ % ENCODER_DECIMATION) == 0U, "Encoder decimation must evenly divide timer rate");

} // namespace tt::board
