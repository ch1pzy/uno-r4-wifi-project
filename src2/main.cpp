/**
 * @file main.cpp
 * @brief Arduino UNO R4 WiFi composition root for the zero-heap Table Tennis Robot firmware.
 *
 * Instantiates static HAL adapters and wires them into the portable `tt::RobotApp`
 * state machine with deterministic ISR queues, hardware watchdog gating, and
 * structured `[TAG]` Serial logging.
 */

#include <Arduino.h>
#include <Wire.h>

#include <cstdint>
#include <cstdio>
#include <string_view>

#include "board_config.h"
#include "config_schema.h"
#include "hal/data_flash_store.h"
#include "hal/fsp_timer_service.h"
#include "hal/i2c_bus_guard.h"
#include "hal/optical_irq.h"
#include "hal/pca9685_driver.h"
#include "hal/pcf8574_lcd.h"
#include "hal/safety_wdt.h"
#include "hal/serial_cli.h"
#include "optical_filter.h"
#include "robot_app.h"
#include "tt_types.h"

namespace {

// Static zero-heap subsystem instances.
tt::hal::I2cBusGuard g_i2cBus{Wire};
tt::hal::Pca9685Driver g_pca{g_i2cBus};
tt::hal::Pcf8574Lcd g_lcd{g_i2cBus};
tt::hal::DataFlashStore g_flash{};
tt::hal::FspTimerService g_timer{};
tt::hal::OpticalIrq g_optical{};
tt::hal::SafetyWdt g_safetyWdt{};
tt::hal::SerialCli g_cli{Serial};
tt::RobotApp g_app{};

// Loop timing telemetry (reset periodically so spikes remain visible).
uint32_t g_minLoopUs = 0xFFFFFFFFUL;
uint32_t g_maxLoopUs = 0U;
uint32_t g_lastTimingResetMs = 0U;
constexpr uint32_t TIMING_WINDOW_MS = 5000U;

void buildAppHal(tt::RobotApp::AppHal& outHal) noexcept {
    outHal.safety = &g_safetyWdt.getSupervisor();
    outHal.pwm = &g_pca;
    outHal.stepper = &g_timer;
    outHal.storage = &g_flash;
    outHal.display = &g_lcd;
}

void logFormatted(std::string_view tag, const char* msg) noexcept {
    g_cli.logLine(tag, std::string_view(msg));
}

void logDiagnostics(int16_t topic) noexcept {
    char buf[96]{};
    switch (topic) {
        case 0: // mem
            std::snprintf(
                buf,
                sizeof(buf),
                "app=%uB cmdDrop=%lu encDrop=%lu logDrop=%lu",
                static_cast<unsigned int>(sizeof(g_app)),
                static_cast<unsigned long>(g_app.getCommandBus().getDroppedCount()),
                static_cast<unsigned long>(g_timer.getDroppedInputCount()),
                static_cast<unsigned long>(g_cli.getDroppedLogBytes()));
            logFormatted("DIAG", buf);
            break;
        case 1: // timing
            std::snprintf(
                buf,
                sizeof(buf),
                "loop=%lu-%luus hb=%lu steps=%lu",
                static_cast<unsigned long>((g_minLoopUs == 0xFFFFFFFFUL) ? 0UL : g_minLoopUs),
                static_cast<unsigned long>(g_maxLoopUs),
                static_cast<unsigned long>(g_timer.getHeartbeatCount()),
                static_cast<unsigned long>(g_timer.getTotalSteps()));
            logFormatted("DIAG", buf);
            break;
        case 2: // i2c
            std::snprintf(
                buf,
                sizeof(buf),
                "err=%lu rec=%lu fault=%u glitch=%lu lock=%lu",
                static_cast<unsigned long>(g_i2cBus.getTotalErrors()),
                static_cast<unsigned long>(g_i2cBus.getRecoveryCount()),
                g_i2cBus.isBusFaulted() ? 1U : 0U,
                static_cast<unsigned long>(g_optical.getGlitchRejectedCount()),
                static_cast<unsigned long>(g_optical.getLockoutRejectedCount()));
            logFormatted("DIAG", buf);
            break;
        case 3: // cal
        default:
            g_cli.logCalibrationSummary(g_app.getCalibration());
            break;
    }
}

} // namespace

void setup() {
    g_cli.begin(tt::board::SERIAL_BAUD);

    // 1. Assert /OE and /EN HIGH immediately, classify reset cause, and arm WDT.
    const bool wdtOk = g_safetyWdt.begin(tt::board::ENABLE_EXT_ESTOP_PIN);

    // 2. Initialize guarded shared 100 kHz I2C bus, PCA9685, and 16x2 LCD.
    (void)g_i2cBus.begin();
    const tt::ErrorCode pcaErr = g_pca.begin(tt::board::PCA_DEFAULT_OSC_HZ, tt::board::PCA_PWM_FREQ_HZ);
    g_safetyWdt.kickBootWatchdog();
    const tt::ErrorCode lcdErr = g_lcd.begin();
    g_safetyWdt.kickBootWatchdog();

    // 3. Start deterministic 4 kHz FspTimer (A4988 STEP + 1 kHz encoder polling).
    const bool timerOk = g_timer.begin();

    // 4. Load calibration, configure actuators, park safe defaults, render LCD.
    tt::RobotApp::AppHal hal{};
    buildAppHal(hal);
    const tt::ErrorCode appErr = g_app.initialize(millis(), hal);

    // 5. Apply calibrated PCA9685 oscillator trim if it differs from nominal 25 MHz.
    const tt::CalibrationRecord& cal = g_app.getCalibration();
    if ((pcaErr == tt::ErrorCode::Ok) && (cal.pcaOscFreqHz != tt::board::PCA_DEFAULT_OSC_HZ)) {
        (void)g_pca.setOutputEnabled(false);
        (void)g_pca.setOscFreqHz(cal.pcaOscFreqHz);
        if (g_safetyWdt.getSupervisor().isSafeToEnableOutputs()) {
            (void)g_pca.setOutputEnabled(true);
        }
    }

    // 6. Start pre-wheel IR break-beam external interrupt (IRQ9, NVIC prio 6).
    tt::OpticalTriggerFilter::Config irCfg{};
    irCfg.isActiveLow = (cal.sensorFlags & tt::SENSOR_FLAG_IR_ACTIVE_LOW) != 0U;
    irCfg.minPulseUs = tt::board::IR_MIN_PULSE_US;
    irCfg.lockoutMs = tt::board::IR_LOCKOUT_MS;
    irCfg.stuckTimeoutMs = 2000U;
    const bool irOk = g_optical.begin(irCfg);

    if (pcaErr != tt::ErrorCode::Ok) {
        g_safetyWdt.getSupervisor().raiseFault(tt::FaultCode::I2cBusError);
        g_safetyWdt.applyHardwareKill();
    }

    char bootMsg[96]{};
    std::snprintf(
        bootMsg,
        sizeof(bootMsg),
        "state=%u fault=%u seq=%lu def=%u wdt=%u tmr=%u pca=%u lcd=%u ir=%u bor=%u",
        static_cast<unsigned int>(g_safetyWdt.getSupervisor().getState()),
        static_cast<unsigned int>(g_safetyWdt.getSupervisor().getFault()),
        static_cast<unsigned long>(g_app.getConfigStore().getActiveSequence()),
        (appErr == tt::ErrorCode::StorageCorrupt) ? 1U : 0U,
        wdtOk ? 1U : 0U,
        timerOk ? 1U : 0U,
        (pcaErr == tt::ErrorCode::Ok) ? 1U : 0U,
        (lcdErr == tt::ErrorCode::Ok) ? 1U : 0U,
        irOk ? 1U : 0U,
        g_safetyWdt.wasBrownoutReset() ? 1U : 0U);
    logFormatted("BOOT", bootMsg);

    g_lastTimingResetMs = millis();
}

void loop() {
    const uint32_t loopStartUs = micros();
    const uint32_t nowMs = millis();

    tt::RobotApp::AppHal hal{};
    buildAppHal(hal);

    // 1. Drain debounced rotary encoder / push-button events from 1 kHz sampler ISR.
    tt::InputEvent inputEv{};
    while (g_timer.pollInputEvent(inputEv)) {
        g_app.onInputEvent(inputEv, nowMs, hal);
    }

    // 2. Drain pre-wheel optical IR shot confirmations from IRQ9.
    tt::OpticalShotEvent shotEv{};
    bool hasOpticalTrigger = false;
    while (g_optical.pollShotEvent(shotEv)) {
        hasOpticalTrigger = true;
    }

    // 3. Poll non-blocking 115200-baud Serial CLI & flush bounded TX log slice.
    g_cli.poll(nowMs, g_app.getCommandBus());

    // 4. Push live bus/timing stats into RobotApp and execute one cooperative tick.
    const uint32_t displayMinUs = (g_minLoopUs == 0xFFFFFFFFUL) ? 0UL : g_minLoopUs;
    g_app.setI2cStats(g_i2cBus.getTotalErrors(), g_i2cBus.getRecoveryCount());
    g_app.setTimingStats(displayMinUs, g_maxLoopUs);
    g_app.tick(
        nowMs,
        hasOpticalTrigger,
        g_safetyWdt.isExtEStopActive(),
        g_optical.isBeamStuck(nowMs),
        hal);

    // 5. Service any pending CLI or LCD diagnostic print request.
    int16_t diagTopic = 0;
    if (g_app.consumeDiagnosticRequest(diagTopic)) {
        logDiagnostics(diagTopic);
    }

    // 6. Enforce hardware /OE enable gate and refresh RA4M1 WDT on ISR heartbeat.
    g_safetyWdt.setOutputsRequested(
        g_pca.isInitialized() && g_safetyWdt.getSupervisor().isSafeToEnableOutputs());
    g_safetyWdt.service(g_timer.getHeartbeatCount());

    // 7. Update superloop execution timing telemetry.
    const uint32_t loopUs = static_cast<uint32_t>(micros() - loopStartUs);
    if (loopUs < g_minLoopUs) {
        g_minLoopUs = loopUs;
    }
    if (loopUs > g_maxLoopUs) {
        g_maxLoopUs = loopUs;
    }
    if (static_cast<uint32_t>(nowMs - g_lastTimingResetMs) >= TIMING_WINDOW_MS) {
        g_minLoopUs = loopUs;
        g_maxLoopUs = loopUs;
        g_lastTimingResetMs = nowMs;
    }
}
