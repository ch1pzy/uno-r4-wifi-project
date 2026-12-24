/**
 * @file optical_irq.cpp
 * @brief Implementation of the Renesas RA4M1 R_ICU optical break-beam driver.
 */

#include "optical_irq.h"

#include "board_config.h"
#include "critical_section.h"

namespace tt::hal {

namespace {

int16_t resolveIrqChannel(uint8_t arduinoPin) noexcept {
    if (arduinoPin >= static_cast<uint8_t>(PINS_COUNT)) {
        return -1;
    }
    const auto cfgList = getPinCfgs(arduinoPin, PIN_CFG_REQ_INTERRUPT);
    if (cfgList[0] == 0U) {
        return -1;
    }
    return static_cast<int16_t>(GET_CHANNEL(cfgList[0]));
}

} // namespace

OpticalIrq::OpticalIrq() noexcept {
    irqCfg_.irq = FSP_INVALID_VECTOR;
}

OpticalIrq::~OpticalIrq() {
    end();
}

bool OpticalIrq::begin(const OpticalTriggerFilter::Config& cfg) noexcept {
    if (isStarted_) {
        return true;
    }

    pinMode(board::PIN_IR_TRIGGER, INPUT_PULLUP);
    if (!resolveArduinoPin(board::PIN_IR_TRIGGER, irPin_)) {
        return false;
    }

    const int16_t channel = resolveIrqChannel(board::PIN_IR_TRIGGER);
    if (channel < 0) {
        return false;
    }

    filter_.configure(cfg);
    filter_.reset(readInput(irPin_));
    shotQueue_.reset();

    irqCfg_.channel = static_cast<uint8_t>(channel);
    irqCfg_.trigger = EXTERNAL_IRQ_TRIG_BOTH_EDGE;
    irqCfg_.filter_enable = true;
    irqCfg_.pclk_div = EXTERNAL_IRQ_PCLK_DIV_BY_64;
    irqCfg_.p_callback = &OpticalIrq::irqCallback;
    irqCfg_.p_context = this;
    irqCfg_.p_extend = nullptr;
    irqCfg_.irq = FSP_INVALID_VECTOR;

    if (!IRQManager::getInstance().addPeripheral(IRQ_EXTERNAL_PIN, &irqCfg_)) {
        return false;
    }

    // IRQManager forces EXTERNAL_PIN_PRIORITY; override to locked optical priority
    // before opening the ICU hardware interrupt.
    irqCfg_.ipl = board::IRQ_PRIO_OPTICAL;

    const bsp_io_port_pin_t ioPin = g_pin_cfg[board::PIN_IR_TRIGGER].pin;
    const fsp_err_t pinErr = R_IOPORT_PinCfg(
        &g_ioport_ctrl,
        ioPin,
        static_cast<uint32_t>(IOPORT_CFG_IRQ_ENABLE |
                              IOPORT_CFG_PORT_DIRECTION_INPUT |
                              IOPORT_CFG_PULLUP_ENABLE));
    if (pinErr != FSP_SUCCESS) {
        return false;
    }

    if (R_ICU_ExternalIrqOpen(&irqCtrl_, &irqCfg_) != FSP_SUCCESS) {
        return false;
    }
    if (R_ICU_ExternalIrqEnable(&irqCtrl_) != FSP_SUCCESS) {
        (void)R_ICU_ExternalIrqClose(&irqCtrl_);
        return false;
    }

    isStarted_ = true;
    return true;
}

void OpticalIrq::end() noexcept {
    if (!isStarted_) {
        return;
    }
    (void)R_ICU_ExternalIrqDisable(&irqCtrl_);
    (void)R_ICU_ExternalIrqClose(&irqCtrl_);
    isStarted_ = false;
}

bool OpticalIrq::pollShotEvent(OpticalShotEvent& outEvent) noexcept {
    return shotQueue_.pop(outEvent);
}

bool OpticalIrq::isBeamOccluded() const noexcept {
    CriticalSection lock;
    return filter_.isOccluded();
}

bool OpticalIrq::isBeamStuck(uint32_t nowMillis) const noexcept {
    CriticalSection lock;
    return filter_.isBeamStuck(nowMillis);
}

uint32_t OpticalIrq::getGlitchRejectedCount() const noexcept {
    CriticalSection lock;
    return filter_.getGlitchRejectedCount();
}

uint32_t OpticalIrq::getLockoutRejectedCount() const noexcept {
    CriticalSection lock;
    return filter_.getLockoutRejectedCount();
}

void OpticalIrq::irqCallback(external_irq_callback_args_t* args) {
    if ((args == nullptr) || (args->p_context == nullptr)) {
        return;
    }
    OpticalIrq* self = static_cast<OpticalIrq*>(const_cast<void*>(args->p_context));
    R_BSP_IrqClearPending(self->irqCfg_.irq);
    self->handleEdge();
}

void OpticalIrq::handleEdge() noexcept {
    const bool isPinHigh = readInput(irPin_);
    filter_.onEdge(isPinHigh, micros(), millis(), shotQueue_);
}

} // namespace tt::hal
