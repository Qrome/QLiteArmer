/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 */
#include "ControlSafety.h"
#include "hardware/irq.h"
#include "hardware/timer.h"
#include "hardware/watchdog.h"
#include "hardware/structs/timer.h"

namespace {
PWMDriver *outputs;
volatile uint32_t lastCycleUs, lastFrameUs;
volatile bool haveFrame = false, stalled = false;
volatile bool linkLost = false;
bool resetByWatchdog = false;
int alarmNumber = -1;

// Use an exclusively claimed alarm with a direct handler. Unlike the SDK alarm
// pool handler, this path never acquires a timer spinlock held by another core.
void __not_in_flash_func(controlAlarmIRQ)() {
    timer_hw->intr = 1u << alarmNumber;
    uint32_t nowUs = timer_hw->timerawl;
    if (uint32_t(nowUs - lastCycleUs) >= RC_STALL_TIMEOUT_US) stalled = true;
    bool expiredFrame = haveFrame && uint32_t(nowUs - lastFrameUs) >= RC_FRAME_TIMEOUT_MS * 1000;
    if (expiredFrame) linkLost = true;
    if (stalled || !haveFrame || expiredFrame) {
        outputs->forceFailsafeFromISR();
    }
    // Relative to the current counter; unsigned wrap is intentional.
    timer_hw->alarm[alarmNumber] = timer_hw->timerawl + RC_GUARD_INTERVAL_US;
    // NEVER service the watchdog from this IRQ.
}
}

void ControlSafety::begin(PWMDriver &pwm) {
    outputs = &pwm;
    resetByWatchdog = watchdog_caused_reboot();
    lastCycleUs = time_us_32();
    haveFrame = stalled = linkLost = false;
    // Still fires if IRQs are disabled or the RC core blocks in a library call.
    watchdog_enable(RC_WATCHDOG_TIMEOUT_MS, false);
    alarmNumber = hardware_alarm_claim_unused(false);
    if (alarmNumber < 0) { stalled = true; return; } // Fail closed; do not feed WDT.
    uint irq = timer_hardware_alarm_get_irq_num(timer_hw, alarmNumber);
    irq_set_exclusive_handler(irq, controlAlarmIRQ);
    irq_set_priority(irq, 0x40); // Above normal UART/USB IRQ priority.
    timer_hw->intr = 1u << alarmNumber;
    hw_set_bits(&timer_hw->inte, 1u << alarmNumber);
    irq_set_enabled(irq, true);
    timer_hw->alarm[alarmNumber] = timer_hw->timerawl + RC_GUARD_INTERVAL_US;
}

void ControlSafety::noteFrame(uint32_t nowUs) {
    // Detect the gap even when a new frame arrives just before the alarm runs.
    if (haveFrame && uint32_t(nowUs - lastFrameUs) >= RC_FRAME_TIMEOUT_MS * 1000) linkLost = true;
    lastFrameUs = nowUs;
    haveFrame = true;
}
bool ControlSafety::frameFresh(uint32_t nowUs) {
    return haveFrame && uint32_t(nowUs - lastFrameUs) < RC_FRAME_TIMEOUT_MS * 1000;
}
bool ControlSafety::consumeLinkLoss() {
    bool result = linkLost;
    linkLost = false;
    return result;
}
bool ControlSafety::faulted(uint32_t nowUs) {
    // Detect a long gap even if the IRQ was delayed and the loop just resumed.
    if (uint32_t(nowUs - lastCycleUs) >= RC_STALL_TIMEOUT_US) stalled = true;
    return stalled;
}
void ControlSafety::completedCycle(uint32_t nowUs) {
    // Do not hide a stall that occurred inside the PWM transaction with IRQs
    // masked. Check completion time as well as the pre-commit timestamp.
    if (uint32_t(nowUs - lastCycleUs) >= RC_STALL_TIMEOUT_US) stalled = true;
    if (stalled) {
        outputs->forceFailsafeFromISR();
        return; // Latched until the watchdog resets us.
    }
    lastCycleUs = nowUs;
    watchdog_update();
}
bool ControlSafety::watchdogReset() { return resetByWatchdog; }
bool ControlSafety::alarmAvailable() { return alarmNumber >= 0; }
