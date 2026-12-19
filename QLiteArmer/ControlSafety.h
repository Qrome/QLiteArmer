/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "PWMDriver.h"

// All methods run on the RC core, including its independent hardware alarm IRQ.
namespace ControlSafety {
void begin(PWMDriver &pwm);
void noteFrame(uint32_t nowUs);
bool frameFresh(uint32_t nowUs);
// Caller must mask local IRQs while consuming this event and committing PWM.
bool consumeLinkLoss();
bool faulted(uint32_t nowUs);
void completedCycle(uint32_t nowUs);
bool watchdogReset();
bool alarmAvailable();
}
