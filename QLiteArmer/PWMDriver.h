/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 * See LICENSE in the project root for the full license text.
 */

#pragma once
#include <Arduino.h>
#include "config.h"

class PWMDriver {
public:
    // Starts every output at its configured failsafe, including smoothing.
    void begin(const uint8_t* pins, uint8_t count);
    void writeUs(uint8_t ch, uint16_t us);
    // RcControl supplies link/interlock permission independently per channel.
    void writeFromCRSF(uint8_t ch, uint16_t raw, bool activeLink);
    uint16_t mappedUs(uint8_t ch, uint16_t raw) { return crsfToUs(ch, raw); }
    // IRQ-safe, integer-only register writes. Caller excludes concurrent writes.
    void forceFailsafeFromISR();

private:
    uint8_t outputPins[8] = {0};
    uint8_t outputCount = 0;
    float smoothedUs[8] = {0};
    uint16_t crsfToUs(uint8_t ch, uint16_t raw);
    uint16_t applySmoothing(uint8_t ch, uint16_t targetUs);
};
