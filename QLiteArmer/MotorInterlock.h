/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <stdint.h>

// Live servos can recover immediately. Motor channels must first be held at
// their configured stopped-throttle position for the release interval.
class MotorInterlock {
public:
    void update(uint32_t nowMs, bool linkFresh, bool allMotorsStopped, uint32_t holdMs) {
        if (!linkFresh) { _inhibited = true; _holding = false; return; }
        if (!_inhibited) return;
        if (!allMotorsStopped) { _holding = false; return; }
        if (!_holding) { _holding = true; _sinceMs = nowMs; }
        if (uint32_t(nowMs - _sinceMs) >= holdMs) _inhibited = false;
    }
    bool inhibited() const { return _inhibited; }
private:
    bool _inhibited = true, _holding = false;
    uint32_t _sinceMs = 0;
};
