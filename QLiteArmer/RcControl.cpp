/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 */
#include "RcControl.h"
#include "CrossfireELRS.h"
#include "ControlSafety.h"
#include "MotorInterlock.h"
#include "hardware/sync.h"
#include "hardware/timer.h"

namespace {
CrossfireELRS crsf;
PWMDriver pwm;
MotorInterlock motorInterlock;
}

void RcControl::begin() {
    pwm.begin(PWM_PINS, 8);
    ControlSafety::begin(pwm);
    crsf.begin(PIN_CRSF_RX, PIN_CRSF_TX);
}

static void sendCrsfTelemetryStep(bool linkFresh) {
    static CrsfTxFrame frame;
    static uint8_t index = 0;
    if (index >= frame.length) {
        frame.length = index = 0;
        // At most one queue item per control pass, even when the peer flooded it.
        if (!crsfTelemetryTx.pop(frame)) return;
        if (!linkFresh || uint32_t(millis() - frame.createdMs) > 100 ||
            !frame.length || frame.length > sizeof(frame.bytes)) {
            frame.length = 0;
            return;
        }
    }
    // No other writer accesses Serial2. A writable FIFO cannot become full
    // between this check and our single-byte write. Never wait for TX space.
    for (uint8_t budget = 0; budget < 4 && index < frame.length; ++budget) {
        if (Serial2.availableForWrite() <= 0) break;
        Serial2.write(frame.bytes[index++]);
    }
}

void RcControl::update() {
    bool receivedFrame = crsf.update();
    uint32_t nowUs = time_us_32();
    if (receivedFrame) ControlSafety::noteFrame(nowUs);
    bool linkFresh;
    bool stopped = true;
    for (uint8_t i = 0; i < 8; ++i) {
        if (!(MOTOR_OUTPUT_MASK & (1u << i))) continue;
        int delta = int(pwm.mappedUs(i, crsf.getChannel(i))) - int(CH_MAP[i].failsafeUs);
        if (delta < -int(MOTOR_RELEASE_TOLERANCE_US) || delta > int(MOTOR_RELEASE_TOLERANCE_US)) stopped = false;
    }

    // One short PWM transaction prevents a delayed normal write undoing the
    // interrupt failsafe. No I/O, lock, allocation, or queue work in this section.
    uint32_t irqState = save_and_disable_interrupts();
    linkFresh = crsf.crsfLinkActive && ControlSafety::frameFresh(time_us_32());
    if (ControlSafety::consumeLinkLoss()) motorInterlock.update(millis(), false, false, MOTOR_RELEASE_HOLD_MS);
    motorInterlock.update(millis(), linkFresh, stopped, MOTOR_RELEASE_HOLD_MS);
    bool fault = ControlSafety::faulted(time_us_32());
    for (uint8_t i = 0; i < 8; ++i) {
        bool motor = MOTOR_OUTPUT_MASK & (1u << i);
        pwm.writeFromCRSF(i, crsf.getChannel(i), linkFresh && !fault &&
                          (!motor || !motorInterlock.inhibited()));
    }
    ControlSafety::completedCycle(time_us_32());
    restore_interrupts(irqState);

    static uint32_t lastSnapshotUs = 0;
    if (uint32_t(nowUs - lastSnapshotUs) >= 10000) {
        lastSnapshotUs = nowUs;
        RcSnapshot state = crsf.snapshot();
        state.linkActive = linkFresh && !fault;
        state.motorsInhibited = motorInterlock.inhibited() || fault;
        state.watchdogReset = ControlSafety::watchdogReset();
        state.alarmAvailable = ControlSafety::alarmAvailable();
        rcSnapshots.push(state); // Full queue is harmless; the RC core never waits.
    }
    if (!fault) sendCrsfTelemetryStep(linkFresh);
}

