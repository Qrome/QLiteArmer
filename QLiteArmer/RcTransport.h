/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <stdint.h>

// One producer and one consumer per queue. No locks, allocation, or retries.
// Never overwrite a slot until the consumer releases it. A stopped peer can
// only cause drops, never block RC. Acquire/release also order the payload copy.
template<typename T, unsigned N = 4> class SpscQueue {
public:
    bool push(const T &value) {
        uint32_t head = __atomic_load_n(&_head, __ATOMIC_RELAXED);
        uint32_t next = (head + 1) % N;
        if (next == __atomic_load_n(&_tail, __ATOMIC_ACQUIRE)) return false;
        _slots[head] = value;
        __atomic_store_n(&_head, next, __ATOMIC_RELEASE);
        return true;
    }
    bool pop(T &value) {
        uint32_t tail = __atomic_load_n(&_tail, __ATOMIC_RELAXED);
        if (tail == __atomic_load_n(&_head, __ATOMIC_ACQUIRE)) return false;
        value = _slots[tail];
        __atomic_store_n(&_tail, (tail + 1) % N, __ATOMIC_RELEASE);
        return true;
    }
private:
    static_assert(N >= 2, "Queue must have at least two slots");
    T _slots[N] = {};
    alignas(4) uint32_t _head = 0, _tail = 0;
};

struct RcSnapshot {
    uint16_t channels[16] = {};
    uint32_t lastFrameMs = 0;
    uint8_t linkQuality = 0;
    bool linkActive = false;
    bool motorsInhibited = true;
    bool watchdogReset = false;
    bool alarmAvailable = false;
};
struct CrsfTxFrame {
    uint32_t createdMs = 0;
    uint8_t length = 0;
    uint8_t bytes[64] = {};
};
extern SpscQueue<RcSnapshot> rcSnapshots;       // RC -> OSD
extern SpscQueue<CrsfTxFrame> crsfTelemetryTx;  // sensors -> RC UART owner
