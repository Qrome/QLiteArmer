/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include <stdint.h>

// MSP v1 request payloads are not used by this read-only endpoint. Consume
// them without storing any bytes; reject lengths above the supported 64 bytes.
class MspRequestParser {
public:
    bool feed(uint8_t byte, uint32_t nowMs, uint8_t &command) {
        if (_state && uint32_t(nowMs - _lastByteMs) >= 30) _state = Idle;
        _lastByteMs = nowMs;
        switch (_state) {
        case Idle: if (byte == '$') _state = Header; break;
        case Header: _state = byte == 'M' ? Direction : byte == '$' ? Header : Idle; break;
        case Direction: _state = byte == '<' ? Length : byte == '$' ? Header : Idle; break;
        case Length:
            _remaining = byte;
            _checksum = byte;
            // Also discard command and checksum, without interpreting nested headers.
            if (byte > 64) { _remaining += 2; _state = Discard; }
            else _state = Command;
            break;
        case Command:
            _command = byte; _checksum ^= byte;
            _state = _remaining ? Payload : Checksum;
            break;
        case Payload:
            _checksum ^= byte;
            if (!--_remaining) _state = Checksum;
            break;
        case Checksum:
            _state = Idle;
            if (byte == _checksum) { command = _command; return true; }
            break;
        case Discard: if (!--_remaining) _state = Idle; break;
        }
        return false;
    }
    void reset() { _state = Idle; }
private:
    enum : uint8_t { Idle, Header, Direction, Length, Command, Payload, Checksum, Discard };
    uint8_t _state = Idle, _checksum = 0, _command = 0;
    uint16_t _remaining = 0;
    uint32_t _lastByteMs = 0;
};
