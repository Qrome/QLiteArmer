/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 * See LICENSE in the project root for the full license text.
 */

#include "GPS.h"
#include "config.h"
#include <string.h>

namespace {
// Scan the desired operating baud first, then common factory defaults.
const uint32_t BAUDS[] = {115200, 9600, 38400, 57600, 19200, 230400, 4800};
constexpr uint32_t SCAN_MS = 2200, ACK_MS = 700, LOST_MS = 5000;
constexpr uint32_t OBSERVE_MS = 4000;
uint32_t u32(const uint8_t *p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
           (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
void put32(uint8_t *p, uint32_t v) {
    for (uint8_t i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i));
}
}

void GPS::openBaud(uint32_t baud) {
    if (_baud) _port->end();
    _port->begin(baud);
    _baud = baud;
    _nmeaPos = _ubxState = 0;
    _seenTraffic = _versionSeen = _pollSent = false;
    _stateMs = millis();
}

void GPS::startConnection() {
    if (!_port) return;
    _scanIndex = 0;
    _modern = false;
    _measuredHz = 0;
    _haveEpoch = false;
    _epochSource = 0;
    _epochCount = 0;
    _healthy = _hasFix = _havePosition = false;
    _satCount = 0;
    _connection = ConnectionState::Scan;
    openBaud(BAUDS[_scanIndex]);
    Serial.println("[GPS] Background discovery started");
}

// Retained for callers of the old API; the main sketch uses startConnection().
bool GPS::autodetectBaud(const uint32_t *bauds, size_t count, uint32_t timeout) {
    if (!_port || !bauds || !count) return false;
    _connection = ConnectionState::Stopped;
    for (size_t i = 0; i < count; ++i) {
        openBaud(bauds[i]);
        uint32_t started = millis();
        while (millis() - started < (timeout < SCAN_MS ? SCAN_MS : timeout)) {
            update();
            if (_seenTraffic) {
                _connection = ConnectionState::Identify;
                _stateMs = millis();
                sendUbx(0x0a, 0x04, nullptr, 0);
                return true;
            }
            delay(1);
        }
    }
    startConnection();
    return false;
}

void GPS::scanNext() {
    _scanIndex = (_scanIndex + 1) % (sizeof(BAUDS) / sizeof(BAUDS[0]));
    if (!_scanIndex) Serial.println("[GPS] Still searching; check GPS power and TX/RX wiring");
    openBaud(BAUDS[_scanIndex]);
}

void GPS::markTraffic() {
    _seenTraffic = true;
    _lastTrafficMs = millis();
    _healthy = true;
}

void GPS::recordEpoch(uint32_t epoch, uint8_t source) {
    // GGA and PVT may describe the same solution. Measure one stream only.
    if (source == 2 && _epochSource == 1 && millis() - _lastGgaMs < 1500) return;
    if (!_haveEpoch || _epochSource != source || _epoch != epoch) {
        ++_epochCount;
        _epoch = epoch;
        _epochSource = source;
        _haveEpoch = true;
    }
}

void GPS::update() {
    if (!_port) return;
    // Bound work per call even when a noisy receiver floods the serial port.
    uint16_t budget = 1024;
    while (budget-- && _port->available()) processByte(char(_port->read()));
    if (_havePosition && millis() - _lastPositionMs > LOST_MS) {
        _hasFix = false;
        _havePosition = false;
    }
    if (_seenTraffic && millis() - _lastTrafficMs > LOST_MS) _healthy = false;
    connectionUpdate();
}

void GPS::sendUbx(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
    // Keep commands small; no waits for receiver replies occur in this method.
    uint8_t packet[80];
    if (!_port || len > sizeof(packet) - 8) return;
    packet[0] = 0xb5; packet[1] = 0x62;
    packet[2] = cls; packet[3] = id;
    packet[4] = uint8_t(len); packet[5] = uint8_t(len >> 8);
    if (len) memcpy(packet + 6, payload, len);
    uint8_t a = 0, b = 0;
    for (uint16_t i = 2; i < len + 6; ++i) { a += packet[i]; b += a; }
    packet[len + 6] = a; packet[len + 7] = b;
    _port->write(packet, len + 8);
}

void GPS::sendConfig(uint8_t id, const uint8_t *payload, uint16_t len) {
    _ack = 0;
    _expectedAckId = id;
    _waiting = true;
    _stateMs = millis();
    sendUbx(0x06, id, payload, len);
}

void GPS::sendValue(uint32_t key, uint32_t value, uint8_t size) {
    // CFG-VALSET: version 0, RAM layer only, no transaction. Never save to BBR/flash.
    uint8_t payload[12] = {0, 1, 0, 0};
    put32(payload + 4, key);
    put32(payload + 8, value);
    sendConfig(0x8a, payload, 8 + size);
}

void GPS::sendRate(uint8_t hz) {
    _targetHz = hz;
    uint16_t period = 1000 / hz;
    if (_modern) {
        uint8_t payload[16] = {0, 1, 0, 0};
        put32(payload + 4, 0x30210001); // CFG-RATE-MEAS (U2)
        payload[8] = uint8_t(period); payload[9] = uint8_t(period >> 8);
        put32(payload + 10, 0x30210002); // CFG-RATE-NAV (U2)
        payload[14] = 1;
        sendConfig(0x8a, payload, sizeof(payload));
    } else {
        // Legacy CFG-RATE: measurement period, nav ratio 1, GPS time reference.
        uint8_t payload[6] = {uint8_t(period), uint8_t(period >> 8), 1, 0, 1, 0};
        sendConfig(0x08, payload, sizeof(payload));
    }
    _connection = ConnectionState::Rate;
}

void GPS::beginObservation() {
    _waiting = false;
    _connection = ConnectionState::Observe;
    // Discard buffered output and allow rate changes to settle before measuring.
    _stateMs = millis();
    _observeCount = _epochCount;
    _step = 0;
}

void GPS::reportConnection() {
    Serial.print("[GPS] Connected: "); Serial.print(_baud);
    Serial.print(" baud, measured position output "); Serial.print(_measuredHz, 1);
    Serial.println(" Hz (settings are temporary)");
    if (_measuredHz < 4.0f) Serial.println("[GPS] Below 5 Hz; retaining available receiver output");
    _connection = ConnectionState::Running;
    _waiting = false;
}

void GPS::connectionUpdate() {
    const uint32_t elapsed = millis() - _stateMs;
    switch (_connection) {
    case ConnectionState::Stopped: return;
    case ConnectionState::Scan:
        if (_seenTraffic) {
            Serial.print("[GPS] Detected traffic at "); Serial.println(_baud);
            _connection = ConnectionState::Identify;
            _stateMs = millis();
            sendUbx(0x0a, 0x04, nullptr, 0); // MON-VER works without a satellite fix.
        } else if (elapsed >= SCAN_MS) {
            scanNext();
        } else if (!_pollSent && elapsed >= 250) {
            _pollSent = true;
            sendUbx(0x0a, 0x04, nullptr, 0); // Also discovers UBX-only receivers.
        }
        return;
    case ConnectionState::Identify:
        if (_versionSeen) {
            Serial.println("[GPS] u-blox identified; probing RAM configuration support");
            // Harmless capability probe: ensure NMEA output is enabled on UART1.
            sendValue(0x10740002, 1, 1);
            _connection = ConnectionState::Probe;
        } else if (elapsed >= 1500) {
            Serial.println("[GPS] No u-blox identification; retaining existing settings");
            _targetHz = 0;
            beginObservation();
        }
        return;
    case ConnectionState::Probe:
        if (!_ack && elapsed < ACK_MS) return;
        _modern = (_ack == 1);
        Serial.println(_modern ? "[GPS] Using CFG-VALSET (RAM only)" : "[GPS] Using legacy UBX configuration (no save)");
        _essentialOK = true;
        if (_baud == 115200 || _skipBaudChange) {
            _waiting = false; _step = 0;
            _connection = ConnectionState::Messages;
        } else {
            if (_modern) sendValue(0x40520001, 115200, 4);
            else {
                // UART1, 8N1, UBX+NMEA input/output. No CFG-CFG save is sent.
                uint8_t payload[20] = {1, 0, 0, 0, 0xd0, 0x08, 0, 0};
                put32(payload + 8, 115200);
                payload[12] = 3; payload[14] = 3;
                sendConfig(0x00, payload, sizeof(payload));
            }
            _connection = ConnectionState::BaudWait;
        }
        return;
    case ConnectionState::BaudWait:
        // An ACK can arrive at either baud. Verify the new baud by fresh traffic.
        if (elapsed < 150) return;
        openBaud(115200);
        sendUbx(0x0a, 0x04, nullptr, 0);
        _waiting = false;
        _connection = ConnectionState::BaudVerify;
        return;
    case ConnectionState::BaudVerify:
        if (_seenTraffic) {
            Serial.println("[GPS] 115200 baud verified");
            _step = 0; _waiting = false;
            _connection = ConnectionState::Messages;
        } else if (elapsed >= SCAN_MS) {
            // Rediscover the receiver without repeatedly attempting a rejected baud.
            Serial.println("[GPS] Baud switch not verified; searching again");
            _skipBaudChange = true;
            startConnection();
        }
        return;
    case ConnectionState::Messages: {
        if (_waiting) {
            if (!_ack && elapsed < ACK_MS) return;
            if (_ack != 1) {
                Serial.print("[GPS] Message configuration not acknowledged, step "); Serial.println(_step);
                if (_step <= 2) _essentialOK = false;
            }
            _waiting = false;
        }
        // Required messages first. Disable extras only if both were acknowledged.
        if (_step >= 7 || (_step >= 2 && !_essentialOK)) {
            if (!_essentialOK) {
                Serial.println("[GPS] Required messages not confirmed; retaining existing update rate");
                _targetHz = 0;
                beginObservation();
                return;
            }
            // At a retained low baud, keep two NMEA streams within the link budget.
            sendRate(_baud >= 38400 ? GPS_TARGET_RATE_HZ : _baud >= 9600 ? 5 : 1);
            return;
        }
        const uint32_t modernKeys[] = {0x209100bb, 0x209100ac, 0x209100c5,
            0x209100c0, 0x209100b1, 0x209100ca, 0x209100d4};
        const uint8_t legacyIds[] = {0x00, 0x04, 0x03, 0x02, 0x05, 0x01, 0x07};
        uint8_t rate = _step < 2 ? 1 : 0;
        if (_modern) sendValue(modernKeys[_step], rate, 1);
        else {
            // Three-byte CFG-MSG affects only the port receiving the command.
            uint8_t payload[3] = {0xf0, legacyIds[_step], rate};
            sendConfig(0x01, payload, sizeof(payload));
        }
        ++_step;
        return;
    }
    case ConnectionState::Rate:
        if (!_ack && elapsed < ACK_MS) return;
        if (_ack != 1) {
            Serial.print("[GPS] Rate request not acknowledged: "); Serial.println(_targetHz);
            if (_targetHz == 10) {
                Serial.println("[GPS] Falling back to 5 Hz");
                sendRate(5);
                return;
            }
        }
        beginObservation();
        return;
    case ConnectionState::Observe:
        if (!_healthy) {
            Serial.println("[GPS] Connection lost during verification; restarting discovery");
            startConnection();
            return;
        }
        if (_step == 2) {
            // Some receivers omit UTC before acquisition. Do not mistake that for
            // a failed rate configuration; wait for measurable position epochs.
            if (_epochCount != _observeCount) {
                _step = 1; _observeCount = _epochCount; _stateMs = millis();
            }
            return;
        }
        if (!_step) {
            if (elapsed < 1000) return;
            _step = 1; _observeCount = _epochCount; _stateMs = millis();
            return;
        }
        if (elapsed < OBSERVE_MS) return;
        if (_epochCount == _observeCount && _targetHz) {
            Serial.println("[GPS] Waiting for position timestamps to verify update rate");
            _step = 2;
            return;
        }
        _measuredHz = (_epochCount - _observeCount) * 1000.0f / elapsed;
        // Allow modest arrival jitter/count-window error, but reject rates
        // substantially below the requested 10 Hz (including clamped 5 Hz).
        if (_targetHz == 10 && _measuredHz < 9.0f) {
            Serial.println("[GPS] 10 Hz not achieved; requesting 5 Hz");
            sendRate(5);
            return;
        }
        reportConnection();
        return;
    case ConnectionState::Running:
        if (!_healthy) {
            Serial.println("[GPS] Connection lost; restarting discovery");
            _skipBaudChange = false;
            startConnection();
        }
        return;
    }
}

// Compatibility entry point; configuration now follows capability discovery.
void GPS::configureM10_VALSET() { startConnection(); }

void GPS::processByte(char input) {
    uint8_t c = uint8_t(input);
    // A truncated binary packet must not swallow subsequent NMEA indefinitely.
    if (_ubxState && millis() - _ubxByteMs > 300) _ubxState = 0;
    _ubxByteMs = millis();
    if (!_ubxState) {
        if (c == 0xb5) { _ubxState = 1; _nmeaPos = 0; }
        else processNmeaByte(input);
        return;
    }
    if (_ubxState == 1) {
        if (c == 0x62) { _ubxState = 2; _ckA = _ckB = 0; }
        else { _ubxState = c == 0xb5 ? 1 : 0; if (!_ubxState) processNmeaByte(input); }
        return;
    }
    if (_ubxState <= 6) { _ckA += c; _ckB += _ckA; }
    switch (_ubxState) {
    case 2: _ubxClass = c; _ubxState = 3; break;
    case 3: _ubxId = c; _ubxState = 4; break;
    case 4: _ubxLength = c; _ubxState = 5; break;
    case 5:
        _ubxLength |= uint16_t(c) << 8; _ubxPos = 0;
        if (_ubxLength > 4096) _ubxState = 0;
        else _ubxState = _ubxLength ? 6 : 7;
        break;
    case 6:
        if (_ubxPos < sizeof(_ubxPayload)) _ubxPayload[_ubxPos] = c;
        if (++_ubxPos >= _ubxLength) _ubxState = 7;
        break;
    case 7: _receivedCkA = c; _ubxState = 8; break;
    case 8:
        if (_receivedCkA == _ckA && c == _ckB) { markTraffic(); processUbx(); }
        _ubxState = 0;
        break;
    }
}

void GPS::processUbx() {
    if (_ubxClass == 0x05 && _ubxLength == 2 && _waiting &&
        _ubxPayload[0] == 0x06 && _ubxPayload[1] == _expectedAckId) {
        if (_ubxId == 1) _ack = 1;
        else if (_ubxId == 0) _ack = -1;
    }
    if (_ubxClass == 0x0a && _ubxId == 0x04 && _ubxLength >= 40) {
        _versionSeen = true;
        if (_connection == ConnectionState::Scan || _connection == ConnectionState::Identify) {
            char software[31] = {}, hardware[11] = {};
            memcpy(software, _ubxPayload, 30); memcpy(hardware, _ubxPayload + 30, 10);
            Serial.print("[GPS] u-blox software: "); Serial.print(software);
            Serial.print(" hardware: "); Serial.println(hardware);
        }
    }
    // NAV-PVT supports receivers initially configured for binary-only navigation.
    if (_ubxClass != 0x01 || _ubxId != 0x07 || _ubxLength < 84) return;
    recordEpoch(u32(_ubxPayload), 2);
    // Once GGA is available, retain the original NMEA telemetry path.
    if (_epochSource == 1 && millis() - _lastGgaMs < 1500) return;
    _satCount = _ubxPayload[23];
    uint8_t fix = _ubxPayload[20];
    _hasFix = (_ubxPayload[21] & 1) && (fix == 2 || fix == 3 || fix == 4);
    _fixType = _hasFix ? 1 : 0; // Preserve the NMEA-quality convention of this API.
    if (!_hasFix) return;
    _lon = int32_t(u32(_ubxPayload + 24));
    _lat = int32_t(u32(_ubxPayload + 28));
    _altMSL = int32_t(u32(_ubxPayload + 36)) / 10;
    int32_t speed = int32_t(u32(_ubxPayload + 60)) / 10;
    _groundSpeed = uint16_t(constrain(speed, 0, 65535));
    int32_t course = int32_t(u32(_ubxPayload + 64)) / 10000;
    _course = uint16_t((course % 3600 + 3600) % 3600);
    _lastPositionMs = _lastUpdateMs = millis(); _havePosition = true;
    // Share existing home-distance behavior with the GGA path.
    if (!_homeSet && _satCount >= 6) forceSetHome();
    if (_homeSet && _satCount >= 6) {
        double lat1 = _homeLat1e7 * 1e-7 * DEG_TO_RAD, lat2 = _lat * 1e-7 * DEG_TO_RAD;
        double dlat = lat2 - lat1, dlon = (_lon - double(_homeLon1e7)) * 1e-7 * DEG_TO_RAD;
        double a = sin(dlat / 2) * sin(dlat / 2) + cos(lat1) * cos(lat2) * sin(dlon / 2) * sin(dlon / 2);
        a = constrain(a, 0.0, 1.0);
        _distHomeM = 6371000.0 * 2 * atan2(sqrt(a), sqrt(1 - a));
    }
}
