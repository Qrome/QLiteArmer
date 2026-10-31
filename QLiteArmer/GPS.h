/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 * See LICENSE in the project root for the full license text.
 */

#pragma once
#include <Arduino.h>

class GPS {
public:
    GPS();

    void begin(HardwareSerial &port);

    bool autodetectBaud(const uint32_t *baudList, size_t baudCount,
                        uint32_t perBaudTimeoutMs = 250);

    void update();

    // Non-blocking discovery/configuration. Call update() frequently.
    void startConnection();
    uint32_t getBaudRate() const { return _baud; }
    float getUpdateRateHz() const { return _measuredHz; }

    bool hasFix() const;
    bool isHealthy() const;
    uint8_t getFixType() const;
    uint8_t getSatCount() const;
    uint32_t lastUpdateMs() const;

    int32_t getLatitude() const;
    int32_t getLongitude() const;
    int32_t getAltitudeMSL() const;

    uint16_t getGroundSpeed() const;
    uint16_t getCourse() const;

    uint32_t getUnixTime() const;

    // Compatibility wrapper: restarts capability-based discovery/configuration.
    void configureM10_VALSET();

    float getDistanceFromHomeM() const;
    void forceSetHome();
    float getBearingToHomeDeg() const;


private:
    HardwareSerial *_port;
    bool _healthy;
    bool _hasFix;
    uint8_t _fixType;
    uint8_t _satCount;
    int32_t _lat;
    int32_t _lon;
    int32_t _altMSL;
    uint16_t _groundSpeed;
    uint16_t _course;
    uint32_t _lastUpdateMs;
    uint32_t _unixTime;

    enum class ConnectionState : uint8_t {
        Stopped, Scan, Identify, Probe, BaudWait, BaudVerify,
        Messages, Rate, Observe, Running
    };
    ConnectionState _connection = ConnectionState::Stopped;
    uint32_t _baud = 0, _stateMs = 0, _lastTrafficMs = 0;
    uint32_t _lastPositionMs = 0, _lastGgaMs = 0;
    uint32_t _epoch = 0, _epochCount = 0, _observeCount = 0;
    uint8_t _epochSource = 0, _scanIndex = 0, _step = 0, _targetHz = 10;
    bool _seenTraffic = false, _versionSeen = false, _modern = false;
    bool _pollSent = false, _waiting = false, _essentialOK = true;
    bool _havePosition = false, _haveEpoch = false;
    bool _skipBaudChange = false;
    float _measuredHz = 0;
    int8_t _ack = 0;
    uint8_t _expectedAckId = 0;
    uint8_t _ubxState = 0, _ubxClass = 0, _ubxId = 0;
    uint8_t _ckA = 0, _ckB = 0, _receivedCkA = 0;
    uint16_t _ubxLength = 0, _ubxPos = 0;
    uint32_t _ubxByteMs = 0;
    uint8_t _ubxPayload[512] = {};

    // NMEA buffer
    static const uint16_t NMEA_BUF_LEN = 256;
    char _nmeaBuf[NMEA_BUF_LEN];
    uint16_t _nmeaPos;

    // Home position
    int32_t _homeLat1e7;
    int32_t _homeLon1e7;
    bool    _homeSet;

    // Distance from home (meters)
    float   _distHomeM;

    void resetState();
    void processByte(char c);
    void processNmeaByte(char c);
    void processSentence(const char *s);

    void parseGGA(const char *s);
    void parseRMC(const char *s);

    static bool parseLatLon(const char *field, char hemi, int32_t &out1e7);
    static int32_t parseInt(const char *s);
    static uint32_t parseUInt(const char *s);
    static uint16_t parseUInt16(const char *s);
    static float parseFloat(const char *s);

    void connectionUpdate();
    void openBaud(uint32_t baud);
    void scanNext();
    void markTraffic();
    void recordEpoch(uint32_t epoch, uint8_t source);
    void processUbx();
    void sendUbx(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len);
    void sendConfig(uint8_t id, const uint8_t *payload, uint16_t len);
    void sendValue(uint32_t key, uint32_t value, uint8_t size);
    void sendRate(uint8_t hz);
    void beginObservation();
    void reportConnection();
};
