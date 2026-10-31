/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 * See LICENSE in the project root for the full license text.
 */

#include "GPS.h"
#include <string.h>

static float haversineDistM(int32_t lat1e7, int32_t lon1e7,
                            int32_t lat2e7, int32_t lon2e7);

GPS::GPS()
    : _port(nullptr),
      _healthy(false),
      _hasFix(false),
      _fixType(0),
      _satCount(0),
      _lat(0),
      _lon(0),
      _altMSL(0),
      _groundSpeed(0),
      _course(0),
      _lastUpdateMs(0),
      _unixTime(0),
      _nmeaPos(0)
{
    memset(_nmeaBuf, 0, sizeof(_nmeaBuf));

    _homeLat1e7 = 0;
    _homeLon1e7 = 0;
    _homeSet = false;
    _distHomeM = 0.0f;
}

void GPS::begin(HardwareSerial &port) {
    _port = &port;
    resetState();
}

bool GPS::hasFix() const        { return _hasFix; }
bool GPS::isHealthy() const     { return _healthy; }
uint8_t GPS::getFixType() const { return _fixType; }
uint8_t GPS::getSatCount() const { return _satCount; }
uint32_t GPS::lastUpdateMs() const { return _lastUpdateMs; }

int32_t GPS::getLatitude() const  { return _lat; }
int32_t GPS::getLongitude() const { return _lon; }
int32_t GPS::getAltitudeMSL() const { return _altMSL; }

uint16_t GPS::getGroundSpeed() const { return _groundSpeed; }
uint16_t GPS::getCourse() const      { return _course; }

uint32_t GPS::getUnixTime() const { return _unixTime; }

void GPS::resetState() {
    _healthy = false;
    _hasFix = false;
    _fixType = 0;
    _satCount = 0;
    _lat = 0;
    _lon = 0;
    _altMSL = 0;
    _groundSpeed = 0;
    _course = 0;
    _lastUpdateMs = 0;
    _unixTime = 0;
    _nmeaPos = 0;
    memset(_nmeaBuf, 0, sizeof(_nmeaBuf));
}

void GPS::processNmeaByte(char c) {
    if (c == '$') {
        _nmeaPos = 0;
        _nmeaBuf[_nmeaPos++] = c;
        return;
    }

    if (_nmeaPos == 0) return;

    if (c == '\n' || c == '\r') {
        _nmeaBuf[_nmeaPos] = '\0';
        if (_nmeaPos > 6) processSentence(_nmeaBuf);
        _nmeaPos = 0;
        return;
    }

    if (_nmeaPos < NMEA_BUF_LEN - 1) {
        _nmeaBuf[_nmeaPos++] = c;
    } else {
        _nmeaPos = 0;
    }
}

void GPS::processSentence(const char *s) {
    if (strlen(s) < 10 || s[0] != '$' || s[6] != ',') return;
    // Accept all standard GNSS talker IDs, but only checksum-valid sentences.
    if (s[1] != 'G' && s[1] != 'B') return;
    const char *star = strchr(s, '*');
    if (!star || strlen(star + 1) != 2) return;
    auto hex = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        return -1;
    };
    int hi = hex(star[1]), lo = hex(star[2]);
    uint8_t checksum = 0;
    for (const char *p = s + 1; p < star; ++p) checksum ^= *p;
    if (hi < 0 || lo < 0 || checksum != ((hi << 4) | lo)) return;
    // Detection must work indoors, before any position fix is available.
    markTraffic();

    if (s[3] == 'G' && s[4] == 'G' && s[5] == 'A') parseGGA(s);
    else if (s[3] == 'R' && s[4] == 'M' && s[5] == 'C') parseRMC(s);
}

void GPS::parseGGA(const char *s) {
    const char *p = s;
    int field = 0;
    char utcStr[20] = {0};
    char latStr[16] = {0};
    char lonStr[16] = {0};
    char ns = 0, ew = 0;
    uint8_t fix = 0;
    uint8_t sats = 0;
    float alt = 0.0f;

    char buf[20];
    int bufPos = 0;

    auto flushField = [&](void) {
        buf[bufPos] = '\0';
        switch (field) {
            case 1: strncpy(utcStr, buf, sizeof(utcStr) - 1); break;
            case 2: strncpy(latStr, buf, sizeof(latStr) - 1); break;
            case 3: ns = buf[0]; break;
            case 4: strncpy(lonStr, buf, sizeof(lonStr) - 1); break;
            case 5: ew = buf[0]; break;
            case 6: fix = (uint8_t)parseUInt(buf); break;
            case 7: sats = (uint8_t)parseUInt(buf); break;
            case 9: alt = parseFloat(buf); break;
        }
        bufPos = 0;
        field++;
    };

    while (*p) {
        char c = *p++;
        if (c == ',' || c == '*') {
            flushField();
            if (c == '*') break;
        } else if (bufPos < 19) {
            buf[bufPos++] = c;
        }
    }

    if (strlen(utcStr) >= 6) {
        recordEpoch((uint32_t)(atof(utcStr) * 1000.0 + 0.5), 1);
        _lastGgaMs = millis();
    }
    _fixType = fix;
    _satCount = sats;
    _hasFix = false;
    if (fix < 1 || sats > 100) return;
    int32_t lat1e7 = 0, lon1e7 = 0;
    if (parseLatLon(latStr, ns, lat1e7) && parseLatLon(lonStr, ew, lon1e7)) {
        if (sats > 100) return;
        if (lat1e7 == 0 || lon1e7 == 0) return;

        _havePosition = true;
        _hasFix = true;
        _lastPositionMs = millis();
        _lat = lat1e7;
        _lon = lon1e7;
        // Only allow home to auto‑set if fix is valid AND sats >= 6
        if (!_homeSet && _hasFix && _satCount >= 6) {
            _homeLat1e7 = _lat;
            _homeLon1e7 = _lon;
            _homeSet = true;
            _distHomeM = 0.0f;
        }

        // Only compute distance if home is set AND fix is valid AND sats >= 6
        if (_homeSet && _hasFix && _satCount >= 6) {
            _distHomeM = haversineDistM(_homeLat1e7, _homeLon1e7, _lat, _lon);
        } else {
            _distHomeM = 0.0f;
        }

        _altMSL = (int32_t)(alt * 100.0f);
        _fixType = fix;
        _satCount = sats;
        _hasFix = (fix >= 1);
        _healthy = true;
        _lastUpdateMs = millis();
    }
}

void GPS::parseRMC(const char *s) {
    const char *p = s;
    int field = 0;
    char status = 'V';

    char sogStr[16] = {0};
    char cogStr[16] = {0};

    char buf[20];
    int bufPos = 0;

    auto flushField = [&](void) {
        buf[bufPos] = '\0';
        switch (field) {
            case 2: status = buf[0]; break;
            case 7: strncpy(sogStr, buf, sizeof(sogStr) - 1); break;
            case 8: strncpy(cogStr, buf, sizeof(cogStr) - 1); break;
        }
        bufPos = 0;
        field++;
    };

    while (*p) {
        char c = *p++;
        if (c == ',' || c == '*') {
            flushField();
            if (c == '*') break;
        } else if (bufPos < 19) {
            buf[bufPos++] = c;
        }
    }

    float sogKnots = parseFloat(sogStr);
    float cogDeg   = parseFloat(cogStr);

    if (status != 'A') { _hasFix = false; return; }

    float sogMs = sogKnots * 0.514444f;
    _groundSpeed = (uint16_t)(sogMs * 100.0f);
    _course = (uint16_t)(cogDeg * 10.0f);
}

bool GPS::parseLatLon(const char *field, char hemi, int32_t &out1e7) {
    if (!field || strlen(field) < 3) return false;

    float v = parseFloat(field);
    if (v == 0.0f) return false;

    int deg = (int)(v / 100.0f);
    float minutes = v - (deg * 100.0f);
    float degFloat = (float)deg + minutes / 60.0f;

    if (hemi == 'S' || hemi == 'W') degFloat = -degFloat;

    out1e7 = (int32_t)(degFloat * 1e7f);
    return true;
}

int32_t GPS::parseInt(const char *s) {
    if (!s || !*s) return 0;
    return (int32_t)strtol(s, nullptr, 10);
}

uint32_t GPS::parseUInt(const char *s) {
    if (!s || !*s) return 0;
    return (uint32_t)strtoul(s, nullptr, 10);
}

uint16_t GPS::parseUInt16(const char *s) {
    return (uint16_t)parseUInt(s);
}

float GPS::parseFloat(const char *s) {
    if (!s || !*s) return 0.0f;
    return (float)atof(s);
}

static float haversineDistM(int32_t lat1e7, int32_t lon1e7,
                            int32_t lat2e7, int32_t lon2e7) {
    const float R = 6371000.0f; // Earth radius in meters

    float lat1 = lat1e7 * 1e-7f * DEG_TO_RAD;
    float lon1 = lon1e7 * 1e-7f * DEG_TO_RAD;
    float lat2 = lat2e7 * 1e-7f * DEG_TO_RAD;
    float lon2 = lon2e7 * 1e-7f * DEG_TO_RAD;

    float dlat = lat2 - lat1;
    float dlon = lon2 - lon1;

    float a = sinf(dlat/2)*sinf(dlat/2) +
              cosf(lat1)*cosf(lat2)*sinf(dlon/2)*sinf(dlon/2);

    float c = 2 * atan2f(sqrtf(a), sqrtf(1-a));
    return R * c;
}


float GPS::getDistanceFromHomeM() const {
    return _distHomeM;
}

void GPS::forceSetHome() {
    if (_hasFix && _satCount >= 6) {
        _homeLat1e7 = _lat;
        _homeLon1e7 = _lon;
        _homeSet = true;
        _distHomeM = 0.0f;   // reset distance
    }
}

float GPS::getBearingToHomeDeg() const
{
    if (!_homeSet) return 0.0f;

    // Convert 1e-7 degrees to float degreesA
    float lat1 = _lat * 1e-7f;
    float lon1 = _lon * 1e-7f;
    float lat2 = _homeLat1e7 * 1e-7f;
    float lon2 = _homeLon1e7 * 1e-7f;

    // Convert to radians
    float rlat1 = radians(lat1);
    float rlon1 = radians(lon1);
    float rlat2 = radians(lat2);
    float rlon2 = radians(lon2);

    float dLon = rlon2 - rlon1;

    float y = sin(dLon) * cos(rlat2);
    float x = cos(rlat1) * sin(rlat2) -
              sin(rlat1) * cos(rlat2) * cos(dLon);

    float bearing = degrees(atan2(y, x));

    if (bearing < 0) bearing += 360.0f;

    return bearing;
}

