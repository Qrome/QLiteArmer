/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 * See LICENSE in the project root for the full license text.
 */

#pragma once
#include <Arduino.h>

extern bool vtxDetected;
extern uint8_t badChecksumCount;
extern uint8_t goodFrameCount;

void detectionInit();
void detectionPoll();