/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 * See LICENSE in the project root for the full license text.
 */

#pragma once
#include <NeoPixelBus.h>

extern NeoPixelBus<NeoGrbFeature, Neo800KbpsMethod>* rgb;

void ledInit();
void ledBlue();
void ledRed();
void ledGreen();
void ledOff();
void ledYellow();
void ledAmberFlash();
void ledUpdateErrorFlash();
