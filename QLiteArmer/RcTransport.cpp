/*
 * QLiteArmer
 * Copyright (c) 2026 David Payne
 * SPDX-License-Identifier: MIT
 */
#include "RcTransport.h"
SpscQueue<RcSnapshot> rcSnapshots;
SpscQueue<CrsfTxFrame> crsfTelemetryTx;
