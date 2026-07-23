/* Display.cpp - Raspberry Pi 7" MIPI-DSI Touch Display (v1.1) driver facade
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 */
#include "Display.h"
#if defined(__IMXRT1176__)
DisplayClass Display;
bool DisplayClass::begin() { return false; }         // stub — Task 12 fills this in
void DisplayClass::fillScreen(uint16_t) {}            // stub — Task 13
#endif
