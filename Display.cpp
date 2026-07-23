/* Display.cpp - Raspberry Pi 7" MIPI-DSI Touch Display (v1.1) driver facade
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 */
#include "Display.h"
#include "rpi_attiny.h"
#if defined(__IMXRT1176__)
DisplayClass Display;
bool DisplayClass::begin() {
  _attiny_ok = attinyBegin();
  if (!_attiny_ok) return false;  // fail-fast: also short-circuits the PLL/LCDIFv2/DSI/bridge
                                   // stages Task 6+ adds below once they exist
  return false;          // overall: still false — later stages (Task 6+) not implemented yet
}
void DisplayClass::fillScreen(uint16_t) {}            // stub — Task 13
#endif
