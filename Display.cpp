/* Display.cpp - Raspberry Pi 7" MIPI-DSI Touch Display (v1.1) driver facade
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 */
#include "Display.h"
#include "rpi_attiny.h"
#include "display_clock.h"
#if defined(__IMXRT1176__)
DisplayClass Display;
bool DisplayClass::begin() {
  _attiny_ok = attinyBegin();
  if (!_attiny_ok) return false;  // fail-fast: also short-circuits the PLL/LCDIFv2/DSI/bridge
                                   // stages below (and Task 8+ adds once they exist)

  // Task 6: VIDEO_PLL + LCDIFv2/MIPI clock-root bring-up. Feeds both the
  // LCDIFv2 (Task 8) and the MIPI-DSI host (Task 10).
  _pll_ok = displayClockInit();
  if (!_pll_ok) return false;     // fail-fast: no point configuring LCDIFv2/DSI without clocks

  return false;          // overall: still false — later stages (Task 8+) not implemented yet
}
void DisplayClass::fillScreen(uint16_t) {}            // stub — Task 13
#endif
