/* Display.cpp - Raspberry Pi 7" MIPI-DSI Touch Display (v1.1) driver facade
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 */
#include "Display.h"
#include "rpi_attiny.h"
#include "display_clock.h"
#include "lcdifv2.h"
#include "mipi_dsi.h"
#include "tc358762.h"
#if defined(__IMXRT1176__)
DisplayClass Display;
bool DisplayClass::begin() {
  _attiny_ok = attinyBegin();
  if (!_attiny_ok) return false;  // fail-fast: also short-circuits the PLL/LCDIFv2/DSI/bridge
                                   // stages below

  // Task 6: VIDEO_PLL + LCDIFv2/MIPI clock-root bring-up. Feeds both the
  // LCDIFv2 (Task 8) and the MIPI-DSI host (Task 10).
  _pll_ok = displayClockInit();
  if (!_pll_ok) return false;     // fail-fast: no point configuring LCDIFv2/DSI without clocks

  // Task 8: LCDIFv2 framebuffer (SDRAM) + panel-timing/layer-0 scanout
  // bring-up. _fb is populated here so fillScreen() (Task 13) and the
  // framebuffer() debug accessor have something to paint/inspect.
  _lcdif_ok = lcdifv2Begin(&_fb);
  if (!_lcdif_ok) return false;   // fail-fast: no point starting DSI without a scanned-out layer

  // Task 10: MIPI-DSI host bring-up — MIPI clock group, host config (1 lane),
  // D-PHY PLL/timing/power-up (bounded lock poll), DPI video-mode config.
  // Runs AFTER lcdifv2Begin(): LCDIFv2 is the DPI source this host packetises.
  _dsi_ok = mipiDsiBegin();
  if (!_dsi_ok) return false;     // fail-fast: no link for the bridge to talk over

  // Task 12: TC358762 DSI->DPI bridge on the panel board. Configured in-band
  // over the DSI link (generic long writes), so it MUST come last: the bridge
  // has no registers in the SoC map and nothing to listen with until the host
  // above is up.
  _bridge_ok = tc358762Init();
  if (!_bridge_ok) return false;  // fail-fast: no point returning true with the bridge unconfigured

  return true;           // every stage up: ATtiny -> clocks -> LCDIFv2 -> DSI host -> bridge
}
void DisplayClass::fillScreen(uint16_t) {}            // stub — Task 13
#endif
