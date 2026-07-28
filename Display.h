/* Display.h - MIPI-DSI panel driver facade (i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * begin() runs the whole bring-up in order (panel power -> display clocks ->
 * ... -> panel config); WHERE the LCDIFv2 scanout stage falls in that sequence
 * is itself a panel property -- PANEL_INIT_BEFORE_SCANOUT in panel_config.h,
 * which documents why the two supported panels need opposite orders.
 * fillScreen() paints the SDRAM framebuffer with the PXP 2D engine and waits
 * for a scanout frame.  See Display.cpp for both.
 *
 * WHICH panel is a compile-time choice -- panels/<name>/panel_config.h, put on
 * the include path by import_evkb_library(MipiDisplay soc panels/<name>).  That
 * is not a limitation: the RT1176 has exactly ONE MIPI-DSI host, so two DSI
 * panels can never be driven at the same time anyway.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)
#include "panel_config.h"   // the selected panel: geometry, DSI link, clock plan

// RGB565 -> RGB888 by standard bit replication (the low bits repeat the high
// ones, so full-scale maps to full-scale).
//
// This is the RGB565 <-> PXP seam and it is PUBLIC deliberately.  fillScreen()
// uses it to build the 24-bit background colour PXP.fill() takes, and the PXP's
// output stage narrows that back to the framebuffer's RGB565 by truncation
// (i.MX RT1170 RM rev.5 52.6.17 PS_BACKGROUND; CSC1 is in RGB bypass, so it is
// a plain format narrow, not a matrix).  Truncation is the exact left inverse
// of bit replication, so the round trip returns the caller's colour unchanged
// for every one of the 65536 RGB565 values.
//
// A verifying caller (the rpi_panel_test gate) has to model that same round
// trip to know what bytes should land in the framebuffer, and it must use the
// IDENTICAL expansion or it is checking the driver against a different rule
// than the driver applies.  Hence one home, exported, rather than a copy on
// each side.
static inline uint32_t displayRgb565To888(uint16_t c) {
  uint32_t r = (c >> 11) & 0x1Fu, g = (c >> 5) & 0x3Fu, b = c & 0x1Fu;
  r = (r << 3) | (r >> 2);
  g = (g << 2) | (g >> 4);
  b = (b << 3) | (b >> 2);
  return (r << 16) | (g << 8) | b;
}

class DisplayClass {
public:
  bool begin();                     // full bring-up; false on any stage failure
  void fillScreen(uint16_t rgb565); // paint the framebuffer (via PXP) + ensure one scanout
  uint16_t width()  const { return PANEL_WIDTH; }
  uint16_t height() const { return PANEL_HEIGHT; }
  uint16_t *framebuffer() const { return _fb; }   // v1 internal/debug
  // Stage status for the gate (each true once that layer is up).  The names are
  // panel-NEUTRAL on purpose: clkOk() is "the display clock roots are up",
  // whether or not bringing them up involved a PLL of our own, and panelOk() is
  // "the panel itself is configured", whatever that panel's driver had to say
  // to it.  Only attinyOk() names a specific part, and it exists only for the
  // panel that has one.
#if PANEL_HAS_RPI7
  bool attinyOk() const { return _attiny_ok; }
#endif
  bool clkOk()    const { return _clk_ok; }
  bool lcdifOk()  const { return _lcdif_ok; }
  bool dsiOk()    const { return _dsi_ok; }
  bool panelOk()  const { return _panel_ok; }
  // True once a fillScreen() has watched a whole LCDIFv2 frame scan out of the
  // framebuffer.  This is the ONLY evidence that display timing is actually
  // running: a pixel checksum (of the buffer, or of what the virtual bridge
  // would deliver) reads the same whether the scanout is live or stopped dead.
  bool frameOk()  const { return _frame_ok; }
private:
  uint16_t *_fb = nullptr;
#if PANEL_HAS_RPI7
  bool _attiny_ok = false;
#endif
  bool _clk_ok = false;
  bool _lcdif_ok = false;
  bool _dsi_ok = false;
  bool _panel_ok = false;
  bool _frame_ok = false;
};
extern DisplayClass Display;
#else
#error "The MipiDisplay library targets the i.MX RT1176 (__IMXRT1176__)"
#endif
