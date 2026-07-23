/* Display.h - Raspberry Pi 7" MIPI-DSI Touch Display (v1.1) driver facade
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * v1 scaffold: declares the public API. begin() and fillScreen() are stubs
 * (see Display.cpp) until the bring-up plan's later tasks land the
 * ATtiny88 / VIDEO_PLL / LCDIFv2 / MIPI-DSI / TC358762 drivers.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)
class DisplayClass {
public:
  bool begin();                     // full bring-up; false on any stage failure
  void fillScreen(uint16_t rgb565); // paint the framebuffer (via PXP) + ensure one scanout
  uint16_t width()  const { return 800; }
  uint16_t height() const { return 480; }
  uint16_t *framebuffer() const { return _fb; }   // v1 internal/debug
  // stage status for the gate (each true once that layer is up)
  bool attinyOk() const { return _attiny_ok; }
  bool pllOk()    const { return _pll_ok; }
  bool lcdifOk()  const { return _lcdif_ok; }
  bool dsiOk()    const { return _dsi_ok; }
  bool bridgeOk() const { return _bridge_ok; }
private:
  uint16_t *_fb = nullptr;
  bool _attiny_ok = false;
  bool _pll_ok = false;
  bool _lcdif_ok = false;
  bool _dsi_ok = false;
  bool _bridge_ok = false;
};
extern DisplayClass Display;
#else
#error "The RPiDisplay library targets the i.MX RT1176 (__IMXRT1176__)"
#endif
