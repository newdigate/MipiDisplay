/* Display.cpp - MIPI-DSI panel driver facade (i.MX RT1176); see Display.h for
 *               how the panel is selected
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 */
#include "Display.h"
#include "display_clock.h"
#include "panel_config.h"
#include "lcdifv2.h"
#include "mipi_dsi.h"
#if PANEL_HAS_RPI7
#include "rpi_attiny.h"
#include "tc358762.h"
#elif PANEL_HAS_RK055
#include "panel_gpio.h"
#include "hx8394.h"
#else
#error "panel_config.h must define exactly one PANEL_HAS_* macro"
#endif
#include <PXP.h>
// Every panel must answer this one explicitly -- an #if on a missing macro would
// silently pick the rpi7 order for a panel that never chose it.
#ifndef PANEL_INIT_BEFORE_SCANOUT
#error "panel_config.h must define PANEL_INIT_BEFORE_SCANOUT (0 or 1)"
#endif
#if defined(__IMXRT1176__)
DisplayClass Display;
bool DisplayClass::begin() {
#if PANEL_HAS_RPI7
  // Panel-board power management (RPi 7" only): the ATtiny on the panel PCB
  // holds the panel and its backlight off until told otherwise over I2C.  A
  // panel with no such controller simply has no stage here.
  _attiny_ok = attinyBegin();
  if (!_attiny_ok) return false;  // fail-fast: also short-circuits the clock/LCDIFv2/DSI/panel
                                   // stages below
#endif

  // Task 6: VIDEO_PLL + LCDIFv2/MIPI clock-root bring-up. Feeds both the
  // LCDIFv2 (Task 8) and the MIPI-DSI host (Task 10).
  _clk_ok = displayClockInit();
  if (!_clk_ok) return false;     // fail-fast: no point configuring LCDIFv2/DSI without clocks

  // WHERE THE SCANOUT GOES IN THIS SEQUENCE IS A PANEL PROPERTY --
  // PANEL_INIT_BEFORE_SCANOUT (panel_config.h), which documents BOTH panels'
  // reasons at length.  In short: the rpi7's TC358762 BRIDGE only locks once it
  // sees valid video sync, so it needs the LCDIFv2 running first; the rk055's
  // native HX8394 is programmed with LP escape packets, which the host can only
  // squeeze into a blanking window once video is streaming -- doing that
  // intermittently wedged the DSI APB state machine mid-transfer on silicon, so
  // it needs the LCDIFv2 held back until the panel is configured.  Neither
  // order works for both panels; do not collapse them.
#if !PANEL_INIT_BEFORE_SCANOUT
  // Task 8: LCDIFv2 framebuffer (SDRAM) + panel-timing/layer-0 scanout
  // bring-up. _fb is populated here so fillScreen() (Task 13) and the
  // framebuffer() debug accessor have something to paint/inspect.
  _lcdif_ok = lcdifv2Begin(&_fb);
  if (!_lcdif_ok) return false;   // fail-fast: no point starting DSI without a scanned-out layer
#endif

  // Task 10: MIPI-DSI host bring-up — MIPI clock group, host config (lane count
  // from PANEL_DSI_LANES), D-PHY PLL/timing/power-up (bounded lock poll), DPI
  // video-mode config.  Purely register-level: it programs the DPI input's
  // geometry, it does not require pixels to already be arriving, which is why
  // it can run on either side of the LCDIFv2 stage.  (NXP's own
  // BOARD_InitDisplayInterface() runs the whole DSI host bring-up before
  // LCDIFV2_Init() is called at all.)
  _dsi_ok = mipiDsiBegin();
  if (!_dsi_ok) return false;     // fail-fast: no link for the panel to talk over

#if PANEL_HAS_RK055
  // M2: the HX8394 on the glass.  This panel is NATIVE DSI -- no bridge chip --
  // so the controller is configured in-band by DSI packets carrying its own
  // command opcodes, plus three out-of-band GPIOs (power, reset, backlight)
  // that hx8394Init() drives itself.
  // It runs AFTER mipiDsiBegin() (the HX8394 is on the far side of the DSI link
  // and has nothing to listen with until the host is up) but BEFORE the
  // LCDIFv2 stage below -- see PANEL_INIT_BEFORE_SCANOUT above.
  _panel_ok = hx8394Init();
  if (!_panel_ok) return false;   // fail-fast: no point returning true with the panel unconfigured
#endif

#if PANEL_HAS_RPI7
  // Task 12: TC358762 DSI->DPI bridge on the panel board. Configured in-band
  // over the DSI link (generic long writes), so it MUST come last: the bridge
  // has no registers in the SoC map and nothing to listen with until the host
  // above is up.  This is the "panel is now configured" stage -- whatever the
  // selected panel needs said to it over the live DSI link.
  _panel_ok = tc358762Init();
  if (!_panel_ok) return false;   // fail-fast: no point returning true with the panel unconfigured
#endif

#if PANEL_INIT_BEFORE_SCANOUT
  // Task 8, run LAST for this panel: LCDIFv2 framebuffer (SDRAM) +
  // panel-timing/layer-0 scanout bring-up, i.e. the moment DPI video starts
  // flowing.  Deliberately after the panel driver above -- see
  // PANEL_INIT_BEFORE_SCANOUT.  _fb is still populated before begin() returns,
  // so fillScreen() (Task 13) and the framebuffer() accessor are unaffected.
  _lcdif_ok = lcdifv2Begin(&_fb);
  if (!_lcdif_ok) return false;   // fail-fast: a configured panel with no scanout is still a failure
#endif

  // Every stage this panel HAS is up: [panel power ->] clocks, the LCDIFv2
  // scanout, the DSI host [and the panel], in whichever of the two orders this
  // panel's PANEL_INIT_BEFORE_SCANOUT asks for.  The bracketed stages exist
  // only for a panel whose config asks for them, so what "true" attests to is
  // per-panel by construction -- on rk055 it is the SoC chain plus the HX8394,
  // on rpi7 it is that plus the ATtiny and the bridge.
  return true;
}
namespace {
// Bound for the scanout wait below.  At the modeline's 59.999 Hz
// (panel_config.h / display_clock.h) a frame is 16.67 ms and the two edges
// this waits for are 33.3 ms; 100 ms is ~6 frames of slack, enough to absorb a
// missed edge without turning a stopped display into a hang.
constexpr uint32_t FRAME_WAIT_MS = 100u;

// Wait until a whole frame has been scanned out of the framebuffer since the
// caller last wrote to it.  Returns false on timeout; never blocks unbounded.
//
// Polls INT_STATUS_D0[VSYNC] ("VSYNC has started", W1C -- i.MX RT1170 RM rev.5
// 48.6.1.7) rather than taking IRQ 55, so this needs no ISR and never touches
// INT_ENABLE_D0 or the NVIC: fillScreen() must not quietly seize an interrupt
// the application may want to own.  Domain 0 is the CM7's interrupt domain.
//
// It does, however, CONSUME that domain's VSYNC latch: every write below is a
// W1C that clears the shared bit, so an application ISR on IRQ 55 would lose
// exactly the events this ate.  Harmless in v1 -- nothing else uses IRQ 55 and
// this deliberately never enables it -- but a future consumer needs to know.
// The register map provides a second, independent status/enable pair
// (INT_STATUS_D1 / INT_ENABLE_D1, offsets 30h/34h) which is the obvious place
// to move this poll if that isolation is ever wanted -- though the RM only
// names the two domains, it does not state that an event latches into both, so
// that would need confirming on silicon first.
//
// TWO edges, not one.  The first edge only ends the frame that was already in
// flight when the fill landed: that frame may have scanned some of its lines
// from the OLD contents and some from the new.  The frame between the first and
// second edge is the first one drawn entirely from the filled buffer, so the
// second edge is the earliest instant at which "the panel has seen these
// pixels" is actually true.
//
// HW-to-confirm (Task 14), two things QEMU cannot settle:
//  - that the status bit latches with INT_ENABLE_D0 clear.  The RM documents
//    STATUS and ENABLE as separate registers and never says otherwise, which is
//    the usual arrangement, but it does not say so in words either.  If silicon
//    disagrees this returns false rather than hanging, and FRAME_OK in the gate
//    is what would say so.
//  - the RATE.  The model sets VSYNC from a free-running 16 ms timer gated on
//    DISP_ON, so passing here proves the display is enabled and ticking, not
//    that it ticks at the panel's real 59.999 Hz.
bool waitScanoutFrame() {
  const uint32_t start = millis();
  for (int edge = 0; edge < 2; edge++) {
    LCDIFV2_INT_STATUS(0) = LCDIFV2_INT_VSYNC;   // W1C: drop any stale latch
    while (!(LCDIFV2_INT_STATUS(0) & LCDIFV2_INT_VSYNC)) {
      if ((millis() - start) > FRAME_WAIT_MS) return false;   // bounded
    }
  }
  // Consume the edge we just waited on, so the latch is left clear rather than
  // holding a vsync this function already accounted for.
  LCDIFV2_INT_STATUS(0) = LCDIFV2_INT_VSYNC;
  return true;
}
}  // namespace

// LCDIFV2_INT_STATUS_D0 bit 1 = "OUTPUT buffer underrun" (i.MX RT1170 RM rev.5
// 48.6.1.7). W1C: clear it, wait a frame, read it back -- a latch that returns
// means the output starved during that frame.
void DisplayClass::sampleUnderrun(uint32_t frames) {
  _underrun_frames = frames;
  _underrun_count = 0;
  for (uint32_t i = 0; i < frames; i++) {
    LCDIFV2_INT_STATUS(0) = LCDIFV2_INT_UNDERRUN;   // W1C
    if (!waitScanoutFrame()) break;                 // bounded; stops on a dead display
    if (LCDIFV2_INT_STATUS(0) & LCDIFV2_INT_UNDERRUN) _underrun_count++;
  }
}

namespace {
// Eight bars, chosen so adjacent ones differ in more than one channel -- a
// swapped or truncated colour channel then shows as a WRONG BAR rather than a
// subtly wrong shade.
constexpr uint16_t kBars[8] = {
  0xFFFF, // white
  0xFFE0, // yellow
  0x07FF, // cyan
  0x07E0, // green
  0xF81F, // magenta
  0xF800, // red
  0x001F, // blue
  0x0000, // black
};
}  // namespace

// Paint eight vertical colour bars with a white diagonal, then wait for the
// display to scan them out.
//
// CPU-drawn, not PXP: the pattern is per-pixel, and the PXP's fill/blit
// primitives would need one op per bar plus a separate diagonal -- more code,
// and a dependency this example does not otherwise need.  fillScreen() keeps
// using the PXP, which is the right tool for the uniform case.
//
// Silent on failure for the same reason fillScreen() is: the API is void and
// every way it can fail is observable -- the framebuffer keeps its old contents
// (which is what the gate's FB_SUM checksums) and frameOk() reports the scanout
// wait.
void DisplayClass::drawTestPattern() {
  _frame_ok = false;
  if (!_fb) return;
  // CONSTRAINT: this routine writes RGB565 patterns through a uint16_t row
  // pointer (kBars values and the 0xFFFF sweep pixel are 565 encodings), so at
  // 4 B/px it would shear every line and mis-color every bar.  Bail out and
  // leave _frame_ok false -- loud in the gates -- rather than paint garbage.
  if (PANEL_BYTES_PER_PIXEL != 2) return;

  const uint32_t barWidth = PANEL_WIDTH / 8u;
  for (uint32_t y = 0; y < PANEL_HEIGHT; y++) {
    uint16_t *row = _fb + (y * (PANEL_PITCH_BYTES / PANEL_BYTES_PER_PIXEL));
    for (uint32_t x = 0; x < PANEL_WIDTH; x++) {
      // Saturating index so a width that is not a multiple of 8 cannot run off
      // the end -- 720/8 is exact, but the guard survives a reuse.
      uint32_t bar = x / barWidth;
      if (bar > 7u) bar = 7u;
      row[x] = kBars[bar];
    }
    // One white pixel per row, sweeping left to right down the full height.
    // Runs the other way if the image is flipped, which is the point.
    const uint32_t dx = (uint32_t)(((uint64_t)y * PANEL_WIDTH) / PANEL_HEIGHT);
    row[dx] = 0xFFFF;
  }

  // The CM7 D-cache is off (startup.c), so there is nothing to clean between
  // these CPU writes and the LCDIFv2's AXI reads of the same buffer. Enabling
  // the D-cache later would make this a coherency problem.
  _frame_ok = waitScanoutFrame();
}

// Paint the whole framebuffer one colour with the PXP 2D engine, then wait for
// the display to scan it out.
//
// Silent on failure by design -- the API is void (spec section 6) and every way
// this can fail is observable: the framebuffer keeps its old contents (which is
// what the gate's FB_SUM checksums), PXP.lastError() names a PXP failure, and
// frameOk() reports the scanout wait.
//
// The `uint16_t rgb565` argument is kept for Teensy API compatibility, so at
// 32 bpp (PANEL_BYTES_PER_PIXEL == 4) fills are still 565-quantized: the color
// is expanded through displayRgb565To888() either way.
void DisplayClass::fillScreen(uint16_t rgb565) {
  _frame_ok = false;
  if (!_fb) return;   // begin() never got as far as allocating the framebuffer

  // PXP.begin() is lazy HERE rather than a sixth stage in begin(): begin()'s
  // stages are exactly the layers between the SoC and the glass, and the PXP is
  // none of them -- it is a drawing accelerator that happens to be the fastest
  // way to fill this buffer, and a caller that only brings the panel up should
  // not have a block it never uses ungated (or have begin() fail because of
  // one). It is idempotent (`if (_begun) return true;`), so paying it on every
  // fill costs one already-true branch.
  if (!PXP.begin()) return;

  // Output surface = the LIVE scanout buffer LCDIFv2 layer 0 reads, described
  // with the same numbers lcdifv2Begin() programmed into CTRLDESCL1/3/5
  // (panel_config.h is the single home for all of them, so the fill and the
  // scanout cannot disagree about the geometry OR the format -- the surface
  // format derives from the panel's bytes-per-pixel just like the scanout
  // descriptor's BPP field does). SDRAM is PXP-reachable --
  // PXPSurface::reachable() lists 0x8000_0000..0x8400_0000, HW-verified by the
  // PXP gate's SDRAM case.
  constexpr auto fb_fmt = (PANEL_BYTES_PER_PIXEL == 2) ? PXP_RGB565 : PXP_XRGB8888;
  const PXPSurface fb(_fb, PANEL_WIDTH, PANEL_HEIGHT, fb_fmt,
                      PANEL_PITCH_BYTES);

  // PXP.fill() takes a 24-bit RGB888 background which the output stage narrows
  // (565) or expands (8888) to the surface's format -- see displayRgb565To888()
  // in Display.h for why the 565 round trip is exact and why the expansion is
  // shared, not copied. run() polls STAT[IRQ] under its own bounded timeout.
  if (PXP.fill(fb, displayRgb565To888(rgb565)) != PXP_OK) return;

  // The PXP writes SDRAM as an AXI bus master and this core runs with the CM7
  // D-cache OFF (startup.c), so there is nothing to clean or invalidate between
  // the fill, the scanout DMA and a CPU read-back of the same buffer. Enabling
  // the D-cache later would make this a three-way coherency problem.
  _frame_ok = waitScanoutFrame();
}
#endif
