/* panels/rk055/panel_config.h - RK055HDMIPI4MA0 (RK055MHD091A0-CTG) panel
 *                    configuration: identity, modeline, DSI link parameters and
 *                    clock plan (i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * 720x1280 portrait IPS, HX8394 driver IC, native 2-lane MIPI-DSI, on the
 * MIMXRT1170-EVKB's J48 40-pin FPC connector.
 *
 * This is the ONLY file the soc/ layer reads panel facts from.  Selecting a
 * panel is selecting a different panels/<name>/ directory on the include path
 * (import_evkb_library(MipiDisplay soc panels/<name>)) -- soc/lcdifv2.cpp,
 * soc/mipi_dsi.cpp and soc/display_clock.cpp are panel-independent and never
 * name a panel.
 *
 * Every value here is transcribed from the local BSD-3 NXP SDK; none is
 * guessed.  Fact-sources, per group:
 *   geometry + modeline   mcuxsdk examples/_boards/evkbmimxrt1170/
 *                         display_support.h (DEMO_PANEL_RK055MHD091 ->
 *                         DEMO_PANEL_WIDTH/DEMO_PANEL_HEIGHT) and
 *                         display_support.c (DEMO_HSW/HFP/HBP/VSW/VFP/VBP)
 *   lane count/video mode display_support.c DEMO_MIPI_DSI_LANE_NUM (2),
 *                         BOARD_SetMipiDsiConfig() videoMode = kDSI_DpiBurst,
 *                         dsiConfig.autoInsertEoTp = true
 *   clock roots           display_support.c BOARD_InitLcdifClock() (mux 4 =
 *                         PLL_528, div 9) and BOARD_InitMipiDsiClock()
 *                         (MIPI_ESC mux 4 div 11, MIPI_REF OSC_24M div 1)
 *   mux encodings         mcuxsdk devices/RT/RT1170/MIMXRT1176/drivers/
 *                         fsl_clock.h kCLOCK_{LCDIFV2,MIPI_ESC,MIPI_REF}_
 *                         ClockRoot_Mux*
 *
 * The active resolution and blanking are needed in two places that MUST agree
 * bit-for-bit: lcdifv2.cpp programs them into LCDIFv2 DISP_SIZE / HSYN_PARA /
 * VSYN_PARA, and mipi_dsi.cpp feeds the SAME horizontal numbers through
 * DSI_SetDpiConfig()'s pixel-clocks -> DSI-bytes conversion and the vertical
 * ones straight into DPI VFP/VBP/VACTIVE.  Nothing at runtime would catch a
 * drift between the two -- the QEMU models store every one of those registers
 * as plain RW -- hence one home.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// === Panel identity =========================================================
// Exactly one PANEL_HAS_* is defined in any build: the RT1176 has exactly one
// MIPI-DSI host, so two DSI panels can never be live at the same time.
#define PANEL_HAS_RK055 1
constexpr const char *PANEL_NAME = "RK055HDMIPI4MA0 720x1280 (HX8394)";

// === Geometry ===============================================================
constexpr uint32_t PANEL_WIDTH  = 720u;    // DEMO_PANEL_WIDTH
constexpr uint32_t PANEL_HEIGHT = 1280u;   // DEMO_PANEL_HEIGHT

// === Modeline ===============================================================
constexpr uint32_t PANEL_HSW = 6u;    // DEMO_HSW
constexpr uint32_t PANEL_HFP = 12u;   // DEMO_HFP
constexpr uint32_t PANEL_HBP = 24u;   // DEMO_HBP
constexpr uint32_t PANEL_VSW = 2u;    // DEMO_VSW
constexpr uint32_t PANEL_VFP = 16u;   // DEMO_VFP
constexpr uint32_t PANEL_VBP = 14u;   // DEMO_VBP

constexpr uint32_t PANEL_HTOTAL = PANEL_WIDTH  + PANEL_HFP + PANEL_HSW + PANEL_HBP;
constexpr uint32_t PANEL_VTOTAL = PANEL_HEIGHT + PANEL_VFP + PANEL_VSW + PANEL_VBP;
static_assert(PANEL_HTOTAL == 762u,  "htotal must stay 720+12+6+24 = 762");
static_assert(PANEL_VTOTAL == 1312u, "vtotal must stay 1280+16+2+14 = 1312");

// === Framebuffer ============================================================
// v7: per-example depth selection.  The default stays RGB565; an XRGB8888
// example defines PANEL_BYTES_PER_PIXEL=4 (paired with LV_COLOR_DEPTH=32 --
// the LVGL binding statically asserts the pair).  Everything below DERIVES,
// so the format and the geometry cannot disagree.
#ifndef PANEL_BYTES_PER_PIXEL
#define PANEL_BYTES_PER_PIXEL 2   // RGB565 -- the default format
#endif
static_assert(PANEL_BYTES_PER_PIXEL == 2 || PANEL_BYTES_PER_PIXEL == 4,
              "LCDIFv2 is programmed as RGB565 (2 B/px) or ARGB8888 (4 B/px) only");
constexpr uint32_t PANEL_PITCH_BYTES = PANEL_WIDTH * PANEL_BYTES_PER_PIXEL;  // 1440 / 2880
constexpr uint32_t PANEL_FB_BYTES    = PANEL_PITCH_BYTES * PANEL_HEIGHT;     // 1.8 MB / 3.7 MB

// The framebuffer lives in SDRAM (extmem_malloc); it will not fit in OCRAM.
// 1440 and 2880 are both multiples of 32, so the SDK's FRAME_BUFFER_ALIGN of 32
// costs no padding -- which the flat FB_SUM walk in the gate depends on.
static_assert(PANEL_PITCH_BYTES % 32u == 0u,
              "pitch must be 32-byte aligned so the scanout stride needs no padding");

// === Register-field headroom ================================================
// The same checks the rpi7 config applies, re-derived for the larger geometry --
// 1280 is the value most likely to overflow something.
static_assert(PANEL_WIDTH <= 0xFFFu && PANEL_HEIGHT <= 0xFFFu,
              "LCDIFv2 DISP_SIZE/CTRLDESCL1 geometry fields are 12-bit");
static_assert(PANEL_HFP <= 0x1FFu && PANEL_HSW <= 0x1FFu && PANEL_HBP <= 0x1FFu,
              "LCDIFv2 horizontal blanking fields are 9-bit");
static_assert(PANEL_VFP <= 0x1FFu && PANEL_VSW <= 0x1FFu && PANEL_VBP <= 0x1FFu,
              "LCDIFv2 vertical blanking fields are 9-bit");
static_assert(PANEL_VFP <= 0xFFu && PANEL_VBP <= 0xFFu, "DSI DPI VFP/VBP are 8-bit");
static_assert(PANEL_HEIGHT <= 0x3FFFu, "DSI DPI VACTIVE is 14-bit");
// The stride has to survive TWO 16-bit fields, not one: LCDIFv2's
// CTRLDESCL3[PITCH] (what the scanout DMA strides by) and PXPSurface::pitch
// (uint16_t, PXP.h -- what Display::fillScreen()'s PXP fill strides by).
// Either would truncate silently, and a sheared picture is the symptom.
static_assert(PANEL_PITCH_BYTES <= 0xFFFFu,
              "pitch must fit LCDIFV2_CTRLDESCL3[PITCH] and PXPSurface::pitch (both 16-bit)");

// === DSI link parameters ====================================================
// Two data lanes (DEMO_MIPI_DSI_LANE_NUM = 2 for every non-RPi panel).
constexpr uint32_t PANEL_DSI_LANES = 2u;
// BURST mode, unlike the RPi panel's non-burst-with-sync-pulse.  Burst lets the
// line go out faster than pixel rate and idle in LP, which relaxes the HS link
// timing; it is what NXP uses for this panel and is NOT interchangeable.
constexpr uint32_t PANEL_DSI_VIDEO_MODE = 2u;      // kDSI_DpiBurst
// EoTp on, also unlike the RPi panel.  Easy to miss; a mismatch here shows up
// as a blank panel with no diagnostic.
constexpr bool     PANEL_DSI_AUTO_EOTP  = true;

// === Bring-up order =========================================================
// Does this panel's own driver have to run BEFORE the LCDIFv2 starts scanning
// out?  The two panels this library supports want OPPOSITE answers, which is
// why this is a panel property and not a fixed sequence in Display.cpp.  Do NOT
// "simplify" one panel to match the other -- both orders are HW-found:
//
//   rk055 (this file): YES.  It is a NATIVE DSI panel: hx8394Init() talks to
//     the controller with LP escape packets over the DSI APB path.  Once the
//     LCDIFv2 is streaming DPI video the host can only fit an LP escape packet
//     into a blanking (BLLP) window, so a long command sent into live video can
//     be left waiting -- and the wait is silent: no FIFO error, no RX error,
//     D-PHY still locked, the APB state machine simply never returns to idle.
//     HW-observed on 4 of 15 boots (~27%), byte-identical every time, always at
//     tuning index 9 (the packet right after the 59-byte 0xE0 gamma table --
//     the longest in the sequence, so it always lands at the same phase offset;
//     what varied was the absolute frame phase at boot, which is where the
//     intermittency came from).  See rk055_panel_test/transcript_hw_evkb.txt.
//     NXP has the same order: examples/driver_examples/lcdifv2/rgb565/
//     lcdifv2_rgb565.c calls BOARD_InitDisplayInterface() -- DSI host bring-up
//     AND the whole panel init -- at :152, only then LCDIFV2_Init() at :161,
//     and LCDIFV2_EnableLayer(true) later still at :184.
//
//   rpi7: NO -- the opposite, and equally HW-found (Task 14).  That panel is
//     driven through a TC358762 DSI->DPI BRIDGE, which gates the panel/backlight
//     on receiving valid video sync: configuring the bridge with no video
//     streaming left the panel dark.  It needs LCDIFv2 running FIRST.
//
// A bridge needs video to lock; a native DSI controller needs quiet to be
// programmed.  Hence the flag.
#define PANEL_INIT_BEFORE_SCANOUT 1

// === Clock plan =============================================================
// No VIDEO_PLL.  NXP sources both the pixel and escape clocks from PLL_528
// (SYS_PLL2), which the boot ROM already has locked -- so this panel skips the
// ANATOP AI-protocol PLL bring-up the RPi panel needs entirely.
#define PANEL_NEEDS_VIDEO_PLL 0
constexpr uint32_t PANEL_ROOT70_LCDIFV2_MUX  = 4u;  // SysPll2Out (528 MHz)
constexpr uint32_t PANEL_ROOT71_MIPI_REF_MUX = 1u;  // Osc24MOut
constexpr uint32_t PANEL_ROOT72_MIPI_ESC_MUX = 4u;  // SysPll2Out

constexpr uint32_t PANEL_ROOT70_LCDIFV2_DIV  = 9u;   // 528/9  = 58.667 MHz pixel
constexpr uint32_t PANEL_ROOT71_MIPI_REF_DIV = 1u;   // 24 MHz D-PHY reference
constexpr uint32_t PANEL_ROOT72_MIPI_ESC_DIV = 11u;  // 528/11 = 48 MHz escape

// Derived root frequencies the rest of the library consumes.  Spelled as
// literals (rather than 528 MHz / div) so this header stays free of the SoC's
// PLL constants -- 528 MHz is a property of the PART, not of this panel, and
// lives once in soc/display_clock.h as DISPLAY_SYS_PLL2_HZ.  That file
// static_asserts both values below against it, so a divider edit on either side
// fails the BUILD; the literals cannot drift.  (Same shape as the rpi7 config,
// which does this against DISPLAY_VIDEO_PLL_HZ.)
//
// The escape root has to be exported alongside the pixel clock rather than
// re-derived in mipi_dsi.cpp, which divides it by 3 (clock-group div0+1) to get
// TxClkEsc and range-checks that against the 12-20 MHz band.
// BOARD_InitMipiDsiClock()'s own comment states the intent: "RxClkEsc = 528MHz
// / 11 = 48MHz", "TxClkEsc = 528MHz / 11 / 4 = 16MHz" (the code divides by 3,
// not 4 -- .div0 = 2 means divide-by-3 -- which is what actually lands on the
// 16 MHz the comment claims).
constexpr uint32_t PANEL_PIXEL_CLK_HZ    = 58666666u;  // 528,000,000 / 9 (integer division)
constexpr uint32_t PANEL_ESC_ROOT_CLK_HZ = 48000000u;  // 528,000,000 / 11

// Refresh rate: 58,666,666 / (762 * 1312) = 58.68 Hz.  NOT 60 -- NXP's divider
// choice trades exact 60 Hz for an integer divide off a PLL that is already up.
// Recorded here so nobody "fixes" it later thinking it is a mistake.  The value
// itself is computed once, in soc/display_clock.h as DISPLAY_REFRESH_MILLIHZ,
// which asserts it lands in a plausible band; it is not restated here because
// this header cannot see that one (display_clock.h includes THIS file, not the
// reverse) and a second copy of the formula is exactly what this split is for.

#else
#error "panel_config (rk055) targets the i.MX RT1176 (__IMXRT1176__)"
#endif
