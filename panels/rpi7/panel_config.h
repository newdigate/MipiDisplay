/* panels/rpi7/panel_config.h - everything the SoC layer needs to know about ONE
 *                    panel: identity, modeline, DSI link parameters and clock
 *                    plan (Raspberry Pi 7" MIPI-DSI display, i.MX RT1176)
 *
 * This is the ONLY file the soc/ layer reads panel facts from.  Selecting a
 * panel is selecting a different panels/<name>/ directory on the include path
 * (import_evkb_library(MipiDisplay soc panels/<name>)) -- soc/lcdifv2.cpp,
 * soc/mipi_dsi.cpp and soc/display_clock.cpp are panel-independent and never
 * name a panel.
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * The RPi 7" panel's active resolution and blanking are needed in two places
 * that MUST agree bit-for-bit:
 *   - lcdifv2.cpp programs them into LCDIFv2 DISP_SIZE / HSYN_PARA / VSYN_PARA
 *     (as raw pixel/line counts), and
 *   - mipi_dsi.cpp feeds the SAME horizontal numbers through
 *     DSI_SetDpiConfig()'s pixel-clocks -> DSI-bytes conversion to produce the
 *     DPI HFP/HBP/HSA byte counts, and the vertical ones straight into
 *     DPI VFP/VBP/VACTIVE.
 * They used to be spelled out separately in both files.  They agreed, but
 * nothing enforced it, and NOTHING WOULD CATCH THE DRIFT: the QEMU models store
 * every one of those registers as plain RW, so a lone edit on either side would
 * sail through the gate green and only fail on the panel.  Hence one home.
 *
 * Fact-source: NXP's validated RPi-7" modeline, mcuxsdk-examples
 * _boards/evkbmimxrt1170/display_support.c, DEMO_PANEL_RASPI_7INCH:
 *   DEMO_PANEL_WIDTH 800 / DEMO_PANEL_HEIGHT 480
 *   DEMO_HSW 20 / DEMO_HFP 70 / DEMO_HBP 23
 *   DEMO_VSW  2 / DEMO_VFP  7 / DEMO_VBP 21
 * (The mainline-Linux modeline for the same panel -- HFP 1 / HSW 2 / HBP 46 --
 * is arithmetically impossible through this SoC's DSI host; see the
 * "DPI H-TIMING" block in mipi_dsi.cpp.)
 *
 * The pixel clock that goes with this modeline lives in the "Clock plan" block
 * below, next to the root divider that produces it -- the two were chosen
 * together and are only meaningful together.  soc/display_clock.h owns the
 * VIDEO_PLL config they hang off and cross-checks all of it at compile time:
 * the pixel clock against the PLL and divider, and the resulting refresh rate
 * against this modeline.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// === Panel identity =========================================================
// Which panel this config describes.  Display.cpp switches on these to decide
// which panel driver to call; the soc/ layer never looks at them -- it only
// reads the geometry, lane and clock constants below, which is the whole point
// of the split.  Exactly one PANEL_HAS_* is defined in any build, because RT1176
// has exactly ONE MIPI-DSI host and two DSI panels can never be live at once.
#define PANEL_HAS_RPI7 1
constexpr const char *PANEL_NAME = "Raspberry Pi 7\" v1.1 (TC358762 bridge)";

// === DSI link parameters ====================================================
// Moved here from mipi_dsi.cpp, which used to hard-code them.  Fact-source:
// mcuxsdk _boards/evkbmimxrt1170/display_support.c, DEMO_PANEL_RASPI_7INCH --
// DEMO_MIPI_DSI_LANE_NUM 1, videoMode kDSI_DpiNonBurstWithSyncPulse (0),
// dsiConfig.autoInsertEoTp = false.
constexpr uint32_t PANEL_DSI_LANES      = 1u;
constexpr uint32_t PANEL_DSI_VIDEO_MODE = 0u;      // kDSI_DpiNonBurstWithSyncPulse
constexpr bool     PANEL_DSI_AUTO_EOTP  = false;

// === Bring-up order =========================================================
// Does this panel's own driver have to run BEFORE the LCDIFv2 starts scanning
// out?  The two panels this library supports want OPPOSITE answers, which is
// why this is a panel property and not a fixed sequence in Display.cpp.  Do NOT
// "simplify" one panel to match the other -- both orders are HW-found:
//
//   rpi7 (this file): NO.  This panel is driven through a TC358762 DSI->DPI
//     BRIDGE, and the bridge gates the panel/backlight on receiving valid video
//     sync -- configuring it with no video streaming left the panel dark
//     (HW-found, Task 14).  So the LCDIFv2 scanout must already be RUNNING when
//     tc358762Init() talks to it: clocks -> LCDIFv2 -> DSI host -> bridge.
//
//   rk055: YES -- the opposite.  That panel is NATIVE DSI (no bridge): its init
//     travels as LP escape packets, which the host can only send during a
//     blanking window once video is streaming, and a long command sent into
//     live video intermittently left the APB state machine waiting forever
//     (HW-observed ~27% of boots, always at the packet after the 59-byte gamma
//     table; see rk055_panel_test/transcript_hw_evkb.txt).  NXP inits it before
//     LCDIFv2 is even initialised (lcdifv2_rgb565.c:
//     BOARD_InitDisplayInterface at :152, LCDIFV2_Init at :161,
//     LCDIFV2_EnableLayer at :184).
//
// A bridge needs video to lock; a native DSI controller needs quiet to be
// programmed.  Hence the flag.
#define PANEL_INIT_BEFORE_SCANOUT 0

// === Clock plan =============================================================
// This panel needs the VIDEO_PLL brought up over the ANATOP AI protocol (the
// direct-register path is dead on silicon -- see display_clock.cpp).  A future
// panel may source its roots from a PLL the boot ROM already started, which is
// why this is a flag rather than an assumption.
#define PANEL_NEEDS_VIDEO_PLL 1
constexpr uint32_t PANEL_ROOT70_LCDIFV2_MUX  = 7u;  // VIDEO_PLL
constexpr uint32_t PANEL_ROOT71_MIPI_REF_MUX = 1u;  // OSC_24M
constexpr uint32_t PANEL_ROOT72_MIPI_ESC_MUX = 7u;  // VIDEO_PLL

// CCM root output = source / divider (the CONTROL register's DIV field holds
// divider-1; display_clock.cpp encodes that and static_asserts the round trip).
// These used to live in display_clock.h as DISPLAY_ROOT7n_*_DIV; they are panel
// facts -- chosen together with the VIDEO_PLL multiplier below to land 60 Hz on
// THIS modeline -- so they belong beside the mux that selects their source, not
// in the panel-independent SoC layer.
//
// Target: a pixel clock that makes this panel's modeline land on 60.0 Hz.
// The modeline below fixes the frame at PANEL_HTOTAL * PANEL_VTOTAL =
// 913 * 510 = 465,630 pixel clocks, so 60 Hz wants 27,937,800 Hz.  Choosing
// the PLL and the ROOT70 divider TOGETHER (both are free) gets essentially
// exactly there:
//     loopDivider 27 + 15/16  ->  24 MHz * 27.9375   = 670,500,000 Hz
//     ROOT70 /24              ->  670,500,000 / 24   =  27,937,500 Hz
//     refresh                 ->  27,937,500/465,630 =      59.99936 Hz
// i.e. 1 part in 93,000 low -- 4 ppm of a frame per second.  (An earlier
// revision fixed ROOT70 at /23 and concluded 60 Hz was unreachable; that only
// held because the divider was pinned.  It is not.)
//
// The same PLL move also carries the OTHER two VIDEO_PLL-sourced roots TOWARD
// their NXP targets rather than away: MIPI_ESC /14 becomes 47.89 MHz (NXP uses
// 48) and its TxClkEsc /3 becomes 15.96 MHz (NXP's comment says 16).
//
// (The VIDEO_PLL fractional-N register config itself -- loopDivider 27 + 15/16
// -- stays in soc/display_clock.h, guarded by PANEL_NEEDS_VIDEO_PLL, because it
// is the bring-up sequence's own input; display_clock.h static_asserts that
// PLL frequency against the two derived frequencies below, so the pairing above
// cannot silently come apart.)
constexpr uint32_t PANEL_ROOT70_LCDIFV2_DIV  = 24u;  // from VIDEO_PLL
constexpr uint32_t PANEL_ROOT71_MIPI_REF_DIV = 1u;   // from OSC_24M
constexpr uint32_t PANEL_ROOT72_MIPI_ESC_DIV = 14u;  // from VIDEO_PLL

// Derived root frequencies the rest of the library consumes.  Spelled as
// literals here (rather than VIDEO_PLL/div) so this header stays free of the
// SoC's PLL constants; display_clock.h checks both against the PLL config it
// owns, so a divider edit on either side fails the BUILD.
constexpr uint32_t PANEL_PIXEL_CLK_HZ    = 27937500u;  // 670,500,000 / 24
constexpr uint32_t PANEL_ESC_ROOT_CLK_HZ = 47892857u;  // 670,500,000 / 14

// Active resolution.
constexpr uint32_t PANEL_WIDTH  = 800u;   // DEMO_PANEL_WIDTH
constexpr uint32_t PANEL_HEIGHT = 480u;   // DEMO_PANEL_HEIGHT

// Blanking, in pixel clocks (H) and lines (V).
constexpr uint32_t PANEL_HFP = 70u;   // DEMO_HFP
constexpr uint32_t PANEL_HSW = 20u;   // DEMO_HSW
constexpr uint32_t PANEL_HBP = 23u;   // DEMO_HBP
constexpr uint32_t PANEL_VFP = 7u;    // DEMO_VFP
constexpr uint32_t PANEL_VSW = 2u;    // DEMO_VSW
constexpr uint32_t PANEL_VBP = 21u;   // DEMO_VBP

// Totals -- what the pixel clock has to cover once per frame.
constexpr uint32_t PANEL_HTOTAL = PANEL_WIDTH + PANEL_HFP + PANEL_HSW + PANEL_HBP;
constexpr uint32_t PANEL_VTOTAL = PANEL_HEIGHT + PANEL_VFP + PANEL_VSW + PANEL_VBP;

// Framebuffer layout.  v1 packs RGB565 tightly, so the pitch is just the active
// width in bytes -- but, like the modeline above, it is needed in two places
// that MUST agree: lcdifv2.cpp programs it into CTRLDESCL3[PITCH] (what the
// scanout DMA strides by) and Display::fillScreen() hands it to the PXP as the
// output surface's pitch (what the fill strides by).  A disagreement would
// paint a sheared picture with nothing to catch it -- the QEMU PXP and LCDIFv2
// models each just believe the pitch they are given -- so it lives here, in the
// one home both sides already read the geometry from.
// v7: a #define (not constexpr) so the cross-TU depth probe in lcdifv2.h can
// token-paste the VALUE into its symbol name (panel_compiled_with_bpp_2), the
// same shape as the rk055 config -- but per-example depth selection is NOT
// offered here: 32 bpp is unvalidated on this panel, and the assert forbids it.
#ifndef PANEL_BYTES_PER_PIXEL
#define PANEL_BYTES_PER_PIXEL 2   // RGB565 -- this panel's only format
#endif
static_assert(PANEL_BYTES_PER_PIXEL == 2,
              "rpi7 supports RGB565 only -- 32 bpp is not validated on this panel");
constexpr uint32_t PANEL_PITCH_BYTES = PANEL_WIDTH * PANEL_BYTES_PER_PIXEL;    // 1600
constexpr uint32_t PANEL_FB_BYTES    = PANEL_PITCH_BYTES * PANEL_HEIGHT;       // 768,000

// --- Compile-time invariants ------------------------------------------------
// These are the checks that turn a future modeline edit into a BUILD failure
// rather than a green gate and a dark panel.
static_assert(PANEL_HTOTAL == 913u, "htotal must stay 800+70+20+23 = 913");
static_assert(PANEL_VTOTAL == 510u, "vtotal must stay 480+7+2+21 = 510");

// LCDIFv2 register field widths (imxrt1176.h): DISP_SIZE DELTA_X/DELTA_Y are
// 12-bit; every HSYN_PARA/VSYN_PARA FP/PW/BP field is 9-bit (masks 0x1FF,
// 0x000FF800 = bits 19:11, 0x7FC00000 = bits 30:22).
static_assert(PANEL_WIDTH  <= 0xFFFu && PANEL_HEIGHT <= 0xFFFu,
              "resolution must fit LCDIFV2_DISP_SIZE's 12-bit DELTA_X/DELTA_Y");
static_assert(PANEL_HFP <= 0x1FFu && PANEL_HSW <= 0x1FFu && PANEL_HBP <= 0x1FFu,
              "H blanking must fit LCDIFV2_HSYN_PARA's 9-bit FP/PW/BP fields");
static_assert(PANEL_VFP <= 0x1FFu && PANEL_VSW <= 0x1FFu && PANEL_VBP <= 0x1FFu,
              "V blanking must fit LCDIFV2_VSYN_PARA's 9-bit FP/PW/BP fields");

// MIPI-DSI DPI register field widths (imxrt1176.h): VBP/VFP are [7:0],
// VACTIVE is [13:0].  (HFP/HBP/HSA are byte counts computed at runtime and
// range-checked there, not here.)
static_assert(PANEL_VFP <= 0xFFu && PANEL_VBP <= 0xFFu,
              "V blanking must fit the DSI DPI VFP/VBP 8-bit registers");
static_assert(PANEL_HEIGHT <= 0x3FFFu,
              "panel height must fit the DSI DPI VACTIVE 14-bit register");

// The framebuffer stride has to survive two 16-bit fields: LCDIFv2's
// CTRLDESCL3[PITCH] (mask 0x0000FFFF, imxrt1176.h) and PXPSurface::pitch
// (uint16_t, PXP.h).  Either would truncate silently.
static_assert(PANEL_PITCH_BYTES <= 0xFFFFu,
              "pitch must fit LCDIFV2_CTRLDESCL3[PITCH] and PXPSurface::pitch (both 16-bit)");

// 1600 is already a multiple of 32, so the SDK's FRAME_BUFFER_ALIGN of 32 costs
// no padding and the pitch stays equal to the active width in bytes -- which
// the flat FB_SUM walk in the gate depends on.
static_assert(PANEL_PITCH_BYTES % 32u == 0u,
              "pitch must be 32-byte aligned so the scanout stride needs no padding");

#else
#error "panel_config (rpi7) targets the i.MX RT1176 (__IMXRT1176__)"
#endif
