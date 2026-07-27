/* soc/display_clock.h - VIDEO_PLL + LCDIFv2/MIPI-DSI clock-root bring-up, and
 *                       the ONE clock plan the display pipeline is built from
 *                       (i.MX RT1176).  Panel-INDEPENDENT: which SOURCE each
 *                       root takes, and whether a PLL has to be brought up at
 *                       all, come from the selected panel's panel_config.h.
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * displayClockInit() brings up the ANATOP VIDEO PLL and the three CCM clock
 * roots the display pipeline needs -- LCDIFv2 pixel (ROOT70), MIPI-DSI D-PHY
 * reference (ROOT71) and MIPI-DSI escape (ROOT72) -- then ungates the LCDIFv2
 * and MIPI-DSI host peripheral clocks (LPCG130 / LPCG131).  The VIDEO PLL feeds
 * BOTH the LCDIFv2 (Task 8) and the MIPI-DSI host (Task 10), so the bring-up
 * lives in its own translation unit rather than inside either driver.
 *
 * This header also EXPORTS the clock plan (PLL config, the three root dividers
 * and the frequencies they produce).  mipi_dsi.cpp needs those frequencies as
 * numbers -- for the D-PHY PLL divider search and for DSI_SetDpiConfig()'s
 * pixel-clocks -> DSI-bytes conversion -- and used to restate them as its own
 * literals.  That is exactly the drift the QEMU gate CANNOT catch (the CCM
 * roots and the DPI registers are plain RW storage in the models), so the
 * dividers are declared once here and everything downstream derives from them.
 *
 * Fact-source (transcribed, NOT invented -- per-value citations in the .cpp):
 *   - PLL bring-up SEQUENCE + fractional-N formula:
 *       mcuxsdk devices/RT/RT1170/MIMXRT1176/drivers/fsl_clock.c
 *       CLOCK_InitVideoPll() / CLOCK_CalcAvPllFreq() /
 *       CLOCK_GPC_SetVideoPllOutputFreq()
 *   - display clock-root targets (pixel / D-PHY ref / escape) + the mux values:
 *       mcuxsdk-examples _boards/evkbmimxrt1170/display_support.c
 *       BOARD_InitLcdifClock() / BOARD_InitMipiDsiClock() (DEMO_PANEL_RASPI_7INCH)
 *       mcuxsdk .../fsl_clock.h kCLOCK_{LCDIFV2,MIPI_REF,MIPI_ESC}_ClockRoot_Mux*
 *
 * The frequency values are a HW-to-confirm starting point (Task 14 confirmed
 * the LOCK; the exact output frequencies remain panel-confirmed).  QEMU's
 * ANADIG model gates PLL_VIDEO STABLE on the AI-protocol POWER_UP (a
 * direct-register bring-up never locks, matching silicon) and its CCM roots are
 * a plain read/write register file, so the gate proves the bring-up SEQUENCE is
 * well-formed (LDO + AI configure -> poll STABLE -> configure roots/LPCGs, no
 * fault), NOT the real 27.9375 MHz pixel / 24 MHz D-PHY reference frequencies.
 */
#pragma once
#include <Arduino.h>
#include "panel_config.h"
#if defined(__IMXRT1176__)

// === Clock sources ==========================================================
// The board's 24 MHz crystal (BOARD_XTAL0_CLK_HZ in the SDK board files).  It
// is both the VIDEO PLL's input reference and -- routed through ROOT71 -- the
// MIPI D-PHY PLL's reference.
constexpr uint32_t DISPLAY_OSC_24M_HZ = 24000000u;

// === VIDEO PLL fractional-N config ==========================================
// fsl_clock.c CLOCK_CalcAvPllFreq():
//     Fvco = 24MHz * (loopDivider + numerator/denominator) / 2^postDivider
// with postDivider fixed at 0 (the direct-register set exposes no post-divider
// field, so the VIDEO_PLL output equals the VCO).  loopDivider's valid range is
// 27..54.
//
// Target: a pixel clock that makes this panel's modeline land on 60.0 Hz.
// panel_config.h fixes the frame at PANEL_HTOTAL * PANEL_VTOTAL =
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
constexpr uint32_t DISPLAY_VIDEO_PLL_DENOM   = 0x0FFFFFFFu;   // 2^28 - 1 (SDK denominator)
// numerator = denominator * 15/16.  Written as a 64-bit product so the intent
// ("fifteen sixteenths", not "denominator/16 scaled by 15") is exact and the
// multiply cannot overflow: 268,435,455 * 15 / 16 = 251,658,239.
constexpr uint32_t DISPLAY_VIDEO_PLL_NUM =
    (uint32_t)(((uint64_t)DISPLAY_VIDEO_PLL_DENOM * 15u) / 16u);
constexpr uint32_t DISPLAY_VIDEO_PLL_DIV_SEL = 27u;           // loopDivider (valid 27..54)

// Nominal VIDEO_PLL output, and the exact value the register config produces.
// They differ by 1 Hz: the integer numerator above is 1/16 of a denominator
// count short of a true 15/16, so the hardware lands on 670,499,999.96 Hz.
// Everything downstream uses the nominal figure; the static_assert below is
// what keeps the two from ever diverging by more than that rounding.
constexpr uint32_t DISPLAY_VIDEO_PLL_HZ = 670500000u;
constexpr uint32_t displayVideoPllHzFromConfig() {
  return (uint32_t)((uint64_t)DISPLAY_OSC_24M_HZ * DISPLAY_VIDEO_PLL_DIV_SEL +
                    ((uint64_t)DISPLAY_OSC_24M_HZ * DISPLAY_VIDEO_PLL_NUM) /
                        DISPLAY_VIDEO_PLL_DENOM);
}

// === CCM clock-root dividers ================================================
// CCM root output = source / divider (the CONTROL register's DIV field holds
// divider-1; display_clock.cpp encodes that and static_asserts the round trip).
constexpr uint32_t DISPLAY_ROOT70_LCDIFV2_DIV  = 24u;  // from VIDEO_PLL
constexpr uint32_t DISPLAY_ROOT71_MIPI_REF_DIV = 1u;   // from OSC_24M
constexpr uint32_t DISPLAY_ROOT72_MIPI_ESC_DIV = 14u;  // from VIDEO_PLL

// === Derived root frequencies (what the rest of the library consumes) =======
constexpr uint32_t DISPLAY_PIXEL_CLK_HZ =
    DISPLAY_VIDEO_PLL_HZ / DISPLAY_ROOT70_LCDIFV2_DIV;      // 27,937,500 Hz
constexpr uint32_t DISPLAY_DPHY_REF_CLK_HZ =
    DISPLAY_OSC_24M_HZ / DISPLAY_ROOT71_MIPI_REF_DIV;       // 24,000,000 Hz
constexpr uint32_t DISPLAY_ESC_ROOT_CLK_HZ =
    DISPLAY_VIDEO_PLL_HZ / DISPLAY_ROOT72_MIPI_ESC_DIV;     // 47,892,857 Hz

// Refresh rate this clock plan gives the panel_config.h modeline, in
// milli-Hz (integer, so it can be asserted on).  59,999 mHz = 59.999 Hz.
constexpr uint32_t DISPLAY_REFRESH_MILLIHZ =
    (uint32_t)(((uint64_t)DISPLAY_PIXEL_CLK_HZ * 1000u) /
               ((uint64_t)PANEL_HTOTAL * PANEL_VTOTAL));

// --- Compile-time invariants ------------------------------------------------
// A divider or PLL edit that breaks the pipeline now fails the BUILD.  It has
// to: the QEMU CCM model is a plain register file and the DPI registers are
// plain RW, so a wrong clock plan produces a fully GREEN gate and a dark panel.
static_assert(DISPLAY_VIDEO_PLL_DIV_SEL >= 27u && DISPLAY_VIDEO_PLL_DIV_SEL <= 54u,
              "VIDEO PLL loopDivider must be in 27..54 (fsl_clock.c)");
static_assert(DISPLAY_VIDEO_PLL_NUM < DISPLAY_VIDEO_PLL_DENOM,
              "VIDEO PLL numerator must be below the denominator (proper fraction)");
static_assert(DISPLAY_VIDEO_PLL_NUM <= 0x3FFFFFFFu && DISPLAY_VIDEO_PLL_DENOM <= 0x3FFFFFFFu,
              "VIDEO PLL NUM/DENOM must fit the 30-bit ANADIG registers");
// The nominal frequency everything derives from must be what the register
// config actually asks the PLL for (1 Hz of integer-numerator rounding).
static_assert(displayVideoPllHzFromConfig() + 1u >= DISPLAY_VIDEO_PLL_HZ &&
              displayVideoPllHzFromConfig() <= DISPLAY_VIDEO_PLL_HZ + 1u,
              "DISPLAY_VIDEO_PLL_HZ must match the DIV_SEL/NUM/DENOM config");
static_assert(DISPLAY_ROOT70_LCDIFV2_DIV >= 1u && DISPLAY_ROOT70_LCDIFV2_DIV <= 256u &&
              DISPLAY_ROOT71_MIPI_REF_DIV >= 1u && DISPLAY_ROOT71_MIPI_REF_DIV <= 256u &&
              DISPLAY_ROOT72_MIPI_ESC_DIV >= 1u && DISPLAY_ROOT72_MIPI_ESC_DIV <= 256u,
              "CCM clock-root dividers must fit the 8-bit DIV field (1..256)");
// THE cross-check between this file and panel_config.h: the pixel clock has
// to actually paint that modeline at a plausible refresh rate.
static_assert(DISPLAY_REFRESH_MILLIHZ >= 55000u && DISPLAY_REFRESH_MILLIHZ <= 65000u,
              "pixel clock / (PANEL_HTOTAL * PANEL_VTOTAL) must land near 60 Hz");

// Bring up VIDEO_PLL (ANATOP AI protocol, only where the selected panel's
// PANEL_NEEDS_VIDEO_PLL asks for it) + the LCDIFv2/MIPI clock roots, and ungate
// LPCG130/131.  Returns true iff the PLL reported STABLE within the spin cap
// AND every clock root read back the value we wrote -- with no PLL to bring up
// there is no lock step to fail, so the root read-back is the whole test.  The
// AI-protocol lock is HW-verified at Task 14 (the direct-register path it
// replaced never locked on silicon); the real output frequencies stay
// panel-confirmed.
bool displayClockInit();

#else
#error "display_clock targets the i.MX RT1176 (__IMXRT1176__)"
#endif
