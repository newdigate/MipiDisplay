/* soc/display_clock.h - VIDEO_PLL + LCDIFv2/MIPI-DSI clock-root bring-up, and
 *                       the ONE clock plan the display pipeline is built from
 *                       (i.MX RT1176).  Panel-INDEPENDENT: which SOURCE each
 *                       root takes, and whether a PLL has to be brought up at
 *                       all, come from the selected panel's panel_config.h.
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * displayClockInit() brings up the three CCM clock roots the display pipeline
 * needs -- LCDIFv2 pixel (ROOT70), MIPI-DSI D-PHY reference (ROOT71) and
 * MIPI-DSI escape (ROOT72) -- plus, for a panel whose plan asks for it
 * (PANEL_NEEDS_VIDEO_PLL), the ANATOP VIDEO PLL that feeds them; then it
 * ungates the LCDIFv2 and MIPI-DSI host peripheral clocks (LPCG130 / LPCG131).
 * Those roots feed BOTH the LCDIFv2 (Task 8) and the MIPI-DSI host (Task 10),
 * so the bring-up lives in its own translation unit rather than inside either
 * driver.
 *
 * WHERE THE NUMBERS LIVE: the clock PLAN -- which source each root takes, the
 * divider off it and the frequency that produces -- is a panel property and
 * lives in panels/<panel>/panel_config.h.  This header owns only what is
 * panel-independent: the crystal, the VIDEO_PLL register config (guarded), and
 * the compile-time welds between the two.  mipi_dsi.cpp needs those frequencies
 * as numbers -- for the D-PHY PLL divider search and for DSI_SetDpiConfig()'s
 * pixel-clocks -> DSI-bytes conversion -- and used to restate them as its own
 * literals.  That is exactly the drift the QEMU gate CANNOT catch (the CCM
 * roots and the DPI registers are plain RW storage in the models), so each
 * number has exactly one home and everything downstream derives from it.
 *
 * Fact-source (transcribed, NOT invented -- per-value citations in the .cpp):
 *   - PLL bring-up SEQUENCE + fractional-N formula:
 *       mcuxsdk devices/RT/RT1170/MIMXRT1176/drivers/fsl_clock.c
 *       CLOCK_InitVideoPll() / CLOCK_CalcAvPllFreq() /
 *       CLOCK_GPC_SetVideoPllOutputFreq()
 *   - display clock-root targets (pixel / D-PHY ref / escape) + the mux values:
 *       mcuxsdk-examples _boards/evkbmimxrt1170/display_support.c
 *       BOARD_InitLcdifClock() / BOARD_InitMipiDsiClock() (per DEMO_PANEL; the
 *       selected panel's own panel_config.h cites the branch it transcribed)
 *       mcuxsdk .../fsl_clock.h kCLOCK_{LCDIFV2,MIPI_REF,MIPI_ESC}_ClockRoot_Mux*
 *
 * The frequency values are a HW-to-confirm starting point (Task 14 confirmed
 * the LOCK; the exact output frequencies remain panel-confirmed).  QEMU's
 * ANADIG model gates PLL_VIDEO STABLE on the AI-protocol POWER_UP (a
 * direct-register bring-up never locks, matching silicon) and its CCM roots are
 * a plain read/write register file, so the gate proves the bring-up SEQUENCE is
 * well-formed (LDO + AI configure -> poll STABLE -> configure roots/LPCGs, no
 * fault), NOT the real pixel / D-PHY reference frequencies.
 */
#pragma once
#include <Arduino.h>
#include "panel_config.h"
#if defined(__IMXRT1176__)

// === Clock sources ==========================================================
// SoC/board facts, identical for every panel on this part -- so they live here
// and a panel config derives from them rather than restating them.
//
// The board's 24 MHz crystal (BOARD_XTAL0_CLK_HZ in the SDK board files).  It
// is both the VIDEO PLL's input reference and -- routed through ROOT71 -- the
// MIPI D-PHY PLL's reference.
constexpr uint32_t DISPLAY_OSC_24M_HZ = 24000000u;

// SYS_PLL2 ("PLL_528"), which the boot ROM brings up before any firmware runs.
// A panel plan that avoids the VIDEO_PLL sources its display roots from this
// instead.  Its frequency is FIXED by the part, not chosen: mcuxsdk
// devices/RT/RT1170/MIMXRT1176/drivers/fsl_clock.h defines
//     SYS_PLL2_FREQ = XTAL_FREQ * SYS_PLL2_MFI = 24 MHz * 22
// (a fixed-MFI integer PLL -- there is no fractional divider to retune), which
// is written out here as that same product so the 528 stays anchored to the
// crystal above rather than being a free-floating literal.
constexpr uint32_t DISPLAY_SYS_PLL2_HZ = DISPLAY_OSC_24M_HZ * 22u;   // 528,000,000 Hz
static_assert(DISPLAY_SYS_PLL2_HZ == 528000000u,
              "SYS_PLL2 is 24 MHz * 22 = 528 MHz (fsl_clock.h SYS_PLL2_FREQ)");

#if PANEL_NEEDS_VIDEO_PLL
// === VIDEO PLL fractional-N config ==========================================
// Only compiled for a panel whose clock plan actually sources a root from
// VIDEO_PLL.  A panel that runs off a PLL the boot ROM already locked never
// reaches any of this, and leaving the constants visible there would invite
// somebody to derive a frequency from a PLL that is not running.
//
// fsl_clock.c CLOCK_CalcAvPllFreq():
//     Fvco = 24MHz * (loopDivider + numerator/denominator) / 2^postDivider
// with postDivider fixed at 0 (the direct-register set exposes no post-divider
// field, so the VIDEO_PLL output equals the VCO).  loopDivider's valid range is
// 27..54.
//
// WHY these particular values: the multiplier and the selected panel's ROOT70
// divider were chosen TOGETHER to land that panel's modeline on its target
// refresh rate.  That derivation is a panel fact and lives with the dividers,
// in panels/<panel>/panel_config.h's clock-plan block; the two are welded
// together by the PANEL_PIXEL_CLK_HZ / PANEL_ESC_ROOT_CLK_HZ static_asserts
// below, so neither side can be edited alone.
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

// The weld between this PLL config and the panel's clock plan.  The panel
// declares the dividers AND the frequencies they produce; this file owns the
// PLL those dividers hang off.  Asserting the two against each other is what
// makes it safe for the panel to spell its frequencies as literals -- edit
// either side alone and the BUILD fails, which is the only place it CAN fail:
// the QEMU CCM model is a plain register file, so a wrong clock plan otherwise
// produces a fully GREEN gate and a dark panel.
static_assert(DISPLAY_VIDEO_PLL_HZ / PANEL_ROOT70_LCDIFV2_DIV == PANEL_PIXEL_CLK_HZ,
              "PANEL_PIXEL_CLK_HZ must equal VIDEO_PLL / PANEL_ROOT70_LCDIFV2_DIV");
static_assert(DISPLAY_VIDEO_PLL_HZ / PANEL_ROOT72_MIPI_ESC_DIV == PANEL_ESC_ROOT_CLK_HZ,
              "PANEL_ESC_ROOT_CLK_HZ must equal VIDEO_PLL / PANEL_ROOT72_MIPI_ESC_DIV");

#else  // !PANEL_NEEDS_VIDEO_PLL

// The same weld for a panel that skips the VIDEO_PLL: it sources its display
// roots from SYS_PLL2, so the frequencies it declares must be what SYS_PLL2
// divided by its own dividers actually produces.
//
// AND -- the constraint that makes the runtime check honest -- those roots must
// actually BE on SYS_PLL2.  displayClockInit()'s no-VIDEO_PLL path hardcodes
// SYS_PLL2_CTRL @ 0x40C84240 as the source it verifies is alive; a panel that
// sourced ROOT70/72 from some other PLL would sail past a check aimed at a PLL
// it does not use.  Enforced HERE rather than in the panel config for the same
// reason as the ROOT71 assert below: the assumption belongs to the soc/ code
// that makes it, so it holds for EVERY panel, including ones not written yet.
// (mux 4 = MuxSysPll2Out, fsl_clock.h kCLOCK_{LCDIFV2,MIPI_ESC}_ClockRoot_Mux*.)
static_assert(PANEL_ROOT70_LCDIFV2_MUX == 4u && PANEL_ROOT72_MIPI_ESC_MUX == 4u,
              "displayClockInit()'s no-VIDEO_PLL path verifies SYS_PLL2 "
              "(0x40C84240); a panel sourcing these roots elsewhere must move "
              "that check too");
static_assert(DISPLAY_SYS_PLL2_HZ / PANEL_ROOT70_LCDIFV2_DIV == PANEL_PIXEL_CLK_HZ,
              "PANEL_PIXEL_CLK_HZ must equal SYS_PLL2 / PANEL_ROOT70_LCDIFV2_DIV");
static_assert(DISPLAY_SYS_PLL2_HZ / PANEL_ROOT72_MIPI_ESC_DIV == PANEL_ESC_ROOT_CLK_HZ,
              "PANEL_ESC_ROOT_CLK_HZ must equal SYS_PLL2 / PANEL_ROOT72_MIPI_ESC_DIV");

#endif  // PANEL_NEEDS_VIDEO_PLL

// === Derived root frequencies (what the rest of the library consumes) =======
// The pixel clock (ROOT70) and the escape root (ROOT72) are PANEL properties --
// their source PLL differs per panel, so the panel declares both the divider
// and the frequency (PANEL_PIXEL_CLK_HZ / PANEL_ESC_ROOT_CLK_HZ) and nothing is
// re-derived here.
//
// The D-PHY reference (ROOT71) is the one root that is NOT a free panel choice:
// it must come from the crystal, not from a PLL, or the D-PHY PLL inherits that
// PLL's jitter.  Every panel therefore sets mux 1 (OSC_24M), and the frequency
// is a SoC fact divided by the panel's divider -- so it is derived here.
static_assert(PANEL_ROOT71_MIPI_REF_MUX == 1u,
              "the D-PHY reference must stay on OSC_24M (mux 1); "
              "DISPLAY_DPHY_REF_CLK_HZ below assumes it");
constexpr uint32_t DISPLAY_DPHY_REF_CLK_HZ =
    DISPLAY_OSC_24M_HZ / PANEL_ROOT71_MIPI_REF_DIV;         // 24,000,000 Hz

// Refresh rate this clock plan gives the panel_config.h modeline, in
// milli-Hz (integer, so it can be asserted on -- e.g. 59,999 mHz = 59.999 Hz).
constexpr uint32_t DISPLAY_REFRESH_MILLIHZ =
    (uint32_t)(((uint64_t)PANEL_PIXEL_CLK_HZ * 1000u) /
               ((uint64_t)PANEL_HTOTAL * PANEL_VTOTAL));

// --- Compile-time invariants ------------------------------------------------
static_assert(PANEL_ROOT70_LCDIFV2_DIV >= 1u && PANEL_ROOT70_LCDIFV2_DIV <= 256u &&
              PANEL_ROOT71_MIPI_REF_DIV >= 1u && PANEL_ROOT71_MIPI_REF_DIV <= 256u &&
              PANEL_ROOT72_MIPI_ESC_DIV >= 1u && PANEL_ROOT72_MIPI_ESC_DIV <= 256u,
              "CCM clock-root dividers must fit the 8-bit DIV field (1..256)");
// THE cross-check between the clock plan and the modeline: the pixel clock has
// to actually paint that modeline at a plausible refresh rate.  Deliberately a
// BAND, not a value -- panels differ (this SoC's integer root dividers do not
// hit 60.000 Hz for every modeline, and NXP's own divider choices do not try).
static_assert(DISPLAY_REFRESH_MILLIHZ >= 55000u && DISPLAY_REFRESH_MILLIHZ <= 65000u,
              "pixel clock / (PANEL_HTOTAL * PANEL_VTOTAL) must land near 60 Hz");

// Bring up VIDEO_PLL (ANATOP AI protocol, only where the selected panel's
// PANEL_NEEDS_VIDEO_PLL asks for it) + the LCDIFv2/MIPI clock roots, and ungate
// LPCG130/131.  Returns true iff the roots' clock SOURCE is confirmed good AND
// every clock root read back the value we wrote.
//
// "Source good" means different work on the two paths, but never nothing:
//   - PANEL_NEEDS_VIDEO_PLL: the PLL reported STABLE within the spin cap.  The
//     AI-protocol lock is HW-verified at Task 14 (the direct-register path it
//     replaced never locked on silicon).
//   - otherwise: the boot-ROM-started PLL the roots select is read back stable,
//     ungated and unbypassed.  The root read-back alone would NOT do -- a CCM
//     CONTROL register latches a mux selection whether or not the source behind
//     it is alive.
// The real output frequencies stay panel-confirmed either way.
bool displayClockInit();

#else
#error "display_clock targets the i.MX RT1176 (__IMXRT1176__)"
#endif
