/* display_clock.cpp - VIDEO_PLL + LCDIFv2/MIPI-DSI clock-root bring-up
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * See display_clock.h for the fact-source attribution.  Every register name
 * comes from the core's imxrt1176.h (pulled in via <Arduino.h>); the bring-up
 * mirrors the NXP SDK sequence cited inline.
 *
 * === PATH DECISION: direct-register mode (CONTROL_MODE = 1) =================
 * imxrt1176.h notes the VIDEO PLL fractional-N config can be written either via
 * the ANATOP AI protocol (as fsl_clock.c CLOCK_InitVideoPll() does at runtime)
 * or via the direct DIV_SELECT/NUM/DENOM registers when
 * PLL_VIDEO_CTRL.CONTROL_MODE = 1, and it leaves the choice to Task 6.  We use
 * direct-register mode because:
 *   - it is the register surface the core actually exposes for the VIDEO PLL
 *     (imxrt1176.h has NO VIDEO AI CTRL/WDATA/RDATA registers, only the direct
 *     DIV_SELECT/NUM/DENOM + CONTROL_MODE), and
 *   - it is what the qemu2 ANADIG model implements (plain register file; STABLE
 *     forced set on read).
 * The observable register ORDER below still mirrors CLOCK_InitVideoPll()
 * (gate/disable -> program divider -> sw-enable -> wait STABLE -> ungate).
 * Writing DIV_SELECT/NUM/DENOM directly mirrors CLOCK_GPC_SetVideoPllOutputFreq()
 * (fsl_clock.c), which is the SDK's own direct-register path (it sets
 * CONTROL_MODE and writes exactly these three registers).
 *
 * HW-to-confirm at Task 14: the AI-only settling steps CLOCK_InitVideoPll()
 * performs -- PLL-LDO enable (PMU_StaticEnablePllLdo), output BYPASS, and the
 * hold-ring toggle -- are NOT reachable through the direct registers.  On real
 * silicon they are expected to be handled by the boot ROM / GPC defaults (this
 * mirrors how the SDRAM bring-up relies on the boot-ROM-configured SYS_PLL2 and
 * PFDs -- see the rt1176-sdram-semc notes).  If direct mode does not lock on the
 * board, Task 14 is where the AI-protocol registers get added to the core.
 *
 * === FREQUENCY PLAN =========================================================
 * The numbers themselves live in display_clock.h (DISPLAY_VIDEO_PLL_* and the
 * three DISPLAY_ROOT7n_*_DIV constants), because mipi_dsi.cpp needs them too
 * and a second copy would be free to drift.  This block explains them.
 *
 * VIDEO_PLL, per the fsl_clock.c CLOCK_CalcAvPllFreq() formula (comment lines
 * ~917-925):
 *     Fvco = 24MHz * (loopDivider + numerator/denominator) / 2^postDivider
 *   loopDivider = 27, numerator = denominator * 15/16, denominator = 0x0FFFFFFF,
 *   postDivider = 0  ->  24MHz * (27 + 15/16) = 24MHz * 27.9375 = 670.5 MHz.
 *   (loopDivider range is 27..54.  postDivider is fixed 0: the direct-register
 *    set exposes no post-divider field, so the VIDEO_PLL output equals the VCO.)
 *
 *   root                          source      divide  frequency    intended target
 *   ROOT70 LCDIFv2 pixel          VIDEO_PLL     /24   27.9375 MHz  60.0 Hz on this panel (*)
 *   ROOT71 MIPI_REF (D-PHY ref)   OSC_24M       / 1   24.000 MHz   24 MHz D-PHY ref (SDK) (**)
 *   ROOT72 MIPI_ESC               VIDEO_PLL     /14   47.893 MHz   48 MHz escape (SDK)   (***)
 *
 *   ("frequency" is what this driver actually produces; "intended target" is the
 *    value it aims to approximate.)
 *
 *   (*)   ROOT70 feeds the LCDIFv2 pixel clock AND (via DISPLAY_PIXEL_CLK_HZ) the
 *         DSI host's DPI byte-count arithmetic, so it is sized from the modeline
 *         in display_timing.h -- NXP's validated RPi-7" one, PANEL_HTOTAL 913 x
 *         PANEL_VTOTAL 510 = 465,630 pixel clocks per frame.  60 Hz therefore
 *         wants 465,630 * 60 = 27,937,800 Hz.  The PLL fraction and the ROOT70
 *         divider were chosen TOGETHER to sit on that:
 *             24 MHz * (27 + 15/16) = 670,500,000 Hz
 *             670,500,000 / 24      =  27,937,500 Hz
 *             27,937,500 / 465,630  =      59.99936 Hz
 *         -- 300 Hz of pixel clock low, i.e. 4 ppm of refresh, ~11 ppm.  For
 *         reference BOARD_InitLcdifClock() reaches ~28 MHz for this panel as
 *         PLL_528 / 19 = 27.789 MHz, which is 0.5% off 60 Hz; this is 130x
 *         closer.  Still HW-to-confirm at Task 14 -- the panel is the only
 *         oracle for what it will actually sync to.
 *         (History: Task 8 used /25 = 25.98 MHz from the mainline-Linux
 *         modeline, which is arithmetically impossible through this SoC's DSI
 *         host -- see the "DPI H-TIMING" block in mipi_dsi.cpp.  Task 10b first
 *         moved to /23 = 28.24 MHz = 60.65 Hz while holding the PLL fixed; once
 *         the PLL fraction is treated as free too, 60.0 Hz is reachable and
 *         strictly better, which is what this is.)
 *   (**)  ROOT71 is the D-PHY PLL *reference*, and it is the one root that must
 *         NOT come from VIDEO_PLL: at VIDEO_PLL / 27 = 24,055,555 Hz it cleared
 *         the RM 49.3.5.2 input-divider floor (24 MHz with CN = 1) by only
 *         55 kHz, and it injected VIDEO_PLL's fractional-N jitter straight into
 *         the PHY reference.  BOARD_InitMipiDsiClock() sources it from OSC_24M
 *         (mux = 1, div = 1 -> exactly 24,000,000 Hz) and so do we.  The mux
 *         value is fsl_clock.h kCLOCK_MIPI_REF_ClockRoot_MuxOsc24MOut = 1U
 *         (CCM_CLOCK_ROOT_MUX_OSC_24M in imxrt1176.h).
 *   (***) BOARD_InitMipiDsiClock() sources the escape clock from PLL_528/11
 *         (48 MHz); this file keeps it on VIDEO_PLL (mux = 7).  The 670.5 MHz
 *         PLL brings it to 47.893 MHz -- within 0.2% of the SDK's 48 MHz (the
 *         649.5 MHz PLL gave 46.393, 3.4% off).  The MIPI-DSI clock group then
 *         divides it by 3 for TxClkEsc = 15.964 MHz, against the SDK comment's
 *         nominal 16 MHz and inside the 12-20 MHz band it quotes (mipi_dsi.cpp
 *         does that divide).  HW-to-confirm.
 */
#include "display_clock.h"
#if defined(__IMXRT1176__)

namespace {
// CCM clock-root CONTROL layout (matches qemu2 imxrt_ccm and the Task-5 probe):
//   MUX [10:8], DIV [7:0];  output = source / (DIV_field + 1).
constexpr uint32_t ROOT_MUX_SHIFT = 8u;
constexpr uint32_t ROOT_DIV_MASK  = 0xFFu;
constexpr uint32_t root_ctrl(uint32_t mux, uint32_t divide) {
  return (mux << ROOT_MUX_SHIFT) | ((divide - 1u) & ROOT_DIV_MASK);
}
// Decode the divider back out of an encoded CONTROL word -- used only by the
// static_asserts below, which check the round trip.
constexpr uint32_t root_ctrl_divide(uint32_t ctrl) {
  return (ctrl & ROOT_DIV_MASK) + 1u;
}
constexpr uint32_t ROOT70_LCDIFV2_VAL =
    root_ctrl(CCM_CLOCK_ROOT_MUX_VIDEO_PLL, DISPLAY_ROOT70_LCDIFV2_DIV);
constexpr uint32_t ROOT71_MIPI_REF_VAL =
    root_ctrl(CCM_CLOCK_ROOT_MUX_OSC_24M, DISPLAY_ROOT71_MIPI_REF_DIV);
constexpr uint32_t ROOT72_MIPI_ESC_VAL =
    root_ctrl(CCM_CLOCK_ROOT_MUX_VIDEO_PLL, DISPLAY_ROOT72_MIPI_ESC_DIV);

// The register words actually written must decode back to the dividers the
// exported frequencies in display_clock.h were derived from.  Without this a
// divider too large for the 8-bit DIV field would silently wrap and every
// downstream frequency would be a lie -- and the QEMU CCM model, being a plain
// register file, would happily read it back and pass the gate.
static_assert(root_ctrl_divide(ROOT70_LCDIFV2_VAL) == DISPLAY_ROOT70_LCDIFV2_DIV,
              "ROOT70 CONTROL word must encode DISPLAY_ROOT70_LCDIFV2_DIV");
static_assert(root_ctrl_divide(ROOT71_MIPI_REF_VAL) == DISPLAY_ROOT71_MIPI_REF_DIV,
              "ROOT71 CONTROL word must encode DISPLAY_ROOT71_MIPI_REF_DIV");
static_assert(root_ctrl_divide(ROOT72_MIPI_ESC_VAL) == DISPLAY_ROOT72_MIPI_ESC_DIV,
              "ROOT72 CONTROL word must encode DISPLAY_ROOT72_MIPI_ESC_DIV");

// Bounded STABLE poll: a hard spin cap so a future model/silicon regression
// fails PLL_OK instead of hanging QEMU forever.  The QEMU ANADIG model reports
// STABLE on the first read, so this normally exits on the first iteration.
constexpr uint32_t PLL_STABLE_SPIN_CAP = 100000u;
}  // namespace

bool displayClockInit() {
  // === VIDEO PLL bring-up (direct-register mode) =========================
  // Mirrors fsl_clock.c CLOCK_InitVideoPll()'s observable register order,
  // rendered through the direct DIV_SELECT/NUM/DENOM registers (see header).

  // 1. Take direct control of the fractional-N divider (mirrors
  //    CLOCK_GPC_SetVideoPllOutputFreq(), which sets CONTROL_MODE).
  ANADIG_PLL_VIDEO_CTRL |= ANADIG_PLL_VIDEO_CTRL_CONTROL_MODE;

  // 2. Gate + disable the output while we reprogram it (the direct-mode
  //    analog of CLOCK_InitVideoPll()'s pre-config bypass / power-down).
  ANADIG_PLL_VIDEO_CTRL |= ANADIG_PLL_VIDEO_CTRL_GATE;
  ANADIG_PLL_VIDEO_CTRL &= ~ANADIG_PLL_VIDEO_CTRL_ENABLE_CLK;

  // 3. Program the fractional-N divider.  Write order (denominator,
  //    numerator, div-select) matches ANATOP_PllConfigure() in fsl_clock.c.
  ANADIG_PLL_VIDEO_DENOMINATOR = DISPLAY_VIDEO_PLL_DENOM   & ANADIG_PLL_VIDEO_DENOM_MASK;
  ANADIG_PLL_VIDEO_NUMERATOR   = DISPLAY_VIDEO_PLL_NUM     & ANADIG_PLL_VIDEO_NUM_MASK;
  ANADIG_PLL_VIDEO_DIV_SELECT  = DISPLAY_VIDEO_PLL_DIV_SEL & ANADIG_PLL_VIDEO_DIV_SELECT_MASK;

  // 4. Sw-enable the PLL clock (mirrors ANATOP_VideoPllSwEnClk(true)).
  ANADIG_PLL_VIDEO_CTRL |= ANADIG_PLL_VIDEO_CTRL_ENABLE_CLK;

  // 5. Wait for lock -- BOUNDED (mirrors CLOCK_InitVideoPll()'s "wait for PLL
  //    locked" do/while, but capped so a regression cannot hang QEMU).
  uint32_t spins = 0;
  while (!(ANADIG_PLL_VIDEO_CTRL & ANADIG_PLL_VIDEO_CTRL_STABLE) &&
         ++spins < PLL_STABLE_SPIN_CAP) {
    // spin until STABLE or the cap trips
  }
  const bool lock = (ANADIG_PLL_VIDEO_CTRL & ANADIG_PLL_VIDEO_CTRL_STABLE) != 0;

  // 6. Ungate the PLL output (mirrors ANATOP_VideoPllGate(false)).
  ANADIG_PLL_VIDEO_CTRL &= ~ANADIG_PLL_VIDEO_CTRL_GATE;

  // === CCM clock roots: LCDIFv2 pixel + MIPI D-PHY ref + MIPI escape ======
  // ROOT70 and ROOT72 are muxed to VIDEO_PLL (mux = 7); ROOT71 to OSC_24M
  // (mux = 1), because the D-PHY PLL reference must not carry VIDEO_PLL's
  // fractional-N jitter -- see (**) in the FREQUENCY PLAN block above.  Read
  // each back to confirm the CCM accepted the config -- these roots are the
  // register file the LCDIFv2 and MIPI-DSI drivers (Tasks 8/10) will rely on.
  CCM_CLOCK_ROOT70_CONTROL = ROOT70_LCDIFV2_VAL;
  CCM_CLOCK_ROOT71_CONTROL = ROOT71_MIPI_REF_VAL;
  CCM_CLOCK_ROOT72_CONTROL = ROOT72_MIPI_ESC_VAL;
  const bool roots_ok =
      (CCM_CLOCK_ROOT70_CONTROL == ROOT70_LCDIFV2_VAL) &&
      (CCM_CLOCK_ROOT71_CONTROL == ROOT71_MIPI_REF_VAL) &&
      (CCM_CLOCK_ROOT72_CONTROL == ROOT72_MIPI_ESC_VAL);

  // === Peripheral clock gates ============================================
  // Ungate LCDIFv2 (LPCG130) + MIPI-DSI host (LPCG131).  DIRECT bit0 = ON,
  // matching every other core driver (e.g. dac.c: CCM_LPCG57_DIRECT = 1).
  CCM_LPCG130_DIRECT = 1u;
  CCM_LPCG131_DIRECT = 1u;

  return lock && roots_ok;
}

#endif
