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
 * === FREQUENCY PLAN (all three roots sourced from VIDEO_PLL, mux = 7) =======
 * VIDEO_PLL, per the fsl_clock.c CLOCK_CalcAvPllFreq() formula (comment lines
 * ~917-925):
 *     Fvco = 24MHz * (loopDivider + numerator/denominator) / 2^postDivider
 *   loopDivider = 27, numerator = denominator/16, denominator = 0x0FFFFFFF,
 *   postDivider = 0  ->  24MHz * (27 + 1/16) = 649.5 MHz.
 *   (loopDivider range is 27..54; 27 is the SDK's own worked example in that
 *    comment.  postDivider is fixed 0: the direct-register set exposes no
 *    post-divider field, so the VIDEO_PLL output equals the VCO.)
 *
 *   root                          source      divide  frequency    intended target
 *   ROOT70 LCDIFv2 pixel          VIDEO_PLL     /23   28.239 MHz   ~28 MHz RPi 7" pixel   (*)
 *   ROOT71 MIPI_REF (D-PHY ref)   OSC_24M       / 1   24.000 MHz   24 MHz D-PHY ref (SDK) (**)
 *   ROOT72 MIPI_ESC               VIDEO_PLL     /14   46.393 MHz   ~48 MHz escape (SDK)   (***)
 *
 *   ("frequency" is what this driver actually produces; "intended target" is the
 *    value it aims to approximate.)
 *
 *   (*)   ROOT70 feeds the LCDIFv2 pixel clock AND (as DSI_DPI_PIXEL_CLK_HZ) the
 *         DSI host's DPI byte-count arithmetic, so it is sized from the modeline
 *         lcdifv2.cpp programs -- NXP's validated RPi-7" one, htotal 913 x
 *         vtotal 510 (display_support.c DEMO_HSW/HFP/HBP + DEMO_VSW/VFP/VBP for
 *         DEMO_PANEL_RASPI_7INCH).  BOARD_InitLcdifClock() reaches ~28 MHz for
 *         that panel as PLL_528 / 19 = 27.789 MHz; staying on VIDEO_PLL (so this
 *         file keeps a single PLL source) the nearest integer divider is
 *             649,500,000 / 23 = 28,239,130 Hz
 *         giving 28,239,130 / (913 * 510) = 28,239,130 / 465,630 = 60.65 Hz.
 *         60.65 Hz rather than exactly 60 Hz is deliberate: 60.0 Hz would need
 *         913 * 510 * 60 = 27,937,800 Hz, which is not VIDEO_PLL / N for any
 *         integer N (27,937,800 * 23 = 642.6 MHz would need loopDivider 26.77,
 *         below the PLL's 27 floor), i.e. it would mean retuning VIDEO_PLL and
 *         dragging ROOT72/TxClkEsc along with it.  A ~1% refresh offset is well
 *         inside what this panel's TC358762 bridge tolerates -- but it is
 *         HW-to-confirm at Task 14, and if the panel objects the fix is to
 *         retune VIDEO_PLL for an exact 27.9378 MHz rather than to touch ROOT70.
 *         (Through Task 10 this root was /25 = 25.98 MHz, sized from the
 *         mainline-Linux modeline; that modeline is arithmetically impossible
 *         through this SoC's DSI host -- see the "DPI H-TIMING" block in
 *         mipi_dsi.cpp -- so the whole pipeline moved to NXP's.)
 *   (**)  ROOT71 is the D-PHY PLL *reference*, and it is the one root that must
 *         NOT come from VIDEO_PLL: at VIDEO_PLL / 27 = 24,055,555 Hz it cleared
 *         the RM 49.3.5.2 input-divider floor (24 MHz with CN = 1) by only
 *         55 kHz, and it injected VIDEO_PLL's fractional-N jitter straight into
 *         the PHY reference.  BOARD_InitMipiDsiClock() sources it from OSC_24M
 *         (mux = 1, div = 1 -> exactly 24,000,000 Hz) and so do we.  The mux
 *         value is fsl_clock.h kCLOCK_MIPI_REF_ClockRoot_MuxOsc24MOut = 1U
 *         (CCM_CLOCK_ROOT_MUX_OSC_24M in imxrt1176.h).
 *   (***) BOARD_InitMipiDsiClock() sources the escape clock from PLL_528/11
 *         (48 MHz); this file keeps it on VIDEO_PLL (mux = 7), landing NEAR but
 *         not ON that target (46.4 vs 48 MHz).  The MIPI-DSI clock group then
 *         divides it by 3 for TxClkEsc = 15.46 MHz, inside the 12-20 MHz band
 *         the SDK quotes (mipi_dsi.cpp does that divide).  HW-to-confirm.
 */
#include "display_clock.h"
#if defined(__IMXRT1176__)

namespace {
// VIDEO_PLL fractional-N (direct-register mode).  See the header block above
// for the derivation:  Fvco = 24MHz * (27 + 1/16) = 649.5 MHz.
constexpr uint32_t VIDEO_PLL_DENOM   = 0x0FFFFFFFu;            // 2^28 - 1 (SDK denominator)
constexpr uint32_t VIDEO_PLL_NUM     = VIDEO_PLL_DENOM / 16u;  // +1/16 fractional part
constexpr uint32_t VIDEO_PLL_DIV_SEL = 27u;                    // loopDivider (valid 27..54)

// CCM clock-root CONTROL layout (matches qemu2 imxrt_ccm and the Task-5 probe):
//   MUX [10:8], DIV [7:0];  output = source / (DIV_field + 1).
constexpr uint32_t ROOT_MUX_SHIFT = 8u;
constexpr uint32_t root_ctrl(uint32_t mux, uint32_t divide) {
    return (mux << ROOT_MUX_SHIFT) | ((divide - 1u) & 0xFFu);
}
constexpr uint32_t ROOT70_LCDIFV2_VAL  = root_ctrl(CCM_CLOCK_ROOT_MUX_VIDEO_PLL, 23u); // 649.5/23 = 28.239 MHz
constexpr uint32_t ROOT71_MIPI_REF_VAL = root_ctrl(CCM_CLOCK_ROOT_MUX_OSC_24M,    1u); // OSC_24M/1 = 24.000 MHz
constexpr uint32_t ROOT72_MIPI_ESC_VAL = root_ctrl(CCM_CLOCK_ROOT_MUX_VIDEO_PLL, 14u); // 649.5/14 = 46.393 MHz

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
  ANADIG_PLL_VIDEO_DENOMINATOR = VIDEO_PLL_DENOM   & ANADIG_PLL_VIDEO_DENOM_MASK;
  ANADIG_PLL_VIDEO_NUMERATOR   = VIDEO_PLL_NUM     & ANADIG_PLL_VIDEO_NUM_MASK;
  ANADIG_PLL_VIDEO_DIV_SELECT  = VIDEO_PLL_DIV_SEL & ANADIG_PLL_VIDEO_DIV_SELECT_MASK;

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
  // All three muxed to VIDEO_PLL (mux = 7).  Read each back to confirm the
  // CCM accepted the config -- these roots are the register file the LCDIFv2
  // and MIPI-DSI drivers (Tasks 8/10) will rely on.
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
