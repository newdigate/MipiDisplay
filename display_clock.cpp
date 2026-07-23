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
 *   root (mux = VIDEO_PLL)        divide  frequency   intended target (see the notes below)
 *   ROOT70 LCDIFv2 pixel            /25   25.98 MHz   ~25.98 MHz RPi 7" pixel (plan)   (*)
 *   ROOT71 MIPI_REF (D-PHY ref)     /27   24.06 MHz   24 MHz D-PHY reference (SDK)     (**)
 *   ROOT72 MIPI_ESC                 /14   46.39 MHz   ~48 MHz escape clock (SDK)       (**)
 *
 *   ("frequency" is what this driver actually produces; "intended target" is the
 *    value it aims to approximate -- for the pixel clock that target is the plan's
 *    mainline-Linux modeline (*), for the MIPI roots it is the SDK's own (**).)
 *
 *   (*)  BOARD_InitLcdifClock() targets ~28 MHz for the RPi 7" panel via
 *        PLL_528/19; the display bring-up plan targets the tighter mainline-
 *        Linux 25.98 MHz pixel clock from VIDEO_PLL instead.  HW-to-confirm.
 *   (**) BOARD_InitMipiDsiClock() sources the D-PHY reference from OSC_24M
 *        (mux=1) and the escape clock from PLL_528/11 (48 MHz); the plan routes
 *        BOTH through VIDEO_PLL (mux=7), so they land NEAR but not ON the SDK
 *        targets (24.06 vs 24 MHz, 46.4 vs 48 MHz).  Whether the D-PHY PLL
 *        tolerates 24.06 MHz rather than a clean 24 MHz is HW-to-confirm at
 *        Task 14 (if not, ROOT71 should fall back to OSC_24M, mux=1).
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
constexpr uint32_t ROOT70_LCDIFV2_VAL  = root_ctrl(CCM_CLOCK_ROOT_MUX_VIDEO_PLL, 25u); // 649.5/25 = 25.98 MHz
constexpr uint32_t ROOT71_MIPI_REF_VAL = root_ctrl(CCM_CLOCK_ROOT_MUX_VIDEO_PLL, 27u); // 649.5/27 = 24.06 MHz
constexpr uint32_t ROOT72_MIPI_ESC_VAL = root_ctrl(CCM_CLOCK_ROOT_MUX_VIDEO_PLL, 14u); // 649.5/14 = 46.39 MHz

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
