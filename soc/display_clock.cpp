/* soc/display_clock.cpp - VIDEO_PLL + LCDIFv2/MIPI-DSI clock-root bring-up on
 *                         the i.MX RT1176 (panel-independent; clock SOURCES and
 *                         PANEL_NEEDS_VIDEO_PLL come from panel_config.h)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * See display_clock.h for the fact-source attribution.  Every register name
 * comes from the core's imxrt1176.h (pulled in via <Arduino.h>); the bring-up
 * mirrors the NXP SDK sequence cited inline.
 *
 * === PATH DECISION: ANATOP AI protocol (was direct-register, HW-corrected) ==
 * The VIDEO PLL fractional-N config can be written either through the direct
 * DIV_SELECT/NUM/DENOM registers with PLL_VIDEO_CTRL.CONTROL_MODE=1, or through
 * the ANATOP "AI" indirect interface (kAI_Itf_Video), which is what the SDK's
 * CLOCK_InitVideoPll() does.  This driver first shipped the direct-register
 * path (it was the register surface imxrt1176.h exposed and the only one the
 * qemu2 model implemented).
 *
 * Task 14 on real silicon proved that path DEAD: with CONTROL_MODE=1 and
 * DIV_SELECT/NUM/DENOM + ENABLE_CLK written directly, PLL_VIDEO_CTRL[STABLE]
 * never sets (probe: CTRL=0x80002000, STABLE=0, spun the full lock cap).  The
 * VIDEO PLL's real POWER_UP / BYPASS / HOLD_RING_OFF / DIV_SELECT and the
 * NUM/DENOM live in AI-space CTRL0/CTRL2/CTRL3 that the direct registers do not
 * reach, and the lock additionally needs the PLL LDO enabled and a hold-ring
 * toggle.  QEMU's ANADIG model had force-set STABLE, hiding this.  Both were
 * corrected together (the qemu2 model now gates VIDEO STABLE on the AI-protocol
 * POWER_UP, so a direct-register bring-up fails the gate exactly as it fails on
 * silicon), and this file now brings the PLL up through the AI protocol,
 * transcribing CLOCK_InitVideoPll() step by step.
 *
 * The AI access primitives (videoAiWrite/Read + the LDO variant) and the PLL
 * LDO enable are clean-room re-expressions of fsl_anatop_ai.c ANATOP_AI_Write/
 * Read (kAI_Itf_Video) and fsl_pmu.c PMU_StaticEnablePllLdo; the ordered
 * bring-up mirrors fsl_clock.c CLOCK_InitVideoPll() / ANATOP_PllConfigure().
 *
 * === FREQUENCY PLAN =========================================================
 * The numbers themselves live in display_clock.h (DISPLAY_VIDEO_PLL_* and the
 * three DISPLAY_ROOT7n_*_DIV constants), because mipi_dsi.cpp needs them too
 * and a second copy would be free to drift.  This block explains them.
 *
 * VIDEO_PLL, per fsl_clock.c CLOCK_CalcAvPllFreq():
 *     Fvco = 24MHz * (loopDivider + numerator/denominator) / 2^postDivider
 *   loopDivider = 27, numerator = denominator * 15/16, denominator = 0x0FFFFFFF,
 *   postDivider = 0  ->  24MHz * (27 + 15/16) = 24MHz * 27.9375 = 670.5 MHz.
 *
 *   root                          source      divide  frequency    intended target
 *   ROOT70 LCDIFv2 pixel          VIDEO_PLL     /24   27.9375 MHz  60.0 Hz on this panel
 *   ROOT71 MIPI_REF (D-PHY ref)   OSC_24M       / 1   24.000 MHz   24 MHz D-PHY ref (SDK)
 *   ROOT72 MIPI_ESC               VIDEO_PLL     /14   47.893 MHz   48 MHz escape (SDK)
 *
 *   ROOT70 feeds the LCDIFv2 pixel clock AND (via DISPLAY_PIXEL_CLK_HZ) the DSI
 *   host's DPI byte arithmetic, so it is sized from the modeline in
 *   panel_config.h: PANEL_HTOTAL 913 x PANEL_VTOTAL 510 = 465,630 clocks/frame
 *   -> 60 Hz wants 27,937,800 Hz; 670,500,000 / 24 = 27,937,500 Hz = 59.99936 Hz.
 *   ROOT71 must NOT come from VIDEO_PLL (D-PHY PLL reference jitter) -> OSC_24M.
 *   The exact frequencies stay HW-to-confirm; this file's job is the LOCK.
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
constexpr uint32_t root_ctrl_divide(uint32_t ctrl) {
  return (ctrl & ROOT_DIV_MASK) + 1u;
}
// The MUX of each root is a PANEL property (which source the panel's clock plan
// wants), so it comes from panel_config.h -- PANEL_ROOT70_LCDIFV2_MUX 7 /
// PANEL_ROOT71_MIPI_REF_MUX 1 / PANEL_ROOT72_MIPI_ESC_MUX 7 are the same
// CCM_CLOCK_ROOT_MUX_{VIDEO_PLL,OSC_24M} values this used to spell inline, so
// this is a rename, not a re-plan.  The DIVIDERS stay in display_clock.h, where
// they are derived alongside the frequencies mipi_dsi.cpp consumes -- only the
// SOURCE is a free panel choice; the divider is bound to those frequencies.
static_assert(PANEL_ROOT70_LCDIFV2_MUX  <= 7u &&
              PANEL_ROOT71_MIPI_REF_MUX <= 7u &&
              PANEL_ROOT72_MIPI_ESC_MUX <= 7u,
              "clock-root MUX must fit CONTROL[10:8] (panel_config.h)");
constexpr uint32_t ROOT70_LCDIFV2_VAL =
    root_ctrl(PANEL_ROOT70_LCDIFV2_MUX, DISPLAY_ROOT70_LCDIFV2_DIV);
constexpr uint32_t ROOT71_MIPI_REF_VAL =
    root_ctrl(PANEL_ROOT71_MIPI_REF_MUX, DISPLAY_ROOT71_MIPI_REF_DIV);
constexpr uint32_t ROOT72_MIPI_ESC_VAL =
    root_ctrl(PANEL_ROOT72_MIPI_ESC_MUX, DISPLAY_ROOT72_MIPI_ESC_DIV);

static_assert(root_ctrl_divide(ROOT70_LCDIFV2_VAL) == DISPLAY_ROOT70_LCDIFV2_DIV,
              "ROOT70 CONTROL word must encode DISPLAY_ROOT70_LCDIFV2_DIV");
static_assert(root_ctrl_divide(ROOT71_MIPI_REF_VAL) == DISPLAY_ROOT71_MIPI_REF_DIV,
              "ROOT71 CONTROL word must encode DISPLAY_ROOT71_MIPI_REF_DIV");
static_assert(root_ctrl_divide(ROOT72_MIPI_ESC_VAL) == DISPLAY_ROOT72_MIPI_ESC_DIV,
              "ROOT72 CONTROL word must encode DISPLAY_ROOT72_MIPI_ESC_DIV");

// --- ANATOP AI-space register addresses (within the VIDEO PLL's AI window) ---
// fsl_anatop_ai.h kAI_PLLVIDEO_*.  _SET / _CLR are write-1-to-set / -clear
// aliases of the same CTRLn word.
constexpr uint32_t AI_CTRL0       = 0x00u;
constexpr uint32_t AI_CTRL0_SET   = 0x04u;
constexpr uint32_t AI_CTRL0_CLR   = 0x08u;
constexpr uint32_t AI_CTRL2_NUM   = 0x20u;   // numerator register
constexpr uint32_t AI_CTRL3_DENOM = 0x30u;   // denominator register

// --- AI CTRL0 bit fields (AI_PLLVIDEO_CTRL0_* / PERI_VIDEO_PLL.h) ---
constexpr uint32_t CTRL0_HOLD_RING_OFF   = (1u << 13);   // 0x2000
constexpr uint32_t CTRL0_POWER_UP        = (1u << 14);   // 0x4000
constexpr uint32_t CTRL0_ENABLE          = (1u << 15);   // 0x8000
constexpr uint32_t CTRL0_BYPASS          = (1u << 16);   // 0x10000
constexpr uint32_t CTRL0_PLL_REG_EN      = (1u << 22);   // 0x400000
constexpr uint32_t CTRL0_DIV_SELECT_MASK = 0x7Fu;        // [6:0] loop divider
constexpr uint32_t CTRL0_POST_DIV_MASK   = (0x7u << 25); // [27:25] post divider
constexpr uint32_t CTRL0_POST_DIV_SHIFT  = 25u;

// --- PHY_LDO (VDDSOC) AI CTRL0 values used by PMU_StaticEnablePllLdo ---
// OUTPUT_TRG(0x10<<4=0x100) | LINREG_EN(0x1) | LIMIT_EN(0x4) = 0x105; once the
// current limiter is cleared the stable value is 0x101 (fsl_pmu.c).
constexpr uint32_t LDO_CTRL0        = 0x00u;
constexpr uint32_t LDO_CFG_WRITE    = 0x105u;
constexpr uint32_t LDO_CFG_STABLE   = 0x101u;
constexpr uint32_t LDO_LIMIT_EN     = 0x4u;
constexpr uint32_t LDO_LIMIT_SHIFT  = 2u;

// Bounded spin caps (this core's convention: never hang QEMU/HW on a status
// poll).  In QEMU the AI handshake and STABLE resolve on the first read.
constexpr uint32_t AI_SPIN_CAP         = 100000u;
constexpr uint32_t PLL_STABLE_SPIN_CAP = 100000u;

// ---- ANATOP AI protocol, VIDEO interface (fsl_anatop_ai.c kAI_Itf_Video) ----
// The commit is a toggle of AITOGGLE; the interface flips AITOGGLE_DONE when it
// has serviced the request, which we spin on (bounded).
void videoAiWrite(uint32_t addr, uint32_t wdata) {
  uint32_t pre = ANADIG_MISC_AI_CTRL_VIDEO & ANADIG_AI_TOGGLE_DONE;
  ANADIG_MISC_AI_CTRL_VIDEO &= ~ANADIG_AI_RWB;                       // write mode
  ANADIG_MISC_AI_CTRL_VIDEO =
      (ANADIG_MISC_AI_CTRL_VIDEO & ~ANADIG_AI_ADDR_MASK) | (addr & ANADIG_AI_ADDR_MASK);
  ANADIG_MISC_AI_WDATA_VIDEO = wdata;
  ANADIG_MISC_AI_CTRL_VIDEO ^= ANADIG_AI_TOGGLE;                     // commit
  for (uint32_t g = 0; (ANADIG_MISC_AI_CTRL_VIDEO & ANADIG_AI_TOGGLE_DONE) == pre &&
                       g < AI_SPIN_CAP; g++) { }
  ANADIG_MISC_AI_CTRL_VIDEO &= ~ANADIG_AI_RWB;
}
uint32_t videoAiRead(uint32_t addr) {
  uint32_t pre = ANADIG_MISC_AI_CTRL_VIDEO & ANADIG_AI_TOGGLE_DONE;
  ANADIG_MISC_AI_CTRL_VIDEO =
      ((ANADIG_MISC_AI_CTRL_VIDEO | ANADIG_AI_RWB) & ~ANADIG_AI_ADDR_MASK) |
      (addr & ANADIG_AI_ADDR_MASK);                                 // read mode + addr
  ANADIG_MISC_AI_CTRL_VIDEO ^= ANADIG_AI_TOGGLE;                     // commit
  for (uint32_t g = 0; (ANADIG_MISC_AI_CTRL_VIDEO & ANADIG_AI_TOGGLE_DONE) == pre &&
                       g < AI_SPIN_CAP; g++) { }
  return ANADIG_MISC_AI_RDATA_VIDEO;
}
void videoAiWriteMaskShift(uint32_t addr, uint32_t wdata, uint32_t mask, uint32_t shift) {
  uint32_t r = videoAiRead(addr);
  r = (r & ~mask) | ((wdata << shift) & mask);
  videoAiWrite(addr, r);
}

// ---- ANATOP AI protocol, LDO interface (fsl_anatop_ai.c kAI_Itf_Ldo) ----
// Same address handshake, but the commit is a toggle of PMU_LDO_PLL[16] and
// there is no done-poll (fsl_anatop_ai.c returns immediately).
void ldoAiWrite(uint32_t addr, uint32_t wdata) {
  ANADIG_MISC_AI_CTRL_LDO &= ~ANADIG_AI_RWB;
  ANADIG_MISC_AI_CTRL_LDO =
      (ANADIG_MISC_AI_CTRL_LDO & ~ANADIG_AI_ADDR_MASK) | (addr & ANADIG_AI_ADDR_MASK);
  ANADIG_MISC_AI_WDATA_LDO = wdata;
  ANADIG_PMU_LDO_PLL ^= ANADIG_PMU_LDO_PLL_AI_TOGGLE;               // commit (no wait)
}
uint32_t ldoAiRead(uint32_t addr) {
  ANADIG_MISC_AI_CTRL_LDO =
      ((ANADIG_MISC_AI_CTRL_LDO | ANADIG_AI_RWB) & ~ANADIG_AI_ADDR_MASK) |
      (addr & ANADIG_AI_ADDR_MASK);
  ANADIG_PMU_LDO_PLL ^= ANADIG_PMU_LDO_PLL_AI_TOGGLE;
  return ANADIG_MISC_AI_RDATA_LDO;
}
void ldoAiWriteMaskShift(uint32_t addr, uint32_t wdata, uint32_t mask, uint32_t shift) {
  uint32_t r = ldoAiRead(addr);
  r = (r & ~mask) | ((wdata << shift) & mask);
  ldoAiWrite(addr, r);
}

// PMU_StaticEnablePllLdo (fsl_pmu.c): bring the PLL LDO to its stable config
// and enable the PLL voltage reference buffer.  Idempotent -- skips if already
// configured, matching the SDK.
void pmuEnablePllLdo() {
  if (ldoAiRead(LDO_CTRL0) != LDO_CFG_STABLE) {
    ldoAiWrite(LDO_CTRL0, LDO_CFG_WRITE);
    delayMicroseconds(100);
    ldoAiWriteMaskShift(LDO_CTRL0, 0u, LDO_LIMIT_EN, LDO_LIMIT_SHIFT);  // clear current limit
    ANADIG_PMU_REF_CTRL |= ANADIG_PMU_REF_CTRL_EN_PLL_VOL_REF_BUFFER;
  }
}
}  // namespace

bool displayClockInit() {
#if PANEL_NEEDS_VIDEO_PLL
  // === VIDEO PLL bring-up via the ANATOP AI protocol =====================
  // Mirrors fsl_clock.c CLOCK_InitVideoPll() step by step (see header).  Cold
  // boot: PLL_VIDEO_CTRL reset = 0x4000 (GATE set, STABLE clear), so the SDK's
  // "PLL already stable" teardown branch does not run and is omitted here.

  // 1. Enable the PLL LDO + voltage reference (PMU_StaticEnablePllLdo).
  pmuEnablePllLdo();

  // 2. Bypass the PLL while it is (re)configured.
  videoAiWrite(AI_CTRL0_SET, CTRL0_BYPASS);

  // 3. Sw-enable the PLL output clock (direct MMIO on PLL_VIDEO_CTRL).
  ANADIG_PLL_VIDEO_CTRL |= ANADIG_PLL_VIDEO_CTRL_ENABLE_CLK;

  // 4. Configure the fractional-N divider (ANATOP_PllConfigure order:
  //    power-down, denominator, numerator, div-select, post-div, reg-enable,
  //    100 us settle, power-up + hold-ring-off).
  videoAiWrite(AI_CTRL0_CLR, CTRL0_POWER_UP);
  videoAiWrite(AI_CTRL3_DENOM, DISPLAY_VIDEO_PLL_DENOM);
  videoAiWrite(AI_CTRL2_NUM,   DISPLAY_VIDEO_PLL_NUM);
  videoAiWriteMaskShift(AI_CTRL0, DISPLAY_VIDEO_PLL_DIV_SEL, CTRL0_DIV_SELECT_MASK, 0u);
  videoAiWriteMaskShift(AI_CTRL0, 0u, CTRL0_POST_DIV_MASK, CTRL0_POST_DIV_SHIFT);  // postDivider = 0
  videoAiWrite(AI_CTRL0_SET, CTRL0_PLL_REG_EN);
  delayMicroseconds(100);
  videoAiWrite(AI_CTRL0_SET, CTRL0_POWER_UP | CTRL0_HOLD_RING_OFF);

  // 5. Toggle the hold ring off (ANATOP_PllToggleHoldRingOff, 225 us).
  videoAiWrite(AI_CTRL0_SET, CTRL0_HOLD_RING_OFF);
  delayMicroseconds(225);
  videoAiWrite(AI_CTRL0_CLR, CTRL0_HOLD_RING_OFF);

  // 6. Wait for lock -- BOUNDED (the SDK's do/while, capped so a regression
  //    cannot hang).  On silicon STABLE now sets because the PLL was powered up
  //    through the AI path; QEMU gates its STABLE on the same POWER_UP.
  uint32_t spins = 0;
  while (!(ANADIG_PLL_VIDEO_CTRL & ANADIG_PLL_VIDEO_CTRL_STABLE) &&
         ++spins < PLL_STABLE_SPIN_CAP) {
  }
  const bool lock = (ANADIG_PLL_VIDEO_CTRL & ANADIG_PLL_VIDEO_CTRL_STABLE) != 0;

  // 7. Enable the analog clock output, ungate, and remove the bypass.
  videoAiWrite(AI_CTRL0_SET, CTRL0_ENABLE);
  ANADIG_PLL_VIDEO_CTRL &= ~ANADIG_PLL_VIDEO_CTRL_GATE;
  videoAiWrite(AI_CTRL0_CLR, CTRL0_BYPASS);
#else
  // This panel sources every display root from a PLL the boot ROM already
  // brought up (see panel_config.h), so there is no PLL to configure here and
  // nothing to poll for lock.  Skipping it is not a shortcut: bringing up a
  // PLL nothing reads would add a failure mode for no benefit.
  //
  // `lock` is the return value's "the clock SOURCE is good" term.  With no PLL
  // to bring up there is no such step to fail, so it is vacuously true -- and
  // the roots' read-back below (roots_ok) is then the whole of what this
  // function verifies, which is exactly right: it is all this function did.
  constexpr bool lock = true;
#endif

  // === CCM clock roots: LCDIFv2 pixel + MIPI D-PHY ref + MIPI escape ======
  // Sources come from panel_config.h's PANEL_ROOT7n_*_MUX (this panel: ROOT70/72
  // VIDEO_PLL mux 7, ROOT71 OSC_24M mux 1).  Read each back to confirm the CCM
  // accepted the config.
  CCM_CLOCK_ROOT70_CONTROL = ROOT70_LCDIFV2_VAL;
  CCM_CLOCK_ROOT71_CONTROL = ROOT71_MIPI_REF_VAL;
  CCM_CLOCK_ROOT72_CONTROL = ROOT72_MIPI_ESC_VAL;
  const bool roots_ok =
      (CCM_CLOCK_ROOT70_CONTROL == ROOT70_LCDIFV2_VAL) &&
      (CCM_CLOCK_ROOT71_CONTROL == ROOT71_MIPI_REF_VAL) &&
      (CCM_CLOCK_ROOT72_CONTROL == ROOT72_MIPI_ESC_VAL);

  // === Peripheral clock gates ============================================
  // Ungate LCDIFv2 (LPCG130) + MIPI-DSI host (LPCG131).
  CCM_LPCG130_DIRECT = 1u;
  CCM_LPCG131_DIRECT = 1u;

  return lock && roots_ok;
}

#endif
