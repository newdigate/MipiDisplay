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
 * The numbers themselves live in panel_config.h (PANEL_ROOT7n_*_MUX/_DIV and
 * the frequencies they produce) and, for the VIDEO_PLL register config only, in
 * display_clock.h.  mipi_dsi.cpp needs the same frequencies and a second copy
 * would be free to drift, so nothing is restated here.  This block explains the
 * SHAPE of the plan; the selected panel's config explains its own numbers.
 *
 *   root                        source                     used for
 *   ROOT70 LCDIFv2 pixel        PANEL_ROOT70_LCDIFV2_MUX   pixel clock, and (via
 *                                                          PANEL_PIXEL_CLK_HZ) the
 *                                                          DSI host's DPI byte
 *                                                          arithmetic + D-PHY bit rate
 *   ROOT71 MIPI_REF (D-PHY ref) PANEL_ROOT71_MIPI_REF_MUX  D-PHY PLL reference
 *   ROOT72 MIPI_ESC             PANEL_ROOT72_MIPI_ESC_MUX  escape clock (/3 = TxClkEsc)
 *
 *   ROOT70's divider is sized against the panel's modeline so the frame lands on
 *   the target refresh rate -- that derivation belongs with the modeline and is
 *   written out in panel_config.h.  ROOT71 must NOT come from a PLL (D-PHY PLL
 *   reference jitter) -> OSC_24M on every panel, which display_clock.h asserts.
 *   The exact frequencies stay HW-to-confirm; this file's job is the SOURCE.
 *
 * For a panel with PANEL_NEEDS_VIDEO_PLL, VIDEO_PLL is configured per
 * fsl_clock.c CLOCK_CalcAvPllFreq():
 *     Fvco = 24MHz * (loopDivider + numerator/denominator) / 2^postDivider
 * from the DISPLAY_VIDEO_PLL_* constants in display_clock.h.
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
// BOTH halves of every root CONTROL word are PANEL properties: which source the
// panel's clock plan wants (PANEL_ROOT7n_*_MUX) and what it divides that source
// by (PANEL_ROOT7n_*_DIV).  The dividers used to live in display_clock.h next
// to the frequencies they produce; the frequencies moved to panel_config.h with
// them, so this file now names nothing panel-specific -- a new panel is a new
// config, not an edit here.
static_assert(PANEL_ROOT70_LCDIFV2_MUX  <= 7u &&
              PANEL_ROOT71_MIPI_REF_MUX <= 7u &&
              PANEL_ROOT72_MIPI_ESC_MUX <= 7u,
              "clock-root MUX must fit CONTROL[10:8] (panel_config.h)");
constexpr uint32_t ROOT70_LCDIFV2_VAL =
    root_ctrl(PANEL_ROOT70_LCDIFV2_MUX, PANEL_ROOT70_LCDIFV2_DIV);
constexpr uint32_t ROOT71_MIPI_REF_VAL =
    root_ctrl(PANEL_ROOT71_MIPI_REF_MUX, PANEL_ROOT71_MIPI_REF_DIV);
constexpr uint32_t ROOT72_MIPI_ESC_VAL =
    root_ctrl(PANEL_ROOT72_MIPI_ESC_MUX, PANEL_ROOT72_MIPI_ESC_DIV);

static_assert(root_ctrl_divide(ROOT70_LCDIFV2_VAL) == PANEL_ROOT70_LCDIFV2_DIV,
              "ROOT70 CONTROL word must encode PANEL_ROOT70_LCDIFV2_DIV");
static_assert(root_ctrl_divide(ROOT71_MIPI_REF_VAL) == PANEL_ROOT71_MIPI_REF_DIV,
              "ROOT71 CONTROL word must encode PANEL_ROOT71_MIPI_REF_DIV");
static_assert(root_ctrl_divide(ROOT72_MIPI_ESC_VAL) == PANEL_ROOT72_MIPI_ESC_DIV,
              "ROOT72 CONTROL word must encode PANEL_ROOT72_MIPI_ESC_DIV");

#if PANEL_NEEDS_VIDEO_PLL
// ============================================================================
// VIDEO_PLL bring-up machinery.  Compiled ONLY for a panel whose clock plan
// sources a root from VIDEO_PLL -- everything from here to the matching #endif
// exists solely to serve displayClockInit()'s PANEL_NEEDS_VIDEO_PLL branch.  A
// panel running off a boot-ROM PLL would otherwise have ~140 lines of ANATOP
// AI-protocol machinery, with no caller, sitting between it and the code that
// does run.
// ============================================================================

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
#endif  // PANEL_NEEDS_VIDEO_PLL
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
  // No VIDEO_PLL on this panel: every display root is sourced from a PLL the
  // boot ROM already brought up (panel_config.h).  There is nothing to
  // configure here -- bringing up a PLL nothing reads would add a failure mode
  // for no benefit -- but there IS still something to verify.
  //
  // `lock` is the return value's "the clock SOURCE is good" term, and it must
  // not be handed out for free.  "The CCM accepted our mux write" is NOT
  // evidence that PLL is running: a CONTROL register latches a mux selection
  // whether or not the source behind it is alive, so the roots' read-back below
  // would happily report success into a dead clock.  Verify the source
  // directly instead, the same way startup.c's BUS_CLK_ROOT guard does:
  // stable, not gated, not bypassed.
  //
  // SYS_PLL2_CTRL @ ANADIG 0x40C84240 (ANADIG_PLL base 0x40C84000 + offset
  // 0x240, mcuxsdk devices/RT/RT1170/periph/PERI_ANADIG_PLL.h; the same address
  // startup.c reads).  The three bits are NAMED below, not spelled as bare
  // shifts at the point of use, precisely because of what the naming prevents:
  // BYPASS is bit 16, NOT bit 0, and that exact misread is what put a wrong
  // "SYS_PLL3 is BYPASSED on this board" claim into cores/imxrt1176/startup.c
  // (these CTRL registers have no field at bit 0 at all, so the test silently
  // passed on a register that happened to read 0 there), corrected in cores
  // commit afff78a.  A warning the code does not spell out is a warning the
  // next edit can walk straight past, so the comment and the condition are
  // welded to the same tokens -- as startup.c's own guard does.
  //
  // Which PLL this is: the roots' PANEL_ROOT7n_*_MUX select it, and
  // display_clock.h static_asserts those muxes against the PLL checked here, so
  // a future mux change cannot leave this verifying a PLL the panel does not
  // use.  Note the LIMIT of this check: it proves SYS_PLL2 is RUNNING, not that
  // it runs at DISPLAY_SYS_PLL2_HZ.  The frequency is fixed by the part (a
  // fixed-MFI integer PLL, fsl_clock.h SYS_PLL2_FREQ), so there is nothing to
  // mis-tune -- but it does mean the derived pixel/escape frequencies stay
  // compile-time claims, HW-confirmed on the panel, exactly as on the PLL path.
  volatile uint32_t *const sys_pll2_ctrl = (volatile uint32_t *)0x40C84240u;
  constexpr uint32_t PLL_BYPASS = (1u << 16);   // BYPASS_MASK          0x00010000
  constexpr uint32_t PLL_STABLE = (1u << 29);   // SYS_PLL2_STABLE_MASK 0x20000000
  constexpr uint32_t PLL_GATE   = (1u << 30);   // SYS_PLL2_GATE_MASK   0x40000000
  const uint32_t p2 = *sys_pll2_ctrl;
  const bool lock = !(p2 & PLL_GATE) && !(p2 & PLL_BYPASS) && (p2 & PLL_STABLE);
#endif

  // === CCM clock roots: LCDIFv2 pixel + MIPI D-PHY ref + MIPI escape ======
  // Source AND divider both come from panel_config.h (PANEL_ROOT7n_*_MUX /
  // PANEL_ROOT7n_*_DIV, encoded into the CONTROL words above).  Read each back
  // to confirm the CCM accepted the config -- necessary, but on its own not
  // sufficient, which is what the `lock` term above is for.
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
