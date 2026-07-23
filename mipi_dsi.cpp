/* mipi_dsi.cpp - MIPI-DSI host bring-up (RPi 7" MIPI-DSI display, i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * See mipi_dsi.h for the fact-source attribution and for what the QEMU gate
 * does / does not prove.  Every register name comes from the core's
 * imxrt1176.h (pulled in via <Arduino.h>); the bring-up mirrors the NXP SDK
 * sequence cited inline (drivers/mipi_dsi_split/fsl_mipi_dsi.c +
 * _boards/evkbmimxrt1170/display_support.c, both BSD-3-Clause), condensed into
 * direct register writes with no per-field helper functions, to match this
 * repo's other display drivers (display_clock.cpp, lcdifv2.cpp).
 *
 * v1 scope (YAGNI): 1 data lane, video mode, TX-only APB packets.  No BTA /
 * read-back, no ULPS, no non-continuous HS clock, no EoTp, no interrupts (all
 * APB IRQs are masked, exactly as DSI_Init() leaves them), no multi-lane
 * generality beyond the DSI_LANES constant.
 *
 * === FREQUENCY PLAN =========================================================
 * Inputs, all produced by Task 6 (display_clock.cpp) from VIDEO_PLL =
 * 24 MHz * (27 + 1/16) = 649,500,000 Hz:
 *   ROOT70 LCDIFv2 pixel   = 649,500,000 / 25 = 25,980,000 Hz  (DPI pixel clock)
 *   ROOT71 MIPI_REF        = 649,500,000 / 27 = 24,055,555 Hz  (D-PHY REF_CLK)
 *   ROOT72 MIPI_ESC        = 649,500,000 / 14 = 46,392,857 Hz  (escape root)
 * plus the MIPI-DSI clock GROUP divider programmed below:
 *   TxClkEsc               = 46,392,857 / 3  = 15,464,285 Hz
 *
 * D-PHY HS bit clock, sized by BOARD_SetMipiDsiConfig()'s rule
 * (display_support.c): "(Pixel clock * bit per output pixel) / number of MIPI
 * data lane", then multiplied by 9/8 for margin
 * (DEMO_MIPI_DPHY_BIT_CLK_ENLARGE):
 *   25,980,000 * (24 / 1)          = 623,520,000 Hz
 *   (623,520,000 / 8) * 9          = 701,460,000 Hz   <- DESIRED bit clock
 * DSI_DphyGetPllDivider() (transcribed below) then picks the closest achievable
 * PLL setting from REF_CLK = 24,055,555 Hz, giving
 *   CN = 1, CM = 29, output divider CO = 1  ->  ACTUAL bit clock 697,611,095 Hz
 *   (i.e. 24,055,555 * 29 / (1 * 1); register encodings CN = 0x1F, CM = 0xFD,
 *    and CO = 0 because the CO register holds the divider's log2 shift, 0..3
 *    for dividers 1/2/4/8)
 * which satisfies the RM 49.3.5.2 limits: REF_CLK/CN = 24.06 MHz is inside the
 * required 24-30 MHz input-divider band, and the VCO (= 697.6 MHz, CO shift 0)
 * is inside the required 640-1500 MHz band.  Both the desired and the actual
 * bit clock are computed at RUNTIME by the transcribed divider search, so this
 * stays correct if the reference clock changes (see HW-to-confirm #1).
 *
 * === HW-TO-CONFIRM AT TASK 14 (ranked: most likely to bite first) ===========
 * 1. *** D-PHY REFERENCE CLOCK (the #1 lock-failure suspect) ***
 *    The SDK sources MIPI_REF from OSC_24M (BOARD_InitMipiDsiClock():
 *    mux = 1, div = 1 -> exactly 24,000,000 Hz).  Task 6 instead routes ROOT71
 *    through VIDEO_PLL (mux = 7, div = 27) -> 24,055,555 Hz, which sits
 *    24 * 10^3 Hz above the RM's 24 MHz input-divider floor with CN = 1 -- i.e.
 *    it only just clears the spec, and it inherits every bit of VIDEO_PLL
 *    fractional-N jitter into the D-PHY reference.  If the D-PHY does not lock
 *    on the board (mipiDsiBegin() returns false at the bounded LOCK poll, or it
 *    "locks" but the panel shows nothing), the FIRST thing to try is the SDK's
 *    choice: point ROOT71 at OSC_24M (mux = 1, divide = 1) in
 *    display_clock.cpp.  No change is needed here -- the divider search re-runs
 *    against whatever DSI_DPHY_REF_CLK_HZ says, and for 24,000,000 Hz it picks
 *    the same CN/CM/CO (giving a 696,000,000 Hz bit clock).  Update
 *    DSI_DPHY_REF_CLK_HZ to match if ROOT71 moves.
 * 2. *** DPI H-BLANKING vs THE LCDIFv2 PANEL TIMING (they DISAGREE today) ***
 *    See the "DPI H-TIMING" block below.  The DPI blanking byte counts here are
 *    derived from the SDK's own RPi-7" modeline (HSW 20 / HFP 70 / HBP 23),
 *    NOT from the mainline-Linux modeline Task 8 programmed into LCDIFv2
 *    (HSW 2 / HFP 1 / HBP 46) -- because the mainline one is arithmetically
 *    impossible for this DSI host.  On silicon these two MUST be made to agree.
 * 3. The SoC-level display-interface plumbing that BOARD_InitDisplayInterface()
 *    does around this driver is NOT performed anywhere in this library yet,
 *    because the registers are not in the core's imxrt1176.h and the QEMU model
 *    has no equivalent: (a) VIDEO_MUX->VID_MUX_CTRL.SET = MIPI_DSI_SEL (route
 *    LCDIFv2, not eLCDIF, into the DSI), (b) PGMC_BPC4->BPC_POWER_CTRL |=
 *    PSW_ON_SOFT | ISO_OFF_SOFT (MIPI power domain on, isolation off),
 *    (c) the IOMUXC_GPR->GPR62 MIPI_DSI_{PCLK,ESC,BYTE,DPI}_SOFT_RESET_N
 *    sequence -- all four deasserted around this bring-up (PCLK+ESC before the
 *    host/D-PHY/DPI config, BYTE+DPI after it; RM 49.3.7 names the same three
 *    reset domains).  Held in reset the DSI is inert, so expect to add these
 *    (core header defines + a call site) as the first Task-14 step.
 * 4. The D-PHY HS timing values below are the SDK's spec-derived defaults for
 *    the DESIRED bit clock; the SDK derives them before the PLL search and
 *    never re-derives them against the ACTUAL PLL output (DSI_GetDphyDefaultConfig
 *    is called with the desired value, DSI_InitDphy returns the actual).  That
 *    0.55% difference is transcribed faithfully, not corrected.
 * 5. Whether the RPi panel/TC358762 wants VSYNC/HSYNC active LOW (the SDK's
 *    choice, transcribed) is unproven here; note Task 8 left the LCDIFv2
 *    polarity at its all-clear default, which is ACTIVE HIGH -- another
 *    LCDIFv2-vs-DSI disagreement to settle on the board.
 *
 * === DPI H-TIMING: why this file does not use Task 8's modeline =============
 * DSI_SetDpiConfig() converts each horizontal blanking period from DPI pixel
 * clocks into DSI bytes and then subtracts that period's DSI packet overhead:
 *     coff = numLanes * hsBitClk / (dpiPixelClk * 8)     [bytes per pixel-clock]
 *     HFP  = hfp * coff - 12   (RGB CRC + HFP header + HFP CRC)
 *     HBP  = hbp * coff - 10   (HSE + HBP header + HBP CRC + RGB packet header)
 *     HSA  = hsw * coff - 10   (HSS + HSA header + HSA CRC)
 * With this clock plan coff = 1 * 697,611,095 / (25,980,000 * 8) = 3.3565
 * bytes per pixel clock, so the mainline-Linux modeline Task 8 used
 * (HFP 1, HSW 2, HBP 46 -- lcdifv2.cpp) gives:
 *     HFP: 1 px  ->   3.36 B - 12 = -8.6    (UNDERFLOW)
 *     HSA: 2 px  ->   6.71 B - 10 = -3.3    (UNDERFLOW)
 *     HBP: 46 px -> 154.40 B - 10 = 144.4   (ok)
 * i.e. a 1-pixel front porch cannot carry the 12 bytes of packet overhead an
 * HFP blanking packet costs, at ANY legal bit rate (12 bytes would need
 * coff >= 12, i.e. a 2.49 GHz bit clock -- far past the 1.5 GHz VCO ceiling).
 * The mainline modeline is what the Raspberry Pi's own VC4 DSI host emits; it
 * is not representable on this DSI host.  NXP's RPi-7" support in
 * display_support.c therefore uses a different, longer-blanking 60 Hz modeline
 * for the same panel (DEMO_HSW 20 / DEMO_HFP 70 / DEMO_HBP 23, htotal 913 at a
 * ~28 MHz pixel clock; the vertical numbers DEMO_VSW 2 / DEMO_VFP 7 /
 * DEMO_VBP 21 are identical to the mainline ones and to Task 8's).  Those are
 * what this file transcribes, and the underflow check below turns a future
 * regression into DSI_FAIL rather than a garbage register.
 *
 * The consequence, stated plainly: LCDIFv2 currently emits htotal 849 at
 * 25.98 MHz while the DSI host is told to expect htotal 913.  QEMU cannot see
 * the mismatch (neither model checks timing), so DSI_OK stays green -- but on
 * real hardware ONE of the two has to move.  The recommended fix at Task 14 is
 * to move LCDIFv2 (and the pixel clock) onto the SDK's modeline, since that is
 * the one NXP validated against this panel on this SoC: lcdifv2.cpp HFP/HSW/HBP
 * -> 70/20/23, and ROOT70 -> ~27.9 MHz (913 * 510 * 60 = 27.94 MHz; the SDK
 * uses PLL_528/19 = 27.789 MHz, or VIDEO_PLL/23 = 28.24 MHz stays on the
 * existing VIDEO_PLL source).  That is deliberately NOT done here: it changes
 * Task 6's and Task 8's verified deliverables and their documented derivations,
 * and the board is the only oracle that can say which modeline the panel
 * actually accepts.
 * =============================================================================
 */
#include "mipi_dsi.h"
#if defined(__IMXRT1176__)

// CCM->CLOCK_GROUP[kCLOCK_Group_MipiDsi].CONTROL.  Not in the core's
// imxrt1176.h yet, so it is spelled out here from the SDK's own map: CCM base
// 0x40CC0000 (imxrt1176.h), CLOCK_GROUP[] array offset 0x4000 with step 0x80
// and CONTROL at +0x00 (devices/RT/RT1170/periph/PERI_CCM.h), group index 1 =
// kCLOCK_Group_MipiDsi (fsl_clock.h) -> 0x40CC0000 + 0x4000 + 0x80 = 0x40CC4080.
// Guarded so the core's definition wins if imxrt1176.h ever gains a
// CCM_CLOCK_GROUP block (at which point this fallback should be deleted).
#ifndef CCM_CLOCK_GROUP1_CONTROL
#define CCM_CLOCK_GROUP1_CONTROL (*(volatile uint32_t *)0x40CC4080u)
#endif

namespace {

// === Panel + link constants =================================================
constexpr uint32_t PANEL_WIDTH  = 800u;
constexpr uint32_t PANEL_HEIGHT = 480u;

// One data lane is enough for 800x480x24bpp at 60 Hz and is what
// display_support.c uses for DEMO_PANEL_RASPI_7INCH (DEMO_MIPI_DSI_LANE_NUM 1;
// the other panels there use 2).  CFG_NUM_LANES holds lanes-1 (DSI_Init()).
constexpr uint32_t DSI_LANES = 1u;

// DPI blanking, in DPI pixel clocks -- display_support.c's DEMO_HSW/HFP/HBP and
// DEMO_VSW/VFP/VBP for DEMO_PANEL_RASPI_7INCH.  See the "DPI H-TIMING" block in
// the file header for why the horizontal set differs from lcdifv2.cpp's.
constexpr uint32_t DPI_HSW = 20u, DPI_HFP = 70u, DPI_HBP = 23u;
constexpr uint32_t DPI_VFP = 7u,  DPI_VBP = 21u;   // DEMO_VSW (2) is not a DPI register

// Blanking-packet overheads in DSI bytes -- fsl_mipi_dsi.c
// DSI_HSA_OVERHEAD_BYTE / DSI_HFP_OVERHEAD_BYTE / DSI_HBP_OVERHEAD_BYTE.
constexpr uint32_t DSI_HSA_OVERHEAD_BYTE = 10u;
constexpr uint32_t DSI_HFP_OVERHEAD_BYTE = 12u;
constexpr uint32_t DSI_HBP_OVERHEAD_BYTE = 10u;

// === Clock plan (see the file header for the arithmetic) =====================
constexpr uint32_t DSI_DPI_PIXEL_CLK_HZ = 25980000u;  // ROOT70, VIDEO_PLL/25
constexpr uint32_t DSI_DPHY_REF_CLK_HZ  = 24055555u;  // ROOT71, VIDEO_PLL/27  <- HW-to-confirm #1
constexpr uint32_t DSI_ESC_ROOT_CLK_HZ  = 46392857u;  // ROOT72, VIDEO_PLL/14
constexpr uint32_t DSI_TX_ESC_CLK_HZ    = DSI_ESC_ROOT_CLK_HZ / 3u;  // clock group div0+1 = 3

// === D-PHY PLL limits -- fsl_mipi_dsi.c + fsl_soc_mipi_dsi.h (MIMXRT1176) ====
// Confirmed by RM 49.3.5.2: PLL out = REF_CLK * CM / (CN * CO); the input
// divider output must land in 24-30 MHz; the VCO must land in 640-1500 MHz.
constexpr uint32_t DSI_DPHY_PLL_CN_MIN = 1u;
constexpr uint32_t DSI_DPHY_PLL_CN_MAX = 32u;
constexpr uint32_t DSI_DPHY_PLL_CM_MIN = 16u;
constexpr uint32_t DSI_DPHY_PLL_CM_MAX = 255u;
constexpr uint32_t DSI_DPHY_PLL_REFCLK_CN_MIN = 24000000u;
constexpr uint32_t DSI_DPHY_PLL_REFCLK_CN_MAX = 30000000u;
constexpr uint32_t DSI_DPHY_PLL_VCO_MIN = 640000000u;
constexpr uint32_t DSI_DPHY_PLL_VCO_MAX = 1500000000u;

// === D-PHY timing register bases -- fsl_mipi_dsi.c ==========================
constexpr uint32_t DSI_THS_ZERO_BYTE_CLK_BASE         = 6u;
constexpr uint32_t DSI_TCLK_ZERO_BYTE_CLK_BASE        = 3u;
constexpr uint32_t DSI_THS_PREPARE_HALF_ESC_CLK_BASE  = 2u;
constexpr uint32_t DSI_TCLK_PREPARE_HALF_ESC_CLK_BASE = 2u;
constexpr uint32_t DSI_THS_PREPARE_HALF_ESC_CLK_MIN   = DSI_THS_PREPARE_HALF_ESC_CLK_BASE;
constexpr uint32_t DSI_THS_PREPARE_HALF_ESC_CLK_MAX   = 5u;
constexpr uint32_t DSI_TCLK_PREPARE_HALF_ESC_CLK_MIN  = DSI_TCLK_PREPARE_HALF_ESC_CLK_BASE;
constexpr uint32_t DSI_TCLK_PREPARE_HALF_ESC_CLK_MAX  = 3u;

// === DPI enumerator values -- fsl_mipi_dsi.h ================================
constexpr uint32_t DSI_DPI_COLOR_CODING_24BIT     = 5u;  // kDSI_Dpi24Bit
constexpr uint32_t DSI_DPI_PIXEL_PACKET_24BIT     = 3u;  // kDSI_PixelPacket24Bit
constexpr uint32_t DSI_DPI_VIDEO_NONBURST_SYNC_PULSE = 0u;  // kDSI_DpiNonBurstWithSyncPulse

// === Bounded spin caps ======================================================
// Every poll in this file is capped so a model or silicon regression fails
// DSI_OK instead of hanging the gate (same rule as display_clock.cpp's
// PLL_STABLE_SPIN_CAP).  FSL_MIPI_DSI_IDLE_TIMEOUT in fsl_mipi_dsi.c is
// 0x1000; the SDK's own lock/idle waits are UNbounded `while` loops, which is
// exactly what we do not want in a gate.
constexpr uint32_t DPHY_LOCK_SPIN_CAP = 100000u;
constexpr uint32_t APB_IDLE_SPIN_CAP  = 100000u;
constexpr uint32_t APB_RX_FIFO_DEPTH  = 64u;    // FSL_DSI_RX_MAX_PAYLOAD_BYTE / 4

// Max APB TX payload -- fsl_mipi_dsi.h FSL_DSI_TX_MAX_PAYLOAD_BYTE (64 * 4).
constexpr uint32_t DSI_TX_MAX_PAYLOAD_BYTE = 256u;

// === CCM clock GROUP config =================================================
// Field positions are CCM_CLOCK_GROUP_CONTROL_{DIV0,RSTDIV,OFF} from
// devices/RT/RT1170/periph/PERI_CCM.h (the register itself is defined above).
constexpr uint32_t CCM_CLOCK_GROUP_CONTROL_DIV0_SHIFT   = 0u;
constexpr uint32_t CCM_CLOCK_GROUP_CONTROL_RSTDIV_SHIFT = 16u;
constexpr uint32_t CCM_CLOCK_GROUP_CONTROL_OFF          = (1u << 24);

// MIPI-DSI clock group, transcribed from BOARD_InitMipiDsiClock():
//   const clock_group_config_t mipiEscClockGroupConfig = {
//       .clockOff = false, .resetDiv = 2, .div0 = 2, /* TX esc clock. */ };
//   CLOCK_SetGroupConfig(kCLOCK_Group_MipiDsi, &mipiEscClockGroupConfig);
// and CLOCK_SetGroupConfig() (fsl_clock.c), which composes exactly:
//   (clockOff ? OFF : 0) | (resetDiv << RSTDIV_SHIFT) | (div0 << DIV0_SHIFT)
// The divider is div0 + 1 = 3, so TxClkEsc = MIPI_ESC root / 3 (the SDK's
// comment: "TxClkEsc = 528MHz / 11 / 4 = 16MHz" is stale -- its own code
// divides by 3, and mipiDsiTxEscClkFreq_Hz = mipiDsiEscClkFreq_Hz / 3
// immediately below the call confirms 3 is what it means).  Here that gives
// 46,392,857 / 3 = 15,464,285 Hz, inside the 12-20 MHz TxClkEsc band the same
// comment quotes.  Task 6 set ROOT71/ROOT72 but NOT this group, so without this
// write TxClkEsc would be the undivided 46.4 MHz root -- out of spec on HW.
constexpr uint32_t MIPI_DSI_GROUP_RESET_DIV = 2u;
constexpr uint32_t MIPI_DSI_GROUP_DIV0      = 2u;

// ---------------------------------------------------------------------------
// D-PHY PLL divider search + CN/CM register encodings.
// Transcribed from fsl_mipi_dsi.c DSI_DphyGetPllDivider() /
// DSI_EncodeDphyPllCn() / DSI_EncodeDphyPllCm().  Kept as runtime code rather
// than folded into constants so the HW-to-confirm #1 reference-clock swap
// (VIDEO_PLL/27 -> OSC_24M) needs no arithmetic here.
// ---------------------------------------------------------------------------
uint32_t dphyEncodePllCn(uint32_t cn) {
  // DSI_EncodeDphyPllCn(): CN 1 is a special case; 2..32 index a packed table.
  return (cn == 1u) ? 0x1Fu : ((0x65BD44E0u >> (cn - 2u)) & 0x1Fu);
}

uint32_t dphyEncodePllCm(uint32_t cm) {
  // DSI_EncodeDphyPllCm(): four ranges, each with its own prefix.
  if (cm <= 31u)  return 0xE0u | cm;
  if (cm <= 63u)  return 0xC0u | (cm & 0x1Fu);
  if (cm <= 127u) return 0x80u | (cm & 0x3Fu);
  return cm & 0xCFu;
}

// Returns the achievable PLL output frequency and fills cn/cm/co, or 0 if no
// divider set can reach the desired frequency (-> mipiDsiBegin() fails).
uint32_t dphyGetPllDivider(uint32_t *cn, uint32_t *cm, uint32_t *co,
                           uint32_t refClkFreq_Hz, uint32_t desiredOutFreq_Hz) {
  uint32_t diff = 0xFFFFFFFFu;
  uint32_t pllFreqCandidate = 0u;

  // CO available values are 1, 2, 4, 8, so the shift values are 0, 1, 2, 3.
  for (uint32_t coShift = 0u; coShift <= 3u; coShift++) {
    const uint32_t vcoFreq = desiredOutFreq_Hz << coShift;
    if (vcoFreq < DSI_DPHY_PLL_VCO_MIN) continue;   // too slow: try a bigger CO
    if (vcoFreq > DSI_DPHY_PLL_VCO_MAX) break;      // too fast: search finished

    for (uint32_t cnCur = DSI_DPHY_PLL_CN_MIN; cnCur <= DSI_DPHY_PLL_CN_MAX; cnCur++) {
      const uint32_t refClk_CN = refClkFreq_Hz / cnCur;
      if (refClk_CN > DSI_DPHY_PLL_REFCLK_CN_MAX) continue;  // try a bigger CN
      if (refClk_CN < DSI_DPHY_PLL_REFCLK_CN_MIN) break;     // stop searching

      uint32_t cmCur = (vcoFreq + (refClk_CN / 2u)) / refClk_CN;   // closest CM
      if (cmCur == DSI_DPHY_PLL_CM_MAX + 1u) cmCur = DSI_DPHY_PLL_CM_MAX;
      if (cmCur < DSI_DPHY_PLL_CM_MIN || cmCur > DSI_DPHY_PLL_CM_MAX) continue;

      const uint32_t pllFreqCur = (refClk_CN * cmCur) >> coShift;
      const uint32_t diffCur = (pllFreqCur > desiredOutFreq_Hz)
                                   ? (pllFreqCur - desiredOutFreq_Hz)
                                   : (desiredOutFreq_Hz - pllFreqCur);
      if (diffCur < diff) {
        diff = diffCur;
        *cm = cmCur;
        *cn = cnCur;
        *co = coShift;
        pllFreqCandidate = pllFreqCur;
        if (diff == 0u) break;   // exact hit
      }
    }
    if (diff == 0u) break;
  }
  return pllFreqCandidate;
}

// ---------------------------------------------------------------------------
// D-PHY HS timing, transcribed from fsl_mipi_dsi.c DSI_GetDphyDefaultConfig()
// (+ its DSI_NsToByteClk / DSI_NsUiToByteClk helpers).  Every comment quoting a
// D-PHY spec minimum ("At least 100ns", "40ns+4*UI to 85ns+6*UI", ...) is the
// SDK's own.  All integer arithmetic, exactly as the SDK does it.
// ---------------------------------------------------------------------------
struct DphyTiming {
  uint32_t tHsExit_ByteClk;
  uint32_t tWakeup_EscClk;
  uint32_t tHsPrepare_HalfEscClk;
  uint32_t tClkPrepare_HalfEscClk;
  uint32_t tHsZero_ByteClk;
  uint32_t tClkZero_ByteClk;
  uint32_t tHsTrail_ByteClk;
  uint32_t tClkTrail_ByteClk;
  uint32_t tClkPre_ByteClk;
  uint32_t tClkPost_ByteClk;
};

uint32_t nsToByteClk(uint32_t ns, uint32_t byteclk_khz) {
  return (ns * byteclk_khz) / 1000000u;
}
uint32_t nsUiToByteClk(uint32_t ns, uint32_t ui, uint32_t byteclk_khz) {
  return ((ns * byteclk_khz) + (ui * 125000u)) / 1000000u;
}

DphyTiming dphyDefaultTiming(uint32_t txHsBitClk_Hz, uint32_t txEscClk_Hz) {
  DphyTiming t{};
  const uint32_t byteClkFreq_kHz = txHsBitClk_Hz / 8u / 1000u;
  const uint32_t txEscClk_kHz    = txEscClk_Hz / 1000u;

  /* THS-EXIT in byte clock. At least 100ns. */
  t.tHsExit_ByteClk = nsToByteClk(100u, byteClkFreq_kHz) + 1u;

  /* T-WAKEUP. At least 1ms. */
  t.tWakeup_EscClk = (txEscClk_Hz / 1000u) + 1u;

  /* THS-PREPARE. 40ns+4*UI to 85ns+6*UI. */
  t.tHsPrepare_HalfEscClk =
      ((40u * txEscClk_kHz * 2u) / 1000000u) + (4u * txEscClk_Hz * 2u / txHsBitClk_Hz) + 1u;
  if (t.tHsPrepare_HalfEscClk < DSI_THS_PREPARE_HALF_ESC_CLK_MIN) {
    t.tHsPrepare_HalfEscClk = DSI_THS_PREPARE_HALF_ESC_CLK_MIN;
  } else if (t.tHsPrepare_HalfEscClk > DSI_THS_PREPARE_HALF_ESC_CLK_MAX) {
    t.tHsPrepare_HalfEscClk = DSI_THS_PREPARE_HALF_ESC_CLK_MAX;
  }

  /* TCLK-PREPARE. 38ns to 95ns. */
  t.tClkPrepare_HalfEscClk = ((38u * txEscClk_kHz * 2u) / 1000000u) + 1u;
  if (t.tClkPrepare_HalfEscClk < DSI_TCLK_PREPARE_HALF_ESC_CLK_MIN) {
    t.tClkPrepare_HalfEscClk = DSI_TCLK_PREPARE_HALF_ESC_CLK_MIN;
  } else if (t.tClkPrepare_HalfEscClk > DSI_TCLK_PREPARE_HALF_ESC_CLK_MAX) {
    t.tClkPrepare_HalfEscClk = DSI_TCLK_PREPARE_HALF_ESC_CLK_MAX;
  }

  /* THS-ZERO, At least 105ns+6*UI. */
  t.tHsZero_ByteClk = nsUiToByteClk(105u, 6u, byteClkFreq_kHz) + 1u;
  if (t.tHsZero_ByteClk < DSI_THS_ZERO_BYTE_CLK_BASE) {
    t.tHsZero_ByteClk = DSI_THS_ZERO_BYTE_CLK_BASE;
  }

  /* TCLK-ZERO, At least 262ns. */
  t.tClkZero_ByteClk = nsToByteClk(262u, byteClkFreq_kHz) + 1u;
  if (t.tClkZero_ByteClk < DSI_TCLK_ZERO_BYTE_CLK_BASE) {
    t.tClkZero_ByteClk = DSI_TCLK_ZERO_BYTE_CLK_BASE;
  }

  /* THS-TRAIL, 60ns+4*UI to 105ns+12UI.  Due to IP design, extra 4*UI added. */
  t.tHsTrail_ByteClk = nsUiToByteClk(60u, 8u, byteClkFreq_kHz) + 1u;

  /* TCLK-TRAIL, at least 60ns.  Due to IP design, extra 4*UI added. */
  t.tClkTrail_ByteClk = nsUiToByteClk(60u, 4u, byteClkFreq_kHz) + 1u;

  /* T_LPX (>=50ns) + T_CLK-PREPARE (>=38ns) + T_CLK-ZERO + T_CLK-PRE (>=8*UI). */
  t.tClkPre_ByteClk = nsUiToByteClk(88u, 8u, byteClkFreq_kHz) + 1u + t.tClkZero_ByteClk;

  /* T_CLK-POST (>=60ns + 52*UI) + T_CLK-TRAIL (>=60ns). */
  t.tClkPost_ByteClk = nsUiToByteClk(60u, 52u, byteClkFreq_kHz) + 1u + t.tClkTrail_ByteClk;

  return t;
}

// DPI blanking period -> DSI bytes, minus that period's packet overhead.
// DSI_SetDpiConfig() computes `(uint32_t)((float)pixels * coff - overhead)`
// with coff = numLanes * hsBitClk / (pixelClk * 8).  Done here in exact 64-bit
// integer arithmetic instead of float: for a non-negative result the two agree
// bit-for-bit (trunc(x) - k == trunc(x - k) for integer k), and the firmware
// stays float-free.  Returns false on underflow -- see the "DPI H-TIMING" block
// in the file header; a negative count would otherwise be written as a huge
// unsigned value and quietly wreck the video timing.
bool dpiBlankingBytes(uint32_t pixels, uint32_t overheadBytes,
                      uint32_t hsBitClk_Hz, uint32_t *out) {
  const uint64_t num = (uint64_t)pixels * (uint64_t)DSI_LANES * (uint64_t)hsBitClk_Hz;
  const uint64_t den = (uint64_t)DSI_DPI_PIXEL_CLK_HZ * 8u;
  const uint64_t bytes = num / den;
  if (bytes < overheadBytes) return false;
  *out = (uint32_t)(bytes - overheadBytes);
  return true;
}

}  // namespace

bool mipiDsiBegin() {
  // === MIPI-DSI clock GROUP (TxClkEsc divider) ===============================
  // Mirrors BOARD_InitMipiDsiClock()'s CLOCK_SetGroupConfig(kCLOCK_Group_MipiDsi,
  // {clockOff = false, resetDiv = 2, div0 = 2}) -- the step Task 6 did not do.
  // Hoisted into a const so the write and the readback verify below share one
  // source of truth (the pattern display_clock.cpp / lcdifv2.cpp use).
  const uint32_t mipi_group_ctrl =
      (MIPI_DSI_GROUP_RESET_DIV << CCM_CLOCK_GROUP_CONTROL_RSTDIV_SHIFT) |
      (MIPI_DSI_GROUP_DIV0 << CCM_CLOCK_GROUP_CONTROL_DIV0_SHIFT);
  // clockOff = false -> the OFF bit is left clear (spelled out rather than
  // implied, since "not setting a bit" is the config here).
  CCM_CLOCK_GROUP1_CONTROL = mipi_group_ctrl & ~CCM_CLOCK_GROUP_CONTROL_OFF;

  // === DSI_Init(): host core config =========================================
  // Peripheral clock is already ungated (displayClockInit() turned on LPCG131
  // at Task 6), so the CLOCK_EnableClock() at the top of DSI_Init() has no
  // analogue here.  Values are DSI_GetDefaultConfig() as amended by
  // BOARD_SetMipiDsiConfig() for DEMO_PANEL_RASPI_7INCH:
  //   numLanes = 1, autoInsertEoTp = false, enableNonContinuousHsClk = false,
  //   numExtraEoTp = 0, htxTo/lrxHostTo/btaTo = 0 (timeouts disabled),
  //   enableTxUlps = false (the ULPS register lives in the DSI CSR block, which
  //   this device/QEMU model does not expose -- FSL_FEATURE_DSI_CSR_OFFSET is
  //   not defined for MIMXRT1176, so the SDK skips it too).
  const uint32_t cfg_num_lanes = DSI_LANES - 1u;
  DSI_HOST_CFG_NUM_LANES             = cfg_num_lanes;
  DSI_HOST_CFG_NONCONTINUOUS_CLK     = 0u;
  DSI_HOST_CFG_AUTOINSERT_EOTP       = 0u;
  DSI_HOST_CFG_EXTRA_CMDS_AFTER_EOTP = 0u;
  DSI_HOST_CFG_HTX_TO_COUNT          = 0u;
  DSI_HOST_CFG_LRX_H_TO_COUNT        = 0u;
  DSI_HOST_CFG_BTA_H_TO_COUNT        = 0u;

  // DSI_ApbClearRxFifo(): drain whatever the RX FIFO holds.  Bounded by the
  // FIFO depth so a stuck level register cannot spin forever.
  {
    uint32_t level = DSI_APB_PKT_FIFO_RD_LEVEL;
    if (level > APB_RX_FIFO_DEPTH) level = APB_RX_FIFO_DEPTH;
    while (level-- != 0u) {
      (void)DSI_APB_PKT_RX_PAYLOAD;
    }
  }

  // Disable all interrupts (DSI_Init()'s final step); v1 is fully polled.
  DSI_APB_IRQ_MASK  = 0xFFFFFFFFu;
  DSI_APB_IRQ_MASK2 = 0xFFFFFFFFu;

  // === DSI_InitDphy(): PLL dividers, HS timing, power-up ====================
  // Desired HS bit clock -- BOARD_SetMipiDsiConfig():
  //   mipiDsiDphyBitClkFreq_Hz = dpiClk * (24 / numLanes);
  //   mipiDsiDphyBitClkFreq_Hz = (mipiDsiDphyBitClkFreq_Hz / 8) * 9;
  // 25,980,000 * 24 = 623,520,000; * 9/8 = 701,460,000 Hz.
  const uint32_t desiredBitClk_Hz =
      ((DSI_DPI_PIXEL_CLK_HZ * (24u / DSI_LANES)) / 8u) * 9u;

  uint32_t cn = 0u, cm = 0u, co = 0u;
  const uint32_t actualBitClk_Hz =
      dphyGetPllDivider(&cn, &cm, &co, DSI_DPHY_REF_CLK_HZ, desiredBitClk_Hz);
  // "If could not find dividers for the output PLL frequency" the SDK returns 0
  // and the caller is left with an unusable PHY; here that is a hard failure.
  if (actualBitClk_Hz == 0u) return false;

  const uint32_t dphy_cn = dphyEncodePllCn(cn) & DSI_DPHY_CN_MASK;
  const uint32_t dphy_cm = dphyEncodePllCm(cm) & DSI_DPHY_CM_MASK;
  const uint32_t dphy_co = co & DSI_DPHY_CO_MASK;
  DSI_DPHY_CN = dphy_cn;
  DSI_DPHY_CM = dphy_cm;
  DSI_DPHY_CO = dphy_co;

  // HS timing, derived against the DESIRED bit clock (the SDK calls
  // DSI_GetDphyDefaultConfig() before the PLL search -- see HW-to-confirm #4)
  // and the TxClkEsc the clock group above produces.
  const DphyTiming t = dphyDefaultTiming(desiredBitClk_Hz, DSI_TX_ESC_CLK_HZ);
  DSI_DPHY_M_PRG_HS_PREPARE  = t.tHsPrepare_HalfEscClk - DSI_THS_PREPARE_HALF_ESC_CLK_BASE;
  DSI_DPHY_MC_PRG_HS_PREPARE = t.tClkPrepare_HalfEscClk - DSI_TCLK_PREPARE_HALF_ESC_CLK_BASE;
  DSI_DPHY_M_PRG_HS_ZERO     = t.tHsZero_ByteClk - DSI_THS_ZERO_BYTE_CLK_BASE;
  DSI_DPHY_MC_PRG_HS_ZERO    = t.tClkZero_ByteClk - DSI_TCLK_ZERO_BYTE_CLK_BASE;
  DSI_DPHY_M_PRG_HS_TRAIL    = t.tHsTrail_ByteClk;
  DSI_DPHY_MC_PRG_HS_TRAIL   = t.tClkTrail_ByteClk;

  DSI_HOST_CFG_T_PRE   = t.tClkPre_ByteClk;
  DSI_HOST_CFG_T_POST  = t.tClkPost_ByteClk;
  DSI_HOST_CFG_TX_GAP  = t.tHsExit_ByteClk;
  DSI_HOST_CFG_TWAKEUP = t.tWakeup_EscClk;

  // DSI_InitDphy() writes RTERM_SEL and TX_RCAL only under
  // #if defined(MIPI_RTERM_SEL_dphy_rterm_sel_MASK) / MIPI_TX_RCAL_dphy_tx_rcal_MASK.
  // Neither macro exists for MIMXRT1176 (its header spells the field
  // DSI_HOST_NXP_FDSOI28_DPHY_INTFC_TX_RCAL_TX_RCAL_MASK, and there is no
  // RTERM_SEL register at all), so the SDK skips both on this part and so do
  // we -- TX_RCAL keeps its POR value.
  DSI_DPHY_RXLPRP = 1u;
  DSI_DPHY_RXCDRP = 1u;
  DSI_DPHY_AUTO_PD_EN = 1u;   // auto power down the inactive lanes
  DSI_DPHY_TST = 0x25u;

  // Power up the PLL, then wait for lock -- BOUNDED (the SDK's
  // `while (0UL == dphy->LOCK) {}` is unbounded; a cap turns a D-PHY that never
  // locks on silicon into DSI_FAIL instead of a hung board).  PD_PLL/PD_TX are
  // active-high power-DOWN bits that reset to 1 (RM 49.7.4.9 / 49.7.4.2).
  DSI_DPHY_PD_PLL = 0u;
  uint32_t spins = 0u;
  while (((DSI_DPHY_LOCK & DSI_DPHY_LOCK_MASK) == 0u) && ++spins < DPHY_LOCK_SPIN_CAP) {
    // spin until LOCK or the cap trips
  }
  const bool dphy_locked = (DSI_DPHY_LOCK & DSI_DPHY_LOCK_MASK) != 0u;

  // Power up the D-PHY TX (the SDK does this unconditionally after the lock
  // wait; keeping it unconditional preserves the register ORDER the QEMU model
  // and real silicon both key off, and the verify below is what decides).
  DSI_DPHY_PD_TX = 0u;

  // === DSI_SetDpiConfig(): DPI video-mode interface =========================
  // dpiConfig for DEMO_PANEL_RASPI_7INCH (BOARD_SetMipiDsiConfig()):
  //   pixelPayloadSize = DEMO_PANEL_WIDTH, dpiColorCoding = kDSI_Dpi24Bit,
  //   pixelPacket = kDSI_PixelPacket24Bit,
  //   videoMode = kDSI_DpiNonBurstWithSyncPulse (burst for the other panels),
  //   bllpMode = kDSI_DpiBllpLowPower,
  //   polarityFlags = kDSI_DpiVsyncActiveLow | kDSI_DpiHsyncActiveLow,
  //   hfp/hbp/hsw/vfp/vbp = DEMO_*, panelHeight = DEMO_PANEL_HEIGHT,
  //   virtualChannel = 0.
  // The PXL2DPI CSR write DSI_SetDpiConfig() makes under
  // FSL_FEATURE_DSI_CSR_OFFSET does not apply to this device (not defined for
  // MIMXRT1176), so there is no analogue here.
  const uint32_t dpi_payload_size = PANEL_WIDTH;
  const uint32_t dpi_color_coding = DSI_DPI_COLOR_CODING_24BIT & DSI_DPI_INTERFACE_COLOR_CODING_MASK;
  const uint32_t dpi_pixel_format = DSI_DPI_PIXEL_PACKET_24BIT & DSI_DPI_PIXEL_FORMAT_MASK;
  const uint32_t dpi_video_mode   = DSI_DPI_VIDEO_NONBURST_SYNC_PULSE & DSI_DPI_VIDEO_MODE_MASK;
  const uint32_t dpi_vactive      = PANEL_HEIGHT & DSI_DPI_VACTIVE_MASK;

  uint32_t dpi_hfp = 0u, dpi_hbp = 0u, dpi_hsa = 0u;
  if (!dpiBlankingBytes(DPI_HFP, DSI_HFP_OVERHEAD_BYTE, actualBitClk_Hz, &dpi_hfp) ||
      !dpiBlankingBytes(DPI_HBP, DSI_HBP_OVERHEAD_BYTE, actualBitClk_Hz, &dpi_hbp) ||
      !dpiBlankingBytes(DPI_HSW, DSI_HSA_OVERHEAD_BYTE, actualBitClk_Hz, &dpi_hsa)) {
    return false;   // blanking too short to carry its packet overhead
  }

  DSI_DPI_PIXEL_PAYLOAD_SIZE     = dpi_payload_size;
  DSI_DPI_INTERFACE_COLOR_CODING = dpi_color_coding;
  DSI_DPI_PIXEL_FORMAT           = dpi_pixel_format;
  DSI_DPI_VIDEO_MODE             = dpi_video_mode;
  // kDSI_DpiBllpLowPower -> BLLP_MODE = 1, USE_NULL_PKT_BLLP = 0.
  DSI_DPI_BLLP_MODE              = 1u;
  DSI_DPI_USE_NULL_PKT_BLLP      = 0u;
  // Both polarity flags clear in the SDK config -> active LOW -> register 0.
  DSI_DPI_VSYNC_POLARITY         = 0u;
  DSI_DPI_HSYNC_POLARITY         = 0u;
  DSI_DPI_HFP                    = dpi_hfp;
  DSI_DPI_HBP                    = dpi_hbp;
  DSI_DPI_HSA                    = dpi_hsa;
  DSI_DPI_PIXEL_FIFO_SEND_LEVEL  = dpi_payload_size;
  DSI_DPI_VBP                    = DPI_VBP;
  DSI_DPI_VFP                    = DPI_VFP;
  DSI_DPI_VACTIVE                = dpi_vactive;

  // === Verify ===============================================================
  // DSI_OK = D-PHY locked AND PLL/TX powered up AND the host + DPI registers
  // read back exactly the locals written above (same single-source-of-truth
  // rule as lcdifv2.cpp -- no second, independently spelled-out expectation).
  // This deliberately mirrors what the QEMU model calls "dsi_ready" (PD_PLL 0,
  // PD_TX 0, DPI resolution non-zero) and then goes further.
  return dphy_locked &&
         ((DSI_DPHY_PD_PLL & 1u) == 0u) &&
         ((DSI_DPHY_PD_TX  & 1u) == 0u) &&
         (DSI_DPHY_CN == dphy_cn) &&
         (DSI_DPHY_CM == dphy_cm) &&
         (DSI_DPHY_CO == dphy_co) &&
         (DSI_HOST_CFG_NUM_LANES == cfg_num_lanes) &&
         (DSI_DPI_PIXEL_PAYLOAD_SIZE     == dpi_payload_size) &&
         (DSI_DPI_INTERFACE_COLOR_CODING == dpi_color_coding) &&
         (DSI_DPI_PIXEL_FORMAT           == dpi_pixel_format) &&
         (DSI_DPI_VIDEO_MODE             == dpi_video_mode) &&
         (DSI_DPI_VACTIVE                == dpi_vactive) &&
         (DSI_DPI_HFP == dpi_hfp) && (DSI_DPI_HBP == dpi_hbp) &&
         (DSI_DPI_HSA == dpi_hsa) &&
         (CCM_CLOCK_GROUP1_CONTROL == mipi_group_ctrl);
}

bool dsiWrite(uint8_t virtualChannel, uint8_t dataType,
              const uint8_t *payload, uint32_t len) {
  if (len > DSI_TX_MAX_PAYLOAD_BYTE) return false;   // FSL_DSI_TX_MAX_PAYLOAD_BYTE
  if (len != 0u && payload == nullptr) return false;

  // Wait for the APB state machine to go idle before touching PKT_CONTROL --
  // DSI_TransferBlocking()'s first step, but BOUNDED.
  uint32_t spins = 0u;
  while ((DSI_APB_PKT_STATUS & DSI_APB_PKT_STATUS_NOT_IDLE) != 0u &&
         ++spins < APB_IDLE_SPIN_CAP) {
    // spin until idle or the cap trips
  }
  if ((DSI_APB_PKT_STATUS & DSI_APB_PKT_STATUS_NOT_IDLE) != 0u) return false;

  uint32_t wordCount;
  if (len <= 2u) {
    // SHORT packet -- DSI_PrepareApbTransfer(): the (up to) two data bytes ARE
    // the word-count field, (data1 << 8) | data0, and NOTHING is written to
    // TX_PAYLOAD.  This is byte-for-byte the sequence the Task-9 probe
    // (dsiApbShortWrite) proved against the QEMU model.
    wordCount = 0u;
    if (len >= 1u) wordCount = payload[0];
    if (len == 2u) wordCount |= ((uint32_t)payload[1] << 8);
  } else {
    // LONG packet -- DSI_WriteApbTxPayloadExt() then wordCount = payload size.
    // The FIFO takes 4 bytes per 32-bit word, little-endian, with the final
    // word zero-padded; the receiver takes WORD_COUNT bytes and drops the pad.
    // Same packing the Task-9 probe (dsiApbLongWrite) proved.
    uint32_t i = 0u;
    while (i < len) {
      uint32_t w = 0u;
      for (uint32_t b = 0u; b < 4u && i < len; b++, i++) {
        w |= (uint32_t)payload[i] << (b * 8u);
      }
      DSI_APB_TX_PAYLOAD = w;
    }
    wordCount = len;
  }

  // DSI_SetApbPacketControl(): word count | virtual channel | data type.  No HS
  // flag and no BTA -- v1 is LP TX-only (see mipi_dsi.h).  For virtualChannel 0
  // this is bit-identical to the value the Task-9 probes wrote.
  DSI_APB_PKT_CONTROL = DSI_APB_PKT_CONTROL_WORD_COUNT(wordCount) |
                        DSI_APB_PKT_CONTROL_VC(virtualChannel) |
                        DSI_APB_PKT_CONTROL_HEADER_TYPE(dataType);

  // DSI_SendApbPacket(): commit it.
  DSI_APB_SEND_PACKET = DSI_APB_SEND_PACKET_TX_SEND;

  // Wait for the transfer to finish -- BOUNDED.  DSI_TransferBlocking() polls
  // the same PKT_STATUS NOT_IDLE bit (and separately watches RX_ERROR_STATUS
  // for HS-TX/LP-RX/BTA timeouts, which are disabled here: CFG_*_TO_COUNT are
  // all 0, so they can never fire).
  spins = 0u;
  while ((DSI_APB_PKT_STATUS & DSI_APB_PKT_STATUS_NOT_IDLE) != 0u &&
         ++spins < APB_IDLE_SPIN_CAP) {
    // spin until idle or the cap trips
  }
  return (DSI_APB_PKT_STATUS & DSI_APB_PKT_STATUS_NOT_IDLE) == 0u;
}

#endif
