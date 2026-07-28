/* soc/mipi_dsi.cpp - MIPI-DSI host bring-up for a MIPI-DSI panel on the i.MX
 *                    RT1176 (panel-independent; link parameters and modeline
 *                    from panel_config.h)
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
 * === DISPLAY-INTERFACE PLUMBING (why mipiDsiBegin() is split into phases) ====
 * The MIPI-DSI host does NOT come out of chip reset usable, and nothing in its
 * own register file says so: it is held in reset by IOMUXC_GPR62[19:16] (four
 * ACTIVE-LOW, non-self-clearing clock-domain soft resets, all 0 in GPR62's
 * 0000_02DBh POR value -- RM 12.4.5.58 / 12.4.5.58.4), its DPI input is muxed
 * from the eLCDIF rather than the LCDIFv2 (VIDEO_MUX VID_MUX_CTRL[MIPI_DSI_SEL]
 * POR 0 -- RM 50.6.1.1 / 50.6.1.2), and its power domain is off and isolated
 * (PGMC_BPC4 BPC_POWER_CTRL POR 0 -- RM 20.6.1.1 / 20.6.1.4).  The APB register
 * file stays reachable through all of that, so a driver that only verifies its
 * own writes can "succeed" against a completely dead block.
 *
 * This file therefore performs BOARD_InitDisplayInterface()'s sequence
 * (display_support.c:501-537) around its own config, in NXP's order:
 *   PHASE 1  ungate VIDEO_MUX (LPCG136), VID_MUX_CTRL.SET = MIPI_DSI_SEL,
 *            PGMC_BPC4 power on + isolation off, then ASSERT all four GPR62
 *            MIPI-DSI resets                            (steps 0/1/2 + "2.")
 *   PHASE 2  MIPI-DSI clock GROUP divider (TxClkEsc)            (NXP step "3.")
 *   PHASE 3  DEASSERT MIPI_DSI_{PCLK,ESC}_SOFT_RESET_N          (NXP step "4.")
 *   PHASE 4  host core + D-PHY (PLL/timing/power-up/lock) + DPI (NXP step "5.")
 *   PHASE 5  DEASSERT MIPI_DSI_{BYTE,DPI}_SOFT_RESET_N          (NXP step "6.")
 * The two deassert points MUST straddle phase 4.  RM 49.6 "Initialization"
 * gives the shape -- (1) "Assert all resets through the chip-specific registers
 * provided for this purpose", (2) "Setup DSI related clocks", (3) "Setup MIPI
 * DSI application by programming all DSI Host Controller and DSI DPHY required
 * parameters", (4) "De-assert all REMAINING resets" -- and the word "remaining"
 * is the point: some come out before step 3.  Which ones is chip-specific, and
 * BOARD_InitDisplayInterface() is the chip-specific answer for this SoC: the
 * APB and escape domains, because the block's register file and its D-PHY PLL
 * live in them (RM 49.3.7 names reset_esc_n as the reset "to all logic in the
 * clk_esc clock domain"), so nothing in phase 4 -- least of all the PLL lock --
 * can work until they are released.  The byte and pixel(DPI) domains
 * (reset_byte_n / reset_dpi_n) carry video data and come out last, once the
 * link and video mode they will immediately start streaming with are in place.
 * Every GPR62 access is a READ-MODIFY-WRITE: bits 13:0 of the POR value are
 * D-PHY trim defaults that a blind write would destroy.
 *
 * === FREQUENCY PLAN =========================================================
 * Every number below is DERIVED from display_clock.h, not restated here -- that
 * header owns the PLL config and the three root dividers precisely so this file
 * cannot drift from what the CCM is actually programmed to.  VIDEO_PLL =
 * 24 MHz * (27 + 15/16) = 670,500,000 Hz feeds two of the three roots; the
 * D-PHY reference comes straight off the 24 MHz crystal oscillator:
 *   ROOT70 LCDIFv2 pixel   = 670,500,000 / 24 = 27,937,500 Hz  (DPI pixel clock)
 *   ROOT71 MIPI_REF        = OSC_24M          = 24,000,000 Hz  (D-PHY REF_CLK)
 *   ROOT72 MIPI_ESC        = 670,500,000 / 14 = 47,892,857 Hz  (escape root)
 * plus the MIPI-DSI clock GROUP divider programmed below:
 *   TxClkEsc               = 47,892,857 / 3  = 15,964,285 Hz
 *                                              (SDK nominal 16 MHz, band 12-20)
 *
 * D-PHY HS bit clock, sized by BOARD_SetMipiDsiConfig()'s rule
 * (display_support.c): "(Pixel clock * bit per output pixel) / number of MIPI
 * data lane", then multiplied by 9/8 for margin
 * (DEMO_MIPI_DPHY_BIT_CLK_ENLARGE):
 *   27,937,500 * (24 / 1)          = 670,500,000 Hz
 *   (670,500,000 / 8) * 9          = 754,312,500 Hz   <- DESIRED bit clock
 * DSI_DphyGetPllDivider() (transcribed below) then picks the closest achievable
 * PLL setting from REF_CLK = 24,000,000 Hz, giving
 *   CN = 1, CM = 31, output divider CO = 1  ->  ACTUAL bit clock 744,000,000 Hz
 *   (i.e. 24,000,000 * 31 / (1 * 1); register encodings CN = 0x1F, CM = 0xFF,
 *    and CO = 0 because the CO register holds the divider's log2 shift, 0..3
 *    for dividers 1/2/4/8)
 * which satisfies the RM 49.3.5.2 limits: REF_CLK/CN = 24.00 MHz is inside the
 * required 24-30 MHz input-divider band, and the VCO (= 744.0 MHz, CO shift 0)
 * is inside the required 640-1500 MHz band.  Both the desired and the actual
 * bit clock are computed at RUNTIME by the transcribed divider search, so this
 * stays correct if the pixel or reference clock changes.
 *
 * === DPI H-TIMING (the whole pipeline is on NXP's RPi-7" modeline) ===========
 * DSI_SetDpiConfig() converts each horizontal blanking period from DPI pixel
 * clocks into DSI bytes and then subtracts that period's DSI packet overhead:
 *     coff = numLanes * hsBitClk / (dpiPixelClk * 8)     [bytes per pixel-clock]
 *     HFP  = trunc(hfp * coff) - 12  (RGB CRC + HFP header + HFP CRC)
 *     HBP  = trunc(hbp * coff) - 10  (HSE + HBP header + HBP CRC + RGB pkt hdr)
 *     HSA  = trunc(hsw * coff) - 10  (HSS + HSA header + HSA CRC)
 * That subtraction is why the mainline-Linux RPi-7" modeline (HFP 1, HSW 2,
 * HBP 46, htotal 849 -- what lcdifv2.cpp used through Task 10) is not merely
 * inconvenient here but arithmetically IMPOSSIBLE: a 1-pixel front porch cannot
 * carry the 12 bytes an HFP blanking packet costs at ANY legal bit rate (it
 * would need coff >= 12, i.e. a 2.49 GHz bit clock against the 1.5 GHz VCO
 * ceiling).  The mainline numbers are what the Raspberry Pi's own VC4 DSI host
 * emits; they are not representable on this DSI host.
 *
 * So the whole pipeline -- the LCDIFv2 modeline, display_clock.h's ROOT70 pixel
 * clock and the DPI blanking here -- is aligned on NXP's own, validated,
 * longer-blanking RPi-7" modeline, which now lives in exactly one place
 * (panel_config.h): PANEL_HSW 20 / PANEL_HFP 70 / PANEL_HBP 23 (htotal 913)
 * with the vertical numbers PANEL_VSW 2 / PANEL_VFP 7 / PANEL_VBP 21
 * (vtotal 510) that mainline and NXP already agreed on.  With
 * coff = 1 * 744,000,000 / (27,937,500 * 8) = 3.3289 bytes per pixel clock, and
 * the truncation to whole bytes shown explicitly:
 *     HFP: 70 px -> 233.02 B -> trunc 233 -> 233 - 12 = 221
 *     HBP: 23 px ->  76.56 B -> trunc  76 ->  76 - 10 =  66
 *     HSA: 20 px ->  66.57 B -> trunc  66 ->  66 - 10 =  56
 * all comfortably positive.  The underflow check below stays: it turns a future
 * modeline/clock regression into DSI_FAIL rather than a garbage register.
 *
 * === HW-TO-CONFIRM AT TASK 14 (ranked: most likely to bite first) ===========
 * 1. The 59.99936 Hz refresh this clock plan lands on
 *    (27,937,500 / (913*510)) -- 4 ppm low.  display_clock.h shows how the PLL
 *    fraction and the ROOT70 divider were chosen together to get there.  If the
 *    panel/TC358762 objects to anything about the timing, the pixel clock and
 *    the modeline are now single-sourced, so there is exactly one place each to
 *    change.
 * 2. The D-PHY HS timing values below are the SDK's spec-derived defaults for
 *    the DESIRED bit clock; the SDK derives them before the PLL search and
 *    never re-derives them against the ACTUAL PLL output (DSI_GetDphyDefaultConfig
 *    is called with the desired value, DSI_InitDphy returns the actual).  That
 *    1.4% difference (desired 754.3 MHz vs actual 744.0 MHz) is transcribed
 *    faithfully, not corrected.
 * 3. Whether the RPi panel/TC358762 wants VSYNC/HSYNC active LOW (the SDK's
 *    choice, transcribed) is unproven here.  lcdifv2.cpp now matches this
 *    file's kDSI_Dpi{V,H}syncActiveLow with LCDIFV2_CTRL_INV_VS|INV_HS, so the
 *    two blocks at least AGREE -- but only the board can say whether the pair
 *    of them is right.
 * 4. Everything the QEMU model cannot see: the D-PHY actually locking, at what
 *    bit rate, and whether the escape/reference clocks are legal.  (Task 14 HW
 *    result: the D-PHY DOES lock at 744 MHz.  The PGMC MIPI power-on is only
 *    WRITTEN, never read back -- its PSW_ON_SOFT/ISO_OFF_SOFT are write-only
 *    self-clearing trigger bits that read 0 on silicon, so verifying them was a
 *    false check; see the return statement.  The D-PHY lock is what proves the
 *    domain came up.)
 * =============================================================================
 */
#include "mipi_dsi.h"
#include "panel_config.h"     // the ONE modeline (shared with lcdifv2.cpp)
#include "display_clock.h"    // the ONE clock plan (shared with display_clock.cpp)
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

// === Panel geometry + DPI blanking ==========================================
// NOT declared here.  PANEL_WIDTH / PANEL_HEIGHT and the modeline
// PANEL_H{FP,SW,BP} / PANEL_V{FP,VSW,BP} come from panel_config.h -- the same
// header lcdifv2.cpp programs into DISP_SIZE / HSYN_PARA / VSYN_PARA.  This
// file feeds the horizontal three through the pixel-clocks -> DSI-bytes
// conversion below and the vertical ones straight into DPI VFP/VBP/VACTIVE, so
// the two blocks are describing the same frame by construction.  (PANEL_VSW is
// not a DPI register; the DSI derives the V sync pulse itself.)

// Lane count, video mode and EoTp are PANEL properties, not SoC properties --
// they now live in panel_config.h so a second panel is a new config, not an
// edit to this file.  CFG_NUM_LANES holds lanes-1 (DSI_Init()).
constexpr uint32_t DSI_LANES = PANEL_DSI_LANES;
static_assert(DSI_LANES == 1u || DSI_LANES == 2u,
              "this SoC's D-PHY exposes 1 or 2 data lanes on this board");

// Blanking-packet overheads in DSI bytes -- fsl_mipi_dsi.c
// DSI_HSA_OVERHEAD_BYTE / DSI_HFP_OVERHEAD_BYTE / DSI_HBP_OVERHEAD_BYTE.
constexpr uint32_t DSI_HSA_OVERHEAD_BYTE = 10u;
constexpr uint32_t DSI_HFP_OVERHEAD_BYTE = 12u;
constexpr uint32_t DSI_HBP_OVERHEAD_BYTE = 10u;

// === Clock plan (see the file header for the arithmetic) =====================
// DERIVED, not restated.  These aliases exist only to keep the SDK-shaped names
// the arithmetic below reads with; a clock-plan edit propagates here
// automatically.
//
// The DPI pixel clock the D-PHY bit rate is sized from, and the escape root, are
// defined by the panel (panel_config.h picks the root mux/divider that produces
// them), never here.  The D-PHY reference is OSC_24M on every panel, so
// display_clock.h owns it.
constexpr uint32_t DSI_DPI_PIXEL_CLK_HZ = PANEL_PIXEL_CLK_HZ;       // ROOT70
constexpr uint32_t DSI_DPHY_REF_CLK_HZ  = DISPLAY_DPHY_REF_CLK_HZ;  // ROOT71, OSC_24M (mux 1)
constexpr uint32_t DSI_ESC_ROOT_CLK_HZ  = PANEL_ESC_ROOT_CLK_HZ;    // ROOT72
constexpr uint32_t DSI_TX_ESC_CLK_HZ    = DSI_ESC_ROOT_CLK_HZ / 3u; // clock group div0+1 = 3

// TxClkEsc must land in the 12-20 MHz band BOARD_InitMipiDsiClock()'s comment
// quotes ("RxClkEsc max 60MHz, TxClkEsc 12 to 20MHz").  Nothing in QEMU checks
// it -- the clock-group register is plain RW -- so check it at compile time.
static_assert(DSI_TX_ESC_CLK_HZ >= 12000000u && DSI_TX_ESC_CLK_HZ <= 20000000u,
              "TxClkEsc (MIPI_ESC root / 3) must stay inside the 12-20 MHz band");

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
// Video-mode encoding (fsl_mipi_dsi.h dsi_dpi_video_mode_t):
//   0 = kDSI_DpiNonBurstWithSyncPulse, 1 = ...SyncEvent, 2 = kDSI_DpiBurst
// The VALUE this build uses is panel_config.h's PANEL_DSI_VIDEO_MODE; these two
// stay as the documentation of what that number means, and as the bound the
// assert below checks it against.
constexpr uint32_t DSI_DPI_VIDEO_NONBURST_SYNC_PULSE = 0u;
constexpr uint32_t DSI_DPI_VIDEO_BURST               = 2u;
static_assert(PANEL_DSI_VIDEO_MODE <= DSI_DPI_VIDEO_BURST,
              "panel_config.h's PANEL_DSI_VIDEO_MODE must be a valid encoding");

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
// 47,892,857 / 3 = 15,964,285 Hz -- essentially the SDK's nominal 16 MHz, and
// inside the 12-20 MHz TxClkEsc band the same comment quotes (the static_assert
// beside DSI_TX_ESC_CLK_HZ above enforces the band).  Task 6 set ROOT71/ROOT72
// but NOT this group, so without this write TxClkEsc would be the undivided
// ~47.9 MHz root -- far out of spec on HW.
constexpr uint32_t MIPI_DSI_GROUP_RESET_DIV = 2u;
constexpr uint32_t MIPI_DSI_GROUP_DIV0      = 2u;

// === Display-interface plumbing (BOARD_InitDisplayInterface) ================
// Register/bit names all come from the core's imxrt1176.h; see the
// "DISPLAY-INTERFACE PLUMBING" block in the file header for the sequence and
// the RM citations.  Grouped here so the phases below read as intent.
//
// The two GPR62 deassert groups, named after what they gate:
//   LOCK group  (PCLK = APB domain, ESC = escape domain) -- released BEFORE the
//               D-PHY is configured: a block whose APB/escape clocks are held
//               in reset cannot be programmed or lock its PLL.
//   DATA group  (BYTE, DPI = pixel domain) -- released AFTER, once the link and
//               video-mode config they stream with is in place.
constexpr uint32_t GPR62_DSI_LOCK_RESET_N = IOMUXC_GPR62_MIPI_DSI_PCLK_SOFT_RESET_N |
                                            IOMUXC_GPR62_MIPI_DSI_ESC_SOFT_RESET_N;
constexpr uint32_t GPR62_DSI_DATA_RESET_N = IOMUXC_GPR62_MIPI_DSI_BYTE_SOFT_RESET_N |
                                            IOMUXC_GPR62_MIPI_DSI_DPI_SOFT_RESET_N;
constexpr uint32_t GPR62_DSI_ALL_RESET_N  = GPR62_DSI_LOCK_RESET_N | GPR62_DSI_DATA_RESET_N;

// PGMC_BPC4 (MIPI power domain): software power-on + isolation-off, exactly
// the pair BOARD_InitDisplayInterface() step "1." sets.
constexpr uint32_t PGMC_MIPI_POWER_ON = PGMC_BPC_POWER_CTRL_PSW_ON_SOFT |
                                        PGMC_BPC_POWER_CTRL_ISO_OFF_SOFT;

// === APB group-1 interrupt-status bits ======================================
// imxrt1176.h defines DSI_APB_IRQ_STATUS but no field macros for it, so this is
// spelled out from the SDK enum: fsl_mipi_dsi.h _dsi_interrupt,
// kDSI_InterruptGroup1ApbNotIdle = (1UL << 0U) -- confirmed by RM 49.7.3.10
// (IRQ_STATUS, "[0] - State machine not idle").  Reading IRQ_STATUS clears it
// on this IP -- that is what DSI_GetAndClearInterruptStatus() relies on (a
// plain read, no write-back), and what the QEMU model implements.
constexpr uint32_t DSI_INT_GROUP1_APB_NOT_IDLE = (1u << 0);

// ---------------------------------------------------------------------------
// D-PHY PLL divider search + CN/CM register encodings.
// Transcribed from fsl_mipi_dsi.c DSI_DphyGetPllDivider() /
// DSI_EncodeDphyPllCn() / DSI_EncodeDphyPllCm().  Kept as runtime code rather
// than folded into constants so a change of pixel or reference clock needs no
// arithmetic here.
//
// dphyGetPllDivider() below (and dphyDefaultTiming() further down) reproduce
// NXP SDK logic and comment text closely enough that the BSD-3-Clause notice
// travels with them:
//   Copyright 2020-2022, 2024-2026 NXP.  All rights reserved.
//   SPDX-License-Identifier: BSD-3-Clause
// (source: mcuxsdk drivers/mipi_dsi_split/fsl_mipi_dsi.c).  The rest of this
// file is MIT, per the header.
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
//
// Substantially copied from NXP source, so its notice travels with it:
//   Copyright 2020-2022, 2024-2026 NXP.  All rights reserved.
//   SPDX-License-Identifier: BSD-3-Clause
// (source: mcuxsdk drivers/mipi_dsi_split/fsl_mipi_dsi.c).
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
  // ==========================================================================
  // PHASE 1 -- display-interface plumbing, up to and including ASSERTING the
  // MIPI-DSI resets.  BOARD_InitDisplayInterface() (display_support.c:501-537)
  // steps: CLOCK_EnableClock(kCLOCK_Video_Mux), the VID_MUX_CTRL.SET, its
  // step "1. Power on and isolation off" and step "2. Assert MIPI reset".
  // ==========================================================================

  // Ungate the VIDEO_MUX register file (LPCG136 = kCLOCK_Video_Mux) before
  // writing it -- BOARD_InitDisplayInterface()'s very first statement.  DIRECT
  // bit0 = ON, same idiom as displayClockInit()'s LPCG130/131.
  CCM_LPCG136_DIRECT = 1u;

  // Route LCDIFv2 (not the eLCDIF) into the DSI's DPI input.  Written through
  // the MXS atomic SET alias exactly as the SDK does, so the other *_SEL bits
  // in VID_MUX_CTRL are untouched.
  VIDEO_MUX_VID_MUX_CTRL_SET = VIDEO_MUX_VID_MUX_CTRL_MIPI_DSI_SEL;

  // MIPI power domain: software power-on + isolation-off (read-modify-write,
  // like the SDK's |=; the rest of BPC_POWER_CTRL is not ours to clear).
  PGMC_BPC4_BPC_POWER_CTRL |= PGMC_MIPI_POWER_ON;

  // Assert all four MIPI-DSI soft resets.  READ-MODIFY-WRITE: the reset bits
  // are active LOW (clear = held in reset) and GPR62's POR value 0x000002DB
  // carries D-PHY trim defaults in bits 13:0 that a blind write would destroy.
  // Snapshot the pre-assert value first so the verify at the end can prove
  // those bits survived all three read-modify-writes.
  const uint32_t gpr62_before = IOMUXC_GPR62;
  IOMUXC_GPR62 &= ~GPR62_DSI_ALL_RESET_N;

  // ==========================================================================
  // PHASE 2 -- MIPI-DSI clock GROUP (TxClkEsc divider).
  // BOARD_InitDisplayInterface() step "3. Setup clock".
  // ==========================================================================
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

  // ==========================================================================
  // PHASE 3 -- DEASSERT the APB (PCLK) and escape (ESC) clock domains.
  // BOARD_InitDisplayInterface() step "4. Deassert PCLK and ESC reset".
  // This is the FIRST of the two deasserts that straddle the config below:
  // nothing in phase 4 -- not the host registers, not the D-PHY, and above all
  // not the PLL lock -- can work while these two domains are held in reset.
  // (RM 49.6's init procedure de-asserts "all REMAINING resets" only after the
  // controller/D-PHY are programmed; these two are the ones that must come out
  // before it -- see the file header.)  Note the DSI register file answers
  // reads and writes either way, so skipping this does not fault: it produces a
  // silent, dead block whose D-PHY simply never locks.
  // ==========================================================================
  IOMUXC_GPR62 |= GPR62_DSI_LOCK_RESET_N;

  // ==========================================================================
  // PHASE 4 -- the peripheral itself: host core, D-PHY, DPI video mode.
  // BOARD_InitDisplayInterface() step "5. Configures peripheral"
  // (= BOARD_SetMipiDsiConfig()).
  // ==========================================================================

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
  // The two of those the SDK varies PER PANEL -- numLanes and autoInsertEoTp --
  // are read from panel_config.h (PANEL_DSI_LANES / PANEL_DSI_AUTO_EOTP); the
  // rest are DSI_GetDefaultConfig() values the SDK uses for every panel on this
  // board, so they stay literals here.
  const uint32_t cfg_num_lanes = DSI_LANES - 1u;
  DSI_HOST_CFG_NUM_LANES             = cfg_num_lanes;
  DSI_HOST_CFG_NONCONTINUOUS_CLK     = 0u;
  DSI_HOST_CFG_AUTOINSERT_EOTP       = PANEL_DSI_AUTO_EOTP ? 1u : 0u;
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
  // 24 bits per output pixel spread over the lanes, then the SDK's 9/8 headroom
  // ("to ensure it is fast enough").  Both inputs are panel facts, so the result
  // is too: 1-lane 27,937,500 Hz -> 754,312,500 Hz; 2-lane 58,666,666 Hz ->
  // 791,999,991 Hz.
  // (desired_bit_clk_hz / actual_bit_clk_hz keep the SDK's own variable names,
  // re-spelled in this file's snake_case -- see mipiDsiDphyBitClkFreq_Hz in
  // BOARD_SetMipiDsiConfig() and DSI_InitDphy()'s return value.)
  const uint32_t desired_bit_clk_hz =
      ((DSI_DPI_PIXEL_CLK_HZ * (24u / DSI_LANES)) / 8u) * 9u;

  uint32_t cn = 0u, cm = 0u, co = 0u;
  const uint32_t actual_bit_clk_hz =
      dphyGetPllDivider(&cn, &cm, &co, DSI_DPHY_REF_CLK_HZ, desired_bit_clk_hz);
  // "If could not find dividers for the output PLL frequency" the SDK returns 0
  // and the caller is left with an unusable PHY; here that is a hard failure.
  if (actual_bit_clk_hz == 0u) return false;

  const uint32_t dphy_cn = dphyEncodePllCn(cn) & DSI_DPHY_CN_MASK;
  const uint32_t dphy_cm = dphyEncodePllCm(cm) & DSI_DPHY_CM_MASK;
  const uint32_t dphy_co = co & DSI_DPHY_CO_MASK;
  DSI_DPHY_CN = dphy_cn;
  DSI_DPHY_CM = dphy_cm;
  DSI_DPHY_CO = dphy_co;

  // HS timing, derived against the DESIRED bit clock (the SDK calls
  // DSI_GetDphyDefaultConfig() before the PLL search -- see HW-to-confirm #2)
  // and the TxClkEsc the clock group above produces.
  const DphyTiming t = dphyDefaultTiming(desired_bit_clk_hz, DSI_TX_ESC_CLK_HZ);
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
  const uint32_t dpi_video_mode   = PANEL_DSI_VIDEO_MODE & DSI_DPI_VIDEO_MODE_MASK;
  const uint32_t dpi_vactive      = PANEL_HEIGHT & DSI_DPI_VACTIVE_MASK;

  uint32_t dpi_hfp = 0u, dpi_hbp = 0u, dpi_hsa = 0u;
  // An early `return false` here (or at the divider search above) leaves the
  // BYTE/DPI domains still asserted -- i.e. the DSI stays inert rather than
  // half-configured and streaming.  That is the safe direction to fail in.
  if (!dpiBlankingBytes(PANEL_HFP, DSI_HFP_OVERHEAD_BYTE, actual_bit_clk_hz, &dpi_hfp) ||
      !dpiBlankingBytes(PANEL_HBP, DSI_HBP_OVERHEAD_BYTE, actual_bit_clk_hz, &dpi_hbp) ||
      !dpiBlankingBytes(PANEL_HSW, DSI_HSA_OVERHEAD_BYTE, actual_bit_clk_hz, &dpi_hsa)) {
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
  DSI_DPI_VBP                    = PANEL_VBP;
  DSI_DPI_VFP                    = PANEL_VFP;
  DSI_DPI_VACTIVE                = dpi_vactive;

  // ==========================================================================
  // PHASE 5 -- DEASSERT the byte and pixel(DPI) clock domains.
  // BOARD_InitDisplayInterface() step "6. Deassert BYTE and DBI reset".
  // The SECOND of the two deasserts straddling phase 4: these are the domains
  // that carry video data, released only now that the link (phase 4's D-PHY)
  // and the DPI video-mode config they will stream with are both in place.
  // ==========================================================================
  IOMUXC_GPR62 |= GPR62_DSI_DATA_RESET_N;

  // === Verify ===============================================================
  // DSI_OK = the plumbing landed AND the D-PHY locked AND PLL/TX are powered up
  // AND the host + DPI registers read back exactly the locals written above
  // (same single-source-of-truth rule as lcdifv2.cpp -- no second,
  // independently spelled-out expectation).  This deliberately mirrors what the
  // QEMU model calls "dsi_ready" (D-PHY locked, PD_TX 0, DPI resolution
  // non-zero, BYTE+DPI out of reset, DSI fed from LCDIFv2) and then goes
  // further.  dphy_locked is the load-bearing term: the LOCK poll above cannot
  // succeed unless phase 3 really released the APB/escape domains.
  const uint32_t gpr62_after = IOMUXC_GPR62;
  return dphy_locked &&
         // plumbing: all four soft resets released, and the read-modify-writes
         // preserved every other GPR62 bit (the POR trim defaults in [13:0]).
         ((gpr62_after & GPR62_DSI_ALL_RESET_N) == GPR62_DSI_ALL_RESET_N) &&
         ((gpr62_after & ~GPR62_DSI_ALL_RESET_N) ==
          (gpr62_before & ~GPR62_DSI_ALL_RESET_N)) &&
         ((VIDEO_MUX_VID_MUX_CTRL & VIDEO_MUX_VID_MUX_CTRL_MIPI_DSI_SEL) != 0u) &&
         // The PGMC_BPC4 MIPI power-on is WRITTEN in phase 1 but is NOT verified
         // by read-back: PSW_ON_SOFT/ISO_OFF_SOFT are WRITE-ONLY self-clearing
         // trigger bits (RM 20.6.1.4's diagram shows the SOFT fields only in the
         // W row), so BPC_POWER_CTRL always reads 0 on silicon.  Reading them
         // back was a false check that only passed against QEMU's old plain-RW
         // PGMC model (HW-found Task 14; the model now drops them too).
         // dphy_locked above already proves the MIPI domain is powered -- a PLL
         // cannot lock in an unpowered/isolated domain.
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

namespace {

// The last dsiWrite()'s outcome + the host status behind it.  See the
// "dsiWrite() FAILURE REPORTING" block in mipi_dsi.h for why one bool is not
// enough.  Zero-initialised, so a caller that asks before the first write gets
// DSI_WRITE_OK with an all-zero snapshot rather than garbage.
DsiWriteStatus g_last_write{};

// Record WHY a dsiWrite() is about to return false, snapshotting the host's
// status registers at the failure point.  Always returns false, so the failure
// sites read `return dsiWriteFail(...)` and stay one line each.
//
// `pkt_status` is passed in rather than read here because the two late failure
// sites decide on a sample they already took -- PKT_STATUS is live, and a
// second read would describe a different machine state than the one that
// failed (the whole reason the snapshot exists).
//
// The extra reads below happen ONLY on the failure path, so the success path
// is untouched: no register access is added to a working transfer.  That
// matters for DSI_HOST_RX_ERROR_STATUS in particular -- the SDK treats it as a
// sticky error latch it consumes while polling, so reading it is not
// guaranteed side-effect-free, and this driver is finished with the transfer
// by the time it gets here.
bool dsiWriteFail(DsiWriteError error, uint32_t pkt_status) {
  g_last_write.error           = error;
  g_last_write.pkt_status      = pkt_status;
  g_last_write.rx_error_status = DSI_HOST_RX_ERROR_STATUS;
  g_last_write.fifo_wr_level   = DSI_APB_PKT_FIFO_WR_LEVEL;
  g_last_write.fifo_rd_level   = DSI_APB_PKT_FIFO_RD_LEVEL;
  // Did the D-PHY PLL stay locked?  mipiDsiBegin() proved it locked ONCE; a
  // link that dies mid-init drops this bit, and nothing else in the failure
  // taxonomy would distinguish that from a packet-level fault.
  g_last_write.dphy_lock       = DSI_DPHY_LOCK;
  return false;
}

}  // namespace

const DsiWriteStatus &dsiLastWriteStatus() { return g_last_write; }

const char *dsiWriteErrorName(DsiWriteError error) {
  switch (error) {
    case DSI_WRITE_OK:                return "OK";
    case DSI_WRITE_ERR_LEN:           return "LEN";
    case DSI_WRITE_ERR_NULL_PAYLOAD:  return "NULL_PAYLOAD";
    case DSI_WRITE_ERR_VC:            return "VC";
    case DSI_WRITE_ERR_BUSY_ON_ENTRY: return "BUSY_ON_ENTRY";
    case DSI_WRITE_ERR_NEVER_STARTED: return "NEVER_STARTED";
    case DSI_WRITE_ERR_NEVER_IDLE:    return "NEVER_IDLE";
    case DSI_WRITE_ERR_TX_FIFO:       return "TX_FIFO";
  }
  // Not reachable through the enum, but a corrupted/extended value must still
  // print something rather than index off the end of a table.
  return "UNKNOWN";
}

bool dsiWrite(uint8_t virtualChannel, uint8_t dataType,
              const uint8_t *payload, uint32_t len) {
  // Reset the failure record for THIS call.  Everything below either overwrites
  // it via dsiWriteFail() or leaves DSI_WRITE_OK standing at the successful
  // return.  The request itself (type + length) is recorded up front so a log
  // line can name the packet that failed without the caller re-deriving it.
  g_last_write = DsiWriteStatus{};
  g_last_write.data_type = dataType;
  g_last_write.len       = len;

  if (len > DSI_TX_MAX_PAYLOAD_BYTE) {   // FSL_DSI_TX_MAX_PAYLOAD_BYTE
    return dsiWriteFail(DSI_WRITE_ERR_LEN, DSI_APB_PKT_STATUS);
  }
  if (len != 0u && payload == nullptr) {
    return dsiWriteFail(DSI_WRITE_ERR_NULL_PAYLOAD, DSI_APB_PKT_STATUS);
  }
  // PKT_CONTROL[17:16] is documented "Reserved" for THIS part (RM 49.7.3.3.4);
  // the virtual-channel encoding in that field comes from NXP's LEGACY flat
  // mipi_dsi driver, not from this SoC's register definition.  vc = 0 (the only
  // value this library ever uses, and what the SDK's own dsiDevice for every
  // evkbmimxrt1170 panel sets) writes zeroes there either way, so it is
  // harmless -- but anything else would be writing a reserved field on a
  // guess, so reject it rather than pretend to support it.
  if (virtualChannel != 0u) {
    return dsiWriteFail(DSI_WRITE_ERR_VC, DSI_APB_PKT_STATUS);
  }

  // Wait for the APB state machine to go idle before touching PKT_CONTROL --
  // DSI_TransferBlocking()'s first step, but BOUNDED.
  uint32_t spins = 0u;
  while ((DSI_APB_PKT_STATUS & DSI_APB_PKT_STATUS_NOT_IDLE) != 0u &&
         ++spins < APB_IDLE_SPIN_CAP) {
    // spin until idle or the cap trips
  }
  // Recorded whether or not this succeeds: a NON-ZERO entry spin count on an
  // otherwise-successful write means the PREVIOUS packet was still draining,
  // which is the early warning that precedes a BUSY_ON_ENTRY failure.
  g_last_write.entry_spins = spins;
  if ((DSI_APB_PKT_STATUS & DSI_APB_PKT_STATUS_NOT_IDLE) != 0u) {
    // The block never went idle after the PREVIOUS packet.  The fault is one
    // packet UPSTREAM of the one being reported -- see mipi_dsi.h.
    return dsiWriteFail(DSI_WRITE_ERR_BUSY_ON_ENTRY, DSI_APB_PKT_STATUS);
  }

  uint32_t word_count;   // SDK spelling: wordCount in DSI_PrepareApbTransfer()
  if (len <= 2u) {
    // SHORT packet -- DSI_PrepareApbTransfer(): the (up to) two data bytes ARE
    // the word-count field, (data1 << 8) | data0, and NOTHING is written to
    // TX_PAYLOAD.  This is byte-for-byte the sequence the Task-9 probe
    // (dsiApbShortWrite) proved against the QEMU model.
    word_count = 0u;
    if (len >= 1u) word_count = payload[0];
    if (len == 2u) word_count |= ((uint32_t)payload[1] << 8);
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
    word_count = len;
  }

  // DSI_SetApbPacketControl(): word count | virtual channel | data type.  No HS
  // flag and no BTA -- v1 is LP TX-only (see mipi_dsi.h).  The VC term is kept
  // (rather than dropped) so the write matches the SDK's composition
  // byte-for-byte; with virtualChannel forced to 0 above it contributes zero to
  // the reserved [17:16] field.
  DSI_APB_PKT_CONTROL = DSI_APB_PKT_CONTROL_WORD_COUNT(word_count) |
                        DSI_APB_PKT_CONTROL_VC(virtualChannel) |
                        DSI_APB_PKT_CONTROL_HEADER_TYPE(dataType);

  // DSI_SendApbPacket(): commit it.
  DSI_APB_SEND_PACKET = DSI_APB_SEND_PACKET_TX_SEND;

  // "Make sure the transfer is started" -- DSI_TransferBlocking()
  // (fsl_mipi_dsi.c ~1090-1099) spins until the group-1 APB-not-idle interrupt
  // status ASSERTS before it starts polling for completion.  Without this step,
  // on silicon the very first completion poll below can legitimately read
  // "idle" simply because the state machine has not started yet, and dsiWrite()
  // would report success for a packet that never went out -- which would
  // silently corrupt the bridge-init sequencing that depends on it.  BOUNDED,
  // like every other poll here.  Both status registers are read, group 2 first
  // then group 1, exactly as DSI_GetAndClearInterruptStatus() does -- the SDK's
  // name says the plain read is what clears them (the RM lists both as "R"
  // without spelling the side effect out), so reading both is what keeps a
  // latched status from leaking into the next transfer.
  spins = 0u;
  bool started = false;
  while (++spins < APB_IDLE_SPIN_CAP) {
    // Both statuses are recorded from the reads this loop ALREADY performs.
    // They must not be re-read for the log: these registers are read-to-clear
    // (DSI_GetAndClearInterruptStatus() is a plain read), so an extra read at
    // the failure site would consume a latched bit and could report a state
    // the loop never saw.
    g_last_write.irq_status2 = DSI_APB_IRQ_STATUS2;
    const uint32_t irq_g1 = DSI_APB_IRQ_STATUS;
    g_last_write.irq_status = irq_g1;
    if ((irq_g1 & DSI_INT_GROUP1_APB_NOT_IDLE) != 0u) {
      started = true;
      break;
    }
  }
  g_last_write.start_spins = spins;
  if (!started) {
    // SEND_PACKET was written and the block never left idle.  It accepted the
    // command and did nothing -- a clock/reset-domain question, not a
    // packet-content one.
    return dsiWriteFail(DSI_WRITE_ERR_NEVER_STARTED, DSI_APB_PKT_STATUS);
  }

  // Wait for the transfer to finish -- BOUNDED.  DSI_TransferBlocking() polls
  // the same PKT_STATUS NOT_IDLE bit (and separately watches RX_ERROR_STATUS
  // for HS-TX/LP-RX/BTA timeouts, which are disabled here: CFG_*_TO_COUNT are
  // all 0, so they can never fire).
  spins = 0u;
  while ((DSI_APB_PKT_STATUS & DSI_APB_PKT_STATUS_NOT_IDLE) != 0u &&
         ++spins < APB_IDLE_SPIN_CAP) {
    // spin until idle or the cap trips
  }
  // One read, then every decision off that single sample (the register is
  // live; re-reading it per test could mix two different states).
  const uint32_t pkt_status = DSI_APB_PKT_STATUS;
  g_last_write.idle_spins = spins;
  g_last_write.pkt_status = pkt_status;
  if ((pkt_status & DSI_APB_PKT_STATUS_NOT_IDLE) != 0u) {
    // The transfer STARTED and never finished: the link, or the byte clock
    // feeding it -- distinct from NEVER_STARTED above, which is the block not
    // moving at all.
    return dsiWriteFail(DSI_WRITE_ERR_NEVER_IDLE, pkt_status);
  }
  // TX FIFO over/underflow: the packet went out malformed (or not at all).
  // fsl_mipi_dsi.h kDSI_ApbTxOverflow / kDSI_ApbTxUnderflow, PKT_STATUS bits
  // 3 and 4 (RM 49.7.3.5.4: "[3] - Tx FIFO overflow", "[4] - Tx FIFO
  // underflow").  The SDK's blocking path never checks these; a gate
  // that silently ignores a corrupted bridge-init packet is exactly the kind of
  // false green Task 12 must not inherit.
  if ((pkt_status & (DSI_APB_PKT_STATUS_TX_OVERFLOW |
                     DSI_APB_PKT_STATUS_TX_UNDERFLOW)) != 0u) {
    return dsiWriteFail(DSI_WRITE_ERR_TX_FIFO, pkt_status);
  }
  // g_last_write.error is still DSI_WRITE_OK from the reset at entry, and the
  // spin counters recorded along the way stay valid: a successful write that
  // needed most of its spin budget is the signal that the NEXT one is about to
  // fail, and this is the only place that is visible.
  return true;
}

#endif
