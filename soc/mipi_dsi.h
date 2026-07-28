/* soc/mipi_dsi.h - MIPI-DSI host bring-up (D-PHY + DPI video mode + APB packet
 *                  TX) on the i.MX RT1176.  Panel-INDEPENDENT: the modeline,
 *                  lane count, video mode and EoTp setting all come from the
 *                  selected panel's panel_config.h.
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * mipiDsiBegin() brings up the MIPI-DSI host that sits between the LCDIFv2
 * (Task 8) and the panel (Task 12 -- the RPi 7"'s TC358762 bridge, or whatever
 * the selected panel's driver is): the SoC-level display-interface
 * plumbing that block is inert without (video mux, MIPI power domain, and the
 * four IOMUXC_GPR62 clock-domain soft resets), the MIPI-DSI clock GROUP divider
 * (TxClkEsc), the host core config (lane count / EoTp / timeouts), the D-PHY
 * (PLL dividers + HS timing + power-up + bounded lock poll), and the DPI
 * video-mode interface (resolution, 24-bit pixel format, non-burst-with-sync-
 * pulse video mode, H/V blanking).  dsiWrite() sends one DSI packet over the
 * DSI_APB packet interface -- the path Task 12's tc358762Init() configures the
 * bridge through.
 *
 * Fact-source (transcribed, NOT invented -- per-value citations in the .cpp):
 *   - host/D-PHY/DPI bring-up sequence, the D-PHY PLL divider search, the
 *     D-PHY HS-timing derivation and the APB packet TX path:
 *       mcuxsdk drivers/mipi_dsi_split/fsl_mipi_dsi.{c,h}
 *       DSI_Init() / DSI_InitDphy() / DSI_GetDphyDefaultConfig() /
 *       DSI_DphyGetPllDivider() / DSI_EncodeDphyPllCn() / DSI_EncodeDphyPllCm() /
 *       DSI_SetDpiConfig() / DSI_SetApbPacketControl() /
 *       DSI_WriteApbTxPayloadExt() / DSI_SendApbPacket() / DSI_TransferBlocking()
 *     (the *split* driver: it matches this device's four separate sub-blocks --
 *      DSI_HOST / DSI_DPI / DSI_APB / DSI_DPHY -- which is what imxrt1176.h and
 *      the QEMU model expose.  drivers/mipi_dsi targets a legacy flat type.)
 *   - the board-level values for THIS panel (lane count, video mode, colour
 *     coding, D-PHY bit-clock sizing rule, the MIPI clock-group divider, the
 *     modeline) AND the display-interface plumbing sequence + its ordering:
 *       mcuxsdk-examples _boards/evkbmimxrt1170/display_support.c
 *       BOARD_InitDisplayInterface() (lines 501-537) / BOARD_SetMipiDsiConfig() /
 *       BOARD_InitMipiDsiClock(), DEMO_PANEL_RASPI_7INCH
 *   - the plumbing registers themselves:  i.MX RT1170 RM rev.5
 *     12.4.5.58 (IOMUXC_GPR62 + its MIPI_DSI_*_SOFT_RESET_N fields),
 *     50.6.1.1/50.6.1.2 (VIDEO_MUX VID_MUX_CTRL[MIPI_DSI_SEL]),
 *     20.6.1.1/20.6.1.4 (PGMC_BPC4 BPC_POWER_CTRL PSW_ON_SOFT/ISO_OFF_SOFT)
 *   - clock-group register write:  fsl_clock.c CLOCK_SetGroupConfig() +
 *     fsl_clock.h clock_group_config_t / kCLOCK_Group_MipiDsi
 *   - D-PHY PLL structure/limits + PD semantics:  i.MX RT1170 RM rev.5 ch.49
 *     (49.3.5.2 "DPHY PLL", 49.7.4.2 PD_TX, 49.7.4.9 PD_PLL)
 *
 * QEMU vs HW -- what DSI_OK does and does NOT prove.  The QEMU model
 * (qemu2/hw/display/imxrt_mipi_dsi.c) treats every DPI/D-PHY/host register as
 * plain RW storage and completes APB packets instantly, BUT it does model the
 * one thing outside that register file that gates the block: D-PHY LOCK reads 0
 * unless IOMUXC_GPR62's PCLK+ESC soft resets are deasserted (and its internal
 * "dsi_ready" additionally needs BYTE+DPI out of reset and the video mux
 * pointed at LCDIFv2).  So DSI_OK proves the bring-up SEQUENCE is well-formed
 * and correctly ORDERED (plumbing/power/reset-assert -> clock group -> PCLK+ESC
 * deassert -> host config -> D-PHY dividers/timing -> PLL up -> lock -> PHY up
 * -> DPI config -> BYTE+DPI deassert, every register reading back what we
 * wrote), that the reset deassert really happened -- skip it and the bounded
 * LOCK poll times out and DSI_FAIL -- and that the packet path is driven
 * exactly as the NXP driver drives it.  It proves NOTHING about whether the
 * D-PHY actually locks on silicon, at what bit rate, whether the
 * escape/reference clocks are legal, or whether the PGMC power-domain handshake
 * completed -- those are silicon-only and land at Task 14.  See the
 * "HW-TO-CONFIRM" block at the top of mipi_dsi.cpp for the ranked list.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// mipiDsiBegin() - bring up the MIPI-DSI host for the SELECTED panel, INCLUDING
// the SoC-level display-interface plumbing that block is dead without.  Runs
// BOARD_InitDisplayInterface()'s sequence in NXP's order, in five phases:
//   1. VIDEO_MUX ungated (LPCG136) + VID_MUX_CTRL.SET = MIPI_DSI_SEL (DPI fed
//      from LCDIFv2, not the eLCDIF), PGMC_BPC4 MIPI power-on + isolation-off,
//      then ASSERT all four IOMUXC_GPR62 MIPI-DSI soft resets;
//   2. the MIPI-DSI clock-group divider (TxClkEsc);
//   3. DEASSERT the PCLK (APB) + ESC soft resets;
//   4. host core config (1 lane), D-PHY PLL + HS timing + power-up with a
//      BOUNDED lock poll, then the DPI video-mode config;
//   5. DEASSERT the BYTE + DPI soft resets.
// The two deassert points MUST straddle phase 4 -- RM 49.6's init procedure
// de-asserts "all remaining resets" only AFTER the controller and D-PHY are
// programmed, and the APB/escape domains are the ones that have to come out
// before that (the register file and the PLL live in them; RM 49.3.7).  All
// three GPR62 accesses are read-modify-write (the POR value carries D-PHY trim
// defaults in bits 13:0).
// Takes no arguments: the panel geometry, lane count, video mode and clock plan
// all come from the selected panel's panel_config.h -- the same header
// lcdifv2.cpp programs its timing from and display_clock.cpp derives ROOT70
// from, so the three cannot disagree about the panel.  The D-PHY bit rate is
// sized from PANEL_PIXEL_CLK_HZ and PANEL_DSI_LANES, so a second panel is a new
// config, not an edit to this file.
// Returns true iff the D-PHY reported LOCK within the spin cap, the PLL
// and TX are powered up (PD_PLL/PD_TX read back 0), the plumbing above reads
// back correct (all four resets released, no other GPR62 bit disturbed, DSI
// muxed from LCDIFv2, MIPI power domain on) and every host/DPI register read
// back the value written.  Must be called after displayClockInit() (it relies
// on ROOT70/ROOT71/ROOT72 and LPCG131) and after lcdifv2Begin() (the DPI input).
bool mipiDsiBegin();

// dsiWrite() - send one DSI packet through the DSI_APB packet interface.
//   len <= 2  -> SHORT packet: the (up to) two payload bytes ride in
//                PKT_CONTROL's WORD_COUNT field as data0 | (data1 << 8); no
//                TX_PAYLOAD write happens.
//   len >  2  -> LONG packet: the payload is pushed into the TX_PAYLOAD FIFO
//                (4 bytes per 32-bit word, little-endian) and WORD_COUNT is the
//                payload byte count.
// In both cases the data type goes to PKT_CONTROL[23:18], then SEND_PACKET
// commits it, the transfer START is awaited (group-1 APB-not-idle interrupt
// status) and completion is polled -- both BOUNDED.
//
// virtualChannel MUST be 0.  PKT_CONTROL[17:16] is documented "Reserved" on
// this SoC (RM 49.7.3.3.4); the virtual-channel encoding written there comes
// from NXP's legacy flat mipi_dsi driver, not from this part's register
// definition, so any non-zero channel is REJECTED rather than guessed at.
// Virtual channels other than 0 are unsupported on this SoC.
//
// Returns false if:
//   - len exceeds the 256-byte TX FIFO (FSL_DSI_TX_MAX_PAYLOAD_BYTE), or
//   - payload is nullptr while len != 0, or
//   - virtualChannel != 0 (see above), or
//   - the APB state machine was still busy when called, or the transfer never
//     STARTED, or it did not go idle again, within the spin caps, or
//   - PKT_STATUS reports a TX FIFO overflow/underflow after the send.
// Transfers are TX-only: no BTA, no read-back, no HS flag (v1 configures the
// bridge in LP escape mode, matching how the NXP RPi panel driver's
// MIPI_DSI_GenericWrite() path leaves dsi_transfer_t::flags clear).
bool dsiWrite(uint8_t virtualChannel, uint8_t dataType,
              const uint8_t *payload, uint32_t len);

// ===========================================================================
// dsiWrite() FAILURE REPORTING
// ===========================================================================
// WHY THIS EXISTS.  dsiWrite() answers with one bool, and its only callers --
// the panel drivers -- turn that bool straight into "the panel did not come
// up".  Seven distinct host-side faults collapse into that single bit, and on
// silicon each one points at a DIFFERENT subsystem:
//
//   BUSY_ON_ENTRY  the APB state machine never went idle after the PREVIOUS
//                  packet -- i.e. the fault is one packet upstream of the one
//                  that reported it.  Points at the link/D-PHY draining
//                  slower than the spin cap allows, not at this packet.
//   NEVER_STARTED  SEND_PACKET was written but the group-1 APB-not-idle status
//                  never asserted.  The block took the command and did
//                  nothing: a clock/reset-domain or escape-clock question.
//   NEVER_IDLE     the transfer started and never finished -- the far end of
//                  the link, or the byte clock feeding it.
//   FIFO           the TX FIFO over/underflowed: a payload-length or FIFO-fill
//                  timing fault, i.e. the packet went out malformed.
//   LEN/NULL/VC    caller bugs, caught before a single register is touched.
//
// Distinguishing those is not a nicety.  The RPi-7" bring-up lost two sessions
// to a driver whose entire failure vocabulary was `false`, and this library's
// convention since then (PXP.lastError(), used by Display::fillScreen()) is
// that any operation which can fail several ways must be able to SAY which.
// So this is a permanent part of the API, not gate scaffolding.
//
// The status snapshot is taken AT the failure point, before the driver
// unwinds, because every register in it is live: PKT_STATUS and the FIFO
// levels change as the block drains, and re-reading them from the caller would
// sample a different machine state than the one that failed.
enum DsiWriteError : uint8_t {
  DSI_WRITE_OK = 0,             // the last dsiWrite() succeeded
  DSI_WRITE_ERR_LEN,            // len > FSL_DSI_TX_MAX_PAYLOAD_BYTE (256)
  DSI_WRITE_ERR_NULL_PAYLOAD,   // payload == nullptr with len != 0
  DSI_WRITE_ERR_VC,             // virtualChannel != 0 (unsupported on this SoC)
  DSI_WRITE_ERR_BUSY_ON_ENTRY,  // APB not idle when called (previous packet)
  DSI_WRITE_ERR_NEVER_STARTED,  // SEND_PACKET written, APB-not-idle never set
  DSI_WRITE_ERR_NEVER_IDLE,     // started, never completed within the spin cap
  DSI_WRITE_ERR_TX_FIFO,        // PKT_STATUS TX FIFO over/underflow after send
};

// The host's state at the moment the write was decided.  Every field is a raw
// register value or a raw loop counter -- deliberately NOT pre-interpreted, so
// a bit this library has no name for yet still reaches the log.
struct DsiWriteStatus {
  DsiWriteError error;      // which of the seven (or DSI_WRITE_OK)
  uint8_t  data_type;       // the DSI data type this call was asked to send
  uint32_t len;             // the payload length it was asked to send
  uint32_t pkt_status;      // DSI_APB_PKT_STATUS -- the sample the decision used
  uint32_t irq_status;      // last DSI_APB_IRQ_STATUS  sample (group 1)
  uint32_t irq_status2;     // last DSI_APB_IRQ_STATUS2 sample (group 2)
  uint32_t rx_error_status; // DSI_HOST_RX_ERROR_STATUS (HS-TX/LP-RX/BTA timeouts)
  uint32_t fifo_wr_level;   // DSI_APB_PKT_FIFO_WR_LEVEL -- TX payload words queued
  uint32_t fifo_rd_level;   // DSI_APB_PKT_FIFO_RD_LEVEL
  uint32_t dphy_lock;       // DSI_DPHY_LOCK -- did the PLL stay locked?
  uint32_t entry_spins;     // spins burnt waiting for idle ON ENTRY
  uint32_t start_spins;     // spins burnt waiting for the transfer to START
  uint32_t idle_spins;      // spins burnt waiting for it to go idle again
};

// The status of the LAST dsiWrite() call, successful or not.  Valid from the
// first call onwards; before that it reads DSI_WRITE_OK with everything zero.
// Returns a reference to storage this file owns -- it is overwritten by the
// next dsiWrite(), so a caller that wants to report a failure must do so
// before sending anything else (which is exactly what the panel drivers'
// fail-fast, bail-on-first-refusal structure guarantees).
const DsiWriteStatus &dsiLastWriteStatus();

// Short, stable, log-safe name for a DsiWriteError ("BUSY_ON_ENTRY", ...).
// Never returns nullptr; an unknown value gives "UNKNOWN".
const char *dsiWriteErrorName(DsiWriteError error);

#else
#error "mipi_dsi targets the i.MX RT1176 (__IMXRT1176__)"
#endif
