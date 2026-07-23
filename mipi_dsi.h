/* mipi_dsi.h - MIPI-DSI host bring-up (D-PHY + DPI video mode + APB packet TX)
 *              (Raspberry Pi 7" MIPI-DSI display, i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * mipiDsiBegin() brings up the MIPI-DSI host that sits between the LCDIFv2
 * (Task 8) and the TC358762 bridge (Task 12): the MIPI-DSI clock GROUP divider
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
 *     coding, D-PHY bit-clock sizing rule, the MIPI clock-group divider):
 *       mcuxsdk-examples _boards/evkbmimxrt1170/display_support.c
 *       BOARD_SetMipiDsiConfig() / BOARD_InitMipiDsiClock(), DEMO_PANEL_RASPI_7INCH
 *   - clock-group register write:  fsl_clock.c CLOCK_SetGroupConfig() +
 *     fsl_clock.h clock_group_config_t / kCLOCK_Group_MipiDsi
 *   - D-PHY PLL structure/limits + PD semantics:  i.MX RT1170 RM rev.5 ch.49
 *     (49.3.5.2 "DPHY PLL", 49.7.4.2 PD_TX, 49.7.4.9 PD_PLL)
 *
 * QEMU vs HW -- what DSI_OK does and does NOT prove.  The Task-9 QEMU model
 * (qemu2/hw/display/imxrt_mipi_dsi.c) reports D-PHY LOCK set the instant PD_PLL
 * is cleared, treats every DPI/D-PHY/host register as plain RW storage, and
 * completes APB packets instantly.  So DSI_OK proves the bring-up SEQUENCE is
 * well-formed and correctly ORDERED (clock group -> host config -> D-PHY
 * dividers/timing -> PLL up -> lock -> PHY up -> DPI config, every register
 * reading back what we wrote) and that the packet path is driven exactly as the
 * NXP driver drives it.  It proves NOTHING about whether the D-PHY actually
 * locks, at what bit rate, or whether the escape/reference clocks are legal --
 * those are silicon-only and land at Task 14.  See the "HW-TO-CONFIRM" block at
 * the top of mipi_dsi.cpp for the ranked list of what to check first.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// mipiDsiBegin() - bring up the MIPI-DSI host for the RPi 7" panel: MIPI-DSI
// clock-group divider, host core config (1 lane), D-PHY PLL + HS timing +
// power-up with a BOUNDED lock poll, then the DPI video-mode config.  Takes no
// arguments: the panel geometry, lane count and clock plan are fixed v1
// constants (see the .cpp) sourced from the same design spec that Task 6/8
// used.  Returns true iff the D-PHY reported LOCK within the spin cap, the PLL
// and TX are powered up (PD_PLL/PD_TX read back 0) and every host/DPI register
// read back the value written.  Must be called after displayClockInit() (it
// relies on ROOT71/ROOT72 and LPCG131) and after lcdifv2Begin() (the DPI input).
bool mipiDsiBegin();

// dsiWrite() - send one DSI packet through the DSI_APB packet interface.
//   len <= 2  -> SHORT packet: the (up to) two payload bytes ride in
//                PKT_CONTROL's WORD_COUNT field as data0 | (data1 << 8); no
//                TX_PAYLOAD write happens.
//   len >  2  -> LONG packet: the payload is pushed into the TX_PAYLOAD FIFO
//                (4 bytes per 32-bit word, little-endian) and WORD_COUNT is the
//                payload byte count.
// In both cases the data type goes to PKT_CONTROL[23:18] and the virtual
// channel to [17:16], then SEND_PACKET commits it and completion is polled
// BOUNDED.  Returns false if len exceeds the 256-byte TX FIFO or if the packet
// did not go idle within the spin cap.  Transfers are TX-only: no BTA, no
// read-back, no HS flag (v1 configures the bridge in LP escape mode, matching
// how the NXP RPi panel driver's MIPI_DSI_GenericWrite() path leaves
// dsi_transfer_t::flags clear).
bool dsiWrite(uint8_t virtualChannel, uint8_t dataType,
              const uint8_t *payload, uint32_t len);

#else
#error "mipi_dsi targets the i.MX RT1176 (__IMXRT1176__)"
#endif
