/* tc358762.cpp - Toshiba TC358762 MIPI-DSI -> DPI bridge init
 *                (Raspberry Pi 7" MIPI-DSI Touch Display v1.1, i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * See tc358762.h for the full fact-source attribution, for the QEMU-vs-HW
 * split, and for the ranked HW-TO-CONFIRM list.  In short: every ADDRESS,
 * every DATA word, the ORDER and both DELAYS below are transcribed from
 *   mcuxsdk components/video/display/rpi/fsl_rpi.c -- RPI_Init(), s_rpiCmds
 *   (Copyright 2024 NXP, SPDX-License-Identifier: BSD-3-Clause)
 * which is the vendor's own bring-up for this panel on this board.  The code
 * is ours; the numbers are hardware facts reproduced with attribution.
 */
#include "tc358762.h"
#if defined(__IMXRT1176__)
#include "mipi_dsi.h"

namespace {

// DSI data type for a generic long write -- the TC358762's only register-write
// channel.  fsl_mipi_dsi.h kDSI_TxDataGenLongWr; selected by
// MIPI_DSI_GenericWrite() for any payload longer than two bytes, which every
// write below is (2 address + 4 data).
constexpr uint8_t DT_GENERIC_LONG_WRITE = 0x29;

// One 16-bit register address + 32-bit data, both little-endian on the wire.
constexpr uint32_t PAYLOAD_BYTES = 6;

struct BridgeWrite {
  uint16_t addr;      // TC358762 register address
  uint32_t data;      // 32-bit register value
  uint16_t delay_ms;  // settling delay AFTER this write (0 = none)
};

// ===========================================================================
// THE INIT SEQUENCE -- fsl_rpi.c s_rpiCmds[11][6], decoded.
// ===========================================================================
// NXP stores this as raw six-byte packets; the same eleven writes are spelled
// out here as (address, data) so the facts are legible.  Decoding rule:
// {a0,a1,d0,d1,d2,d3} -> addr = a0 | a1<<8, data = d0 | d1<<8 | d2<<16 | d3<<24.
//
//   s_rpiCmds[ 0] = {0x10,0x02, 0x03,0x00,0x00,0x00} -> 0x0210 = 0x00000003
//   s_rpiCmds[ 1] = {0x64,0x01, 0x05,0x00,0x00,0x00} -> 0x0164 = 0x00000005
//   s_rpiCmds[ 2] = {0x68,0x01, 0x05,0x00,0x00,0x00} -> 0x0168 = 0x00000005
//   s_rpiCmds[ 3] = {0x44,0x01, 0x00,0x00,0x00,0x00} -> 0x0144 = 0x00000000
//   s_rpiCmds[ 4] = {0x48,0x01, 0x00,0x00,0x00,0x00} -> 0x0148 = 0x00000000
//   s_rpiCmds[ 5] = {0x14,0x01, 0x03,0x00,0x00,0x00} -> 0x0114 = 0x00000003
//   s_rpiCmds[ 6] = {0x50,0x04, 0x00,0x00,0x00,0x00} -> 0x0450 = 0x00000000
//   s_rpiCmds[ 7] = {0x20,0x04, 0x50,0x01,0x10,0x00} -> 0x0420 = 0x00100150
//   s_rpiCmds[ 8] = {0x64,0x04, 0x0f,0x04,0x00,0x00} -> 0x0464 = 0x0000040F
//   s_rpiCmds[ 9] = {0x04,0x01, 0x01,0x00,0x00,0x00} -> 0x0104 = 0x00000001
//   s_rpiCmds[10] = {0x04,0x02, 0x01,0x00,0x00,0x00} -> 0x0204 = 0x00000001
//
// Delays: RPI_Init() waits 100 ms after indices 8 and 10 -- i.e. after SYSCTRL
// and after the final DSI_STARTDSI -- and nowhere else.  Both are reproduced.
//
// Register names are the RPi/Linux-derived map recorded in spec Amendment 1
// (NXP's table is unnamed).  Amendment 1 names 0x0104/0x0114/0x0164/0x0204/
// 0x0210/0x0420/0x0450/0x0464 directly; 0x0168/0x0144/0x0148 are named by the
// D0S/D1S lane symmetry of their siblings and are the least certain labels
// here -- LABELS ONLY, nothing depends on them.
//
// ORDER is NXP's, unchanged: DSI lane enable, then the PPI (D-PHY receive)
// layer, then the video/system path, then the two start bits last.  It matches
// spec Amendment 1's canonical sequence write-for-write.  NOT trimmed to the
// QEMU model's three-write minimum and NOT padded to satisfy it.
constexpr BridgeWrite INIT_SEQUENCE[] = {
  // --- DSI + PPI receive layer (region 0x0100-0x02FF) ---------------------
  {0x0210, 0x00000003,   0},  // DSI_LANEENABLE       clock lane + data lane 0
  {0x0164, 0x00000005,   0},  // PPI_D0S_CLRSIPOCOUNT lane 0 SIPO clear count
  {0x0168, 0x00000005,   0},  // PPI_D1S_CLRSIPOCOUNT lane 1 SIPO clear count
  {0x0144, 0x00000000,   0},  // PPI_D0S_ATMR         lane 0 analogue timer
  {0x0148, 0x00000000,   0},  // PPI_D1S_ATMR         lane 1 analogue timer
  {0x0114, 0x00000003,   0},  // PPI_LPTXTIMECNT      LP-TX time count
  // --- video / system path (region 0x0400-0x04FF) -------------------------
  {0x0450, 0x00000000,   0},  // SPICMR               SPI command register
  {0x0420, 0x00100150,   0},  // LCDCTRL              DPI output control
  {0x0464, 0x0000040F, 100},  // SYSCTRL              system control  + 100 ms
  // --- start the receive layer, then the DSI link -------------------------
  {0x0104, 0x00000001,   0},  // PPI_STARTPPI         start the PPI
  {0x0204, 0x00000001, 100},  // DSI_STARTDSI         start DSI      + 100 ms
};

constexpr uint32_t INIT_SEQUENCE_LEN =
    sizeof(INIT_SEQUENCE) / sizeof(INIT_SEQUENCE[0]);
static_assert(INIT_SEQUENCE_LEN == 11,
              "the transcribed fsl_rpi.c sequence is eleven writes");

}  // namespace

bool tc358762Init() {
  for (uint32_t i = 0; i < INIT_SEQUENCE_LEN; i++) {
    const BridgeWrite &w = INIT_SEQUENCE[i];
    const uint8_t payload[PAYLOAD_BYTES] = {
        (uint8_t)(w.addr & 0xFF),        (uint8_t)(w.addr >> 8),
        (uint8_t)(w.data & 0xFF),        (uint8_t)((w.data >> 8) & 0xFF),
        (uint8_t)((w.data >> 16) & 0xFF), (uint8_t)((w.data >> 24) & 0xFF),
    };
    // Bail on the FIRST failure: the sequence is order-dependent, so pushing
    // later writes after a dropped one would configure the bridge from a state
    // the source never describes.
    if (!dsiWrite(0, DT_GENERIC_LONG_WRITE, payload, PAYLOAD_BYTES)) {
      return false;
    }
    if (w.delay_ms) delay(w.delay_ms);
  }
  return true;
}

#endif
