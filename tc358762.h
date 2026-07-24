/* tc358762.h - Toshiba TC358762 MIPI-DSI -> DPI bridge init
 *              (Raspberry Pi 7" MIPI-DSI Touch Display v1.1, i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * The TC358762 is the bridge chip on the RPi display board: it receives the
 * DSI video stream this SoC's MIPI-DSI host emits (Task 10) and drives the
 * panel's parallel DPI input.  It has NO registers in the SoC address map --
 * it is configured entirely in-band, by DSI GENERIC LONG WRITE packets
 * (data type 0x29) whose payload is a 16-bit little-endian register address
 * followed by 32-bit little-endian register data:
 *
 *     payload = { addr_lo, addr_hi, data0, data1, data2, data3 }
 *
 * tc358762Init() sends that sequence over dsiWrite() (mipi_dsi.h) and is the
 * last stage of DisplayClass::begin().
 *
 * Fact-source (TRANSCRIBED, NOT invented -- the table itself is in the .cpp
 * with a per-write citation):
 *   - the init register-write sequence, its data values, its ORDER and its two
 *     100 ms delays:
 *       ~/Development/mcuxsdk-ws/mcuxsdk/components/video/display/rpi/fsl_rpi.c
 *       RPI_Init() / the s_rpiCmds[11][6] table          (Copyright 2024 NXP,
 *       SPDX-License-Identifier: BSD-3-Clause -- permissive, values reproduced
 *       with attribution; the code below is our own)
 *     That driver is the vendor's own bring-up for THIS panel on THIS board:
 *       ~/Development/mcuxsdk-examples/_boards/evkbmimxrt1170/display_support.c
 *       DEMO_PANEL_RASPI_7INCH -> rpi_ops / RPI_Init(&rpiHandle, &displayConfig)
 *     which is also the file every other value in this library is transcribed
 *     from (modeline, lane count, clock plan).  Same board, same panel, same
 *     source -- so the bridge sequence cannot drift from the timing it feeds.
 *   - the packet form (generic long write == 0x29):
 *       mcuxsdk components/video/display/mipi_dsi_cmd/fsl_mipi_dsi_cmd.c
 *       MIPI_DSI_GenericWrite() (txDataSize 6 > 2 -> kDSI_TxDataGenLongWr)
 *       + drivers/mipi_dsi_split/fsl_mipi_dsi.h  kDSI_TxDataGenLongWr = 0x29U
 *   - register NAMES only (NXP's table is unnamed raw bytes): the RPi/Linux-
 *     derived TC358762 map recorded in this project's spec Amendment 1
 *     (evkb/docs/superpowers/specs/2026-07-23-rt1176-rpi-display-design.md
 *     sec "Amendment 1").  Names are comments; nothing depends on them.  No
 *     GPL source was consulted -- the values come from the BSD-3-Clause driver
 *     above, and the names from our own spec.
 *
 * Two published TC358762 register maps exist and they disagree (spec Amendment
 * 1).  This driver follows the RPi/Linux-derived one, because that is the map
 * NXP's own transcribed byte table lands in.
 *
 * QEMU vs HW -- what TC358762_OK does and does NOT prove.  The QEMU bridge
 * (qemu2/hw/display/imxrt_tc358762.c) has no register model at all: it decodes
 * generic long writes and checks a deliberately REGION-based "required-init
 * contract" -- >=1 write in 0x0100-0x02FF, >=1 in 0x0400-0x04FF, the former
 * first, and >=1 further write after (see the contract block in qemu2
 * include/hw/display/imxrt_tc358762.h).  The sequence below satisfies it with
 * margin (lane-seq 1, video-seq 7, four post-video writes) but was NOT trimmed
 * to that minimum nor padded to reach it -- it is NXP's sequence verbatim, all
 * eleven writes.  So TC358762_OK proves the bring-up is well-formed, correctly
 * ORDERED, and that all eleven packets made it through the DSI host's APB
 * packet path.  It proves NOTHING about the register ADDRESSES or their DATA:
 * QEMU never interprets either.  Silicon is the only oracle for those.
 *
 * HW-TO-CONFIRM at Task 14 (every value here, ranked):
 *   1. LCDCTRL 0x0420 = 0x00100150 and SYSCTRL 0x0464 = 0x0000040F -- the two
 *      composite video-path words.  If the panel is dark or mistimed with
 *      every other stage green, suspect these first.
 *   2. DSI_LANEENABLE 0x0210 = 0x00000003 (clock lane + one data lane) must
 *      agree with mipi_dsi.cpp's DSI_LANES == 1.  Both come from the same NXP
 *      board file, but this is the one cross-file coupling worth re-checking.
 *   3. the PPI D-PHY numbers (0x0164/0x0168 = 5, 0x0144/0x0148 = 0,
 *      0x0114 = 3) -- lane-timing counts, sized by NXP for its own D-PHY bit
 *      rate; ours is derived independently in mipi_dsi.cpp.
 *   4. the two 100 ms settling delays (after SYSCTRL, after DSI_STARTDSI) --
 *      NXP's, and unverifiable without a panel.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// tc358762Init() - configure the TC358762 bridge by sending its eleven-write
// init sequence as DSI generic long writes.  Must be called AFTER
// mipiDsiBegin(): the DSI link is the only channel this chip has.
//
// Returns false as soon as any dsiWrite() fails, leaving the bridge in
// whatever state the last successful write left it in (this library's
// convention -- same as attinyBegin()/lcdifv2Begin(); no rollback, because a
// half-configured bridge cannot be un-configured except by powering the panel
// down again).  Returns true only once all eleven writes have been accepted by
// the DSI host.  Bounded by construction: a fixed-length table, no polling,
// and the only waits are the two fixed delays the source specifies.
//
// Note "accepted by the DSI host" is the strongest claim available from this
// side of the link -- v1 sends TX-only packets with no BTA, so the bridge
// never acknowledges anything.  A panel that stays dark with TC358762_OK green
// is exactly the Task-14 case the HW-TO-CONFIRM list above exists for.
bool tc358762Init();

#else
#error "tc358762 targets the i.MX RT1176 (__IMXRT1176__)"
#endif
