/* hx8394.h - Himax HX8394 MIPI-DSI panel controller init
 *            (RK055HDMIPI4MA0 720x1280, i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * The HX8394 is the driver IC ON THE GLASS.  Unlike the RPi 7" board -- which
 * puts a TC358762 DSI->DPI bridge between the host and the panel -- this is a
 * NATIVE DSI panel: DSI packets reach the controller directly, so there is no
 * register address to decode.  The command opcode IS payload byte 0 of a DSI
 * write and that command's parameters follow it:
 *
 *     payload = { cmd, p0, p1, ... }
 *
 * hx8394Init() drives the panel's three out-of-band pins (panel_gpio.h) and
 * then sends the whole init sequence over dsiWrite() (mipi_dsi.h).  It is the
 * last stage of DisplayClass::begin().
 *
 * Fact-source (TRANSCRIBED, NOT invented -- the table itself is in the .cpp):
 *   - the init sequence, its ORDER, every register value, the SETMIPI lane
 *     encoding and all three delays:
 *       ~/Development/mcuxsdk-ws/mcuxsdk/components/video/display/hx8394/
 *       fsl_hx8394.c -- HX8394_Init(), the s_hx8394Cmds[21] table and the
 *       setmipi[7] builder             (Copyright 2021 NXP,
 *       SPDX-License-Identifier: BSD-3-Clause -- permissive, values reproduced
 *       with attribution; the code below is our own)
 *   - the packet-type rule (payload length -> DSI data type):
 *       mcuxsdk components/video/display/mipi_dsi_cmd/fsl_mipi_dsi_cmd.c
 *       MIPI_DSI_GenericWrite() (1 -> GenShortWrOneParam, 2 ->
 *       GenShortWrTwoParam, more -> GenLongWr) and MIPI_DSI_DCS_SetDisplayOn()
 *       / MIPI_DSI_DCS_EnterSleepMode() (both DcsShortWrNoParam)
 *       + drivers/mipi_dsi_split/fsl_mipi_dsi.h for the numeric data types
 * NO GPL source was consulted for this panel.  Unlike the RPi bridge, whose
 * register NAMES had to come from elsewhere, everything here is in NXP's own
 * BSD-3-Clause driver.
 *
 * THE THREE THINGS THAT ARE SILENT WHEN WRONG.  Each of these produces a
 * completely dark panel with no status bit anywhere saying why, which is why
 * each gets called out rather than left to the table:
 *
 *  1. THE 50 ms AFTER RESET RELEASE is the panel's own internal boot.  A
 *     SETEXTC sent inside that window is simply ignored -- and since the
 *     unlock is what makes every later command take effect, losing it loses
 *     the whole sequence.
 *
 *  2. SETEXTC (B9 FF 83 94) MUST BE FIRST.  The HX8394 discards every
 *     manufacturer command until this unlock arrives.  Nothing acknowledges
 *     it; the only evidence is the panel working.
 *
 *  3. SETMIPI'S LANE COUNT MUST MATCH THE HOST.  Parameter 0 is
 *     0x60 | (PANEL_DSI_LANES - 1) and the DSI host's CFG_NUM_LANES is
 *     (lanes - 1) -- the same number in the same encoding, from the same
 *     panel_config.h constant, so they cannot drift.  Telling the panel one
 *     lane count while the host drives another is undetectable on silicon.
 *
 * ORDER IS LOAD-BEARING inside the tuning table too.  0xBD is a page/bank
 * select, so the four 0xBD writes and the two 0xB1 writes are NOT redundant --
 * each 0xB1 lands on whichever page the preceding 0xBD selected.  Reordering
 * or de-duplicating the table silently mis-calibrates the panel.
 *
 * QEMU vs HW -- what PANEL_OK does and does NOT prove.  The QEMU model
 * (qemu2/hw/display/imxrt_hx8394.c) checks a four-part contract: SETEXTC is the
 * FIRST command, a SETMIPI arrives whose parameter-0 low bits equal the host's
 * CFG_NUM_LANES, DCS 0x11 precedes DCS 0x29, and DCS 0x29 arrived at all.  The
 * 21 tuning commands are COUNTED and never inspected -- they are gamma curves,
 * power rails and gate timing, values an emulator has no way to judge.  So
 * PANEL_OK proves the sequence is well-formed, correctly ordered and
 * lane-consistent with the host, and that all 27 packets made it through the
 * APB packet path.  It proves NOTHING about the tuning VALUES, about the three
 * GPIOs actually moving, or about the D-PHY locking at the real bit rate.
 * Silicon is the only oracle for those.
 *
 * HW-TO-CONFIRM, ranked:
 *   1. the three panel GPIOs (panel_gpio.h) -- pad, polarity and that the J48
 *      flex really is wired to them.  Nothing below this line can work if the
 *      panel never leaves reset.
 *   2. the 1/1/50/120 ms delays.  NXP's, and unverifiable without glass.
 *   3. the tuning table's values -- 0xB4/0xD3/0xD5/0xD6 (gate timing) and 0xE0
 *      (the 59-byte gamma table) first if the picture appears but looks wrong.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// hx8394Init() - power the panel, release it from reset, and send the full
// fsl_hx8394.c init sequence over the DSI link.  Must be called AFTER
// mipiDsiBegin(): the controller is on the far side of that link and has
// nothing to listen with until the host is up.
//
// Sequence: panel power high, 1 ms; reset asserted, 1 ms; reset released,
// 50 ms; SETEXTC unlock; SETMIPI carrying the lane count; the 21-entry tuning
// table in the source's order; DCS exit_sleep_mode; 120 ms; DCS
// set_display_on; backlight on.
//
// Returns false at the FIRST refused packet (or if panelGpioBegin() could not
// configure the pins), leaving the panel in whatever state the last accepted
// packet left it -- this library's convention; there is no rollback, because a
// half-configured controller cannot be un-configured except by cycling its
// power.
//
// THE BACKLIGHT IS DRIVEN LAST AND ONLY ON FULL SUCCESS.  Lighting a panel
// that was never configured yields "backlit but blank", which looks like a
// timing or framebuffer problem and is not one -- exactly the misdiagnosis
// that cost the RPi bring-up two sessions.  A failed init leaves the panel
// dark, which reads correctly as "the panel is not up".
//
// Bounded by construction: a fixed-length table, no polling, and the only
// waits are the four fixed delays the source specifies.
bool hx8394Init();

// ===========================================================================
// FAILURE-POINT REPORTING
// ===========================================================================
// WHY THIS EXISTS.  hx8394Init() has SIX early returns and they used to be
// indistinguishable: a caller saw `false` and could not tell a GPIO direction
// bit that would not stick from the twelfth tuning command being refused.
// Those are not variations of one problem -- the first is a pad/mux fault
// nowhere near the DSI link, the last is a link fault at a known byte count.
// Collapsing them cost the RPi-7" bring-up two sessions, and this library's
// answer since then (PXP.lastError(), consumed by Display::fillScreen()) is
// that any operation with several distinct failure modes must be able to name
// the one it hit.  So this is a permanent part of the driver's API.
//
// For the tuning table the point alone is not enough: it is 21 commands, and
// "TUNING refused" says nothing without WHICH.  The index and the opcode are
// therefore recorded too -- the index because the table's order is
// load-bearing (0xBD is a page select; see the block above), and the opcode
// because an index alone would silently re-point at a different command the
// moment the table is edited.  Together they are self-checking.
//
// The DSI-host reason behind a refused packet is NOT duplicated here.  It
// lives in dsiLastWriteStatus() (mipi_dsi.h), which the failing dsiWrite()
// filled in before returning, and which is still valid on this path because
// this driver bails at the FIRST refusal and sends nothing afterwards.  A
// caller reporting a failure reads both: this says WHICH packet, that says
// WHY the host refused it.
enum Hx8394Error : uint8_t {
  HX8394_OK = 0,           // the last hx8394Init() succeeded
  HX8394_ERR_GPIO,         // panelGpioBegin(): a GDIR bit did not read back
  HX8394_ERR_SETEXTC,      // the B9 FF 83 94 unlock was refused
  HX8394_ERR_SETMIPI,      // the BA .. lane-count command was refused
  HX8394_ERR_TUNING,       // a tuning command was refused -- see index/opcode
  HX8394_ERR_SLEEP_OUT,    // DCS 0x11 exit_sleep_mode was refused
  HX8394_ERR_DISPLAY_ON,   // DCS 0x29 set_display_on was refused
};

// Which of the six points the last hx8394Init() stopped at (HX8394_OK if it
// did not stop).  Before the first call this reads HX8394_OK.
Hx8394Error hx8394LastError();

// For HX8394_ERR_TUNING: the 0-based index into the 21-entry tuning table.
// HX8394_NO_INDEX for every other error and for success -- the tuning table is
// the only failure point with an index, and returning 0 there would be
// indistinguishable from "the first tuning command".
constexpr uint8_t HX8394_NO_INDEX = 0xFFu;
uint8_t hx8394LastErrorIndex();

// The opcode (payload byte 0) of the command that was refused: 0xB9 for
// SETEXTC, 0xBA for SETMIPI, the table entry's opcode for TUNING, 0x11/0x29
// for the two DCS commands, and 0x00 for HX8394_ERR_GPIO (no packet was sent)
// and for success.
uint8_t hx8394LastErrorOpcode();

// Short, stable, log-safe name for an Hx8394Error ("TUNING", ...).  Never
// returns nullptr; an unknown value gives "UNKNOWN".
const char *hx8394ErrorName(Hx8394Error error);

#else
#error "hx8394 targets the i.MX RT1176 (__IMXRT1176__)"
#endif
