/* rpi_attiny.h - ATtiny88 panel power/backlight driver (RPi 7" MIPI-DSI display)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * The RPi 7" Touch Display (v1.1) carries an Atmel ATtiny88 on I2C (LPI2C5,
 * device address 0x45) that gates panel power and backlight (and relays
 * touch, which v1 ignores).
 *
 * BUS (LPI2C5 / Wire2 -- HW-confirmed, corrects an earlier LPI2C1 assumption):
 * NXP's board code for this exact board routes the RPi panel/touch I2C to
 * LPI2C5, NOT the Arduino-header LPI2C1 that the default Wire drives --
 *   BOARD_MIPI_PANEL_TOUCH_I2C_BASEADDR = LPI2C5
 *   (~/Development/mcuxsdk-examples/_boards/evkbmimxrt1170/board.h:168).
 * So the ATtiny (0x45) sits on the one physical LPI2C5 bus alongside the
 * WM8962 audio codec (0x1A), which this project already drives HW-verified
 * over Wire2 (Audio/control_wm8962.cpp -- Wire2.begin(); codec.begin(Wire2,
 * 0x1A)). This driver therefore uses Wire2, the LPI2C5 Wire instance
 * (declared in Wire's WireIMXRT1176.h, with LPI2C5's pin mux GPIO_LPSR_05/04
 * + clock handled there), for every transaction. The earlier LPI2C1/Wire
 * assumption came from this project's design reference doc (not a vendor
 * source) and was silicon-falsified: on the real EVKB the first flash got no
 * ACK from 0x45 on LPI2C1 and the gate's first stage failed ATTINY_FAIL.
 *
 * Fact-source (Task 12b correction -- see rpi_attiny.cpp for the register
 * map this produces): transcribed from NXP's own bring-up for this exact
 * panel on this exact board --
 *   ~/Development/mcuxsdk-ws/mcuxsdk/components/video/display/rpi/fsl_rpi.c
 *   RPI_Init()                           (Copyright 2024 NXP,
 *                                          SPDX-License-Identifier: BSD-3-Clause)
 * reached via _boards/evkbmimxrt1170/display_support.c
 * DEMO_PANEL_RASPI_7INCH -> rpi_ops -> RPI_Init(&rpiHandle, &displayConfig),
 * the same file tc358762.cpp's sequence and every other value in this
 * library (modeline, lane count, clock plan) is transcribed from. Permissive
 * license; values are reproduced as hardware facts with attribution -- the
 * code below is our own, not NXP's structure or expression. The sequence was
 * confirmed against RPI_Init() by two independent readings (the Task 12
 * review that found the file, then this rewrite).
 *
 * SUPERSEDES Task 4's original map (REG_ID 0xFC read expecting constant
 * 0xDE and gating begin() on it, REG_POWERON 0x01 written nonzero once,
 * REG_BRIGHTNESS 0x86 written 0xFF), which came from this project's design
 * spec (docs/superpowers/specs/2026-07-23-rt1176-rpi-display-design.md sec
 * 3) -- an UNSOURCED project reference doc, not a vendor driver -- written
 * before fsl_rpi.c had been located. The 0xFC/0xDE pair does not appear
 * anywhere in fsl_rpi.c's RPI surface; it was never a real NXP identity
 * register. See rpi_attiny.cpp for what became of that read (kept, but
 * demoted to a non-gating diagnostic -- not deleted outright).
 *
 * Real-hardware values are HW-to-confirm at Task 14 -- see the ranked list
 * at the top of rpi_attiny.cpp.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// attinyBegin() - bring up the ATtiny88 over Wire2 (LPI2C5 -- see the BUS note
// above), following NXP's
// RPI_Init() sequence: power-cycle the panel (PWRON=0, settle, PWRON=1,
// settle), poll PORTB (BOUNDED) until it reports readiness, then set the
// backlight level. Returns true only if every I2C transaction ACKed and the
// readiness poll observed the ready mask before its deadline; on any NAK or
// a poll timeout, this returns false and the panel is left in whatever
// state the last successful write left it in (no rollback -- same
// convention as tc358762Init()/lcdifv2Begin()).
bool attinyBegin();

// attinyIdByte() - the byte last read from the legacy, unsourced "identity"
// register (0xFC) that Task 4's map used to gate on. Mirrors Stream::read()'s
// contract: -1 means "no byte" (that read NAK'd, or attinyBegin() has not
// run yet), 0..255 is the byte actually read. Purely informational -- see
// rpi_attiny.cpp -- retained only as a Task-14 diagnostic breadcrumb.
// Nothing in this library gates on it, in either direction.
int16_t attinyIdByte();

#else
#error "rpi_attiny targets the i.MX RT1176 (__IMXRT1176__)"
#endif
