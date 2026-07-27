/* rpi_attiny.cpp - ATtiny88 panel power/backlight driver (RPi 7" MIPI-DSI display)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * Task 12b: register map REPLACED end to end. See rpi_attiny.h for the full
 * fact-source attribution and for why the previous map was wrong; in short,
 * this now transcribes NXP's own bring-up for this panel --
 *   mcuxsdk components/video/display/rpi/fsl_rpi.c, RPI_Init()
 *   (Copyright 2024 NXP, SPDX-License-Identifier: BSD-3-Clause)
 * -- confirmed against that source by two independent readings. The panel
 * I2C is LPI2C5 / Wire2, not LPI2C1 (BOARD_MIPI_PANEL_TOUCH_I2C_BASEADDR,
 * board.h:168, HW-confirmed) -- see the BUS note in rpi_attiny.h. Register
 * map (device address 0x45):
 *   PWRON  0x85  W  0x00 = panel power off (reset), 0x01 = panel power on
 *   PORTB  0x82  R  readiness; poll until (v & 0x11) != 0 -- see attinyBegin()
 *   PWM    0x86  W  0..255 backlight level; NXP writes 0x80
 * Wire2 idiom (the transaction pattern is UNCHANGED from Task 4; only the bus
 * instance moved Wire -> Wire2): a write is [register][data...]
 * (register pointer, then data, one beginTransmission/endTransmission per
 * register); a read sets the pointer with a register-only write
 * (repeated-START, no STOP) then requestFrom() clocks the byte back -- see
 * WM8962Codec::readReg (Audio/control_wm8962.cpp) for the same idiom against
 * a different device. Only the register SCRIPT (addresses, values, step
 * order, the bounded poll) changed.
 *
 * === HW-TO-CONFIRM AT TASK 14 (ranked: most likely to bite first) ===========
 * 1. Backlight value: NXP writes PWM=0x80; Task 4's old (unsourced) map wrote
 *    0xFF. 0x80 is what ships now. Whether it reads as "half brightness" or
 *    simply "on" on this ATtiny firmware/board is unconfirmed off real glass.
 * 2. The PORTB 0x11 mask / panel-variant question: fsl_rpi.c documents two
 *    panel variants that signal ready on different bits (bit 0 vs bit 4) and
 *    says the variant "cannot be told from version or ID" -- both bits are
 *    polled here (see PORTB_READY_MASK below), so this should be moot for
 *    correctness, but which variant our EVKB unit actually is stays unknown
 *    until Task 14.
 * 3. Both 400 ms settles (after PWRON=0, after PWRON=1): transcribed
 *    verbatim from fsl_rpi.c's two VIDEO_DelayMs(400) calls. Untested
 *    against a real panel -- it may tolerate less, or want more.
 * 4. STAGE-ORDERING difference from NXP: RPI_Init() runs this whole ATtiny
 *    sequence FROM INSIDE ITSELF, called as the display ops->init AFTER the
 *    DSI host and DPI config are already up -- i.e. after what this library
 *    calls displayClockInit()/lcdifv2Begin()/mipiDsiBegin(). Display::begin()
 *    instead runs attinyBegin() FIRST, before any of clocks/LCDIFv2/DSI/
 *    tc358762Init(). Deliberately KEPT this way, for two reasons: (a) it
 *    gives strictly MORE settle margin before the bridge's in-band DSI
 *    writes than NXP's placement does -- the panel has been powered since
 *    stage 1, not moments before the bridge sequence starts; (b) the five
 *    gate stage tokens (ATTINY/PLL/LCDIFV2/DSI/TC358762) stay in a
 *    diagnostically ordered sequence, each one pinpointing the first broken
 *    layer in the order this driver actually brings them up. If Task 14
 *    shows a dark panel with every stage token green, moving attinyBegin()
 *    to run immediately before tc358762Init() -- matching NXP's placement
 *    exactly -- is a concrete, ranked thing to try; it is the one
 *    bring-up-ORDER difference from the vendor sequence left in this driver.
 * =============================================================================
 */
#include "rpi_attiny.h"
#if defined(__IMXRT1176__)
#include <Wire.h>  // brings in Wire2 (LPI2C5) via WireIMXRT1176.h

namespace {
constexpr uint8_t ATTINY_ADDR = 0x45;

// --- fsl_rpi.c RPI_Init() register map -- see rpi_attiny.h for the source. ---
constexpr uint8_t REG_PWRON = 0x85;  // RPI_PWRON_ADDR
constexpr uint8_t REG_PORTB = 0x82;  // RPI_PORTB_ADDR
constexpr uint8_t REG_PWM   = 0x86;  // RPI_PWM_ADDR

constexpr uint8_t PWRON_OFF = 0x00;
constexpr uint8_t PWRON_ON  = 0x01;
constexpr uint32_t PWRON_SETTLE_MS = 400;  // RPI_Init(): VIDEO_DelayMs(400), twice

// PORTB readiness mask -- fsl_rpi.c's own comment: two panel variants exist,
// one sets bit 0, the other sets bit 4, and the variant "cannot be told from
// version or ID" -- so both bits are accepted. Test the FULL mask, never
// just one bit, or one of the two variants would never pass.
constexpr uint8_t PORTB_READY_MASK = 0x11;

constexpr uint8_t BACKLIGHT_ON = 0x80;  // NXP's value -- see HW-TO-CONFIRM #1 above

// PORTB readiness poll timeout -- BOUNDED. fsl_rpi.c's own loop here is
// `while ((regVal & 0x11) == 0) { read(); }`, i.e. literally unbounded,
// which is deliberately NOT copied: a panel that never asserts readiness
// must fail attinyBegin(), not hang the gate or the board -- the same rule
// mipi_dsi.cpp applies to its D-PHY LOCK poll (DPHY_LOCK_SPIN_CAP) and
// dsiWrite's APB-idle waits (APB_IDLE_SPIN_CAP). Those are free
// register-peek spins, so they bound cleanly by iteration count; this
// poll's unit of work is a full I2C transaction with real bus time instead,
// so a wall-clock millis() deadline is the more meaningful bound here --
// same idiom as delay.c / enet.c / Stream.cpp elsewhere in this core
// (`start = millis(); ... while (millis() - start < timeout)`). 1000 ms is
// generous relative to the two 400 ms settles already elapsed by the time
// this poll starts; the real ready-assertion latency is HW-to-confirm at
// Task 14 (see #3 above). In QEMU the model reports ready the instant it is
// powered, so the loop body below runs exactly once there.
constexpr uint32_t PORTB_READY_TIMEOUT_MS = 1000;

// Task 4's legacy, unsourced "identity" register. There is no 0xFC register
// and no 0xDE constant anywhere in fsl_rpi.c's RPI surface -- NXP's
// RPI_Init() performs no identity read at all. Retained ONLY as a Task-14
// diagnostic breadcrumb: read once, informationally, with the result (or
// its absence) recorded via attinyIdByte() and otherwise completely
// ignored. It reads back 0xFF in QEMU (the model's unknown-register
// default) and may NAK outright on real silicon; neither outcome may fail
// attinyBegin() below.
constexpr uint8_t REG_ID_INFORMATIONAL = 0xFC;

int16_t g_id_byte = -1;  // Stream::read()-style: -1 = no byte, else 0..255
}  // namespace

int16_t attinyIdByte() { return g_id_byte; }

bool attinyBegin() {
  Wire2.begin();

  // --- informational only, see REG_ID_INFORMATIONAL above -------------------
  // Every outcome (NAK on the pointer write, a short/failed read, or any
  // byte value at all) is recorded and then ignored: this block can never
  // make attinyBegin() fail.
  g_id_byte = -1;
  Wire2.beginTransmission(ATTINY_ADDR);
  Wire2.write(REG_ID_INFORMATIONAL);
  if (Wire2.endTransmission(false) == 0 &&                // repeated-START
      Wire2.requestFrom(ATTINY_ADDR, (uint8_t)1) == 1) {
    g_id_byte = Wire2.read();
  }

  // 1. Reset the panel: PWRON = 0x00.
  Wire2.beginTransmission(ATTINY_ADDR);
  Wire2.write(REG_PWRON);
  Wire2.write(PWRON_OFF);
  if (Wire2.endTransmission() != 0) return false;  // our real bus-sanity signal

  // 2. Settle.
  delay(PWRON_SETTLE_MS);

  // 3. Power the panel: PWRON = 0x01.
  Wire2.beginTransmission(ATTINY_ADDR);
  Wire2.write(REG_PWRON);
  Wire2.write(PWRON_ON);
  if (Wire2.endTransmission() != 0) return false;

  // 4. Settle.
  delay(PWRON_SETTLE_MS);

  // 5. Poll PORTB for readiness -- BOUNDED, see PORTB_READY_MASK /
  // PORTB_READY_TIMEOUT_MS above.
  uint8_t portb = 0;
  bool ready = false;
  uint32_t start = millis();
  do {
    Wire2.beginTransmission(ATTINY_ADDR);
    Wire2.write(REG_PORTB);
    if (Wire2.endTransmission(false) != 0) return false;  // repeated-START, keep the bus for the read
    if (Wire2.requestFrom(ATTINY_ADDR, (uint8_t)1) != 1) return false;
    portb = Wire2.read();
    if ((portb & PORTB_READY_MASK) != 0) { ready = true; break; }
  } while ((millis() - start) < PORTB_READY_TIMEOUT_MS);
  if (!ready) return false;  // timed out -- see PORTB_READY_TIMEOUT_MS above

  // 6. Backlight.
  Wire2.beginTransmission(ATTINY_ADDR);
  Wire2.write(REG_PWM);
  Wire2.write(BACKLIGHT_ON);
  if (Wire2.endTransmission() != 0) return false;

  return true;
}

#endif
