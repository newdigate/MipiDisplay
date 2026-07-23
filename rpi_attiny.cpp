/* rpi_attiny.cpp - ATtiny88 panel power/backlight driver (RPi 7" MIPI-DSI display)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * See rpi_attiny.h for the fact-source attribution. Register map (LPI2C1,
 * device address 0x45):
 *   REG_ID         0xFC  R  identity; expected constant 0xDE
 *   REG_POWERON    0x01  W  nonzero -> panel power on
 *   REG_BRIGHTNESS 0x86  W  0..255 backlight level
 * Wire idiom: a write is [register][data...] (register pointer, then data,
 * one beginTransmission/endTransmission per register); a read sets the
 * pointer with a register-only write (repeated-START, no STOP) then
 * requestFrom() clocks the byte back -- see WM8962Codec::readReg
 * (Audio/control_wm8962.cpp) for the same idiom against a different device.
 */
#include "rpi_attiny.h"
#if defined(__IMXRT1176__)
#include <Wire.h>

namespace {
constexpr uint8_t ATTINY_ADDR      = 0x45;
constexpr uint8_t REG_ID           = 0xFC;
constexpr uint8_t REG_POWERON      = 0x01;
constexpr uint8_t REG_BRIGHTNESS   = 0x86;
constexpr uint8_t ID_VALUE         = 0xDE;
constexpr uint8_t BRIGHTNESS_FULL  = 0xFF;
constexpr uint32_t POWERON_SETTLE_MS = 100; // panel-power settle before backlight
}  // namespace

bool attinyBegin() {
  Wire.begin();

  // Identity check: set the register pointer to REG_ID, then read it back.
  Wire.beginTransmission(ATTINY_ADDR);
  Wire.write(REG_ID);
  Wire.endTransmission(false);   // repeated-START, keep the bus for the read
  if (Wire.requestFrom(ATTINY_ADDR, (uint8_t)1) != 1) return false;
  uint8_t id = Wire.read();
  if (id != ID_VALUE) return false;

  // Power the panel on.
  Wire.beginTransmission(ATTINY_ADDR);
  Wire.write(REG_POWERON);
  Wire.write((uint8_t)1);
  Wire.endTransmission();

  delay(POWERON_SETTLE_MS);

  // Full backlight.
  Wire.beginTransmission(ATTINY_ADDR);
  Wire.write(REG_BRIGHTNESS);
  Wire.write(BRIGHTNESS_FULL);
  Wire.endTransmission();

  return true;
}

#endif
