/* rpi_attiny.h - ATtiny88 panel power/backlight driver (RPi 7" MIPI-DSI display)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * The RPi 7" Touch Display (v1.1) carries an Atmel ATtiny88 on I2C (LPI2C1,
 * address 0x45) that gates panel power and backlight (and relays touch,
 * which v1 ignores). Register map + protocol per the upstream RPi kernel
 * driver family (panel-raspberrypi-touchscreen.c / rpi-panel-attiny-regulator.c
 * -- read for facts only, this is our own Teensy-style implementation) and
 * this project's design spec (docs/superpowers/specs/2026-07-23-rt1176-rpi-
 * display-design.md sec 3). The concrete register numbers below are pinned to
 * match this project's QEMU ATtiny88 model exactly
 * (qemu2/include/hw/i2c/imxrt_rpi_attiny.h) so firmware and model stay
 * self-consistent; real-hardware values are HW-to-confirm at Task 14.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// attinyBegin() - bring up the ATtiny88 over Wire (LPI2C1): verify identity via
// REG_ID, then power the panel on and set full backlight. Returns true only if
// REG_ID read back the expected constant; on a mismatch (or short read) the
// panel is left untouched (POWERON/BRIGHTNESS are not written) and this
// returns false.
bool attinyBegin();

#endif
