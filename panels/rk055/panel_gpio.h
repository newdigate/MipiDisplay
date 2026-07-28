/* panels/rk055/panel_gpio.h - out-of-band panel control pins for the
 *                             RK055HDMIPI4MA0 on the MIMXRT1170-EVKB (J48)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * This panel's ENTIRE out-of-band control surface is three plain digital
 * outputs driven straight off the SoC.  There is no I2C controller, no ATtiny
 * and no external supply to negotiate with -- the contrast with the RPi 7"
 * board (which needs attinyBegin() before anything else works) is the reason
 * this file is so much smaller than that one.
 *
 *   panel reset   GPIO9_IO01   pad GPIO_AD_02        active LOW
 *   backlight     GPIO9_IO29   pad GPIO_AD_30        active HIGH
 *   panel power   GPIO11_IO16  pad GPIO_DISP_B2_15   active HIGH
 *
 * Fact-source (TRANSCRIBED, not guessed):
 *   - signal -> GPIO instance/pin:
 *       mcuxsdk examples/_boards/evkbmimxrt1170/board.h
 *       BOARD_MIPI_PANEL_RST_GPIO/PIN, BOARD_MIPI_PANEL_BL_GPIO/PIN,
 *       BOARD_MIPI_PANEL_POWER_GPIO/PIN
 *   - GPIO -> pad, ALT mode and the mux/pad register addresses:
 *       mcuxsdk devices/RT/RT1170/MIMXRT1176/drivers/fsl_iomuxc.h
 *       IOMUXC_GPIO_AD_02_GPIO9_IO01 / IOMUXC_GPIO_AD_30_GPIO9_IO29 /
 *       IOMUXC_GPIO_DISP_B2_15_GPIO11_IO16
 *     (both BSD-3-Clause; values reproduced with attribution, the code is ours)
 *   The register addresses themselves live once, in the core's imxrt1176.h,
 *   next to the GPIO9/GPIO11 accessors -- see the "MIPI-DSI panel control pads"
 *   block there.  Nothing in this library open-codes a raw IOMUXC address.
 *
 * ACTIVE LEVELS.  Only reset is inverted, and only reset has an argument named
 * for the electrical state rather than the logical one: panelReset(true) means
 * "hold the panel in reset", which drives the pin LOW.  Getting this backwards
 * is a silent failure -- the panel simply never boots -- so the polarity is
 * spelled out in the name of the parameter, not left to the caller.
 *
 * QEMU vs HW.  The QEMU machine models GPIO9/GPIO11 as plain register files
 * and no virtual panel watches these pins, so a green gate proves the mux and
 * direction writes happen and read back, NOT that the panel's reset line
 * actually moved.  Silicon is the oracle for the wiring.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// panelGpioBegin() - mux all three pads to GPIO (ALT10), make them outputs and
// drive them all LOW, i.e. power off / held in reset / backlight off.  That is
// deliberately the safe resting state: hx8394Init() sequences up from it, and
// a panel that is never initialised stays dark rather than backlit-and-blank.
//
// IDEMPOTENT: it only writes, never toggles, so calling it twice leaves the
// same state.  It does NOT preserve any previous use of these pads -- muxing
// GPIO_AD_30 here takes it away from LPSPI1_SOUT.
//
// Returns false if any of the three GDIR bits does not read back set.  Worth
// checking rather than assuming: a pad that failed to take the direction write
// presents later as a panel that never leaves reset, which is indistinguishable
// from a dead panel at every layer above this one.
bool panelGpioBegin();

// panelPower(true) drives GPIO11_IO16 high (panel supply on).
void panelPower(bool on);

// panelReset(true) ASSERTS reset, driving GPIO9_IO01 LOW (the line is active
// low).  panelReset(false) releases it.
void panelReset(bool asserted);

// panelBacklight(true) drives GPIO9_IO29 high (backlight on).
void panelBacklight(bool on);

#else
#error "panel_gpio (rk055) targets the i.MX RT1176 (__IMXRT1176__)"
#endif
