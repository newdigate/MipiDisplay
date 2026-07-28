/* panels/rk055/panel_gpio.cpp - out-of-band panel control pins for the
 *                               RK055HDMIPI4MA0 on the MIMXRT1170-EVKB (J48)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * See panel_gpio.h for the pin table, the fact-source attribution and the
 * active-level convention.
 */
#include "panel_gpio.h"
#if defined(__IMXRT1176__)
#include "imxrt1176.h"

namespace {

// Bit positions within each GPIO instance's DR/GDIR.  Pin numbers from board.h
// (BOARD_MIPI_PANEL_*_PIN); the pads they belong to are asserted by the
// IOMUXC_<pad>_GPIO<n>_IO<m> macro names cited in the header.
constexpr uint32_t RESET_BIT     = 1u << 1;    // GPIO9_IO01
constexpr uint32_t BACKLIGHT_BIT = 1u << 29;   // GPIO9_IO29
constexpr uint32_t POWER_BIT     = 1u << 16;   // GPIO11_IO16

}  // namespace

bool panelGpioBegin() {
  // Mux each pad to GPIO.  Plain ALT10, no SION: SION forces the pad's input
  // path on so software can read back what it is driving, and nothing here
  // ever reads these pins -- all three are outputs and their state is known
  // from what we wrote.  (Contrast the ENET pads in imxrt1176.h, which do set
  // SION because the peripheral itself needs the loopback.)
  IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_02      = IOMUXC_MUX_MODE_ALT10;  // reset
  IOMUXC_SW_MUX_CTL_PAD_GPIO_AD_30      = IOMUXC_MUX_MODE_ALT10;  // backlight
  IOMUXC_SW_MUX_CTL_PAD_GPIO_DISP_B2_15 = IOMUXC_MUX_MODE_ALT10;  // power
  // The pad-control registers are left at their POR values.  These are slow
  // level signals into high-impedance loads, not a timed bus, so drive
  // strength and slew rate have nothing to do here; NXP's own board files
  // configure them the same way.

  // Drive LOW *before* enabling the output.  Ordering it the other way would
  // briefly drive whatever stale value DR happened to hold -- and for the
  // active-low reset line "stale high" means a glitch out of reset at exactly
  // the moment the panel supply is coming up.
  GPIO9_DR_CLEAR  = RESET_BIT | BACKLIGHT_BIT;
  GPIO11_DR_CLEAR = POWER_BIT;

  GPIO9_GDIR  |= RESET_BIT | BACKLIGHT_BIT;
  GPIO11_GDIR |= POWER_BIT;

  // Read back the direction bits.  A pad that silently refused the write shows
  // up later as a panel that never boots, which looks identical to dead glass
  // -- so the failure is caught here, where it can still be named.
  if ((GPIO9_GDIR & (RESET_BIT | BACKLIGHT_BIT)) != (RESET_BIT | BACKLIGHT_BIT)) {
    return false;
  }
  if ((GPIO11_GDIR & POWER_BIT) != POWER_BIT) {
    return false;
  }
  return true;
}

void panelPower(bool on) {
  if (on) {
    GPIO11_DR_SET = POWER_BIT;
  } else {
    GPIO11_DR_CLEAR = POWER_BIT;
  }
}

void panelReset(bool asserted) {
  // Active LOW: asserting reset drives the pin to 0.
  if (asserted) {
    GPIO9_DR_CLEAR = RESET_BIT;
  } else {
    GPIO9_DR_SET = RESET_BIT;
  }
}

void panelBacklight(bool on) {
  if (on) {
    GPIO9_DR_SET = BACKLIGHT_BIT;
  } else {
    GPIO9_DR_CLEAR = BACKLIGHT_BIT;
  }
}

#endif
