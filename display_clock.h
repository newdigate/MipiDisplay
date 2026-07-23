/* display_clock.h - VIDEO_PLL + LCDIFv2/MIPI-DSI clock-root bring-up
 *                   (Raspberry Pi 7" MIPI-DSI display, i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * displayClockInit() brings up the ANATOP VIDEO PLL and the three CCM clock
 * roots the display pipeline needs -- LCDIFv2 pixel (ROOT70), MIPI-DSI D-PHY
 * reference (ROOT71) and MIPI-DSI escape (ROOT72) -- then ungates the LCDIFv2
 * and MIPI-DSI host peripheral clocks (LPCG130 / LPCG131).  The VIDEO PLL feeds
 * BOTH the LCDIFv2 (Task 8) and the MIPI-DSI host (Task 10), so the bring-up
 * lives in its own translation unit rather than inside either driver.
 *
 * Fact-source (transcribed, NOT invented -- per-value citations in the .cpp):
 *   - PLL bring-up SEQUENCE + fractional-N formula:
 *       mcuxsdk devices/RT/RT1170/MIMXRT1176/drivers/fsl_clock.c
 *       CLOCK_InitVideoPll() / CLOCK_CalcAvPllFreq() /
 *       CLOCK_GPC_SetVideoPllOutputFreq()
 *   - display clock-root targets (pixel / D-PHY ref / escape):
 *       mcuxsdk-examples _boards/evkbmimxrt1170/display_support.c
 *       BOARD_InitLcdifClock() / BOARD_InitMipiDsiClock() (DEMO_PANEL_RASPI_7INCH)
 *
 * The frequency values are a HW-to-confirm starting point (Task 14).  QEMU's
 * ANADIG model reports PLL_VIDEO STABLE unconditionally and its CCM roots are a
 * plain read/write register file, so the gate proves the bring-up SEQUENCE is
 * well-formed (enable -> poll STABLE -> configure roots/LPCGs, no fault), NOT
 * the real ~28.24 MHz pixel / 24 MHz D-PHY reference output frequencies.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// Bring up VIDEO_PLL (direct-register mode) + the LCDIFv2/MIPI clock roots and
// ungate LPCG130/131.  Returns true iff the PLL reported STABLE within the spin
// cap AND every clock root read back the value we wrote.  On the QEMU model
// (which stubs the clock tree) this proves the sequence; the real PLL lock and
// output frequencies are confirmed on silicon at Task 14.
bool displayClockInit();

#else
#error "display_clock targets the i.MX RT1176 (__IMXRT1176__)"
#endif
