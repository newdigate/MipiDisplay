/* display_timing.h - the ONE panel modeline the whole pipeline is built from
 *                    (Raspberry Pi 7" MIPI-DSI display, i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * The RPi 7" panel's active resolution and blanking are needed in two places
 * that MUST agree bit-for-bit:
 *   - lcdifv2.cpp programs them into LCDIFv2 DISP_SIZE / HSYN_PARA / VSYN_PARA
 *     (as raw pixel/line counts), and
 *   - mipi_dsi.cpp feeds the SAME horizontal numbers through
 *     DSI_SetDpiConfig()'s pixel-clocks -> DSI-bytes conversion to produce the
 *     DPI HFP/HBP/HSA byte counts, and the vertical ones straight into
 *     DPI VFP/VBP/VACTIVE.
 * They used to be spelled out separately in both files.  They agreed, but
 * nothing enforced it, and NOTHING WOULD CATCH THE DRIFT: the QEMU models store
 * every one of those registers as plain RW, so a lone edit on either side would
 * sail through the gate green and only fail on the panel.  Hence one home.
 *
 * Fact-source: NXP's validated RPi-7" modeline, mcuxsdk-examples
 * _boards/evkbmimxrt1170/display_support.c, DEMO_PANEL_RASPI_7INCH:
 *   DEMO_PANEL_WIDTH 800 / DEMO_PANEL_HEIGHT 480
 *   DEMO_HSW 20 / DEMO_HFP 70 / DEMO_HBP 23
 *   DEMO_VSW  2 / DEMO_VFP  7 / DEMO_VBP 21
 * (The mainline-Linux modeline for the same panel -- HFP 1 / HSW 2 / HBP 46 --
 * is arithmetically impossible through this SoC's DSI host; see the
 * "DPI H-TIMING" block in mipi_dsi.cpp.)
 *
 * The pixel clock that goes with this modeline lives in display_clock.h, which
 * cross-checks the two against each other at compile time.
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// Active resolution.
constexpr uint32_t PANEL_WIDTH  = 800u;   // DEMO_PANEL_WIDTH
constexpr uint32_t PANEL_HEIGHT = 480u;   // DEMO_PANEL_HEIGHT

// Blanking, in pixel clocks (H) and lines (V).
constexpr uint32_t PANEL_HFP = 70u;   // DEMO_HFP
constexpr uint32_t PANEL_HSW = 20u;   // DEMO_HSW
constexpr uint32_t PANEL_HBP = 23u;   // DEMO_HBP
constexpr uint32_t PANEL_VFP = 7u;    // DEMO_VFP
constexpr uint32_t PANEL_VSW = 2u;    // DEMO_VSW
constexpr uint32_t PANEL_VBP = 21u;   // DEMO_VBP

// Totals -- what the pixel clock has to cover once per frame.
constexpr uint32_t PANEL_HTOTAL = PANEL_WIDTH + PANEL_HFP + PANEL_HSW + PANEL_HBP;
constexpr uint32_t PANEL_VTOTAL = PANEL_HEIGHT + PANEL_VFP + PANEL_VSW + PANEL_VBP;

// --- Compile-time invariants ------------------------------------------------
// These are the checks that turn a future modeline edit into a BUILD failure
// rather than a green gate and a dark panel.
static_assert(PANEL_HTOTAL == 913u, "htotal must stay 800+70+20+23 = 913");
static_assert(PANEL_VTOTAL == 510u, "vtotal must stay 480+7+2+21 = 510");

// LCDIFv2 register field widths (imxrt1176.h): DISP_SIZE DELTA_X/DELTA_Y are
// 12-bit; every HSYN_PARA/VSYN_PARA FP/PW/BP field is 9-bit (masks 0x1FF,
// 0x000FF800 = bits 19:11, 0x7FC00000 = bits 30:22).
static_assert(PANEL_WIDTH  <= 0xFFFu && PANEL_HEIGHT <= 0xFFFu,
              "resolution must fit LCDIFV2_DISP_SIZE's 12-bit DELTA_X/DELTA_Y");
static_assert(PANEL_HFP <= 0x1FFu && PANEL_HSW <= 0x1FFu && PANEL_HBP <= 0x1FFu,
              "H blanking must fit LCDIFV2_HSYN_PARA's 9-bit FP/PW/BP fields");
static_assert(PANEL_VFP <= 0x1FFu && PANEL_VSW <= 0x1FFu && PANEL_VBP <= 0x1FFu,
              "V blanking must fit LCDIFV2_VSYN_PARA's 9-bit FP/PW/BP fields");

// MIPI-DSI DPI register field widths (imxrt1176.h): VBP/VFP are [7:0],
// VACTIVE is [13:0].  (HFP/HBP/HSA are byte counts computed at runtime and
// range-checked there, not here.)
static_assert(PANEL_VFP <= 0xFFu && PANEL_VBP <= 0xFFu,
              "V blanking must fit the DSI DPI VFP/VBP 8-bit registers");
static_assert(PANEL_HEIGHT <= 0x3FFFu,
              "panel height must fit the DSI DPI VACTIVE 14-bit register");

#else
#error "display_timing targets the i.MX RT1176 (__IMXRT1176__)"
#endif
