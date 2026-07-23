/* lcdifv2.h - LCDIFv2 display-controller bring-up (RPi 7" MIPI-DSI display,
 *             i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * lcdifv2Begin() allocates the v1 framebuffer (single RGB565 buffer, SDRAM)
 * and brings up the LCDIFv2 display controller: panel active resolution,
 * H/V sync timing, and the layer-0 scanout descriptor (buffer address,
 * pitch, RGB565 format, enable, shadow-load), then turns the display on.
 * LCDIFv2 feeds the MIPI-DSI host's DPI video-mode input (Task 10); it knows
 * nothing about DSI itself.
 *
 * Fact-source (transcribed, NOT invented -- per-value citations in the .cpp):
 *   - LCDIFv2 bring-up + layer/timing config sequence:
 *       ~/Development/mcuxsdk-ws/mcuxsdk/drivers/lcdifv2/fsl_lcdifv2.{c,h}
 *       LCDIFV2_Init() / LCDIFV2_ResetRegister() / LCDIFV2_SetDisplayConfig() /
 *       LCDIFV2_SetLayerSize() / LCDIFV2_SetLayerBufferConfig() /
 *       LCDIFV2_SetLayerBufferAddr() / LCDIFV2_EnableLayer() /
 *       LCDIFV2_TriggerLayerShadowLoad() / LCDIFV2_EnableDisplay()
 *   - Panel timing (RPi 7" v1.1): the mainline-Linux modeline, also
 *     transcribed in the design spec sec 3 -- 800x480 active, htotal 849
 *     (hsync_start 801, hsync_end 803), vtotal 510 (vsync_start 487,
 *     vsync_end 489).
 *
 * QEMU vs HW: the Task-7 QEMU LCDIFv2 model (qemu2/hw/display/
 * imxrt_lcdifv2.c) is a plain RW register file that scans layer 0 out of
 * SDRAM whenever it is enabled -- it does not check DISP_SIZE/HSYN_PARA/
 * VSYN_PARA against any real timing. So LCDIFV2_OK (register readback ==
 * what was written) proves the driver programmed the display controller
 * correctly; the panel timing VALUES themselves are only proven against the
 * real TC358762/panel (Task 14).
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)

// lcdifv2Begin() - allocate the 800x480 RGB565 framebuffer in SDRAM
// (extmem_malloc) and bring up LCDIFv2: SW_RESET, DISP_SIZE, H/V sync
// timing, the layer-0 descriptor (buffer addr / pitch / RGB565 format /
// enable / shadow-load), then DISP_ON. *fb is set to the allocated buffer
// whenever allocation succeeds -- even if the register verify below then
// fails (this codebase's convention: leave state as the last successful
// step left it, same as attinyBegin(); no rollback) -- and left null only
// when extmem_malloc itself fails. Returns true only if every layer-0
// register (ADDR, PITCH, WIDTH/HEIGHT, BPP/EN) and DISP_SIZE reads back
// exactly what was written.
bool lcdifv2Begin(uint16_t **fb);

#else
#error "lcdifv2 targets the i.MX RT1176 (__IMXRT1176__)"
#endif
