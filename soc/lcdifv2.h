/* soc/lcdifv2.h - LCDIFv2 layer scanout for a MIPI-DSI panel on the i.MX
 *                 RT1176.  Panel-INDEPENDENT: the geometry it programs comes
 *                 entirely from the selected panel's panel_config.h.
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * lcdifv2Begin() allocates the v1 framebuffer (single buffer, SDRAM; format
 * derives from PANEL_BYTES_PER_PIXEL -- RGB565 at 2 B/px, ARGB8888 at 4)
 * and brings up the LCDIFv2 display controller: panel active resolution,
 * H/V sync timing, and the layer-0 scanout descriptor (buffer address,
 * pitch, derived format, enable, shadow-load), then turns the display on.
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
 *   - Panel timing (RPi 7" v1.1): NOT spelled out here or in the .cpp -- it
 *     lives in panel_config.h, the single home shared with mipi_dsi.cpp so
 *     the LCDIFv2 registers and the DSI DPI blanking cannot drift apart.  It
 *     is NXP's validated RPi-7" modeline (mcuxsdk-examples
 *     _boards/evkbmimxrt1170/display_support.c, DEMO_PANEL_RASPI_7INCH):
 *     800x480 active, HFP 70 / HSW 20 / HBP 23 (htotal 913), VFP 7 / VSW 2 /
 *     VBP 21 (vtotal 510).
 *     This SUPERSEDES the mainline-Linux modeline (htotal 849: HFP 1 / HSW 2 /
 *     HBP 46) that this driver used through Task 10.  That modeline is
 *     unusable through this SoC's DSI host at any legal bit rate: the host
 *     subtracts 12 bytes of packet overhead from the front porch, and a
 *     1-pixel HFP cannot carry them.  See the "DPI H-TIMING" block in
 *     mipi_dsi.cpp for the arithmetic.
 *   - Signal polarity: DEMO_LCDIF_POL_FLAGS (same file) -- VSYNC/HSYNC active
 *     low + drive data on the falling clock edge, which is also what makes
 *     LCDIFv2 agree with the DSI host's kDSI_Dpi{V,H}syncActiveLow.
 *
 * QEMU vs HW: the Task-7 QEMU LCDIFv2 model (qemu2/hw/display/
 * imxrt_lcdifv2.c) is a plain RW register file that scans layer 0 out of
 * SDRAM whenever it is enabled -- it does not check DISP_SIZE/HSYN_PARA/
 * VSYN_PARA/CTRL against any real timing. So LCDIFV2_OK (register readback ==
 * what was written) proves the driver programmed the display controller
 * correctly; the panel timing and polarity VALUES themselves are only proven
 * against the real TC358762/panel (Task 14).  panel_config.h and
 * display_clock.h carry static_asserts for the invariants that CAN be checked
 * without hardware (htotal/vtotal, register field widths, and that the pixel
 * clock paints this modeline at ~60 Hz).
 */
#pragma once
#include <Arduino.h>
#if defined(__IMXRT1176__)
#include "panel_config.h"   /* the selected panel's -- see the .cpp's include */

/* v7 cross-TU depth probe.  The symbol NAME encodes the bytes-per-pixel these
 * library objects were compiled with; the LVGL binding references the name for
 * ITS value.  If a build ever feeds the two sides different depths (e.g. a
 * compile definition that failed to propagate), the link fails by name --
 * "undefined reference to panel_compiled_with_bpp_4" -- instead of shipping
 * two libraries that disagree about PANEL_FB_BYTES. */
#define PANEL_BPP_PROBE_(n) panel_compiled_with_bpp_##n
#define PANEL_BPP_PROBE(n)  PANEL_BPP_PROBE_(n)
extern "C" const uint32_t PANEL_BPP_PROBE(PANEL_BYTES_PER_PIXEL);

// lcdifv2Begin() - allocate the PANEL_WIDTH x PANEL_HEIGHT framebuffer
// (PANEL_FB_BYTES, from the selected panel's panel_config.h; the format
// derives from PANEL_BYTES_PER_PIXEL -- RGB565 or ARGB8888) in SDRAM
// (extmem_malloc) and bring up LCDIFv2: SW_RESET, DISP_SIZE, H/V sync
// timing, the layer-0 descriptor (buffer addr / pitch / derived format /
// enable / shadow-load), then DISP_ON. *fb is set to the allocated buffer
// whenever allocation succeeds -- even if the register verify below then
// fails (this codebase's convention: leave state as the last successful
// step left it, same as attinyBegin(); no rollback) -- and left null only
// when extmem_malloc itself fails. Returns true only if every layer-0
// register (ADDR, PITCH, WIDTH/HEIGHT, BPP/EN) and DISP_SIZE reads back
// exactly what was written.
bool lcdifv2Begin(uint16_t **fb);

// --- v4 double-buffer primitives --------------------------------------------
// Allocate a second framebuffer with the same size, alignment and zero-fill as
// the one lcdifv2Begin() allocated.  nullptr on allocation failure -- the
// caller must fail LOUDLY, never fall back to single-buffer silently.
uint16_t *lcdifv2AllocAltFramebuffer();

// Program the shadowed CTRLDESCL4 ADDR and pulse SHADOW_LOAD_EN.  The flip
// TAKES EFFECT AT THE NEXT VSYNC, not at the call: until then the panel keeps
// scanning the previous buffer.  Pair with the vsync helpers below to know
// when it landed.
void lcdifv2FlipTo(const uint16_t *fb);

// Vsync event over INT_STATUS_D0 (write-1-to-clear), POLLED from thread
// context -- deliberately not the SHADOW_LOAD_EN self-clear, and deliberately
// not an interrupt (v4 stages the ISR out; see the vsync-isr session brief).
// arm() clears the latched bit; seen() reports whether a vsync arrived since.
void lcdifv2VsyncArm();
bool lcdifv2VsyncSeen();

// Has the last lcdifv2FlipTo() actually LATCHED?  The hardware self-clears
// SHADOW_LOAD_EN at the vsync that performs the load (the QEMU model does the
// same since qemu2 6a7e95aaac), so the pulse bit still reading 1 means the
// flip is armed but NOT yet on the glass.  ISR-safe: one Device-memory read,
// ordered after any posted FlipTo writes to the same peripheral.
bool lcdifv2FlipLatched();

// Enable the LCDIFv2 vsync interrupt (INT_ENABLE_D0 bit 0, IRQ 55) and
// register the ONE callback it invokes.  The ISR lives here, in the
// controller's owner: it write-1-clears ONLY the VSYNC bit (UNDERRUN and
// VS_BLANK share INT_STATUS and belong to other diagnostics) and then calls
// `cb` -- WHICH RUNS IN INTERRUPT CONTEXT.  Keep it to flag work: no bus
// traffic, no LVGL calls, no printf.  A second attach replaces the first.
// The polled v4 primitives above never touch this path.
void lcdifv2AttachVsyncInterrupt(void (*cb)(void));

#else
#error "lcdifv2 targets the i.MX RT1176 (__IMXRT1176__)"
#endif
