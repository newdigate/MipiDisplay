/* lcdifv2.cpp - LCDIFv2 display-controller bring-up (RPi 7" MIPI-DSI display)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * See lcdifv2.h for the fact-source attribution. Every register name comes
 * from the core's imxrt1176.h (pulled in via <Arduino.h>); the bring-up
 * mirrors the NXP SDK sequence cited inline (fsl_lcdifv2.c/.h):
 *   LCDIFV2_Init() -> LCDIFV2_ResetRegister()'s CTRL=SW_RESET assertion,
 *   then Init()'s out-of-reset CTRL=0
 *   LCDIFV2_SetDisplayConfig() -> DISP_SIZE / HSYN_PARA / VSYN_PARA /
 *   DISP_PARA(line order) / CTRL(polarity)
 *   LCDIFV2_SetLayerSize() + _SetLayerBufferConfig() + _SetLayerBufferAddr()
 *   -> CTRLDESCL1 (WIDTH/HEIGHT) + CTRLDESCL3 (PITCH) + CTRLDESCL4 (ADDR)
 *   LCDIFV2_EnableLayer() + _TriggerLayerShadowLoad() -> CTRLDESCL5
 *   (BPP | EN, then | SHADOW_LOAD_EN once the descriptor is complete)
 *   LCDIFV2_EnableDisplay() -> DISP_PARA |= DISP_ON, done last
 * condensed into direct register writes (no per-field helper functions), to
 * match this repo's other display drivers (rpi_attiny.cpp, display_clock.cpp).
 *
 * v1 scope (YAGNI): layer 0 only, RGB565, one framebuffer, no CSC/blend/CLUT/
 * multi-layer/interrupts. The other registers LCDIFV2_ResetRegister() would
 * default (INT_ENABLE, CSC_COEF, CTRLDESCL2/6, layers 1-7) are left
 * untouched -- v1 never uses them, and the reset+out-of-reset CTRL bracket
 * plus fully specifying every register this single-layer RGB565 scanout
 * DOES need is a complete, self-sufficient bring-up regardless of what
 * SW_RESET zeroes.
 *
 * === PANEL TIMING (RPi 7" v1.1) =============================================
 * From the mainline-Linux modeline transcribed in the design spec (sec 3):
 * 800x480 active, htotal 849 (hsync_start 801, hsync_end 803), vtotal 510
 * (vsync_start 487, vsync_end 489). LCDIFv2's HSYN_PARA/VSYN_PARA encode
 * front-porch/pulse-width/back-porch (FP/PW/BP), not start/end positions
 * (see LCDIFV2_SetDisplayConfig() in fsl_lcdifv2.c), so:
 *   HFP = hsync_start - hactive     = 801 - 800 = 1
 *   HSW = hsync_end   - hsync_start = 803 - 801 = 2
 *   HBP = htotal      - hsync_end   = 849 - 803 = 46
 *   VFP = vsync_start - vactive     = 487 - 480 = 7
 *   VSW = vsync_end   - vsync_start = 489 - 487 = 2
 *   VBP = vtotal      - vsync_end   = 510 - 489 = 21
 * (check: htotal 800+1+2+46 = 849; vtotal 480+7+2+21 = 510.)
 *
 * HW-to-confirm at Task 14: the Task-7 QEMU LCDIFv2 model
 * (qemu2/hw/display/imxrt_lcdifv2.c) is a plain RW register file + SDRAM
 * scanout -- it does not check DISP_SIZE/HSYN_PARA/VSYN_PARA against any
 * real timing, so these values are unverified until they reach the real
 * TC358762/panel. Signal polarity (HSYNC/VSYNC/DE active-high, sample on the
 * rising pixel clock edge, no output negation -- CTRL left at its default
 * all-clear state, matching the SDK's LCDIFV2_DisplayGetDefaultConfig(),
 * whose ActiveHigh and RisingClkEdge enumerators are all 0) is likewise
 * HW-to-confirm; the RPi panel/TC358762's actual required polarity may
 * differ.
 * =============================================================================
 */
#include "lcdifv2.h"
#if defined(__IMXRT1176__)

namespace {
constexpr uint32_t PANEL_WIDTH  = 800u;
constexpr uint32_t PANEL_HEIGHT = 480u;
constexpr uint32_t PITCH_BYTES  = PANEL_WIDTH * 2u;                    // RGB565, tightly packed = 1600
constexpr size_t   FB_BYTES     = (size_t)PANEL_WIDTH * PANEL_HEIGHT * 2u; // 768,000

// Panel timing (RPi 7" v1.1) -- see the file header above for the modeline ->
// FP/PW/BP derivation.
constexpr uint32_t HFP = 1u, HSW = 2u, HBP = 46u;  // htotal 800+1+2+46 = 849
constexpr uint32_t VFP = 7u, VSW = 2u, VBP = 21u;  // vtotal 480+7+2+21 = 510

// Line order RGB (kLCDIFV2_LineOrderRGB in the SDK enum) = field value 0.
constexpr uint32_t LINE_ORDER_RGB = 0u;
}  // namespace

bool lcdifv2Begin(uint16_t **fb) {
  *fb = nullptr;

  // Framebuffer: single RGB565 buffer in SDRAM (extmem_malloc) -- reachable
  // by both LCDIFv2 (scanout reads, here) and PXP (fill writes, Task 13);
  // must NOT land in OCRAM/DTCM. Not zeroed/painted here: Task 8 only proves
  // the LCDIFv2 registers are programmed correctly (register readback,
  // below) -- pixel content is Task 13's job (fillScreen(), via PXP).
  uint16_t *buf = (uint16_t *)extmem_malloc(FB_BYTES);
  if (!buf) return false;
  *fb = buf;   // stored even if the register verify below fails -- see the
               // header comment (no-rollback, matches attinyBegin()).

  // === LCDIFV2_Init(): assert SW_RESET, then release it ======================
  // Mirrors fsl_lcdifv2.c LCDIFV2_ResetRegister()'s CTRL=0x80000000 (peripheral
  // clock is already ungated -- displayClockInit() turned on LPCG130 at Task
  // 6) followed by LCDIFV2_Init()'s out-of-reset `base->CTRL = 0U`.
  LCDIFV2_CTRL = LCDIFV2_CTRL_SW_RESET;
  LCDIFV2_CTRL = 0;

  // === LCDIFV2_SetDisplayConfig(): panel size + H/V sync timing ==============
  // Hoisted into a local BEFORE the write (matches display_clock.cpp's
  // ROOT70_LCDIFV2_VAL-style pattern) so the write and the readback verify
  // below read from the same single source of truth -- they cannot drift.
  const uint32_t disp_size = LCDIFV2_DISP_SIZE_DELTA_X(PANEL_WIDTH) |
                             LCDIFV2_DISP_SIZE_DELTA_Y(PANEL_HEIGHT);
  LCDIFV2_DISP_SIZE = disp_size;
  LCDIFV2_HSYN_PARA = LCDIFV2_HSYN_PARA_FP_H(HFP) |
                      LCDIFV2_HSYN_PARA_PW_H(HSW) |
                      LCDIFV2_HSYN_PARA_BP_H(HBP);
  LCDIFV2_VSYN_PARA = LCDIFV2_VSYN_PARA_FP_V(VFP) |
                      LCDIFV2_VSYN_PARA_PW_V(VSW) |
                      LCDIFV2_VSYN_PARA_BP_V(VBP);
  // Line order only; background color and DISP_MODE stay at their POR
  // default (0) -- unused with one opaque full-screen layer. DISP_ON is set
  // later, once layer 0 is fully configured (mirrors EnableDisplay() being
  // called last).
  LCDIFV2_DISP_PARA = LCDIFV2_DISP_PARA_LINE_PATTERN(LINE_ORDER_RGB);
  // Default signal polarity (all bits clear) -- see the file header's
  // HW-to-confirm note.
  LCDIFV2_CTRL = 0;

  // === Layer 0: WIDTH/HEIGHT, PITCH, buffer ADDR ==============================
  // Mirrors LCDIFV2_SetLayerSize() + _SetLayerBufferConfig()'s stride write +
  // _SetLayerBufferAddr(). Position (CTRLDESCL2, POSX/POSY) is left at its
  // POR default 0/0 -- the only layer, full-screen, no offset. Each written
  // value is hoisted into a local first, same single-source-of-truth pattern
  // as disp_size above.
  const uint32_t descl1 = LCDIFV2_CTRLDESCL1_WIDTH(PANEL_WIDTH) |
                          LCDIFV2_CTRLDESCL1_HEIGHT(PANEL_HEIGHT);
  LCDIFV2_CTRLDESCL1(0) = descl1;
  const uint32_t descl3 = LCDIFV2_CTRLDESCL3_PITCH(PITCH_BYTES);
  LCDIFV2_CTRLDESCL3(0) = descl3;
  // SDK's LCDIFV2_SetLayerBufferAddr() passes the address through
  // LCDIFV2_ADDR_CPU_2_IP(), which resolves to a plain passthrough on parts
  // without a registered Local/DMA address-alias table (fsl_lcdifv2.h) --
  // true here (flat 32-bit physical map) and already what the Task-7 probe
  // validated, so no transform is needed.
  const uint32_t descl4 = (uint32_t)buf;
  LCDIFV2_CTRLDESCL4(0) = descl4;

  // RGB565 format + enable the layer DMA (mirrors SetLayerBufferConfig's BPP
  // field + EnableLayer(), condensed into one write since CTRLDESCL5 starts
  // at 0 and v1 uses neither blend nor safety-check bits). This is the
  // *persistent* layer-0 config -- SHADOW_LOAD_EN is deliberately NOT folded
  // in here; see below.
  const uint32_t descl5_cfg = LCDIFV2_CTRLDESCL5_BPP(LCDIFV2_CTRLDESCL5_BPP_RGB565) |
                              LCDIFV2_CTRLDESCL5_EN;
  LCDIFV2_CTRLDESCL5(0) = descl5_cfg;
  // Trigger the shadow load LAST, once the descriptor is fully programmed
  // (mirrors TriggerLayerShadowLoad(): on real HW this is what pushes the
  // shadowed WIDTH/HEIGHT/PITCH/ADDR/BPP into the active registers used by
  // the scanout DMA, at the next VSYNC). Per the i.MX RT1170 RM (ch.48,
  // sec 48.6.1.16.4, CTRLDESCL5 bit 30): "Hardware will automatically clear
  // this bit, when the shadow registers are loaded to the active control
  // registers" -- i.e. SHADOW_LOAD_EN is a one-shot trigger, not persisted
  // config, so it is excluded from descl5_cfg and masked out of the
  // readback verify below (a naive == compare could spuriously fail on real
  // HW depending on VSYNC timing; QEMU's model stores it as plain RW and
  // never clears it, which is exactly the kind of HW-only failure mode this
  // avoids).
  LCDIFV2_CTRLDESCL5(0) |= LCDIFV2_CTRLDESCL5_SHADOW_LOAD_EN;

  // Turn the display on (mirrors EnableDisplay(true), called after the
  // layer is configured).
  LCDIFV2_DISP_PARA |= LCDIFV2_DISP_PARA_DISP_ON;

  // === Verify by register readback ============================================
  // LCDIFV2_OK is "the driver programmed the registers correctly" -- proven
  // by reading every register just written back and comparing against the
  // SAME locals used for the writes above (not a second, independently
  // spelled-out expectation -- that duplication is exactly what convention
  // #2 exists to prevent), NOT a pixel checksum (that needs a painted
  // framebuffer + a live scanout path, which is Task 13). See lcdifv2.h /
  // the file header above for what QEMU's plain-RW-register model does and
  // does not prove.
  return (LCDIFV2_CTRLDESCL1(0) == descl1) &&
         (LCDIFV2_CTRLDESCL3(0) == descl3) &&
         (LCDIFV2_CTRLDESCL4(0) == descl4) &&
         ((LCDIFV2_CTRLDESCL5(0) & ~LCDIFV2_CTRLDESCL5_SHADOW_LOAD_EN) == descl5_cfg) &&
         (LCDIFV2_DISP_SIZE    == disp_size);
}

#endif
