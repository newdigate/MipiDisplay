/* soc/lcdifv2.cpp - LCDIFv2 layer scanout for a MIPI-DSI panel on the i.MX
 *                   RT1176 (panel-independent; geometry from panel_config.h)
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
 * match this library's other drivers (display_clock.cpp, mipi_dsi.cpp).
 *
 * v1 scope (YAGNI): layer 0 only, one framebuffer, one format per build
 * (derived from PANEL_BYTES_PER_PIXEL -- RGB565 or ARGB8888), no CSC/blend/
 * CLUT/multi-layer/interrupts. The other registers LCDIFV2_ResetRegister() would
 * default (INT_ENABLE, CSC_COEF, CTRLDESCL2/6, layers 1-7) are left
 * untouched -- v1 never uses them, and the reset+out-of-reset CTRL bracket
 * plus fully specifying every register this single-layer scanout
 * DOES need is a complete, self-sufficient bring-up regardless of what
 * SW_RESET zeroes.
 *
 * === PANEL TIMING (RPi 7" v1.1) =============================================
 * The modeline is NOT spelled out here: it lives in panel_config.h, the one
 * place mipi_dsi.cpp also reads it from, so the LCDIFv2 registers and the DSI
 * DPI blanking cannot drift apart.  It is NXP's validated RPi-7" modeline
 * (display_support.c, DEMO_PANEL_RASPI_7INCH): HSW 20 / HFP 70 / HBP 23,
 * VSW 2 / VFP 7 / VBP 21, i.e. PANEL_HTOTAL 913 x PANEL_VTOTAL 510.
 * LCDIFv2's HSYN_PARA/VSYN_PARA encode front-porch/pulse-width/back-porch
 * (FP/PW/BP) directly (see LCDIFV2_SetDisplayConfig() in fsl_lcdifv2.c), so
 * those six numbers go in as-is.  At the ROOT70 pixel clock display_clock.h
 * defines (VIDEO_PLL 670.5 MHz / 24 = 27,937,500 Hz) that modeline refreshes at
 * 27,937,500 / (913 * 510) = 59.99936 Hz.
 *
 * WHY NOT the mainline-Linux modeline (HFP 1 / HSW 2 / HBP 46, htotal 849)
 * this file used through Task 10: it is arithmetically UNUSABLE through this
 * SoC's DSI host.  DSI_SetDpiConfig() converts each horizontal blanking period
 * to DSI bytes and subtracts that period's packet overhead (HFP 12 B, HBP
 * 10 B, HSA 10 B -- fsl_mipi_dsi.c); a 1-pixel front porch cannot carry 12
 * bytes at ANY legal bit rate (it would need a 2.49 GHz bit clock against a
 * 1.5 GHz VCO ceiling).  The mainline numbers are what the Raspberry Pi's own
 * VC4 DSI host emits and are not representable here, so the whole pipeline
 * (this file, display_clock.cpp's ROOT70, mipi_dsi.cpp's DPI blanking) is
 * aligned on NXP's longer-blanking modeline instead -- the one NXP validated
 * against this panel on this SoC.  See the "DPI H-TIMING" block in
 * mipi_dsi.cpp for the full arithmetic.
 *
 * Signal polarity: DEMO_LCDIF_POL_FLAGS (display_support.c, the
 * DEMO_DISPLAY_CONTROLLER_LCDIFV2 branch) is
 *   kLCDIFV2_DataEnableActiveHigh | kLCDIFV2_VsyncActiveLow |
 *   kLCDIFV2_HsyncActiveLow | kLCDIFV2_DriveDataOnFallingClkEdge
 * whose enumerators are (fsl_lcdifv2.h _lcdifv2_polarity_flags)
 * 0 / CTRL_INV_VS / CTRL_INV_HS / CTRL_INV_PXCK -- i.e. CTRL bits 1, 0 and 3
 * (LCDIFV2_CTRL_INV_VS / _INV_HS / _INV_PXCK in imxrt1176.h).  The two sync
 * bits are not optional: the DSI host is configured kDSI_DpiVsyncActiveLow |
 * kDSI_DpiHsyncActiveLow (mipi_dsi.cpp), so leaving LCDIFv2 at its all-clear
 * ACTIVE-HIGH default -- which is what this file did through Task 10 -- feeds
 * the DSI inverted sync.  INV_PXCK comes from the same validated constant and
 * fixes which clock edge the DPI path samples LCDIFv2's data on; it has no DSI
 * -side counterpart to cross-check, so it is transcribed, not derived.
 *
 * HW-to-confirm at Task 14: the Task-7 QEMU LCDIFv2 model
 * (qemu2/hw/display/imxrt_lcdifv2.c) is a plain RW register file + SDRAM
 * scanout -- it does not check DISP_SIZE/HSYN_PARA/VSYN_PARA/CTRL against any
 * real timing, so the modeline, the 59.999 Hz refresh and the polarity above
 * are all unverified until they reach the real TC358762/panel.
 * =============================================================================
 */
#include "lcdifv2.h"
#include "panel_config.h"
#if defined(__IMXRT1176__)

/* The v7 depth probe's definition -- see lcdifv2.h. */
extern "C" const uint32_t PANEL_BPP_PROBE(PANEL_BYTES_PER_PIXEL) = PANEL_BYTES_PER_PIXEL;

namespace {
// Panel geometry, the modeline and the framebuffer layout all come from
// panel_config.h -- PANEL_WIDTH / PANEL_HEIGHT / PANEL_H{FP,SW,BP} /
// PANEL_V{FP,SW,BP} / PANEL_PITCH_BYTES / PANEL_FB_BYTES.  The stride and size
// used to be local constants here; they moved out when Task 13's PXP fill
// became a second consumer of the same stride (see panel_config.h).  Only the
// things that are genuinely LCDIFv2's own are declared here.

// Line order RGB (kLCDIFV2_LineOrderRGB in the SDK enum) = field value 0.
constexpr uint32_t LINE_ORDER_RGB = 0u;

// Signal polarity -- DEMO_LCDIF_POL_FLAGS (display_support.c) expanded through
// fsl_lcdifv2.h's _lcdifv2_polarity_flags enumerators (see the file header):
//   kLCDIFV2_DataEnableActiveHigh      = 0
//   kLCDIFV2_VsyncActiveLow            = LCDIFV2_CTRL_INV_VS   (bit 1)
//   kLCDIFV2_HsyncActiveLow            = LCDIFV2_CTRL_INV_HS   (bit 0)
//   kLCDIFV2_DriveDataOnFallingClkEdge = LCDIFV2_CTRL_INV_PXCK (bit 3)
// The two sync bits are what make LCDIFv2 agree with the DSI host's
// kDSI_Dpi{V,H}syncActiveLow config (mipi_dsi.cpp).
constexpr uint32_t CTRL_POLARITY = LCDIFV2_CTRL_INV_VS | LCDIFV2_CTRL_INV_HS |
                                   LCDIFV2_CTRL_INV_PXCK;

// ALIGNMENT: extmem_malloc only 4-byte-aligns (it returned 0x8000000C); a base
// that unaligned makes the LCDIFv2's AXI burst fetch straddle cache-line
// boundaries, so the scanout base is rounded up to 64 bytes -- over-allocate a
// cache line and round up. File-scope (not local to lcdifv2Begin()) so
// lcdifv2AllocAltFramebuffer() can mirror the same allocation exactly instead
// of duplicating the value.
constexpr uint32_t FB_ALIGN = 64u;
}  // namespace

bool lcdifv2Begin(uint16_t **fb) {
  *fb = nullptr;

  // Framebuffer: single buffer in SDRAM (extmem_malloc), format derived from
  // PANEL_BYTES_PER_PIXEL (RGB565 or ARGB8888) -- reachable
  // by both LCDIFv2 (scanout reads, here) and PXP (fill writes, Task 13);
  // must NOT land in OCRAM/DTCM. Not zeroed/painted here: Task 8 only proves
  // the LCDIFv2 registers are programmed correctly (register readback,
  // below) -- pixel content is Task 13's job (fillScreen(), via PXP).
  //
  // ALIGNMENT: extmem_malloc only 4-byte-aligns (it returned 0x8000000C); a
  // base that unaligned makes the LCDIFv2's AXI burst fetch straddle cache-line
  // boundaries, so the scanout base is rounded up to FB_ALIGN (file-scope,
  // above) -- over-allocate a cache line and round up.  (PXP writes and FB_SUM
  // use the SAME aligned pointer, so nothing downstream sees the padding.)
  // NOTE (Task 14): alignment was first SUSPECTED as the cause of the
  // backlit-white panel and fixed here, but on HW it did NOT clear the
  // display-FIFO underrun -- the real cause was a missing
  // CTRLDESCL5.SAFETY_EN (see the layer-config write below).  The 64-byte
  // alignment is kept anyway: it is correct AXI-burst practice regardless.
  uint8_t *raw = (uint8_t *)extmem_malloc(PANEL_FB_BYTES + FB_ALIGN);
  if (!raw) return false;
  uint16_t *buf =
      (uint16_t *)(((uintptr_t)raw + (FB_ALIGN - 1u)) & ~(uintptr_t)(FB_ALIGN - 1u));
  *fb = buf;   // stored even if the register verify below fails -- see the
               // header comment (no-rollback, matches attinyBegin()).
  // NOTE (Task 14): setting the LCDIFv2 NIC-301 AXI QoS to max (GPV0 0x41045100
  // /104) also did NOT clear the display-FIFO underrun, so it is NOT done here
  // -- the underrun was never a SEMC bandwidth / AXI-QoS problem (that lead was
  // chased and ruled out on HW), it was the missing CTRLDESCL5.SAFETY_EN below.
  // The QoS write also targets an address the QEMU machine does not model, which
  // would need adding there first.  See the memory note
  // rt1176-rpi-display-hw-bringup for the full diagnosis.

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
  const uint32_t hsyn_para = LCDIFV2_HSYN_PARA_FP_H(PANEL_HFP) |
                             LCDIFV2_HSYN_PARA_PW_H(PANEL_HSW) |
                             LCDIFV2_HSYN_PARA_BP_H(PANEL_HBP);
  LCDIFV2_HSYN_PARA = hsyn_para;
  const uint32_t vsyn_para = LCDIFV2_VSYN_PARA_FP_V(PANEL_VFP) |
                             LCDIFV2_VSYN_PARA_PW_V(PANEL_VSW) |
                             LCDIFV2_VSYN_PARA_BP_V(PANEL_VBP);
  LCDIFV2_VSYN_PARA = vsyn_para;
  // Line order only; background color and DISP_MODE stay at their POR
  // default (0) -- unused with one opaque full-screen layer. DISP_ON is set
  // later, once layer 0 is fully configured (mirrors EnableDisplay() being
  // called last).
  LCDIFV2_DISP_PARA = LCDIFV2_DISP_PARA_LINE_PATTERN(LINE_ORDER_RGB);
  // Signal polarity (mirrors LCDIFV2_SetDisplayConfig()'s CTRL write of
  // config->polarityFlags).  Every other CTRL bit stays clear, so a plain
  // assignment is the whole polarity config -- see CTRL_POLARITY above.
  LCDIFV2_CTRL = CTRL_POLARITY;

  // === Layer 0: WIDTH/HEIGHT, PITCH, buffer ADDR ==============================
  // Mirrors LCDIFV2_SetLayerSize() + _SetLayerBufferConfig()'s stride write +
  // _SetLayerBufferAddr(). Position (CTRLDESCL2, POSX/POSY) is left at its
  // POR default 0/0 -- the only layer, full-screen, no offset. Each written
  // value is hoisted into a local first, same single-source-of-truth pattern
  // as disp_size above.
  const uint32_t descl1 = LCDIFV2_CTRLDESCL1_WIDTH(PANEL_WIDTH) |
                          LCDIFV2_CTRLDESCL1_HEIGHT(PANEL_HEIGHT);
  LCDIFV2_CTRLDESCL1(0) = descl1;
  const uint32_t descl3 = LCDIFV2_CTRLDESCL3_PITCH(PANEL_PITCH_BYTES);
  LCDIFV2_CTRLDESCL3(0) = descl3;
  // SDK's LCDIFV2_SetLayerBufferAddr() passes the address through
  // LCDIFV2_ADDR_CPU_2_IP(), which resolves to a plain passthrough on parts
  // without a registered Local/DMA address-alias table (fsl_lcdifv2.h) --
  // true here (flat 32-bit physical map) and already what the Task-7 probe
  // validated, so no transform is needed.
  const uint32_t descl4 = (uint32_t)buf;
  LCDIFV2_CTRLDESCL4(0) = descl4;

  // Scanout format (derived from the panel config below) + SAFETY_EN + enable
  // the layer DMA (mirrors
  // SetLayerBufferConfig's BPP field + its mandatory SAFETY_EN, then
  // EnableLayer(), condensed into one write since CTRLDESCL5 starts at 0 and
  // v1 uses no blending). This is the *persistent* layer-0 config --
  // SHADOW_LOAD_EN is deliberately NOT folded in here; see below.
  //
  // SAFETY_EN is NOT optional here (Task-14 HW root cause of the backlit-white
  // panel). The layer leaves AB_MODE at its POR default 0b00 = "No alpha
  // Blending", and the i.MX RT1170 RM (rev.5, CTRLDESCL5 AB_MODE field table)
  // states that case as "The SAFETY_EN bit need set to 1". NXP's
  // LCDIFV2_SetLayerBufferConfig() enforces exactly this: `if (AB_MODE == 0)
  // reg |= SAFETY_EN`. Omitting it leaves an invalid single-opaque-layer
  // config whose display FIFO underruns every frame (LCDIFV2_INT_STATUS_D0
  // [UNDERRUN] re-latches; sync still emitted so the panel is backlit but
  // shows no valid pixels = white). Setting SAFETY_EN is the fix -- it was NOT
  // a SEMC bandwidth / AXI-QoS / framebuffer-alignment problem (all three were
  // ruled out on HW first; see the memory note rt1176-rpi-display-hw-bringup).
  // v7: the scanout format DERIVES from the panel's bytes-per-pixel --
  // panel_config.h is the single source of truth for format and geometry both.
  constexpr uint32_t descl5_bpp = (PANEL_BYTES_PER_PIXEL == 2)
      ? LCDIFV2_CTRLDESCL5_BPP_RGB565
      : LCDIFV2_CTRLDESCL5_BPP_ARGB8888;
  const uint32_t descl5_cfg = LCDIFV2_CTRLDESCL5_BPP(descl5_bpp) |
                              LCDIFV2_CTRLDESCL5_SAFETY_EN |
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
  // readback verify below (a naive == compare could spuriously fail
  // depending on VSYNC timing.  Since qemu2 6a7e95aaac the model also
  // latches at vsync and self-clears the bit, so BOTH sides now clear it --
  // the mask stays because WHEN it clears is still timing the verify must
  // not race).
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
         (LCDIFV2_DISP_SIZE    == disp_size) &&
         (LCDIFV2_HSYN_PARA    == hsyn_para) &&
         (LCDIFV2_VSYN_PARA    == vsyn_para) &&
         (LCDIFV2_CTRL         == CTRL_POLARITY);
}

// === v4 double-buffer primitives ============================================
// See lcdifv2.h for the contract. lcdifv2Begin() stays v1 (single buffer,
// untouched) -- these are additive.

uint16_t *lcdifv2AllocAltFramebuffer() {
  // Mirrors lcdifv2Begin()'s allocation exactly: extmem_malloc only 4-byte
  // aligns, so over-allocate and round up to FB_ALIGN for the AXI burst fetch.
  // CALL ONCE: there is no free path, so a repeat caller leaks the previous
  // buffer.  The one intended caller (lvgl_mipi_panel_create_db) allocates
  // per create; creating displays repeatedly was never in scope.
  uint8_t *raw = (uint8_t *)extmem_malloc(PANEL_FB_BYTES + FB_ALIGN);
  if (!raw) return nullptr;
  uint16_t *fb = (uint16_t *)(((uintptr_t)raw + FB_ALIGN - 1) &
                              ~(uintptr_t)(FB_ALIGN - 1));
  memset(fb, 0, PANEL_FB_BYTES);
  return fb;
}

void lcdifv2FlipTo(const uint16_t *fb) {
  LCDIFV2_CTRLDESCL4(0) = (uint32_t)(uintptr_t)fb;
  // One-shot trigger; hardware latches at the next vsync and self-clears.
  LCDIFV2_CTRLDESCL5(0) |= LCDIFV2_CTRLDESCL5_SHADOW_LOAD_EN;
}

void lcdifv2VsyncArm()  { LCDIFV2_INT_STATUS_D0 = LCDIFV2_INT_VSYNC; }
bool lcdifv2VsyncSeen() { return (LCDIFV2_INT_STATUS_D0 & LCDIFV2_INT_VSYNC) != 0; }

bool lcdifv2FlipLatched() {
  return (LCDIFV2_CTRLDESCL5(0) & LCDIFV2_CTRLDESCL5_SHADOW_LOAD_EN) == 0;
}

static void (*volatile s_vsync_cb)(void) = nullptr;

static void lcdifv2_vsync_isr() {
  // W1C ONLY the vsync bit -- UNDERRUN/VS_BLANK share this register and are
  // read by other diagnostics.  This is also what drops the level IRQ line.
  LCDIFV2_INT_STATUS_D0 = LCDIFV2_INT_VSYNC;
  void (*cb)(void) = s_vsync_cb;
  if (cb) cb();
}

void lcdifv2AttachVsyncInterrupt(void (*cb)(void)) {
  s_vsync_cb = cb;
  attachInterruptVector(IRQ_LCDIFV2, lcdifv2_vsync_isr);
  // 128 = the core's default peripheral priority (IntervalTimer's default).
  NVIC_SET_PRIORITY(IRQ_LCDIFV2, 128);
  NVIC_ENABLE_IRQ(IRQ_LCDIFV2);
  // Enable LAST: no interrupt can arrive before the vector and callback are
  // in place.
  LCDIFV2_INT_ENABLE_D0 |= LCDIFV2_INT_VSYNC;
}

#endif
