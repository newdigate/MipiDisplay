/* hx8394.cpp - Himax HX8394 MIPI-DSI panel controller init
 *              (RK055HDMIPI4MA0 720x1280, i.MX RT1176)
 *
 * Copyright (c) 2026 Nicholas Newdigate
 * SPDX-License-Identifier: MIT
 *
 * See hx8394.h for the full fact-source attribution, the QEMU-vs-HW split and
 * the ranked HW-TO-CONFIRM list.  In short: every BYTE below, their ORDER and
 * all four DELAYS are transcribed from
 *   mcuxsdk components/video/display/hx8394/fsl_hx8394.c -- HX8394_Init(), the
 *   s_hx8394Cmds[] table and the setmipi[] builder
 *   (Copyright 2021 NXP, SPDX-License-Identifier: BSD-3-Clause)
 * which is the vendor's own bring-up for this panel on this board.  The code is
 * ours; the numbers are hardware facts reproduced with attribution.  No GPL
 * source was consulted.
 */
#include "hx8394.h"
#if defined(__IMXRT1176__)
#include "mipi_dsi.h"
#include "panel_config.h"
#include "panel_gpio.h"

namespace {

// --- DSI data types ---------------------------------------------------------
// fsl_mipi_dsi.h _dsi_tx_data_type.  MIPI_DSI_GenericWrite() picks among the
// first three by PAYLOAD LENGTH -- see dataTypeForLength() below -- and the DCS
// helpers (MIPI_DSI_DCS_EnterSleepMode / MIPI_DSI_DCS_SetDisplayOn) always use
// the no-parameter DCS short write.
constexpr uint8_t DT_GENERIC_SHORT_WRITE_1B = 0x13;  // kDSI_TxDataGenShortWrOneParam
constexpr uint8_t DT_GENERIC_SHORT_WRITE_2B = 0x23;  // kDSI_TxDataGenShortWrTwoParam
constexpr uint8_t DT_GENERIC_LONG_WRITE     = 0x29;  // kDSI_TxDataGenLongWr
constexpr uint8_t DT_DCS_SHORT_WRITE_0P     = 0x05;  // kDSI_TxDataDcsShortWrNoParam

// The suffix on the two short types is the number of DATA BYTES in the packet,
// not the parameter count: a 1-byte payload is opcode-only (0 parameters) and a
// 2-byte payload is opcode + 1 parameter.  Naming them for the byte count is
// what makes the length rule below read as a straight mapping.
constexpr uint8_t dataTypeForLength(uint32_t len) {
  return (len == 1u)   ? DT_GENERIC_SHORT_WRITE_1B
         : (len == 2u) ? DT_GENERIC_SHORT_WRITE_2B
                       : DT_GENERIC_LONG_WRITE;
}

// --- DCS commands -----------------------------------------------------------
// Note DCS 0x29 (set_display_on) and DSI data type 0x29 (generic long write)
// are the same number in two unrelated namespaces -- a coincidence.
constexpr uint8_t DCS_EXIT_SLEEP_MODE = 0x11;
constexpr uint8_t DCS_SET_DISPLAY_ON  = 0x29;

// --- Delays (HX8394_Init(), verbatim) --------------------------------------
constexpr uint32_t DELAY_POWER_MS       = 1u;    // after panel power on
constexpr uint32_t DELAY_RESET_LOW_MS   = 1u;    // reset held asserted
constexpr uint32_t DELAY_RESET_BOOT_MS  = 50u;   // the panel's internal boot
constexpr uint32_t DELAY_SLEEP_OUT_MS   = 120u;  // exit_sleep_mode -> display_on

// --- The unlock and the link configuration ---------------------------------
// SETEXTC: the documented magic key.  Until this arrives the HX8394 discards
// every manufacturer command, so it is unconditionally the first packet sent.
constexpr uint8_t SETEXTC[] = {0xB9, 0xFF, 0x83, 0x94};

// SETMIPI.  fsl_hx8394.c starts from {0xBA, 0x60, 0x03, 0x68, 0x6B, 0xB2, 0xC0}
// and then does `setmipi[1] |= (config->dsiLanes - 1U)`, so parameter 0 is
// 0x60 | (lanes - 1).  Built from the SAME PANEL_DSI_LANES that mipiDsiBegin()
// programs into the host's CFG_NUM_LANES = lanes - 1, which is the whole point:
// the panel and the host cannot be told different lane counts because there is
// only one constant.
constexpr uint8_t SETMIPI_LANES_BASE = 0x60;
constexpr uint8_t SETMIPI[] = {
    0xBA, (uint8_t)(SETMIPI_LANES_BASE | (PANEL_DSI_LANES - 1u)),
    0x03, 0x68, 0x6B, 0xB2, 0xC0,
};
// The OR only encodes the lane count if it does not collide with the rest of
// the byte -- true for 1..4 lanes (0x60 has its low two bits clear), which is
// also the whole range this SoC's D-PHY supports.
static_assert(PANEL_DSI_LANES >= 1u && PANEL_DSI_LANES <= 4u,
              "SETMIPI encodes lanes-1 in the low two bits of parameter 0");
static_assert((SETMIPI_LANES_BASE & 0x03u) == 0u,
              "the lane field must not collide with SETMIPI's base value");

// ===========================================================================
// THE TUNING TABLE -- fsl_hx8394.c s_hx8394Cmds[], transcribed verbatim.
// ===========================================================================
// Panel calibration: gamma curves, power rails, gate/source timing.  These
// values are NOT derivable from anything -- they are properties of this glass,
// published by NXP, and the only correct action is to reproduce them exactly.
//
// ORDER IS LOAD-BEARING.  0xBD is a PAGE/BANK SELECT, so the four 0xBD writes
// and the two 0xB1 writes below are not redundant: the 0xB1 at index 16 lands
// on page 1 because the 0xBD at index 15 selected it, while the 0xB1 at index 1
// lands on the default page.  De-duplicating them, or sorting the table by
// opcode to "tidy" it, silently mis-calibrates the panel.  Do not reorder.
constexpr uint32_t MAX_CMD_BYTES = 59;   // the 0xE0 gamma table, the longest

struct PanelCmd {
  uint8_t len;                     // meaningful bytes in `bytes`
  uint8_t bytes[MAX_CMD_BYTES];    // { opcode, params... }; tail zero-padded
};

constexpr PanelCmd TUNING[] = {
    /*  0 */ {2, {0x36, 0x02}},
    /*  1 */ {11, {0xB1, 0x48, 0x12, 0x72, 0x09, 0x32, 0x54, 0x71, 0x71, 0x57,
                   0x47}},
    /*  2 */ {7, {0xB2, 0x00, 0x80, 0x64, 0x0C, 0x0D, 0x2F}},
    /*  3 */ {22, {0xB4, 0x73, 0x74, 0x73, 0x74, 0x73, 0x74, 0x01, 0x0C, 0x86,
                   0x75, 0x00, 0x3F, 0x73, 0x74, 0x73, 0x74, 0x73, 0x74, 0x01,
                   0x0C, 0x86}},
    /*  4 */ {34, {0xD3, 0x00, 0x00, 0x07, 0x07, 0x40, 0x07, 0x0C, 0x00, 0x08,
                   0x10, 0x08, 0x00, 0x08, 0x54, 0x15, 0x0A, 0x05, 0x0A, 0x02,
                   0x15, 0x06, 0x05, 0x06, 0x47, 0x44, 0x0A, 0x0A, 0x4B, 0x10,
                   0x07, 0x07, 0x0C, 0x40}},
    /*  5 */ {45, {0xD5, 0x1C, 0x1C, 0x1D, 0x1D, 0x00, 0x01, 0x02, 0x03, 0x04,
                   0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x24, 0x25, 0x18,
                   0x18, 0x26, 0x27, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18,
                   0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x20,
                   0x21, 0x18, 0x18, 0x18, 0x18}},
    /*  6 */ {45, {0xD6, 0x1C, 0x1C, 0x1D, 0x1D, 0x07, 0x06, 0x05, 0x04, 0x03,
                   0x02, 0x01, 0x00, 0x0B, 0x0A, 0x09, 0x08, 0x21, 0x20, 0x18,
                   0x18, 0x27, 0x26, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18,
                   0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x25,
                   0x24, 0x18, 0x18, 0x18, 0x18}},
    /*  7 */ {3, {0xB6, 0x92, 0x92}},
    /*  8 */ {59, {0xE0, 0x00, 0x0A, 0x15, 0x1B, 0x1E, 0x21, 0x24, 0x22, 0x47,
                   0x56, 0x65, 0x66, 0x6E, 0x82, 0x88, 0x8B, 0x9A, 0x9D, 0x98,
                   0xA8, 0xB9, 0x5D, 0x5C, 0x61, 0x66, 0x6A, 0x6F, 0x7F, 0x7F,
                   0x00, 0x0A, 0x15, 0x1B, 0x1E, 0x21, 0x24, 0x22, 0x47, 0x56,
                   0x65, 0x65, 0x6E, 0x81, 0x87, 0x8B, 0x98, 0x9D, 0x99, 0xA8,
                   0xBA, 0x5D, 0x5D, 0x62, 0x67, 0x6B, 0x72, 0x7F, 0x7F}},
    /*  9 */ {3, {0xC0, 0x1F, 0x31}},
    /* 10 */ {2, {0xCC, 0x03}},
    /* 11 */ {2, {0xD4, 0x02}},
    /* 12 */ {2, {0xBD, 0x02}},              // page select -> 2
    /* 13 */ {13, {0xD8, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                   0xFF, 0xFF, 0xFF}},       //   on page 2
    /* 14 */ {2, {0xBD, 0x00}},              // page select -> 0
    /* 15 */ {2, {0xBD, 0x01}},              // page select -> 1
    /* 16 */ {2, {0xB1, 0x00}},              //   on page 1 -- NOT the index-1 0xB1
    /* 17 */ {2, {0xBD, 0x00}},              // page select -> 0
    /* 18 */ {8, {0xBF, 0x40, 0x81, 0x50, 0x00, 0x1A, 0xFC, 0x01}},
    /* 19 */ {2, {0xC6, 0xED}},
    /* 20 */ {2, {0x35, 0x00}},
};

constexpr uint32_t TUNING_LEN = sizeof(TUNING) / sizeof(TUNING[0]);
// A dropped command is a BUILD error, not a silent mis-calibration: nothing at
// runtime -- and nothing in the QEMU model, which counts these but never
// inspects them -- would notice the table being one entry short.
static_assert(TUNING_LEN == 21,
              "the transcribed fsl_hx8394.c table is twenty-one commands");
// hx8394LastErrorIndex() reports the failing index as a uint8_t and reserves
// 0xFF for "no index", so the table may never grow past 255 entries.
static_assert(TUNING_LEN < 255u,
              "the tuning index must fit a uint8_t alongside HX8394_NO_INDEX");

// Every payload must fit dsiWrite()'s 256-byte TX FIFO
// (FSL_DSI_TX_MAX_PAYLOAD_BYTE, mipi_dsi.h), and every entry must carry at
// least an opcode.  Checked over the actual table rather than asserted about
// MAX_CMD_BYTES alone, so a future edit that adds a longer command has to move
// the bound deliberately.
constexpr uint32_t DSI_TX_MAX_PAYLOAD_BYTES = 256;
constexpr bool tuningLengthsOk(uint32_t i = 0) {
  return (i >= TUNING_LEN) ||
         ((TUNING[i].len >= 1u && TUNING[i].len <= MAX_CMD_BYTES) &&
          tuningLengthsOk(i + 1u));
}
static_assert(tuningLengthsOk(), "every tuning command must be 1..MAX_CMD_BYTES");
static_assert(MAX_CMD_BYTES <= DSI_TX_MAX_PAYLOAD_BYTES,
              "the 59-byte gamma table must fit dsiWrite()'s TX FIFO");
static_assert(sizeof(SETEXTC) <= DSI_TX_MAX_PAYLOAD_BYTES &&
                  sizeof(SETMIPI) <= DSI_TX_MAX_PAYLOAD_BYTES,
              "SETEXTC/SETMIPI must fit dsiWrite()'s TX FIFO");

// Send one panel command as the DSI packet type its length selects.
bool sendCmd(const uint8_t *bytes, uint32_t len) {
  return dsiWrite(0, dataTypeForLength(len), bytes, len);
}

// Send a DCS command that takes no parameters.
bool sendDcs(uint8_t cmd) {
  return dsiWrite(0, DT_DCS_SHORT_WRITE_0P, &cmd, 1);
}

// --- Failure-point record ---------------------------------------------------
// See hx8394.h for why one bool was not enough.  Held at file scope rather than
// returned through hx8394Init()'s signature so the accessor can be added
// without changing the call, which Display.cpp and the QEMU/HW gates share.
Hx8394Error g_last_error  = HX8394_OK;
uint8_t     g_last_index  = HX8394_NO_INDEX;
uint8_t     g_last_opcode = 0u;

// Record the point hx8394Init() stopped at.  Always returns false, so each
// failure site stays a single `return fail(...)` line and cannot record a
// failure while accidentally continuing.
//
// `opcode` is passed rather than derived: at the GPIO site no packet exists to
// take one from, and at the two DCS sites the opcode is the whole payload.
bool fail(Hx8394Error error, uint8_t opcode, uint8_t index = HX8394_NO_INDEX) {
  g_last_error  = error;
  g_last_opcode = opcode;
  g_last_index  = index;
  return false;
}

}  // namespace

Hx8394Error hx8394LastError()       { return g_last_error; }
uint8_t     hx8394LastErrorIndex()  { return g_last_index; }
uint8_t     hx8394LastErrorOpcode() { return g_last_opcode; }

const char *hx8394ErrorName(Hx8394Error error) {
  switch (error) {
    case HX8394_OK:             return "OK";
    case HX8394_ERR_GPIO:       return "GPIO";
    case HX8394_ERR_SETEXTC:    return "SETEXTC";
    case HX8394_ERR_SETMIPI:    return "SETMIPI";
    case HX8394_ERR_TUNING:     return "TUNING";
    case HX8394_ERR_SLEEP_OUT:  return "SLEEP_OUT";
    case HX8394_ERR_DISPLAY_ON: return "DISPLAY_ON";
  }
  // Unreachable through the enum, but a corrupted value must still print
  // something rather than index off the end of a table.
  return "UNKNOWN";
}

bool hx8394Init() {
  // Clear the record for THIS attempt, so a second call after a failure cannot
  // report the first call's failure point.
  g_last_error  = HX8394_OK;
  g_last_index  = HX8394_NO_INDEX;
  g_last_opcode = 0u;

  // The three out-of-band pins, all left low: power off, reset asserted,
  // backlight off.  Everything below sequences up from that resting state.
  // No packet has been sent at this point, so there is no opcode to name.
  if (!panelGpioBegin()) return fail(HX8394_ERR_GPIO, 0x00u);

  panelPower(true);
  delay(DELAY_POWER_MS);

  panelReset(true);                 // active low: hold the panel in reset
  delay(DELAY_RESET_LOW_MS);
  panelReset(false);                // release
  // The panel BOOTS here.  Commands sent inside this window are silently
  // discarded -- including the SETEXTC unlock, whose loss would take the whole
  // sequence with it.  Do not shorten this.
  delay(DELAY_RESET_BOOT_MS);

  // UNCONDITIONALLY FIRST.  Nothing above sent a packet, and nothing may be
  // inserted before this line: until the unlock lands the controller ignores
  // every manufacturer command that follows.
  if (!sendCmd(SETEXTC, sizeof(SETEXTC))) {
    return fail(HX8394_ERR_SETEXTC, SETEXTC[0]);
  }

  // Tell the panel the lane count the host is actually driving.
  if (!sendCmd(SETMIPI, sizeof(SETMIPI))) {
    return fail(HX8394_ERR_SETMIPI, SETMIPI[0]);
  }

  for (uint32_t i = 0; i < TUNING_LEN; i++) {
    // Bail on the FIRST failure: the table is page-select ordered, so pushing
    // later commands past a dropped one writes them to whichever page the
    // panel happens to be on -- a state the source never describes.
    if (!sendCmd(TUNING[i].bytes, TUNING[i].len)) {
      // Both the index AND the opcode, so the report survives a table edit:
      // an index alone would silently re-point at a different command.
      return fail(HX8394_ERR_TUNING, TUNING[i].bytes[0], (uint8_t)i);
    }
  }

  if (!sendDcs(DCS_EXIT_SLEEP_MODE)) {
    return fail(HX8394_ERR_SLEEP_OUT, DCS_EXIT_SLEEP_MODE);
  }
  // The controller's power-on/charge-pump settling time.  Issuing display_on
  // early lands it on a panel still leaving sleep.
  delay(DELAY_SLEEP_OUT_MS);
  if (!sendDcs(DCS_SET_DISPLAY_ON)) {
    return fail(HX8394_ERR_DISPLAY_ON, DCS_SET_DISPLAY_ON);
  }

  // LAST, and only now.  Every packet above was accepted, so the panel is
  // configured and scanning; lighting it any earlier would produce a lit,
  // blank screen on any failure path above -- a symptom that reads as a
  // framebuffer or timing fault rather than as "the panel init failed".
  panelBacklight(true);
  return true;
}

#endif
