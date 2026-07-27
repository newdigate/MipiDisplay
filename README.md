# MipiDisplay

Arduino/Teensyduino-style MIPI-DSI display driver for the NXP i.MX RT1176
(`__IMXRT1176__` only).

Register-level facts (LCDIFv2, MIPI DSI, VIDEO PLL/CCM, TC358762, ATtiny88) are
transcribed from cited local sources (NXP BSD SDK headers, RPi kernel drivers,
the i.MX RT1170 Reference Manual) — never code-copied. MIT licensed; see
`LICENSE`.

## Layout

```
Display.h  Display.cpp        facade: begin() / fillScreen() / stage status
soc/    lcdifv2.{h,cpp}       LCDIFv2 layer scanout
        mipi_dsi.{h,cpp}      MIPI-DSI host: D-PHY, DPI video mode, APB packet TX
        display_clock.{h,cpp} VIDEO PLL + the three display clock roots
panels/rpi7/  panel_config.h  the panel: identity, modeline, DSI link, clock plan
              tc358762.{h,cpp}  DSI-to-DPI bridge on the RPi panel board
              rpi_attiny.{h,cpp} power/backlight MCU on the RPi panel board
```

`soc/` is **panel-independent**: every panel fact it uses — resolution,
blanking, framebuffer pitch, DSI lane count, DPI video mode, EoTp, which clock
source each root takes, and whether a PLL has to be brought up at all — is read
from the selected panel's `panel_config.h`. No file under `soc/` names a panel.

## Choosing a panel

The panel is a **compile-time** choice, made by which `panels/<name>/` directory
lands on the include path:

```cmake
import_evkb_library(MipiDisplay soc panels/rpi7)
```

`import_arduino_library` compiles and adds to the include path exactly the
library root plus the named subdirectories, so an unselected `panels/*` is never
compiled and `#include "panel_config.h"` resolves to the selected one with no
relative paths anywhere.

Compile-time is the right granularity here, not a limitation: the RT1176 has
exactly **one** MIPI-DSI host, so two DSI panels can never be driven at once.

## Supported panels

| directory | panel |
|---|---|
| `panels/rpi7` | Raspberry Pi 7" Touch Display v1.1 — 800x480 RGB565, 1 DSI lane, ATtiny88 power sequencing over LPI2C1, TC358762 DSI-to-DPI bridge |

## Scope (v1)

Bring the panel up and paint it a solid colour: an SDRAM RGB565 framebuffer
filled via the `PXP` 2D accelerator, LCDIFv2 scanout, a MIPI DSI host in DPI
video mode — verified in a full-transport QEMU model and on real glass by
`rt1176-evkb/examples/display/rpi_panel_test`. Touch input, partial-frame
updates and additional colour depths are out of scope for v1.
