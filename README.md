# RPiDisplay

Arduino/Teensyduino-style driver for the **Raspberry Pi 7" Touch Display
(v1.1)** on the NXP i.MX RT1176 (`__IMXRT1176__` only).

Register-level facts (LCDIFv2, MIPI DSI, TC358762, ATtiny88) are transcribed
from cited local sources (NXP BSD SDK headers, RPi kernel drivers, the i.MX
RT1170 Reference Manual) — never code-copied. MIT licensed; see `LICENSE`.

## Status

**v1 skeleton — not yet functional.** This checkout currently holds the
public API surface (`Display.h`) and a stub driver (`Display.cpp`) whose
every entry point fails deterministically (`begin()` returns `false`,
`fillScreen()` does nothing). It exists to prove the build/import plumbing
(`import_evkb_library(RPiDisplay)` in `newdigate/rt1176-evkb`) before any
real register-level driver is written.

Consumed as a manifest library by the `rpi_panel_test` gate in
`rt1176-evkb/examples/display/rpi_panel_test`, which is expected to build
and link against this stub and then fail at runtime with `ATTINY_FAIL` (and
every other stage token `FAIL`) — the intentional "red" of a red/green
bring-up.

## Planned scope (v1)

Light the panel with a single solid color: ATtiny88 power-on over LPI2C1, an
SDRAM RGB565 framebuffer painted via the `PXP` 2D accelerator, LCDIFv2
scanout, a MIPI DSI host in DPI video mode, and TC358762 DSI-to-DPI bridge
init — verified in a full-transport QEMU model and on real glass. Touch
input, partial-frame updates, and additional color depths are out of scope
for v1.

Usage documentation will be written up here once the driver is implemented
and hardware-verified.
