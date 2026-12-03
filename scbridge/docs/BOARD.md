# Waveshare RP2350-USB-A

Source: <https://www.waveshare.com/wiki/RP2350-USB-A>

## Specs

- MCU: RP2350 (dual Cortex-M33 + dual Hazard3 RISC-V), 150 MHz
- SRAM: 520 KB; Flash: 2 MB onboard
- GPIO: 15 led out; SPI×2, I2C×2, UART×2, ADC×4, 14 PWM
- USB:
  - **Type-C** — native USB (RP2350 USB0), USB 2.0/1.1
  - **Type-A** — USB expansion port via **PIO-USB**, USB 2.0/1.1
- LDO: 500 mA
- Drag-and-drop UF2 flashing (BOOT button + reset sequence)
- Castellated edges (can be soldered into a carrier/enclosure later)

## Our topology

```
 host PC ◀── Type-C (native USB, TinyUSB HID device: Xbox 360 0x045E:0x028E)
                [ RP2350-USB-A ]
                SC2015 ◀── Type-A (PIO-USB, Pico-PIO-USB host: HID reports)
```

Both roles run simultaneously — same pattern as the Waveshare
`Host_hid_to_device_cdc` demo (host on the PIO-USB port, device on the
native USB port).

## ⚠️ R13 caveat (read before first plug-in)

From the Waveshare FAQ (verbatim):

> 1. In PIO-USB host mode, is hot-swapping supported?
>    → Yes, but **resistor R13 must be removed**.
> 2. In PIO-USB host mode, there is no response after connecting a keyboard
>    or mouse?
>    → The connected keyboard or mouse may be a USB **low-speed** device, so
>    **resistor R13 must be removed**.
> 3. Note that after removing resistor R13, the PIO-USB port cannot be used
>    as a device.

Interpretation: the schematic (Type-A section, connector J1) shows
`R11 27R`, `R12 27R` (series resistors on D+/D-) and **`R13 1.5K`**,
annotated `NC / 1.5K` — i.e. the design offers the choice of leaving it
unpopulated (NC) or populating it with 1.5K; Waveshare ships it populated.
The extra 1.5K bias/load on the data line interferes with the PIO-USB host's
bit-banged PHY (K/J states, reset, detection) for low/full-speed devices.
Low/full-speed devices (typical gamepads; the SC 2015 is almost certainly
one of these) may fail to enumerate with it in place.

**Action plan:** try M0.2 with R13 intact first. If the SC does not
enumerate: desolder R13 (1 × SMD resistor, location marked in the FAQ
image). We will never use the Type-A port as a device, so the trade-off is
acceptable.

## Power

- SC is powered from the Type-A VBUS (board LDO 500 mA).
- SC 2015 USB draw is modest; verify in M0.4 (if the board browns out,
  feed 5 V to the board's VIN instead of through the Type-C data cable).

## Build notes

- Pico SDK **2.1.0**, Pico-PIO-USB **0.5.3** (versions from the Waveshare demo).
- Known workaround from the wiki when compiling the host demo with TinyUSB:
  comment out the `return` statements in
  `SDK/lib/tinyusb/src/portable/raspberrypi/pio_usb/hcd_pio_usb.c`
  (`hcd_edpt_abort_xfer`, `hcd_frame_number`) — apply only if we hit the
  same symptom the demo did.
- Flashing: hold BOOT + press reset → release reset → release BOOT →
  copy `.uf2` to the `RP2350` mass-storage volume (or via our CDC/serial
  tooling later).

## References

- Schematic: <https://files.waveshare.com/wiki/RP2350-USB-A/RP2350-USB-A.pdf>
- Waveshare demo (Pico-PIO-USB based, incl. `Host_hid_to_device_cdc`):
  <https://files.waveshare.com/wiki/RP2350-USB-A/RP2350-USB-A.zip>
- Pico-PIO-USB: <https://github.com/sekigon-gonnoc/Pico-PIO-USB>
- OGX-Mini (MegaCade) — targets this exact board, PIO-USB host gamepads:
  <https://github.com/MegaCadeDev/OGX-Mini-2026>
- HID Remapper (jfedor2) — linked in the wiki's user projects, SC support:
  <https://github.com/jfedor2/hid-remapper>
