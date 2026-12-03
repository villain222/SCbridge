# Steam Controller 2015 — HID protocol reference

Status: **capture build ready (2026-11-30).** The diagnostic firmware mounts both
28DE:1102 (wired 2015) and 28DE:1142 (wireless receiver) and prints a decoded
0x01 line plus an optional raw dump, so the offsets below can be confirmed on
real hardware before any parser is written. Everything below comes from the
Linux kernel driver `drivers/hid/hid-steam.c` (torvalds/linux), community
captures, and SDL. Byte offsets marked ⚠ need verification against our own
capture.

## Device identity

| Field | Value |
|---|---|
| VID | `0x28DE` (Valve) |
| PID | `0x1102` wired (verified on hardware), `0x1142` wireless receiver |
| Interfaces | wired: 3 — 0 = emulated mouse, 1 = emulated keyboard, 2 = gamepad |
| | wireless receiver: 5 — 0 = keyboard, 1–4 = controller slots |
| Gamepad itf | the only one with a feature report (wired: always 2) |
| USB class | HID, full-speed |
| IMU | streams in the state report; needs the IMU-mode setting (below) |

## State report (64 bytes, report ID `0x01` per community captures ⚠)

Layout confirmed on hardware. The report is the Valve in-report header plus
`ValveControllerStatePacket_t` (SDL, `steam/controller_structs.h`):

| Bytes | Type | Meaning |
|---|---|---|
| 0–1 | u16 | report version = `0x0001` |
| 2 | u8 | report type: 1 = state, 4 = status/battery |
| 3 | u8 | payload length (60 for state) |
| 4–7 | u32 | sequence counter (wraps) |
| 8–10 | bitfield | **buttons + touch flags** (bit table below) |
| 11 | u8 | left trigger, 8-bit |
| 12 | u8 | right trigger, 8-bit |
| 13–15 | — | unused |
| 16–17 | s16 | left pad X — **or left stick X**, see bit 10.3 |
| 18–19 | s16 | left pad Y (sign flipped) — or stick Y |
| 20–21 | s16 | right pad X |
| 22–23 | s16 | right pad Y |
| 24–25 | u16 | **left trigger, 16-bit** (redundant on wired) |
| 26–27 | u16 | **right trigger, 16-bit** |
| 28–29 | s16 | accel X |
| 30–31 | s16 | accel Y |
| 32–33 | s16 | accel Z |
| 34–35 | s16 | gyro pitch (X) |
| 36–37 | s16 | gyro roll (Y) |
| 38–39 | s16 | gyro yaw (Z) |
| 40–47 | s16 ×4 | quaternion W, X, Y, Z |
| 48–59 | — | pad pressure / extra fields (not needed) |

Notes:

- `hid-steam.c`'s comment omits the redundant 16-bit trigger pair at 24/26, so
  every offset after it is four bytes lower there. SDL's struct is correct.
- Bytes 16/18 are *either* left-pad or left-stick values: `data[10]` bit 3 means
  "these are pad coords" and bit 7 means "pad and stick are both active". With
  both clear, 16/18 hold the stick. (Kernel: `steam_do_input_event`.)
- IMU mode `0x14` = raw gyro + quaternion (what sc-controller sends); `0x18` =
  raw accel + gyro and was not accepted by this firmware in testing.
- Gyro full-scale: ±2000 °/s assumed (16 LSB/°/s, same as the 2026). ⚠ verify.

## Button bitmask (bytes 8–15, u64)

Expected members, with exact bits from the kernel's mapping table:

| Bit | Button |
|---|---|
| 8.0 | right trigger fully pressed |
| 8.1 | left trigger fully pressed |
| 8.2 | right shoulder (RB) |
| 8.3 | left shoulder (LB) |
| 8.4 | Y |
| 8.5 | B |
| 8.6 | X |
| 8.7 | A |
| 9.0 | left pad up (dpad) |
| 9.1 | left pad right |
| 9.2 | left pad left |
| 9.3 | left pad down |
| 9.4 | view |
| 9.5 | Steam |
| 9.6 | menu |
| 9.7 | left grip |
| 10.0 | right grip |
| 10.1 | left pad pressed (touch/click) |
| 10.2 | right pad pressed |
| 10.3 | left pad touched |
| 10.4 | right pad touched |
| 10.6 | left stick click (L3) |

## Output / feature reports (for M3 rumble)

From `hid-steam.c` (pre-2026 controllers are "the only ones with a feature
report"):

- `ID_TRIGGER_HAPTIC_PULSE` — single haptic pulse (pad, duration, interval,
  count, gain)
- trigger rumble command — left/right intensity, speeds, gains
- Exact command IDs/bytes: pull from `hid-steam.c` when implementing M3.

## Init sequence (verified on hardware)

`SET_REPORT` class request, `wValue = 0x0300` (feature, ID 0), `wIndex = 2`,
`wLength = 64`, **command at byte 0** — the gamepad interface has one 64-byte
vendor input and one 64-byte vendor output report, no report IDs. A 0x00 prefix
(as used for the 2026) and 65-byte lengths are ACKed but ignored.

One CONFIGURE packet carries the whole block (this is what sc-controller sends):

```
0x87 0x15                      SET_SETTINGS, 21 payload bytes
  0x32 0x58 0x02               sleep timeout = 600 s
  0x18 0x00 0x00
  0x31 0x02 0x00               wireless packet version = 2
  0x08 0x07 0x00               right trackpad mode = NONE
  0x07 0x07 0x00               left trackpad mode = NONE
  0x30 0x14 0x00               IMU mode = raw gyro | quaternion
  0x2e 0x00 0x00               raw joystick off
```

then `0x81` (`CLEAR_DIGITAL_MAPPINGS`) to stop the emulated keyboard/mouse.

Single-register writes such as `0x87 03 30 18 00` are accepted but not applied
on this firmware. IMU mode `0x14` works; `0x18` (accel + gyro) was not accepted.

Read-back: not supported. `GET_REPORT` on this interface returns a zero-length
packet, so there is no way to read the settings back; the IMU fields appearing
in the state report are the confirmation.

## Button translation (firmware)

The 2015 bits are translated into the 2026 bit positions in `bridge.c`
(`sc2015_buttons`), so one profile button map, gyro gate, trim chord and boot
chord work for both controllers:

| 2015 bit | Meaning | 2026 bit |
|---|---|---|
| 8.0 / 8.1 | trigger fully pressed (R / L) | `0x00800000` / `0x08000000` |
| 8.2 / 8.3 | RB / LB | bit 9 / bit 19 |
| 8.4–8.7 | Y, B, X, A | bits 3, 1, 2, 0 |
| 9.0–9.3 | d-pad up/right/left/down | bits 13, 11, 12, 10 |
| 9.4 / 9.5 / 9.6 | view / Steam / menu | bits 6, 16, 14 |
| 9.7 | left grip | L4 (bit 17) |
| 10.0 | right grip | R4 (bit 7) |
| 10.1 / 10.2 | left / right pad click | L3 / R3 |
| 10.3 / 10.4 | left / right pad touched | `0x02000000` / `0x00200000` |
| 10.6 | left stick click | L3 (bit 15) |

## Runtime path

`handle_2015_state()` builds a synthetic 64-byte buffer in the 2026 layout
(left pad 18/20, right pad 24/26, accel 34/36/38, gyro 40/42/44), so
`pad_to_stick()` and `gyro_to_stick()` are reused unchanged. Left pad and left
stick share 16/18; SDL's rule (bit 10.3 = pad, bit 10.7 = both) decides which.
Left/right stick outputs are then assembled exactly like the 2026 path.

## What the 2015 SC needs (vs 2026 Triton)

- A 64-byte SET_REPORT with the command at byte 0 (the 2026 uses report ID 1 at
  byte 0 and 63-byte payloads).
- Trackpad modes and IMU mode wrapped in one 21-byte CONFIGURE block, not
  separate writes.
- Only the gamepad interface (itf 2 on the wired unit) may be used as the state
  source; interfaces 0 and 1 are the emulated keyboard and mouse.

## Sources

- `drivers/hid/hid-steam.c` — <https://github.com/torvalds/linux/blob/master/drivers/hid/hid-steam.c>
- `sc-controller` `scc/drivers/sc_dongle.py` + `sc_by_cable.py` — the working
  wired-2015 CONFIGURE packet and framing
- SDL `src/joystick/hidapi/steam/controller_structs.h` — wire state struct
- Community capture notes (tandemonium-controller-lab issue #8)
- SDL Triton driver (for the 2026 path) — <https://github.com/libsdl-org/SDL>
- OpenSteamController (greggersaurus) — 2015 hardware/RE background
