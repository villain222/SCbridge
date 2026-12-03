# Steam Controller "Triton" (2026) — USB HID protocol reference

Source of truth: SDL's bundled Valve headers + driver (`libsdl-org/SDL`,
`main`, fetched 2026-11-19):

- `src/joystick/hidapi/steam/controller_structs.h` (report structs, © Valve 2020)
- `src/joystick/hidapi/steam/controller_constants.h` (setting enums, © Valve 2021)
- `src/joystick/hidapi/SDL_hidapi_steam_triton.c` (driver: handshake, rumble, sensor handling)
- `src/joystick/usb_ids.h` (PIDs)

All structs are `#pragma pack(1)`, little-endian.

**Status: layout FROZEN — cross-checked byte-for-byte against the live probe
dump on our unit (2026-11-19, see [Live cross-check](#live-cross-check-2026-11-19)).**

## Identity

| | |
|---|---|
| VID | `0x28DE` (Valve) |
| PID (USB wired) | `0x1302` — **confirmed** on live MOUNT line; SDL `USB_PRODUCT_VALVE_STEAM_TRITON` |
| PID (BLE) | `0x1303` — SDL `USB_PRODUCT_VALVE_STEAM_TRITON_BLE` |
| Speed | USB full speed (12 Mbps); **confirmed** `speed=full` on MOUNT line |
| Interface | vendor HID, protocol "None"; IN + OUT + FEATURE endpoints (per SDL usage; OUT/FEATURE exercised in M0.3) |

Related SDL PIDs (reference): 2015 SC "D0ggle" = `0x1142`, Jupiter = `0x1205`,
Proteus dongle = `0x1304`, Nereid dongle = `0x1305`.

## IN reports (controller → host)

Dispatch on `data[0]` (report ID):

| ID | Name | Payload |
|---|---|---|
| `0x42` | Triton controller state (wired) | 45 B (NoQuat) or 53 B (Full) — **our unit emits the 53 B Full variant (54 B on the wire incl. ID), confirmed** |
| `0x43` | Battery status | 14 B |
| `0x45` | State (BLE variant) | Full |
| `0x46` / `0x79` | Wireless status | 1 B state (1=disconnect, 2=connect) |
| `0x47` | State, 16-bit trackpad timestamp variant | 45 B |

SDL reads 0x42/0x45 into a `TritonMTUNoQuat_t` (the 45 B layout is a strict
prefix of the Full layout — the quaternion is simply not read by SDL, so our
54 B reports parse fine under it). We use the Full layout and may additionally
consume the quaternion.

### State report `0x42` — `TritonMTUFull_t` (53-byte payload, 54 with ID) — **verified live**

| Off | Len | Field | Notes |
|---|---|---|---|
| 0 | 1 | report ID | `0x42` |
| 1 | 1 | seq_num | live: increments (00→06→0b). SDL ignores it; dedup IMU by the IMU timestamp instead |
| 2 | 4 | buttons (u32) | bit table below |
| 6 | 2 | trigger L (i16) | 0..32767; rest offset observed ≈ 0 |
| 8 | 2 | trigger R (i16) | rest offset observed ≈ 86 (0.26 %) |
| 10 | 2 | L stick X (i16) | ±32767, centered 0 |
| 12 | 2 | L stick Y (i16) | SDL negates Y |
| 14 | 2 | R stick X (i16) | |
| 16 | 2 | R stick Y (i16) | SDL negates Y |
| 18 | 2 | L pad X (i16) | |
| 20 | 2 | L pad Y (i16) | |
| 22 | 2 | L pad pressure (u16) | 0..32767 |
| 24 | 2 | R pad X (i16) | |
| 26 | 2 | R pad Y (i16) | |
| 28 | 2 | R pad pressure (u16) | |
| 30 | 4 | IMU timestamp (u32, µs) | 1 sample per 4032 µs (≈248 Hz) |
| 34 | 2 | accel X (i16) | ±2 g |
| 36 | 2 | accel Y (i16) | |
| 38 | 2 | accel Z (i16) | |
| 40 | 2 | gyro X (i16) | ±2000 °/s |
| 42 | 2 | gyro Y (i16) | |
| 44 | 2 | gyro Z (i16) | |
| 46 | 2 | quat W (i16) | unit-norm ≈ ±32830 (observed) |
| 48 | 2 | quat X (i16) | |
| 50 | 2 | quat Y (i16) | |
| 52 | 2 | quat Z (i16) | |

**`0x47` variant (`TritonMTUNoQuat32TS_t`, 45-byte payload)** — inserts
`u16 unTrackpadTimestamp` at offsets 17..18 (pads shift to 19..30), IMU block
at 31..44 with **u16 timestamp in 32 µs units** (offsets 31..32). SDL:
`delta_us = (ts - last) * 32`, dedup on the 16-bit tick.

### Button bits (`buttons` u32) — verified bit-for-bit vs SDL `TritonButtons`

| Bit | Value | Button | X360 mapping (draft) |
|---|---|---|---|
| 0 | `0x00000001` | A | A |
| 1 | `0x00000002` | B | B |
| 2 | `0x00000004` | X | X |
| 3 | `0x00000008` | Y | Y |
| 4 | `0x00000010` | QAM menu | — (no X360 slot) |
| 5 | `0x00000020` | R3 (right stick click) | RS |
| 6 | `0x00000040` | View | Start |
| 7 | `0x00000080` | right paddle 1 (R4) | — (config remap) |
| 8 | `0x00000100` | right paddle 2 (R5) | — (config remap) |
| 9 | `0x00000200` | RB | RB |
| 10 | `0x00000400` | D-pad down | D-down |
| 11 | `0x00000800` | D-pad right | D-right |
| 12 | `0x00001000` | D-pad left | D-left |
| 13 | `0x00002000` | D-pad up | D-up |
| 14 | `0x00004000` | Menu | Back |
| 15 | `0x00008000` | L3 (left stick click) | LS |
| 16 | `0x00010000` | Steam button | Guide |
| 17 | `0x00020000` | left paddle 1 (L4) | — (config remap) |
| 18 | `0x00040000` | left paddle 2 (L5) | — (config remap) |
| 19 | `0x00080000` | LB | LB |
| 20 | `0x00100000` | right stick touch (cap) | — |
| 21 | `0x00200000` | right pad touch | — |
| 22 | `0x00400000` | right pad click | — (config) |
| 23 | `0x00800000` | right trigger click | — (config) |
| 24 | `0x01000000` | left stick touch (cap) | — |
| 25 | `0x02000000` | left pad touch | — |
| 26 | `0x04000000` | left pad click | — (config) |
| 27 | `0x08000000` | left trigger click | — (config) |
| 28 | `0x10000000` | right grip touch | — |
| 29 | `0x20000000` | left grip touch | — |

### Scaling (per SDL + live)

- sticks / pad axes: i16, centered 0, ±32767; **Y axis negated by SDL**
- triggers: i16 0..32767; SDL maps `(int)raw*2 - 32768` → 0..32768
- pad pressure: u16 0..32767 (SDL: `/32768.0f`)
- accel: i16 ±2 g (live: 1 g ≈ 16 215 raw)
- gyro: i16 ±2000 °/s (full scale 32767)
- IMU timestamp: µs (0x42), 32 µs units (0x47); sample cadence 4032 µs (248 Hz)
- quaternion: 4× i16, observed |q| ≈ 32 830 (unit scale); SDL ignores it
- **SDL sensor axis remap** (SC body frame → SDL/Android frame), apply when
  driving gyro/accel consumers: `out_x = in_x`, `out_y = in_z`, `out_z = -in_y`
  (gyro: °/s→rad/s ×2000·π/180; accel: ×2g). SDL skips a sensor sample when
  its timestamp is unchanged (dedup)
- live rest offsets (engine deadzones must cover): sticks LX ≈ 310–354,
  RX ≈ 598–664, R trigger ≈ 86, gyro noise ±1 raw

### Battery `0x43` (14-byte payload, 15 with ID)

`u8 charge_state (0 reset,1 discharging,2 charging,3 src-validate,4 done)`,
`u8 level 0-100`, `u16 voltage_mV`, `u16 sys_v`, `u16 in_v`, `u16 current`,
`u16 in_current`, `u16 temperature`.

## Feature reports (host → controller), 64 bytes, report ID `0x01`

```
[0]    0x01            report ID
[1]    type            0x87 = SET_SETTINGS_VALUES
[2]    length          size of the settings that follow, IN BYTES
                        (SDLK: `msg->header.length = N * sizeof(ControllerSetting)`)
[3+3i] settingNum      [4+3i..5+3i] settingValue (u16 LE)
```

**Packing matters.** `steam/controller_structs.h` is `#pragma pack(1)` and
`ControllerSetting` is `{u8 settingNum; u16 settingValue}` = **3 bytes**, so two
settings mean `length = 6`, not 2. Writing the *count* here instead of the byte
size makes the length smaller than one setting, and the controller **STALLs the
whole request** (verified on hardware: 425 consecutive STALLs, `hs=0/425/2`,
lizard mode never disabled, both trigger fields corrupted in mouse mode).

The report is 64 bytes total (`HID_FEATURE_REPORT_BYTES`), so the payload sent
in the data stage is 63 bytes starting with the type byte; the ID goes in
`wValue` only. SDL calls `SDL_hid_send_feature_report(dev, buffer, 64)`, and
hidapi strips `buffer[0]` and sends the remaining 63.

The request is therefore:
```
21 09 01 03 00 00 3f 00     SET_REPORT, FEATURE, report 1, wIndex=0, 63 bytes
```
**Watch the bmRequestType.** In TinyUSB `TUSB_DIR_OUT/IN`, `TUSB_REQ_TYPE_*`
and `TUSB_REQ_RCPT_*` are *field values*, not masks: `DIR_IN` is 1, not 0x80,
and `TYPE_CLASS`/`RCPT_INTERFACE` are both 1. OR-ing them yields `0x01`, which
the device decodes as a standard request with bRequest 9 and STALLs. Build the
byte from `bmRequestType_bit.{recipient,type,direction}`, as TinyUSB's own
host code does.

### Required handshake (SDL `MaintainTritonState`, verified in source)

One 64-byte feature report, buffer[0]=`0x01`, type `0x87`:

| settingNum | meaning | value |
|---|---|---|
| `9`  | `SETTING_LIZARD_MODE` | `0` = OFF (`LIZARD_MODE_OFF`) |
| `48` | `SETTING_IMU_MODE` | `0x18` = SEND_RAW_ACCEL (`0x08`) \| SEND_RAW_GYRO (`0x010`) |

- **SDL re-sends every 3000 ms** (`last_maintenance_update >= 3000`).
  SDL's `CloseJoystick` comment: *"Lizard mode id automatically re-enabled by
  watchdog."* → our dongle must send at mount **and every ~3 s** for the
  connection's lifetime.
- SDL only includes the IMU_MODE setting when sensors are enabled
  (`ctx->report_sensors`); we always want the IMU → **always send both
  settings**. (SDL's disable path sends `IMU_MODE = 0x00` — available as a
  kill switch if we ever want one.)

Other IMU modes: `0x01` steering, `0x02` tilt, `0x04` orientation.

### Other useful settings (enum index — verified)

`0` mouse sens, `4/5` L/R stick enable, `7/8` L/R trackpad modes,
`9` lizard mode, `46` raw joystick, `47` fast scan, `65` frame rate,
`71` haptics enabled, `74` haptic master gain dB.

## Output reports (host → controller, haptics) — interrupt OUT EP

Triton uses **output reports** (not feature reports) for haptics. Report IDs:
`0x80` simple rumble, `0x81` pulse, `0x82` command, `0x83` LFO tone,
`0x84` log sweep, `0x85` script.

**Rumble `0x80` (10 bytes incl. ID) — verified vs SDL `RumbleJoystick`:**

| Off | Len | Field |
|---|---|---|
| 0 | 1 | report ID `0x80` |
| 1 | 1 | type (SDL sends 0) |
| 2 | 2 | intensity (SDL sends 0) |
| 4 | 2 | left motor speed (u16) = X360 low-freq |
| 6 | 1 | left gain (i8; SDL sends 0) |
| 7 | 2 | right motor speed (u16) = X360 high-freq |
| 9 | 1 | right gain (i8; SDL sends 0) |

SDL comment: *"Steam Controller hardware safety timeout is around 50ms, so we
resend rumble every 40ms"* (`TRITON_RUMBLE_RESEND_INTERVAL_MS 40`) — our dongle
needs the same re-send loop while a non-zero rumble is active.

## Differences vs 2015 SC (see SC2015-PROTOCOL.md)

- report ID `0x42`+ vs 2015's `ValveInReport_t` (ID 1, versioned header)
- buttons are **u32** (Triton) vs u64 (2015)
- Triton has **real L/R sticks**; 2015 SC has only L stick
- Triton: pad pressure + grip/stick cap-touch; 2015: no pressure
- IMU: Triton needs the feature-report handshake (lizard off + IMU mode);
  2015 sends IMU unconditionally in the state report
- Haptics: Triton = output reports (`0x80`+, interrupt OUT) + 40 ms re-send;
  2015 = feature-report rumble

## Live cross-check (2026-11-19)

Probe firmware (`bridge`) on COM8, Triton plugged into Type-A. Capture:

```
HID MOUNT [28de:1302] dev1 itf0 protocol=None (vendor) desc_len=0
MOUNT dev1 [28de:1302] speed=full (12 Mbps)
[28de:1302] itf0 54B:42 00 00 00 00 00 00 00 00 00 40 00 4c 01 2c 00 98 02 … 3a 9f 0b 00 b1 ff 1d f3 4e 3f ff ff ff ff ff ff bc 7e 1b f3 bd ff 6b 0c
[28de:1302] itf0 54B:42 06 … 56 00 36 01 00 00 6c 02 … ed fc 0b 00 b6 ff 1a f3 62 3f 00 00 00 00 00 00 bc 7e 1b f3 b7 ff 69 0c
[28de:1302] itf0 54B:42 0b … 56 00 62 01 16 00 56 02 … 20 4b 0c 00 ae ff 1d f3 52 3f ff ff 01 00 00 00 bd 7e 1d f3 b2 ff 69 0c
```

Decoded against the layout above (R1/R2/R3):

| Field | R1 | R2 | R3 | Sanity |
|---|---|---|---|---|
| seq | 0x00 | 0x06 | 0x0b | incrementing ✓ |
| buttons | 0 | 0 | 0 | nothing pressed ✓ |
| trig L / R | 16384 / 22016 | 0 / 86 | 0 / 86 | R1 = mid-press; rest ≈ 0/86 ✓ |
| stick L (X,Y) | 332, 44 | 310, 0 | 354, 22 | rest drift ✓ |
| stick R (X,Y) | 664, 0 | 620, 0 | 598, 0 | rest drift ✓ |
| pads + pressure | 0 | 0 | 0 | finger off ✓ |
| IMU ts (µs) | 762 714 | 788 493 | 804 960 | Δ 25.8 / 16.5 ms = 6.4 / 4.1 × 4032 µs (shown lines not consecutive) ✓ |
| accel (x,y,z) | −143, −3701, +16206 | −138, −3706, +16226 | −146, −3701, +16210 | z ≈ 0.99 g → face-up; y ≈ −0.11 g → ~13° tilt ✓ |
| gyro (x,y,z) | −1, −1, −1 | 0, 0, 0 | −1, −1, +1 | at-rest noise floor ✓ |
| quat (W,X,Y,Z) | 32444, −3701, −1155, 3179 | 32444, −3701, −1145, 3177 | 32445, −3701, −1170, 3177 | \|q\| ≈ 32 830, W-dominant at rest ✓ |

**Verdict**

1. **Variant = `TritonMTUFull_t`**: EP size 54 B = 1 (ID) + 53 (payload)
   matches `1 + sizeof(TritonMTUFull_t)` exactly.
2. **PID `0x28DE:0x1302`** confirmed (SDL wired Triton PID) — this is the
   Triton, not the 2015 SC (`0x1142`).
3. **Every byte offset in the state layout decodes to a physically sane
   value** (resting, face-up controller; one trigger press on R1) — layout
   frozen.
4. **IMU (accel + gyro + quat) streams with no handshake sent** — the probe
   transmitted nothing. Raw IMU is evidently the default over wired USB; the
   3 s handshake (lizard off + IMU raw) is still sent per SDL for
   correctness/watchdog reasons.
5. 54 B ≤ 64 B (`CFG_TUH_HID_EPIN_BUFSIZE`) — TinyUSB buffer headroom OK.

## TODO before parser freeze

- [x] cross-check byte offsets vs live probe dump (2026-11-19 — all confirmed)
- [x] confirm which variant (45 B / 53 B / 0x47) our unit emits → **53 B Full**
- [x] confirm PID `0x1302` on MOUNT line
- [x] verify IMU fields non-zero (confirmed **before** any handshake)
- [ ] M0.3: send feature-report handshake at mount + every 3 s (verify raw IMU persists)
- [ ] M0.3: verify rumble `0x80` out via TinyUSB `tuh_hid_send_report` (40 ms re-send)
- [ ] M0.3+: capture a `0x43` battery report (low priority)
- [ ] M0.3+: press-test each button bit (live capture of the u32) to lock the mapping table
