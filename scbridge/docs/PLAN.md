# Plan & Decisions

## Goal

A wired USB dongle (Waveshare RP2350-USB-A) between a Valve Steam Controller
(2015 or 2026 "Triton") and any host PC. The dongle re-presents the
controller as a standard **Xbox 360 (XInput)** controller, with a
config-driven mapping engine:

- trackpad → L/R stick (`absolute` | `relative`/spring)
- physical stick → stick (2015 SC: one left stick)
- **gyro → L/R stick** (`direct` | `spring` | `nudge`) — core requirement,
  must "carry over" to whichever stick it is mapped to
- buttons / triggers (passthrough or remap)
- response curves, deadzones, smoothing, axis remap/invert
- rumble pass-through (host → SC haptics)

Wired-only. No BT, no puck.

## Decisions

| # | Decision | Rationale |
|---|---|---|
| 1 | **Dongle-first** (RP2350-USB-A) | zero-install on any Win/Linux/macOS host; on-chip latency; indistinguishable from a real Xbox pad (anti-cheat friendly) |
| 2 | **C + Pico SDK 2.1.0 + Pico-PIO-USB 0.5.3** | proven combo on this exact board (Waveshare demo, OGX-Mini) |
| 3 | **Type-C = XInput device** (native USB, TinyUSB **vendor class**) | XInput is a vendor-specific interface (`0xFF/0x5D/0x01`), not standard HID — the vendor class opens exactly our EPs and passes the inline XID descriptor through untouched |
| 4 | **Type-A = SC host** (Pico-PIO-USB host) | the board's only host port |
| 5 | **Mapping engine in portable C** (`firmware/engine/`) | shared later with an optional Windows config/tuning app; unit-testable on the host |
| 6 | **Triton (2026) is the primary target; 2015 SC later** | the unit in hand is a Triton (PID `0x1302`); its protocol is fully documented in SDL's Valve headers and cross-checked live (TRITON2026-PROTOCOL.md); 2015 layout stays in SC2015-PROTOCOL.md as a second parser profile |
| 7 | **Steam Input stays *above* the dongle (optional)** | Steam can remap our X360 output per-game (its strength); we handle the gyro/curves it can't (its gap) |
| 8 | **XInput identity `0x045E:0x028E`** (canonical wired X360 PID) | native support: Windows XUSB, Linux `xpad`, macOS IOKit — no driver installs; interface `0xFF/0x5D/0x01` with a 17-byte XID **inline in the config descriptor** (no `GET_DESCRIPTOR(0x21)` path) |

## Milestones (pause + review after each sub-step)

Workflow: I finish a sub-step → stop → you review the diff/files, flash and
test on hardware, run your own ops (solder, installs) → say go.

### M0 — Bring-up (go/no-go gate)

| Step | Deliverable | Acceptance |
|---|---|---|
| M0.1 ✅ | Portable toolchain in `.tools/` (arm-gcc 13.x, CMake, Ninja, Git, hostgcc); Pico SDK 2.1.0 + Waveshare demo; `host_hid_to_device_cdc` builds to a valid `.uf2` | build succeeds; UF2 verified byte-identical to linker `.bin`; user flashes & sees it |
| M0.2 ✅ | **Host side**: enumerate SC on Type-A (PIO-USB host), dump interface descriptors + live report stream to CDC serial. **Probe firmware built** (`firmware/bridge/` → `build\bridge\bridge.uf2`): arms ALL HID interfaces incl. vendor, hex-dumps every report, MOUNT/UMOUNT + VID:PID + USB speed, 2 s heartbeat, console commands (d/r/k/s/h) | Triton `28DE:1302` MOUNTs at full speed (12 Mbps) and streams 54 B `0x42` Full reports continuously; IMU (accel/gyro/quat) non-zero with no handshake sent. Layout cross-checked + frozen in TRITON2026-PROTOCOL.md. **R13 confirmed NOT a blocker.** |
| M0.3 | **Device side + SC driver**: X360 device on Type-C — vendor XUSB interface `0xFF/0x5D/0x01` as `0x045E:0x028E`, 17-byte XID inline in the config descriptor, IN 20 B / OUT 8 B on EP `0x81`/`0x01`; **no CDC console** (matches a real controller; all verification is host-side). Triton `0x42` Full parser (TRITON2026-PROTOCOL.md); FEATURE-report handshake (ID `0x01`, `SET_REPORT`) at mount + every 3 s (lizard off, IMU raw); rumble `0x80` OUTPUT report (OUT EP) forwarding with 40 ms re-send | host OS shows "Xbox 360 Controller" (`0x045E:0x028E`); XInput test tool sees the pad; SC stays responsive 10+ s after mount (handshake holding); rumble fires on X360 effect |
| M0.4 | **Bridge**: SC button A → X360 A, stick/pads → X360 sticks, passthrough end-to-end; throughput check | full state visible on host while mashing SC; sustained report rate measured on host port |
| M0.5 | **Sign-off**: latency estimate (SC event → X360 state on host), risk log update | explicit go/no-go to M1 |

### M1 — Mapping engine (portable C)

- `engine/` core: sources (stick, pad L/R, gyro, triggers, buttons) →
  destinations (X360 axes/buttons/triggers)
- response curves (exponent + point lists), deadzones, smoothing
- gyro modes: `direct` (k·rate, clamped), `spring` (integrate + centering
  decay + rate limit), `nudge` (decaying offset adder)
- default profile: L stick→L stick, R pad→R stick, gyro→R stick (`spring`)
- host-side unit tests for engine math (curve vectors, spring integration)

### M2 — Config & calibration

- config text in flash (profiles), button-combo profile switching
- gyro zero/level calibration, pad bounds, per-device (serial) storage
- CLI over CDC serial (set/get, live axis dump)

### M3 — Rumble & robustness

- XInput rumble (8-byte OUT) → SC haptic output reports
- reconnect handling (SC unplug/replug on host port), power sanity
- flash/install guide, enclosure notes

### M4 — 2015 SC adapter + companion app (optional stretch)

- 2015 SC parser profile (report ID 1 `ValveInReport_t`, u64 buttons, no
  handshake) behind the same engine (SC2015-PROTOCOL.md)
- capability manifest per controller (Triton: real sticks + pads + grip sense)
- optional Windows companion app: live axis view + curve editor, writes
  config to dongle over CDC

## Risks & open questions

| Risk | Impact | Mitigation |
|---|---|---|
| **R13 = 1.5K** on the Type-A port (schematic: `R13 1.5K`, "NC/1.5K" option, beside 27R series R11/R12 on DP/DN of J1). Waveshare FAQ: remove for PIO-USB host mode with LS/FS + hot-plug | M0.2 blocked if SC doesn't enumerate | probe firmware tells us if it matters (MOUNT event = fine); otherwise 1-resistor desolder per BOARD.md |
| PIO-USB host throughput/CPU load with a 1 kHz HID endpoint + engine | judder | M0.4 measurement; engine is cheap; drop poll interval if needed |
| 2015 SC button bitmask / IMU scale / rate unverified (no 2015 unit in hand) | wrong mapping if a 2015 SC appears in M4 | Triton layout already verified live (2026-11-19); 2015 stays per kernel `hid-steam.c` + SC2015-PROTOCOL.md until a unit is available |
| SC firmware updates changing report layout | breakage | versioned parser; keep SDL + kernel driver as references |
| Power: LDO 500 mA must cover MCU + SC | brownout | measure; SC draw is modest (< 200 mA) |
| Configurator reported "version/length do not match" on a good base image | users cannot build any profile | **Fixed.** The 112-byte blob's 12-byte magic+version+length signature landed 8 bytes before the end of a 256-byte UF2 payload block once the firmware grew, and `Uf2Image.find_all` searched each block separately, so the signature could never match. Now the image is flattened before searching, and `host_tests` has a regression test that puts a signature exactly across a block boundary. |
| Windows USB selective suspend on the fake X360 | device drops | host-side power policy note in docs |
| 2026 Triton over puck = extra USB hop | latency | out of scope (wired direct only) |
| RT reads as released while physically held, only when combining right pad + both triggers + grips (`right_max = 65`) | actions drop mid-game | **FIXED AND CONFIRMED ON HARDWARE.** The controller only accepts the settings report with the report ID *inside* the data stage: `21 09 01 03 00 00 40 00` + 64 bytes starting `01 87 06 …`. The 63-byte form (ID in `wValue` only) is rejected. Verified from a Windows host with hidapi (64 B → OK, 63 B → error, with Steam closed) and then on the device: `hs=299/0/0`, `lz=0` — lizard mode off, first attempt, every attempt. Two further bugs were found and fixed on the way: `header.length` was a setting count instead of byte size, and `bmRequestType` was built by OR-ing TinyUSB enum *field values* into `0x01`. Lizard mode was what consumed the pad and both triggers as mouse input (report `0x40` = Mouse collection, 2 buttons) and what corrupted the `0x42` trigger fields. |
| Touchpad causes a one-frame full-scale stick flick on first contact | aim jumps every time a thumb lands | **Fixed.** The pad's first positions after contact jump from 0 to the contact point while pressure ramps, and MOUSE mode differentiates position, so that step became a huge velocity — the step clamp allowed 0.08 of travel per 4 ms, i.e. 20 units/s, far too loose. Now every touch-down zeroes the output, restarts the derivative and ignores 3 reports (~12 ms). The touch bit is authoritative once observed, so a stale position cannot hide the next touch-down. |

## Toolchain (native Windows, no admin)

Installed under `.tools/` (gitignored). Setup is `tools/setup-tools.ps1`
(idempotent); PATH is wired by `tools/build-env.ps1` (dot-source it first).

- `.tools/armgcc/` — xpack arm-none-eabi-gcc **13.3.1-1.1** (the SDK was built
  against GCC 13; keep this as the cross compiler)
- `.tools/cmake/` — CMake **3.28.6**
- `.tools/ninja/` — Ninja **1.12.1**
- `.tools/git/` — MinGit **2.47.0** (zip; the PortableGit 7z SFX stub self-extract
  is broken here — exits 0, writes nothing)
- `.tools/hostgcc/mingw64/` — WinLibs MinGW-w64 **GCC 16.2.0** (x64 ucrt posix-seh,
  .zip via Expand-Archive). Only used by the SDK's *host-tool* sub-builds
  (pioasm, picotool); it is listed **last** on PATH because it ships its own
  `cmake.exe` that would shadow ours.

### Patches applied to `third_party/pico_sdk` (v2.1.0)

1. **pioasm `#include <cstdint>`** — `tools/pioasm/output_format.h` and
   `tools/pioasm/pio_types.h`. GCC 16's libstdc++ no longer provides `uint8_t`
   transitively; these headers relied on it. One-line compat fix.
2. **`hcd_pio_usb.c` abort/frame-number** — `lib/tinyusb/.../pio_usb/hcd_pio_usb.c`.
   The Waveshare RP2350-USB-A driver (Pico-PIO-USB 0.5.3) does not provide
   `pio_usb_host_endpoint_abort_transfer` / `pio_usb_host_get_frame_number`.
   Waveshare's own wiki documents this workaround (comment the calls out); we
   keep the calls commented and add safe `return 0;` / `return true;`.

### Build command (M0.2+, working)

The repo root is now the project root (root `CMakeLists.txt` builds the
vendor demo + our bridge firmware). The M0.1 build tree was preserved as
`build-m0.1-backup/` (its UF2s still flashable as fallback).

```powershell
. tools\build-env.ps1
$env:PICO_SDK_PATH = "$PWD\third_party\pico_sdk"
cmake -B build -G Ninja -S . -DPICO_BOARD=pico2 -DCMAKE_BUILD_TYPE=Release
cmake --build build
# -> build\bridge\bridge.uf2                       (M0.3 dongle — flash this)
# -> build\host_hid_to_device_cdc\host_hid_to_device_cdc.uf2 (vendor demo)
```

Board is `pico2` (not `rp2350`). `picotool` builds natively (no Python needed)
and emits the `.uf2`.

### M0.3 verification (host-side; the firmware has no serial console)

M0.3 removed the CDC console — the Type-C face is a pure single-interface
X360 device, exactly like a real controller. Verification is host-side:

- Windows Device Manager (or `lsusb` on Linux) shows `0x045E:0x028E`
  "Xbox 360 Controller" at full speed; no driver install prompted.
- An XInput test tool sees the pad: buttons/triggers/sticks track the SC
  (check the Y-axis sign while pushing a stick up/down).
- Rumble: `host-tools\XinputRumbleTest.ps1` (zero-install; sends
  `XInputSetState` big → small → both → rest) fires the SC motors.
- Handshake holding: 10+ s after mount, touch the SC — the host state must
  still update (a dead SC would freeze the X360 state).

### Descriptor pitfalls (learned the hard way)

1. **Config header must be exactly 9 bytes — `bConfigurationValue` is real
   and non-optional.** The first M0.3 build wrote the config header as
   `bLength, type, wTotalLength, bNumInterfaces, iConfiguration, bmAttributes,
   bMaxPower` = **8 bytes**, omitting `bConfigurationValue`. Windows then
   reports `CONFIGURATION_DESCRIPTOR_VALIDATION_FAILURE` (the
   `USB\VID_0000&PID_0006` pseudo-device, "The USB device returned an invalid
   USB configuration descriptor", PnP problem 0x2B / status 0xC0000719). Two
   invariants break at once: the header's own `bLength` (9) ≠ actual bytes (8)
   → every later descriptor misaligns, and `wTotalLength` (49) ≠ actual array
   length (48). **Verify the array length in the binary, not just the source**
   (`arm-none-eabi-objdump -t bridge.elf | grep desc_fs_configuration` →
   `0x31` = 49). M0.2 never hit this because it used TinyUSB's standard
   composite descriptor, which has the full header.
2. **`CFG_TUD_ENDPOINT0_SIZE` = 64.** The RP2040/2350 dcd + Windows mishandle
   multi-packet EP0 IN at 8-byte packet size (TinyUSB issue #184 class). A real
   X360 uses EP0=8, but that is irrelevant to host identity; espp (ESP32) and
   VIIPER (RP2040) both enumerate as `0x045E:0x028E` fine at EP0=64, and the
   Waveshare demo sets it to 64. (Note: the EP0=8→64 change was investigated
   as the cause of the validation failure above, but the *actual* cause was
   pitfall #1. EP0=64 is kept because it is the safe, correct value.)
