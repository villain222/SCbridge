# SCBridge — Steam Controller → Xbox 360 dongle (RP2350)

A wired USB dongle that reads a Valve Steam Controller over USB and presents it
to any host PC as a plain **Xbox 360 (XInput)** pad, with a mapping engine for
trackpads, gyro and triggers in between.

No drivers on the host. Windows sees `045E:028E` ("Xbox 360 Controller for
Windows"), Linux uses `xpad`, macOS uses the built-in 360 driver.

## Status

| Controller | USB PID | Support |
|---|---|---|
| Steam Controller (2026, "Triton") | `28DE:1302` | Complete |
| Steam Controller (2015, wired) | `28DE:1102` | Complete |
| Steam Controller (2015, wireless receiver) | `28DE:1142` | Accepted by the firmware, untested |
| Steam Controller (2015, Bluetooth) | — | Not supported (wired only by design) |

The image auto-selects the controller by PID at mount, so one firmware serves
both pads.

## Features

- **Trackpads → sticks.** Each pad has its own mode (`absolute` or
  `relative`/mouse), gain, max step, position smoothing and speed gate. The 2015
  pads are counter-rotated 15° (the mounting angle Steam/SDL compensate for).
- **Physical stick pass-through** with a radial dead zone per stick (100% = the
  physical stick is ignored, so a pad can drive that stick).
- **Gyro → right stick**, with yaw/pitch gains, smoothing, a dead zone in °/s,
  and three gate modes: off, always, or while chosen inputs are held (triggers
  and/or any controller button).
- **Trigger shaping.** Per-trigger rest calibration, a full-scale point, an
  optional "fully pressed" latch and clamp, and an optional trigger→button
  alias with hysteresis. The latch and clamp can be turned off for a straight
  analog reading (racing).
- **Button remapping.** Any controller input to any X360 button, including the
  back grips, stored in the profile.
- **Live trim.** Hold a centre button + LB/RB to nudge gyro/pad gain from the
  couch; no reflash.
- **Profiles are firmware images.** The config blob lives in `.rodata`; the
  configurator patches a copy of the base `.uf2`. No config mode, no flash
  resident settings to corrupt.
- **Flash without a button.** LB + RB + Steam reboots the dongle into the ROM
  UF2 bootloader (3 s on the 2026, 1.2 s on the 2015 so its own long-press
  power-off cannot cut the chord short).

## Hardware

Waveshare **RP2350-USB-A** (RP2350A, 2 MB flash):

| Port | USB | Role |
|---|---|---|
| Type-C | native | Host PC — XInput (TinyUSB device) |
| Type-A | PIO-USB | Steam Controller (USB host) |

> The Type-A port needs the **R13 resistor removed** for hot-plug to work: with
> it fitted, an empty port looks like an attached device, so a controller
> plugged in later causes no attach transition. Cold-booting with the controller
> attached works either way. See `docs/BOARD.md`.

## Repository layout

```
CMakeLists.txt               firmware build (Pico SDK)
firmware/bridge/             bridge.c, fw_config.*, descriptors, tusb_config.h
tools/                       configurator, profile engine, build and test tools
profiles/                    example profiles + profile documentation
docs/                        board, protocol and plan notes
patches/                     required patches for the Pico SDK / TinyUSB
third_party/RP2350-USB-A/    Waveshare PIO-USB driver + demo (vendored)
```

## Building the firmware

Requirements: Windows (the helper scripts are PowerShell), Python 3.10+, and
the portable toolchain. `tools/setup-tools.ps1` expects these archives in
`.tools/dl/` (already extracted in the author's tree, hence git-ignored):

| File | What |
|---|---|
| `armgcc.zip` | xPack `arm-none-eabi-gcc` |
| `cmake.zip` | CMake 3.28+ |
| `ninja.zip` | Ninja |
| `mingit.zip` | MinGit (used for the SDK patches) |
| `winlibs-x64.zip` | WinLibs MinGW-w64 host compiler |

Then:

```powershell
. .\tools\build-env.ps1            # puts the toolchain on PATH
```

Get the Pico SDK (not vendored — see `third_party/README.md`):

```powershell
git clone https://github.com/raspberrypi/pico-sdk third_party/pico_sdk
git -C third_party/pico_sdk submodule update --init --recursive
.\tools\apply-pico-sdk-patches.ps1  # two patches, idempotent
```

Configure and build:

```powershell
$env:PICO_SDK_PATH = "$PWD\third_party\pico_sdk"
$env:PICO_TOOLCHAIN_PATH = "$PWD\.tools\armgcc"
cmake -B build -G Ninja -DPICO_BOARD=pico2
ninja -C build bridge bridge_diag
```

Artifacts: `build/bridge/bridge.uf2` (production) and
`build/bridge/bridge_diag.uf2` (diagnostic). Copy the production image to
`firmware/bridge_x360.uf2` to use it as the configurator's base.

After a descriptor change, verify with:

```powershell
python tools\dump_config_desc.py build\bridge\bridge.elf 49
python tools\uf2_verify_bin.py build\bridge\bridge.uf2 build\bridge\bridge.bin
```

## The configurator

Run from source:

```powershell
python tools\scprofile_gui.py
```

Or build a stand-alone executable (PyInstaller, one file, must be built on the
target OS):

```powershell
.\tools\build-exe.ps1
```

`build-exe.ps1` produces `dist/SCProfile.exe` and a ready-to-copy
`dist/SCProfile portable/` folder (executable + `firmware/` + `profiles/`). The
frozen build creates `profiles/` and `firmware/` next to the executable, so the
folder can live on a USB stick.

Workflow: open a profile, adjust, **Save**, then **Build** to write a `.uf2`,
then **Flash** (or copy it to the `RPI-RM2` drive).

## Flashing

1. Put the dongle in bootloader mode: LB + RB + Steam, or BOOT + RESET on the
   board.
2. Copy the `.uf2` to the `RPI-RM2` drive that appears. The board reboots into
   the new image within about a second.
3. If the drive stays mounted and nothing happens, the image was rejected
   (usually a corrupt UF2).

## Diagnostic build

`bridge_diag` exposes a USB serial console instead of the XInput face. It
prints decoded controller reports and lets you toggle the trigger guard, print
peak values, re-zero the gyro, run rumble tests, dump raw report bytes, and
drop straight into the bootloader with `b`.

## Tools

| Tool | Purpose |
|---|---|
| `tools/scprofile_gui.py` | Configurator GUI |
| `tools/scprofile.py` | Profile ↔ blob engine and UF2 patcher (CLI) |
| `tools/dump_config_desc.py` | Walk the USB config descriptor in an ELF |
| `tools/uf2_inspect.py` | Inspect UF2 blocks |
| `tools/uf2_verify_bin.py` | Check a UF2 payload against the linked `.bin` |
| `tools/xinput_probe.ps1` | Enumerate XInput pads and read state |
| `tools/xinput_rumble.ps1` | Drive XInput rumble |
| `tools/ffb_caps.ps1` | What HID/XUSB capabilities Windows assigned |
| `host-tools/XinputRumbleTest.ps1` | Direct XInput rumble test |

## Known limitations

- **2015 rumble is off.** The controller's autonomous haptics (ticks on pad and
  stick input) are disabled, which also silences host rumble for now. Enabling
  rumble means re-enabling the haptic engine at a low intensity and implementing
  the pre-2026 haptic command.
- **The 2015 keeps its settings.** The dongle writes settings the controller
  stores (lizard mode off, IMU on), so it stays that way when plugged into a PC
  until Steam or a reset changes it.
- **Wireless receiver untested** (`28DE:1142`). The mount logic accepts it via
  its feature-report interface, but it has not been run on hardware.
- **Axis tuning** is per-unit: the 2015's raw pitch sign matches the 2026's, so
  no per-model inversion is applied.

## References

- Linux `drivers/hid/hid-steam.c` — 2015 protocol
- SDL `SDL_hidapi_steam.c`, `SDL_hidapi_steam_triton.c`,
  `steam/controller_structs.h` — 2026 protocol and wire layouts
- `sc-controller` — working wired-2015 configuration packet
- Waveshare RP2350-USB-A demo and wiki — PIO-USB host
- xusb / x360ce — Xbox 360 descriptor reference
