# Steam Controller Bridge — profiles

A profile is **not** a settings file on the dongle. It *is* the firmware image.
`tools/scprofile.py` (or `scprofile_gui.py`) rewrites the 128-byte config blob
inside a prebuilt `.uf2`, fixes its CRC, and writes a new image you flash.

That means:

* no ARM toolchain, SDK or CMake on the end user's machine;
* no config mode, no driver, no persistence code in the firmware;
* any number of profiles, each a shareable `.json` + a `.uf2` you can keep.

## Quick start (GUI)

```
python tools/scprofile_gui.py
```

The window is styled like the Steam Controller configuration screen: click any
labelled input on the controller (or the side labels) and pick its Xbox 360
target from the chips underneath.

1. **Base firmware** — the stock `bridge_x360.uf2` (auto-detected if you build
   the project locally).
2. Adjust buttons / gyro / touchpad / triggers.
3. **Save** the profile somewhere next to your other profiles.
4. **Build firmware** → writes `<name>.uf2`.
5. Flash it: hold **LB + RB + "..."** on the controller for three seconds to get
   the `RPI-RM2` drive, or hold BOOT and tap RESET, then copy the `.uf2` across.

**FLASH TO DONGLE** copies the last build (building first if needed). If the
dongle is not in flash mode it opens a window telling you the chord and polls
for the drive, then copies automatically the moment it appears. The status bar
always shows what the tool currently sees — `dongle drive: F:\` or
`dongle drive: not mounted` — and *Copy after build* does the same thing
automatically at the end of a build.

One honest limitation: the tool **cannot put the dongle into flash mode itself**.
The production image is XInput-only with no vendor interface, so there is nothing
on the PC side to send a reset request to — the chord (or BOOT+RESET) is the
trigger. This is deliberate: it is what keeps Windows binding xusb cleanly.

On the **Gyro** tab, `WHEN DOES THE GYRO WORK?` has three states: **always on**,
**on button press** (the gyro only works while one of the selected inputs is
held), and **off** (gyro disabled, everything else normal). Pick any mix of the
triggers and controller buttons for the press mode; the trigger list is greyed
out in the other two states because it does not apply.

## Command line

```
python tools/scprofile.py dump  --image bridge_x360.uf2
python tools/scprofile.py init  --image bridge_x360.uf2 --out profiles/mine.json
python tools/scprofile.py build --image bridge_x360.uf2 --profile profiles/mine.json -o mine.uf2
python tools/scprofile.py check --image mine.uf2
python tools/scprofile.py drive
```

`build` accepts `--copy` to push the result to the mounted bootloader drive.

## Portable builds (Windows / macOS / Linux)

The GUI is stdlib-only Python (tkinter), and the parts that touch the OS are
platform-aware: the `RPI-RM2` drive is found under drive letters on Windows and
under `/Volumes`, `/media`, `/run/media` and `/mnt` elsewhere; the remembered
profile lives in `%APPDATA%\SCBridge` or `$XDG_CONFIG_HOME/SCBridge`; and the
fonts fall back to Helvetica Neue/Menlo on macOS and DejaVu on Linux, so the
layout behaves the same.

Two ways to run it on any machine:

* **Python** — `python3 tools/scprofile_gui.py`. macOS and most Linux installs
  already have Python 3; Debian/Ubuntu need `sudo apt install python3-tk`.
* **Single executable** — `tools/build-exe.ps1` builds one with PyInstaller *on
  the machine you run it on* (PyInstaller cannot cross-compile). It produces
  `dist\SCProfile.exe` and a self-contained folder:

```
SCProfile portable\
    SCProfile.exe
    INSTALL.txt
    firmware\bridge_x360.uf2
    profiles\*.json
```

  The exe looks for the base firmware in `firmware\` beside itself and writes
  built images into `profiles\`, so a profile and its `.uf2` stay together. On
  first run it creates both folders if they are missing — copy the folder to a
  USB stick and it runs on any Windows machine with no Python and no install.
  For macOS or Linux, run the same script there (`pwsh ./tools/build-exe.ps1`);
  `INSTALL.txt` ships in the folder and explains that, plus the Python path.

The executable looks for the base firmware **next to itself**, so the portable
folder is self-contained: pick a profile, build, flash. The `.exe` is unsigned,
so SmartScreen may ask once.

Nothing is installed and no driver is used either way: flashing is a file copy to
the bootloader's mass-storage drive, which every OS mounts natively.

## File format

```json
{
  "name": "My aim profile",
  "pad_mode": "mouse",
  "gyro": {
    "yaw_gain": 160,
    "pitch_gain": 140,
    "deadzone_dps": 2.5,
    "smoothing": 4,
    "mode": "press",
    "gate": { "threshold": 1500, "buttons": ["LT", "RT"] },
    "invert_yaw": false,
    "invert_pitch": false
  },
  "touchpad": { "mode": "mouse", "gain": 0.25, "max_step": 0.08,
                "smoothing": 1,
                "speed_gate_lo": 0.60, "speed_gate_hi": 1.00 },
  "left_touchpad": { "mode": "abs", "gain": 0.25, "max_step": 0.08,
                     "smoothing": 1,
                     "speed_gate_lo": 0.60, "speed_gate_hi": 1.00 },
  "triggers": {
    "left_rest": 0, "right_rest": 86,
    "left_button": "none", "right_button": "none",
    "button_threshold": 30,
    "left_max": 100, "right_max": 100,
    "full_press_latch": true, "full_press_clamp": true
  },
  "sticks": { "invert_y": false, "left_deadzone": 0, "right_deadzone": 0 },
  "buttons": {
    "A": "a", "B": "b", "X": "x", "Y": "y",
    "LB": "lb", "RB": "rb", "L3": "ls", "R3": "rs",
    "DpadUp": "dpad_up", "DpadDown": "dpad_down",
    "DpadLeft": "dpad_left", "DpadRight": "dpad_right",
    "Menu": "back", "View": "start", "Steam": "guide",
    "L4": "a", "L5": "a", "R4": "b", "R5": "b"
  }
}
```

### Fields

| Field | Range | Meaning |
|---|---|---|
| `pad_mode` | `off` / `abs` / `mouse` | **legacy** home of the right pad's mode. Prefer `touchpad.mode`; `pad_mode` is still honoured when `touchpad.mode` is absent |
| `gyro.yaw_gain` | 20–640 | stick counts per deg/s, turning left/right |
| `gyro.pitch_gain` | 20–640 | stick counts per deg/s, looking up/down |
| `gyro.deadzone_dps` | 0-50 | rates below this are ignored |
| `gyro.smoothing` | 1-16 | low-pass strength on the gyro; 1 = raw and twitchy, 8+ = smooth but laggy (default 4) |
| `gyro.mode` | `off` / `always` / `press` | `off` disables the gyro entirely, `always` lets it work all the time, `press` arms it only while one of the gate sources is held |
| `gyro.gate.buttons` | list | used in `press` mode: **any** mix of `LT`, `RT` and the button names below. The gyro is live while ANY of them is active (triggers use the threshold, buttons are on/off) |
| `gyro.gate.threshold` | 0–32000 | raw trigger value that counts as pressed (~1500 ≈ 4.6% pull) |
| `gyro.invert_yaw` / `invert_pitch` | bool | flip that axis if it feels backwards |
| `touchpad.mode` | `off` / `abs` / `mouse` | right pad mapping. `mouse` = thumb velocity (springs back), `abs` = position maps to stick position |
| `touchpad.gain` | 0.02–2.0 | stick fraction per pad width/second |
| `touchpad.max_step` | 0.005-1.0 | per-sample cap on pad movement (lower = less spiky) |
| `touchpad.smoothing` | 1-12 | low-pass on the pad position before it becomes velocity; raise it if swipes feel gritty (default 1) |
| `touchpad.speed_gate_lo` | 0-10 | pad widths/second. The pad's centroid drifts even with a still thumb; **below** this speed the output is exactly zero (default 0.60) |
| `touchpad.speed_gate_hi` | 0-10 | **above** this speed the output is the full `gain`, untouched. Must be >= `lo`; the gap is hysteresis so the gate cannot chatter. Set both to 0 to disable the gate (default 1.00) |
| `left_touchpad.*` | same as `touchpad.*` | the left pad, driving the **left** stick. Defaults to `"mode": "abs"` because MOUSE mode cannot hold a movement direction |
| `triggers.left_rest` / `right_rest` | -4096-8192 | raw count at 0% pull; per-unit calibration |
| `triggers.left_button` / `right_button` | button name or `none` | optional: also press this Xbox button while the trigger is down |
| `triggers.button_threshold` | 1.5-100 | % of trigger travel where that button counts as pressed (default **30**) |
| `triggers.left_max` / `right_max` | 20-100 | % of physical travel at which the analogue axis reads **100%**; lower it for a hair trigger (default 100) |
| `triggers.full_press_latch` | bool | keep reporting 100% once the trigger is fully pulled, even if the finger relaxes a little (default **true**; some games need an exact 255) |
| `triggers.full_press_clamp` | bool | while the controller's digital "fully pressed" bit is set, report at least 250/255 (default **true**) |
| `sticks.invert_y` | bool | negate both physical stick Y axes |
| `sticks.left_deadzone` / `right_deadzone` | 0-100 | radial dead zone on that **physical** stick, percent of the half-range. 0 = stock, 100 = the stick is off entirely. Applied before the pads and gyro add, so a trackpad can drive a stick whose physical stick is disabled |
| `buttons.*` | see below | Steam Controller button → Xbox 360 button |

### Trigger buttons

A trigger is always reported as an analogue axis. Optionally it can *also* press
a button:

```json
"triggers": { "left_button": "b", "right_button": "rb", "button_threshold": 30 }
```

The button fires **as soon as the trigger passes the press point** — it is not a
"fully pressed only" switch — and the analogue trigger keeps working. A small
hysteresis (~1.8% of travel) stops it chattering at the boundary. Set the
threshold to 95 if you want full-pull behaviour.

### Trigger travel (hair triggers)

`left_max` / `right_max` move where the analogue axis reaches full scale:

```json
"triggers": { "left_max": 60, "right_max": 60 }
```

With 60 the trigger reports 90% after 54% of its travel and 100% at 60%, so the
last 40% of the pull does nothing — useful in racing games and for anything that
treats the trigger as a switch. It is independent of `button_threshold`; lower
that one too if you also want the mapped button to fire earlier.

Note the top-of-travel latch still applies: once the value crosses the top band
it holds at 255 until it drops back, so a hair trigger is also very stable.
Minimum is 20%, where the trigger has only a few usable steps.

### True analog top end (racing)

Two conveniences shape the very top of the trigger's range, and both can be
turned off:

```json
"triggers": { "full_press_latch": false, "full_press_clamp": false }
```

* `full_press_latch` — once the trigger passes ~97% it reports 100% and stays
  there until you fall back below ~92%. Some games only count a trigger as
  pressed at exactly 255, which is why it exists.
* `full_press_clamp` — the controller reports a digital "trigger fully pressed"
  bit at the end of the stroke. (SDL calls it a click; the 2026 controller has
  no physical click — the firmware derives it from position.) While that bit is
  set the axis is reported as at least 250, so a sensor wobble at full pull
  cannot cancel a shot.

With **both off** the axis is a straight analog reading from 0 to 255 with
nothing shaping the top of the stroke. That is what a racing game wants: the
whole travel — including the last few percent — belongs to you. The falling-edge
guard stays on either way; it only reacts to impossible jumps, never to a normal
pull or release, so it does not affect feel.

The configurator exposes both as toggles on the TRIGGERS page, under ANALOG
OUTPUT.

### Physical stick dead zone, or turning a stick off

```json
"sticks": { "left_deadzone": 0, "right_deadzone": 100 }
```

The dead zone is a circle: movement inside it reads as zero, movement outside it
passes through unchanged. Two uses:

* 2-10% hides a stick that does not quite rest in the centre.
* **100% turns that stick off completely.** If a trackpad drives the right stick,
  switching the physical stick off means clicking R3 no longer nudges the aim —
  the pad becomes the only source for that axis.

The pad and gyro contributions are added *after* the dead zone, so turning the
physical stick off leaves them working. Both sticks have their own setting, and
the configurator puts them on the STICKS page with the Y-invert toggle.

Gate source names are `LT`, `RT` plus every key of `buttons`: `A`, `B`, `X`, `Y`,
`LB`, `RB`, `L3`, `R3`, `Menu`, `View`, `Steam`, `L4`, `L5`, `R4`, `R5`,
`DpadUp`, `DpadDown`, `DpadLeft`, `DpadRight`.

A partial `buttons` block is fine: anything you omit keeps its stock binding, so
you only need to list what you actually change. Write `"none"` to unbind a
button deliberately.

Examples:

```json
"mode": "press",  "gate": { "buttons": ["RT"] }               // right trigger only
"mode": "press",  "gate": { "buttons": ["L4", "R4"] }        // either back grip
"mode": "press",  "gate": { "buttons": ["RT", "R3"] }        // trigger OR right stick click
"mode": "always", "gate": { "buttons": [] }                  // always on
"mode": "off",    "gate": { "buttons": [] }                  // gyro disabled
```

In `press` mode the list must not be empty; the tool refuses to build, because
the gyro would never turn on.

Valid Xbox 360 targets: `none`, `a`, `b`, `x`, `y`, `lb`, `rb`, `ls`, `rs`,
`guide`, `start`, `back`, `dpad_up`, `dpad_down`, `dpad_left`, `dpad_right`.

### Notes

* **Grips are aliases.** XInput has exactly 15 buttons and the Steam Controller
  uses them all, so a grip can only duplicate an existing button — it cannot
  invent a new one. Two grips on the same side usually share one target.
* **Trim chords and the bootloader chord ignore `buttons` and `gate`.** They are
  wired to fixed physical bits, so a remap or an exotic gate can never take away
  your ability to tune the gains or reflash the dongle.
* **Gains are still trimmable at runtime** (small centre button + LB/RB +
  D-pad) but that is RAM-only — it exists so you can find a value, then bake it
  into a profile.

## Trackpad modes

Each pad has its own `mode`:

* `mouse` — thumb **velocity** moves the stick, and it springs back when the
  thumb stops. `gain`, `max_step` and both speed-gate fields apply here.
* `abs` — pad **position** maps straight to stick position (radial deadzone plus
  a 1.6 response curve), so holding a direction holds the stick. `gain`,
  `max_step` and the gate do nothing in this mode; the configurator greys them
  out rather than leaving live-looking sliders that have no effect.
* `off` — the pad does nothing.

The right pad defaults to `mouse` (aiming) and the left pad to `abs` (movement):
MOUSE mode recentres the moment the thumb stops, so it cannot hold a walk or
strafe direction. Each pad adds into its own stick and neither gates the gyro.

## Smoothing

Both inputs have a one-pole low-pass whose strength is in the profile:

* `gyro.smoothing` (1-16, default 4) filters the raw gyro samples before the
  rate is turned into stick deflection. Raise it if the view feels twitchy;
  every step adds a little lag, so 4-6 is the useful range for aiming.
* `touchpad.smoothing` (1-12, default 1) filters the pad *position*. MOUSE mode
  turns position into speed, so finite pad resolution shows up as shimmer; 2-4
  usually cleans that up without making the pad feel heavy. In ABS mode it just
  softens the aim. 1 is raw and untouched.

## Firmware side

* `firmware/bridge/fw_config.h` — the struct, the version, the field meaning.
* `firmware/bridge/fw_config.c` — the default blob and the boot-time
  validation/clamping.
* The blob is found by `"SCBRIDG1"` + version + length, so the patcher cannot
  confuse it with the same string used in the boot-time comparison.
* `crc32 == 0` means "as built, trust it", which is why an unpatched image works
  without any post-build step. Patched images carry a real CRC-32/IEEE, the same
  algorithm as Python's `zlib.crc32`.
* If validation fails, the firmware silently falls back to compiled defaults and
  clamps every field, so a bad profile cannot brick the dongle — at worst it
  behaves like the stock image.
* Layout version 9 replaced the left pad's reserved bytes with the two physical
  stick dead zones (`stick_dz_l`, `stick_dz_r`); the blob is still 128 bytes.
* Layout version 8 added the left pad (`pad_l_gain_x100`,
  `pad_l_max_step_x1000`, `pad_l_vel_gate_lo/hi_x100`, `pad_l_mode`,
  `pad_l_smooth`); the blob became 128 bytes.
* Layout version 7 added the pad speed gate (`pad_vel_gate_lo`,
  `pad_vel_gate_hi`); the blob was 116 bytes.
* Layout version 6 added the two smoothing strengths (`gyro_smooth`,
  `pad_smooth`); the blob was 112 bytes.
* Layout version 5 added per-trigger full-scale points (`trig_l_max`,
  `trig_r_max`); the blob was 110 bytes.
* Layout version 4 added optional trigger-to-button mapping at the end of the
  blob (`trig_l_btn`, `trig_r_btn`, `trig_btn_thresh`), still 108 bytes.
* Layout version 3 replaced the gate boolean with a three-state `gyro_mode`
  (off / always / press); the blob is still 108 bytes. Older profiles still
  load — a plain `"gate": true` is read as "on button press", `false` as
  "always on".

## Tests

```
python tools/host_tests/run_tests.py
```

Compiles the real `fw_config.c` on the host and checks field offsets, CRC
compatibility with `zlib.crc32`, that a patched profile arrives intact, that one
flipped bit falls back to defaults, and that out-of-range values clamp.
