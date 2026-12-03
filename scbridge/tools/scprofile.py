#!/usr/bin/env python3
"""
scprofile.py â€” read and write Steam Controller bridge profiles.

A profile is not a settings file on the dongle: it is the firmware image.
This tool finds the config blob inside a prebuilt .uf2, overwrites the payload,
fixes the CRC, and writes a new .uf2. No compiler, no SDK, no config mode.

  scprofile.py dump   --image bridge_x360.uf2
  scprofile.py init   --image bridge_x360.uf2 --out profiles/default.json
  scprofile.py build  --image bridge_x360.uf2 --profile profiles/aim.json -o aim.uf2
  scprofile.py build  ... --copy            # copy to the RPI-RM2 drive if mounted
  scprofile.py check  --image aim.uf2

The blob layout must match firmware/bridge/fw_config.h exactly.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import struct
import sys
import zlib
from pathlib import Path
from typing import Any

# --------------------------------------------------------------------------
# Blob layout â€” keep in sync with fw_config.h
# --------------------------------------------------------------------------
MAGIC = b"SCBRIDG1"
FORMAT_VERSION = 9
BLOB_SIZE = 128

# char[8], u16 version, u16 length, u32 crc32, u16 btn_map[32],
# u16 yaw, u16 pitch, u16 pad_x100, u16 dz_x10, u16 maxstep_x1000, u16 gate_thresh,
# s16 trig_l_rest, s16 trig_r_rest, u8 pad_mode, u8 gyro_gate, u8 flags, u8 gate_trig,
# u32 gate_btn_mask, u8 trig_l_btn, u8 trig_r_btn, u16 trig_btn_thresh,
# u8 trig_l_max, u8 trig_r_max, u8 gyro_smooth, u8 pad_smooth,
# u16 pad_vel_gate_lo_x100, u16 pad_vel_gate_hi_x100,
# u16 lpad_gain_x100, u16 lpad_maxstep_x1000,
# u16 lpad_vel_gate_lo_x100, u16 lpad_vel_gate_hi_x100,
# u8 lpad_mode, u8 lpad_smooth, u8 stick_dz_l, u8 stick_dz_r
FMT = "<8sHHI32H6H2h4BI2BH2B2B2H4H2B2B"
assert struct.calcsize(FMT) == BLOB_SIZE, struct.calcsize(FMT)

PAYLOAD_OFFSET = 16  # after magic, version, length, crc32

# Steam Controller button bit index -> friendly name (SDL TritonButtons order).
SC_BUTTONS: dict[int, str] = {
    0: "A",
    1: "B",
    2: "X",
    3: "Y",
    5: "R3",
    6: "View",      # right small centre button
    7: "R4",        # right back grip, upper
    8: "R5",        # right back grip, lower
    9: "RB",
    10: "DpadDown",
    11: "DpadRight",
    12: "DpadLeft",
    13: "DpadUp",
    14: "Menu",     # left small centre button
    15: "L3",
    16: "Steam",    # "..."
    17: "L4",       # left back grip, upper
    18: "L5",       # left back grip, lower
    19: "LB",
}
SC_BITS: dict[str, int] = {v: k for k, v in SC_BUTTONS.items()}

# X360 button mask -> friendly name.
XL_BUTTONS: dict[str, int] = {
    "none": 0,
    "dpad_up": 1 << 0,
    "dpad_down": 1 << 1,
    "dpad_left": 1 << 2,
    "dpad_right": 1 << 3,
    "start": 1 << 4,
    "back": 1 << 5,
    "ls": 1 << 6,
    "rs": 1 << 7,
    "lb": 1 << 8,
    "rb": 1 << 9,
    "guide": 1 << 10,
    "a": 1 << 12,
    "b": 1 << 13,
    "x": 1 << 14,
    "y": 1 << 15,
}
XL_NAMES: dict[int, str] = {v: k for k, v in XL_BUTTONS.items()}

PAD_MODES = {"off": 0, "abs": 1, "mouse": 2}
PAD_MODE_NAMES = {v: k for k, v in PAD_MODES.items()}

# Gate sources can be triggers or any Steam Controller button. "LT"/"RT" are
# special names; everything else must be a key of SC_BITS.
GATE_TRIGGERS = {"LT": 0x01, "RT": 0x02}

# gyro.mode: what decides when the gyro may move the right stick.
GYRO_MODES = {"off": 0, "always": 1, "press": 2}
GYRO_MODE_NAMES = {v: k for k, v in GYRO_MODES.items()}

FLAG_YAW_INVERT = 0x01
FLAG_PITCH_INVERT = 0x02
FLAG_STICK_Y_INV = 0x04
FLAG_TRIG_LATCH = 0x08
FLAG_TRIG_FULLCLAMP = 0x10


class ProfileError(ValueError):
    """Raised for anything the user can fix in their profile file."""


# --------------------------------------------------------------------------
# UF2 container
# --------------------------------------------------------------------------
UF2_MAGIC0 = 0x0A324655
UF2_MAGIC1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_BLOCK = 512
UF2_DATA_OFFSET = 32
UF2_DATA_MAX = 476


class Uf2Image:
    """A parsed .uf2, editable in place and re-emitted byte-for-byte."""

    def __init__(self, raw: bytes):
        if len(raw) % UF2_BLOCK:
            raise ValueError(f"not a UF2 file: {len(raw)} bytes is not a multiple of {UF2_BLOCK}")
        self.raw = bytearray(raw)
        self.blocks: list[dict[str, Any]] = []
        for i in range(len(raw) // UF2_BLOCK):
            off = i * UF2_BLOCK
            m0, m1, _flags, addr, size, _no, _num, _fam = struct.unpack_from(
                "<8I", raw, off
            )
            m_end = struct.unpack_from("<I", raw, off + UF2_BLOCK - 4)[0]
            if m0 != UF2_MAGIC0 or m1 != UF2_MAGIC1 or m_end != UF2_MAGIC_END:
                raise ValueError(f"block {i} is not a UF2 block (bad magic)")
            if size > UF2_DATA_MAX:
                raise ValueError(f"block {i} declares {size} payload bytes")
            self.blocks.append(
                {
                    "offset": off,
                    "addr": addr,
                    "size": size,
                    "data": self.raw[off + UF2_DATA_OFFSET : off + UF2_DATA_OFFSET + size],
                }
            )
        self.blocks = [b for b in self.blocks if b["size"] > 0]

    @classmethod
    def load(cls, path: str | os.PathLike[str]) -> "Uf2Image":
        return cls(Path(path).read_bytes())

    def flash_range(self) -> tuple[int, int]:
        lo = min(b["addr"] for b in self.blocks)
        hi = max(b["addr"] + b["size"] for b in self.blocks)
        return lo, hi

    def read(self, addr: int, n: int) -> bytes:
        out = bytearray()
        for i in range(n):
            a = addr + i
            for b in self.blocks:
                if b["addr"] <= a < b["addr"] + b["size"]:
                    out.append(b["data"][a - b["addr"]])
                    break
            else:
                raise ValueError(f"address 0x{a:08X} is not present in this image")
        return bytes(out)

    def write(self, addr: int, data: bytes) -> None:
        for i, byte in enumerate(data):
            a = addr + i
            for b in self.blocks:
                if b["addr"] <= a < b["addr"] + b["size"]:
                    idx = a - b["addr"]
                    b["data"][idx] = byte
                    self.raw[b["offset"] + UF2_DATA_OFFSET + idx] = byte
                    break
            else:
                raise ValueError(f"address 0x{a:08X} is not present in this image")

    def find_all(self, needle: bytes) -> list[int]:
        """Search the flash image as one contiguous span.

        Searching each block separately is wrong: a needle can straddle a block
        boundary, and the config blob does exactly that as soon as the firmware
        grows (its 12-byte signature landed 8 bytes before the end of a block).
        The image is small, so flatten it and search that.
        """
        if not needle:
            return []
        lo, hi = self.flash_range()
        flat = bytearray(hi - lo)
        for b in sorted(self.blocks, key=lambda x: x["addr"]):
            start = b["addr"] - lo
            flat[start : start + len(b["data"])] = b["data"]

        hits: list[int] = []
        start = 0
        while True:
            i = flat.find(needle, start)
            if i < 0:
                break
            hits.append(lo + i)
            start = i + 1
        return hits

    def save(self, path: str | os.PathLike[str]) -> None:
        Path(path).write_bytes(self.raw)


# --------------------------------------------------------------------------
# Profile <-> blob
# --------------------------------------------------------------------------
DEFAULT_PROFILE: dict[str, Any] = {
    "name": "Default",
    "pad_mode": "mouse",
    "gyro": {
        "yaw_gain": 160,
        "pitch_gain": 140,
        "deadzone_dps": 2.5,
        "mode": "press",
        "gate": {"threshold": 1500, "buttons": ["LT", "RT"]},
        "invert_yaw": False,
        "invert_pitch": False,
    },
    "touchpad": {"mode": "mouse", "gain": 0.25, "max_step": 0.08, "smoothing": 1,
                 "speed_gate_lo": 0.60, "speed_gate_hi": 1.00},
    # The left pad drives the left stick. ABSOLUTE is the sane default: MOUSE
    # mode springs back the moment the thumb stops, so it cannot hold a
    # walk/strafe direction.
    "left_touchpad": {"mode": "abs", "gain": 0.25, "max_step": 0.08,
                      "smoothing": 1,
                      "speed_gate_lo": 0.60, "speed_gate_hi": 1.00},
    "triggers": {"left_rest": 0, "right_rest": 86,
                 "left_button": "none", "right_button": "none",
                 "button_threshold": 30,
                 # Both on: the top of the stroke is pinned to 100%, which hosts
                 # that test for an exact 255 need. Turn both off for a straight
                 # analog reading (racing games).
                 "full_press_latch": True,
                 "full_press_clamp": True},
    "sticks": {"invert_y": False, "left_deadzone": 0, "right_deadzone": 0},
    "buttons": {
        "A": "a",
        "B": "b",
        "X": "x",
        "Y": "y",
        "LB": "lb",
        "RB": "rb",
        "L3": "ls",
        "R3": "rs",
        "DpadUp": "dpad_up",
        "DpadDown": "dpad_down",
        "DpadLeft": "dpad_left",
        "DpadRight": "dpad_right",
        "Menu": "back",
        "View": "start",
        "Steam": "guide",
        "L4": "a",
        "L5": "a",
        "R4": "b",
        "R5": "b",
    },
}


def _num(value: Any, lo: float, hi: float, what: str) -> float:
    try:
        f = float(value)
    except (TypeError, ValueError):
        raise ProfileError(f"{what}: expected a number, got {value!r}")
    if not lo <= f <= hi:
        raise ProfileError(f"{what}: {f} is outside the allowed range {lo}..{hi}")
    return f


def _bool(value: Any, what: str) -> bool:
    """Accept JSON true/false, 0/1, or "yes"/"no" and nothing else."""
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return value != 0
    if isinstance(value, str):
        v = value.strip().lower()
        if v in ("1", "true", "yes", "on"):
            return True
        if v in ("0", "false", "no", "off", ""):
            return False
    raise ProfileError(f"{what}: {value!r} must be true or false")


def _button_mask(name: Any, what: str) -> int:
    key = str(name).strip().lower()
    if key not in XL_BUTTONS:
        raise ProfileError(
            f"{what}: {name!r} is not an Xbox 360 button. "
            f"Valid: {', '.join(sorted(k for k in XL_BUTTONS if k != 'none'))}, none"
        )
    return XL_BUTTONS[key]


def _parse_gyro_mode(gyro: dict[str, Any]) -> str:
    """Return "off" | "always" | "press" for the gyro.

    Accepts the current `"mode": "press"` form and the older
    `"gate": {"enabled": true}` / `"gate": true` form, where a disabled gate
    meant "always on" (there was no way to switch the gyro off).
    """
    if "mode" in gyro:
        key = str(gyro["mode"]).strip().lower()
        if key not in GYRO_MODES:
            raise ProfileError(
                f"gyro.mode: {gyro['mode']!r} must be off, always or press"
            )
        return key
    gate = gyro.get("gate", {})
    if isinstance(gate, dict):
        enabled = bool(gate.get("enabled", True))
    else:
        enabled = bool(gate)
    return "press" if enabled else "always"


def _parse_gate(gyro: dict[str, Any], mode: str) -> tuple[int, int, int]:
    """Return (trigger_mask, button_mask, threshold) for the gyro gate.

    Accepts both the current nested form

        "gate": {"threshold": 1500, "buttons": ["LT", "RT"]}

    and the older flat form ("gate": true, "gate_threshold": 1500), which means
    "either trigger".
    """
    gate = gyro.get("gate", {"threshold": 1500, "buttons": ["LT", "RT"]})
    if isinstance(gate, dict):
        sources = gate.get("buttons", ["LT", "RT"])
        threshold = gate.get("threshold", gyro.get("gate_threshold", 1500))
    else:
        sources = ["LT", "RT"]
        threshold = gyro.get("gate_threshold", 1500)

    trig_mask = 0
    btn_mask = 0
    for name in sources:
        key = str(name).strip()
        if key.upper() in GATE_TRIGGERS:
            trig_mask |= GATE_TRIGGERS[key.upper()]
        elif key in SC_BITS:
            btn_mask |= 1 << SC_BITS[key]
        else:
            raise ProfileError(
                f"gyro.gate.buttons: {name!r} is not a gate source. "
                f"Valid: LT, RT, {', '.join(sorted(SC_BITS))}"
            )
    if mode == "press" and not (trig_mask or btn_mask):
        raise ProfileError(
            "gyro.mode is 'press' but no gate source is selected, so the gyro "
            "would never turn on. Add at least one source, or choose 'always' "
            "or 'off'."
        )
    return (trig_mask, btn_mask,
            int(round(_num(threshold, 0, 32000, "gyro.gate.threshold"))))


def _button_index(name: Any, what: str) -> int:
    """X360 button name -> bit index, or 0xFF for none."""
    key = str(name).strip().lower()
    if key not in XL_BUTTONS:
        raise ProfileError(
            f"{what}: {name!r} is not an Xbox 360 button. "
            f"Valid: {', '.join(sorted(XL_BUTTONS))}"
        )
    mask = XL_BUTTONS[key]
    if mask == 0:
        return 0xFF
    return mask.bit_length() - 1


def _pad_section(section: dict[str, Any], what: str,
                 default_mode: str) -> tuple[int, int, int, int, int, int]:
    """Validate one trackpad section.

    Returns (gain_x100, max_step_x1000, mode, smooth, gate_lo_x100,
    gate_hi_x100) ready to pack. Both pads use the same shape, so the right and
    left pages cannot drift apart.
    """
    mode = str(section.get("mode", default_mode)).strip().lower()
    if mode not in PAD_MODES:
        raise ProfileError(
            f"{what}.mode: {mode!r} must be one of {', '.join(PAD_MODES)}"
        )
    gain = int(round(_num(section.get("gain", 0.25), 0.02, 2.0,
                          f"{what}.gain") * 100))
    max_step = int(round(_num(section.get("max_step", 0.08), 0.005, 1.0,
                              f"{what}.max_step") * 1000))
    smooth = int(round(_num(section.get("smoothing", 1), 1, 12,
                            f"{what}.smoothing")))
    # Speed gate: hundredths of a pad-width per second. 0 disables the gate.
    gate_lo = int(round(_num(section.get("speed_gate_lo", 0.60), 0, 10,
                            f"{what}.speed_gate_lo") * 100))
    gate_hi = int(round(_num(section.get("speed_gate_hi", 1.00), 0, 10,
                            f"{what}.speed_gate_hi") * 100))
    if gate_hi < gate_lo:
        gate_hi = gate_lo
    return gain, max_step, PAD_MODES[mode], smooth, gate_lo, gate_hi


def profile_to_blob(profile: dict[str, Any], *, magic: bytes = MAGIC) -> bytes:
    """Validate a profile dict and return the 128-byte blob with a fresh CRC."""
    gyro = profile.get("gyro", {})
    pad = profile.get("touchpad", {})
    lpad = profile.get("left_touchpad", {})
    trig = profile.get("triggers", {})
    sticks = profile.get("sticks", {})

    btn_map = [0] * 32
    # Start from the stock bindings so a partial profile only has to list what
    # it changes; an explicit "none" is still how you unbind something.
    buttons_in = dict(DEFAULT_PROFILE["buttons"])
    buttons_in.update(profile.get("buttons") or {})
    for sc_name, xb_name in buttons_in.items():
        if sc_name not in SC_BITS:
            raise ProfileError(
                f"buttons: {sc_name!r} is not a Steam Controller button. "
                f"Valid: {', '.join(sorted(SC_BITS))}"
            )
        btn_map[SC_BITS[sc_name]] = _button_mask(xb_name, f"buttons.{sc_name}")

    # `pad_mode` at the top level is the pre-v8 home of the right pad's mode;
    # `touchpad.mode` wins when both are present.
    right_default_mode = str(profile.get("pad_mode", "mouse")).strip().lower()

    flags = 0
    if gyro.get("invert_yaw"):
        flags |= FLAG_YAW_INVERT
    if gyro.get("invert_pitch"):
        flags |= FLAG_PITCH_INVERT
    if sticks.get("invert_y"):
        flags |= FLAG_STICK_Y_INV
    # Trigger shaping: absent means "on", which keeps older profiles behaving
    # exactly as they did. Set false for a true analog top end.
    if _bool(trig.get("full_press_latch", True), "triggers.full_press_latch"):
        flags |= FLAG_TRIG_LATCH
    if _bool(trig.get("full_press_clamp", True), "triggers.full_press_clamp"):
        flags |= FLAG_TRIG_FULLCLAMP

    yaw = int(round(_num(gyro.get("yaw_gain", 160), 20, 640, "gyro.yaw_gain")))
    pitch = int(round(_num(gyro.get("pitch_gain", 140), 20, 640, "gyro.pitch_gain")))
    pad_gain, max_step, pad_mode, pad_smooth, gate_lo, gate_hi = _pad_section(
        pad, "touchpad", right_default_mode)
    l_pad_gain, l_max_step, l_pad_mode, l_pad_smooth, l_gate_lo, l_gate_hi = \
        _pad_section(lpad, "left_touchpad", "abs")
    deadzone = int(round(_num(gyro.get("deadzone_dps", 2.5), 0, 50, "gyro.deadzone_dps") * 10))
    l_rest = int(round(_num(trig.get("left_rest", 0), -4096, 8192, "triggers.left_rest")))
    r_rest = int(round(_num(trig.get("right_rest", 86), -4096, 8192, "triggers.right_rest")))
    gyro_mode = _parse_gyro_mode(gyro)
    gate_trig, gate_mask, gate_thresh = _parse_gate(gyro, gyro_mode)

    l_btn = _button_index(trig.get("left_button", "none"), "triggers.left_button")
    r_btn = _button_index(trig.get("right_button", "none"), "triggers.right_button")
    pct = _num(trig.get("button_threshold", 30), 1.5, 100,
               "triggers.button_threshold")
    btn_thresh = max(500, min(32000, int(round(pct / 100.0 * 32767))))
    l_max = int(round(_num(trig.get("left_max", 100), 20, 100, "triggers.left_max")))
    r_max = int(round(_num(trig.get("right_max", 100), 20, 100, "triggers.right_max")))
    # Physical stick dead zones, percent. 100 = the stick is off entirely.
    l_dz = int(round(_num(sticks.get("left_deadzone", 0), 0, 100,
                          "sticks.left_deadzone")))
    r_dz = int(round(_num(sticks.get("right_deadzone", 0), 0, 100,
                          "sticks.right_deadzone")))
    gyro_smooth = int(round(_num(gyro.get("smoothing", 4), 1, 16, "gyro.smoothing")))

    payload = struct.pack(
        "<32H6H2h4BI2BH2B2B2H4H2B2B",
        *btn_map,
        yaw, pitch, pad_gain, deadzone, max_step, gate_thresh,
        l_rest, r_rest,
        pad_mode,
        GYRO_MODES[gyro_mode],
        flags,
        gate_trig,
        gate_mask,
        l_btn,
        r_btn,
        btn_thresh,
        l_max,
        r_max,
        gyro_smooth,
        pad_smooth,
        gate_lo,
        gate_hi,
        l_pad_gain,
        l_max_step,
        l_gate_lo,
        l_gate_hi,
        l_pad_mode,
        l_pad_smooth,
        l_dz,
        r_dz,
    )
    assert len(payload) == BLOB_SIZE - PAYLOAD_OFFSET

    crc = zlib.crc32(payload) & 0xFFFFFFFF
    header = struct.pack("<8sHHI", magic, FORMAT_VERSION, BLOB_SIZE, crc)
    return header + payload


def blob_to_profile(blob: bytes, *, name: str = "Default") -> dict[str, Any]:
    """Turn a 128-byte blob into a profile dict with friendly units."""
    if len(blob) != BLOB_SIZE:
        raise ValueError("wrong blob size")
    fields = struct.unpack(FMT, blob)
    magic = fields[0]
    version, length, crc = fields[1], fields[2], fields[3]
    if magic != MAGIC:
        raise ValueError(f"blob magic is {magic!r}, expected {MAGIC!r}")
    if version != FORMAT_VERSION:
        raise ValueError(f"blob version {version} != {FORMAT_VERSION} (rebuild the firmware?)")
    if length != BLOB_SIZE:
        raise ValueError(f"blob length {length} != {BLOB_SIZE}")

    btn_map = fields[4 : 4 + 32]
    (
        yaw, pitch, pad_gain, deadzone, max_step, gate_thresh,
        l_rest, r_rest, pad_mode, gyro_mode, flags, gate_trig,
        gate_mask, l_btn, r_btn, btn_thresh, l_max, r_max, gyro_smooth, pad_smooth,
        gate_lo, gate_hi,
        l_pad_gain, l_max_step, l_gate_lo, l_gate_hi, l_pad_mode, l_pad_smooth,
        l_dz, r_dz,
    ) = fields[4 + 32 :]

    payload = blob[PAYLOAD_OFFSET:]
    crc_ok = crc == 0 or crc == (zlib.crc32(payload) & 0xFFFFFFFF)

    buttons: dict[str, str] = {}
    for bit, sc_name in SC_BUTTONS.items():
        mask = btn_map[bit]
        buttons[sc_name] = XL_NAMES.get(mask, f"0x{mask:04X}")

    gate_sources: list[str] = []
    if gate_trig & GATE_TRIGGERS["LT"]:
        gate_sources.append("LT")
    if gate_trig & GATE_TRIGGERS["RT"]:
        gate_sources.append("RT")
    for bit in sorted(SC_BUTTONS):
        if gate_mask & (1 << bit):
            gate_sources.append(SC_BUTTONS[bit])

    return {
        "name": name,
        "pad_mode": PAD_MODE_NAMES.get(pad_mode, f"unknown({pad_mode})"),
        "gyro": {
            "yaw_gain": yaw,
            "pitch_gain": pitch,
            "deadzone_dps": deadzone / 10.0,
            "mode": GYRO_MODE_NAMES.get(gyro_mode, f"unknown({gyro_mode})"),
            "gate": {
                "threshold": gate_thresh,
                "buttons": gate_sources,
            },
            "smoothing": gyro_smooth,
            "invert_yaw": bool(flags & FLAG_YAW_INVERT),
            "invert_pitch": bool(flags & FLAG_PITCH_INVERT),
        },
        "touchpad": {"mode": PAD_MODE_NAMES.get(pad_mode, f"unknown({pad_mode})"),
                     "gain": pad_gain / 100.0, "max_step": max_step / 1000.0,
                     "smoothing": pad_smooth,
                     "speed_gate_lo": gate_lo / 100.0,
                     "speed_gate_hi": gate_hi / 100.0},
        "left_touchpad": {
                     "mode": PAD_MODE_NAMES.get(l_pad_mode, f"unknown({l_pad_mode})"),
                     "gain": l_pad_gain / 100.0,
                     "max_step": l_max_step / 1000.0,
                     "smoothing": l_pad_smooth,
                     "speed_gate_lo": l_gate_lo / 100.0,
                     "speed_gate_hi": l_gate_hi / 100.0},
        "triggers": {
            "left_rest": l_rest,
            "right_rest": r_rest,
            "left_button": XL_NAMES.get(1 << l_btn, "none") if l_btn < 16 else "none",
            "right_button": XL_NAMES.get(1 << r_btn, "none") if r_btn < 16 else "none",
            "button_threshold": round(btn_thresh / 32767.0 * 100.0, 1),
            "left_max": l_max,
            "right_max": r_max,
            "full_press_latch": bool(flags & FLAG_TRIG_LATCH),
            "full_press_clamp": bool(flags & FLAG_TRIG_FULLCLAMP),
        },
        "sticks": {"invert_y": bool(flags & FLAG_STICK_Y_INV),
                   "left_deadzone": l_dz, "right_deadzone": r_dz},
        "buttons": dict(sorted(buttons.items(), key=lambda kv: SC_BITS[kv[0]])),
        "_meta": {"magic": magic.decode("ascii", "replace"), "version": version,
                  "crc32": crc, "crc_ok": crc_ok},
    }


# --------------------------------------------------------------------------
# Image <-> blob
# --------------------------------------------------------------------------
def find_blob(img: Uf2Image) -> int:
    """Return the flash address of the one and only config blob."""
    # The magic alone is not unique: the firmware also contains "SCBRIDG1" as a
    # string literal for the boot-time comparison. Requiring the version and
    # length right behind the magic matches only the real struct.
    signature = MAGIC + struct.pack("<HH", FORMAT_VERSION, BLOB_SIZE)
    hits = img.find_all(signature)
    if not hits:
        if img.find_all(MAGIC):
            raise ValueError(
                "found a profile blob, but its version/length do not match this "
                f"tool (tool speaks v{FORMAT_VERSION}, {BLOB_SIZE} bytes). "
                "Rebuild the firmware, or use the matching scprofile.py."
            )
        raise ValueError(
            "no profile blob found in this image. Is it a bridge firmware .uf2 "
            "built after the profile support was added?"
        )
    if len(hits) > 1:
        addrs = ", ".join(f"0x{a:08X}" for a in hits)
        raise ValueError(
            f"found {len(hits)} profile blobs ({addrs}); refusing to guess which "
            "one is live. Rebuild the firmware, or pass the right image."
        )
    return hits[0]


def read_profile(img: Uf2Image, *, name: str = "Default") -> dict[str, Any]:
    return blob_to_profile(img.read(find_blob(img), BLOB_SIZE), name=name)


def apply_profile(img: Uf2Image, profile: dict[str, Any]) -> None:
    addr = find_blob(img)
    blob = profile_to_blob(profile)
    img.write(addr, blob)


# --------------------------------------------------------------------------
# Drive helpers
# --------------------------------------------------------------------------
def _drive_candidates() -> list[Path]:
    """Every mounted volume we can enumerate, without touching dead media."""
    if os.name == "nt":
        out: list[Path] = []
        lister = getattr(os, "listdrives", None)
        if lister is not None:
            try:
                for d in lister():
                    try:
                        out.append(Path(d))
                    except OSError:
                        pass
                return out
            except OSError:
                pass
        import string
        for letter in string.ascii_uppercase:
            try:
                root = Path(f"{letter}:\\")
                if root.exists():          # a CD-ROM with no disc raises here
                    out.append(root)
            except OSError:
                continue
        return out

    out = []
    for base in ("/media", "/run/media", "/Volumes", "/mnt"):
        p = Path(base)
        try:
            if p.is_dir():
                out.extend([d for d in p.iterdir() if d.is_dir()])
                out.extend([d for d in p.glob("*/*") if d.is_dir()])
        except OSError:
            continue
    return out


def find_uf2_drive() -> Path | None:
    """Locate a mounted RP-series bootloader drive, cross-platform.

    The UF2 bootloader always writes INFO_UF2.TXT to the volume root, so that
    file is the reliable marker. Anything unreadable is skipped, never fatal.
    """
    for root in _drive_candidates():
        try:
            if (root / "INFO_UF2.TXT").is_file():
                return root
        except OSError:
            continue
    return None


def describe_drive() -> str:
    """One-line description of the bootloader drive, for the UI status bar."""
    try:
        drive = find_uf2_drive()
    except OSError as exc:
        return f"drive scan failed: {exc}"
    return f"dongle drive: {drive}" if drive is not None else "dongle drive: not mounted"


def copy_to_drive(uf2: Path, drive: Path) -> Path:
    dest = drive / uf2.name
    shutil.copyfile(uf2, dest)
    return dest


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------
def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Read and write Steam Controller bridge profiles inside a .uf2."
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_dump = sub.add_parser("dump", help="print the profile stored in an image")
    p_dump.add_argument("--image", required=True)

    p_init = sub.add_parser("init", help="write the image's profile out as JSON")
    p_init.add_argument("--image", required=True)
    p_init.add_argument("--out", required=True)

    p_build = sub.add_parser("build", help="produce a .uf2 for a profile")
    p_build.add_argument("--image", required=True, help="base firmware .uf2")
    p_build.add_argument("--profile", required=True, help="profile JSON")
    p_build.add_argument("-o", "--out", required=True)
    p_build.add_argument("--copy", action="store_true",
                         help="copy the result to the mounted RPI-RM2 drive")

    p_check = sub.add_parser("check", help="validate that a .uf2 carries a good blob")
    p_check.add_argument("--image", required=True)

    p_drive = sub.add_parser("drive", help="report the bootloader drive, if mounted")
    args = parser.parse_args(argv)

    try:
        if args.cmd == "dump":
            img = Uf2Image.load(args.image)
            prof = read_profile(img, name=Path(args.image).stem)
            print(json.dumps(prof, indent=2))
            return 0

        if args.cmd == "init":
            img = Uf2Image.load(args.image)
            prof = read_profile(img, name="Default")
            prof.pop("_meta", None)
            Path(args.out).parent.mkdir(parents=True, exist_ok=True)
            Path(args.out).write_text(json.dumps(prof, indent=2) + "\n", encoding="utf-8")
            print(f"wrote {args.out}")
            return 0

        if args.cmd == "build":
            profile = json.loads(Path(args.profile).read_text(encoding="utf-8-sig"))
            img = Uf2Image.load(args.image)
            apply_profile(img, profile)
            out = Path(args.out)
            out.parent.mkdir(parents=True, exist_ok=True)
            img.save(out)
            print(f"wrote {out}  ({out.stat().st_size} bytes)  profile={profile.get('name', '?')}")
            if args.copy:
                drive = find_uf2_drive()
                if drive is None:
                    print("no RPI-RM2 drive mounted; copy the .uf2 by hand", file=sys.stderr)
                    return 0
                dest = copy_to_drive(out, drive)
                print(f"copied to {dest}")
            return 0

        if args.cmd == "check":
            img = Uf2Image.load(args.image)
            addr = find_blob(img)
            prof = read_profile(img)
            meta = prof["_meta"]
            print(f"blob at 0x{addr:08X}, version {meta['version']}, "
                  f"crc32 {'ok' if meta['crc_ok'] else 'MISMATCH'}")
            if not meta["crc_ok"]:
                return 1
            print(f"profile: {json.dumps({k: v for k, v in prof.items() if k != '_meta'})[:120]}...")
            return 0

        if args.cmd == "drive":
            drive = find_uf2_drive()
            print(drive if drive else "not mounted")
            return 0

    except (ProfileError, ValueError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
