#!/usr/bin/env python3
"""
scprofile_gui.py - point-and-click profile builder for the Steam Controller

Styled after the Steam Controller configuration screen: dark navy, cyan glow,
a vector controller you click, and the current binding shown underneath.

Everything here is stdlib: tkinter + the engine in scprofile.py. No compiler, no
SDK, no driver, and nothing is written to the dongle except firmware.
"""
from __future__ import annotations

import copy
import json
import os
import sys
import tkinter as tk
import tkinter.font as tkfont
from pathlib import Path
from tkinter import filedialog, messagebox

import scprofile as engine

if getattr(sys, "frozen", False):
    FROZEN = True
    REPO_ROOT = Path(sys.executable).resolve().parent
else:
    FROZEN = False
    REPO_ROOT = Path(__file__).resolve().parents[1]
PROFILE_DIR = REPO_ROOT / "profiles"
FIRMWARE_DIR = REPO_ROOT / "firmware"

# A packaged build is meant to live on a flash drive and be run from anywhere:
# it owns its two data folders and creates them on first run. A read-only stick
# must not crash the tool, so a failure here is ignored and only surfaces when
# the user tries to save.
if FROZEN:
    for _d in (PROFILE_DIR, FIRMWARE_DIR):
        try:
            _d.mkdir(parents=True, exist_ok=True)
        except OSError:
            pass


def _out_dir() -> Path:
    """Where built .uf2 files go: profiles/ in a packaged build, build/ in the tree."""
    return PROFILE_DIR if FROZEN else REPO_ROOT / "build"

# Platform fonts. Tk would silently substitute a missing family, but the
# resulting metrics differ enough to break the layout that was tuned on Windows.
if sys.platform.startswith("win"):
    UI_FONT, MONO_FONT = "Segoe UI", "Consolas"
elif sys.platform == "darwin":
    UI_FONT, MONO_FONT = "Helvetica Neue", "Menlo"
else:
    UI_FONT, MONO_FONT = "DejaVu Sans", "DejaVu Sans Mono"


def _state_dir() -> Path:
    """Where the GUI remembers the last profile it had open."""
    base = os.environ.get("APPDATA") or os.environ.get("XDG_CONFIG_HOME")
    if base:
        return Path(base) / "SCBridge"
    return Path.home() / ".config" / "SCBridge"


# %APPDATA% survives moving the tool folder, and works when the tool sits in a
# read-only place. Nothing here is required for the tool to run: if it cannot be
# written, the GUI simply starts on the default profile as before.
STATE_FILE = _state_dir() / "ui_state.json"

C = {
    "bg": "#050c17",
    "bg2": "#071223",
    "panel": "#0a1a2c",
    "panel_hi": "#0f2438",
    "border": "#1b4763",
    "border_hi": "#2d6d8e",
    "cyan": "#5ad4ef",
    "cyan_dim": "#2f86a3",
    "cyan_glow": "#0e3b50",
    "text": "#cfe9f5",
    "muted": "#6c93a8",
    "body": "#16293c",
    "body_dark": "#0e1d2c",
    "body_hi": "#1e3a52",
    "green": "#7ddc52",
    "red": "#e2564d",
    "blue": "#4aa8e8",
    "yellow": "#e8c84a",
}


# ---------------------------------------------------------------------------
# Fonts
# ---------------------------------------------------------------------------
# The window is sized to its content, so on a TV the type is small. When the
# window is maximized, every font goes up two points: one for the sofa, one
# more for the body/explanation text that was smallest to begin with. Base
# sizes are captured the first time a widget is seen; applying delta 2 and then
# 0 is therefore idempotent no matter how many <Configure> events arrive.
def _font_parts(spec) -> tuple[str, int, tuple[str, ...]] | None:
    """Resolve a Tk font spec to (family, size, extra style words)."""
    try:
        actual = tkfont.Font(font=spec).actual()
    except tk.TclError:
        return None
    styles: list[str] = []
    if actual["weight"] == "bold":
        styles.append("bold")
    if actual["slant"] == "italic":
        styles.append("italic")
    if actual["underline"]:
        styles.append("underline")
    if actual["overstrike"]:
        styles.append("overstrike")
    return (str(actual["family"]), int(actual["size"]), tuple(styles))


def _font_spec(base: tuple[str, int, tuple[str, ...]], delta: int):
    family, size, styles = base
    # Sizes are in points (positive) except for deliberately pixel-sized fonts,
    # which should not be nudged by a point.
    if size <= 0:
        return (family, size, *styles)
    return (family, size + delta, *styles)


def _walk_widgets(widget):
    yield widget
    for child in widget.winfo_children():
        yield from _walk_widgets(child)


TARGET_CHOICES: list[tuple[str, str]] = [
    ("NONE", "none"), ("A", "a"), ("B", "b"), ("X", "x"), ("Y", "y"),
    ("LB", "lb"), ("RB", "rb"), ("LS", "ls"), ("RS", "rs"),
    ("GUIDE", "guide"), ("START", "start"), ("BACK", "back"),
    # Solid triangles rather than thin arrows: at this size the arrow glyphs
    # nearly disappear against the chip background.
    ("D\u25b2", "dpad_up"), ("D\u25bc", "dpad_down"),
    ("D\u25c0", "dpad_left"), ("D\u25b6", "dpad_right"),
]
TARGET_LABEL = {v: k for k, v in TARGET_CHOICES}
LONG_LABEL = dict(TARGET_LABEL)
LONG_LABEL.update({"dpad_up": "D-PAD \u25b2", "dpad_down": "D-PAD \u25bc",
                   "dpad_left": "D-PAD \u25c0", "dpad_right": "D-PAD \u25b6"})

# Canvas geometry for each Steam Controller input: anchor (x, y) of its hotspot.
# The canvas is deliberately compact: on a 1080p laptop at 150% scaling the
# logical screen is only 1024x576, so the whole app must fit in about 860x540.
HOTSPOTS: dict[str, tuple[float, float]] = {
    "LT": (300, 58), "LB": (332, 74),
    "RT": (560, 58), "RB": (528, 74),
    "DpadUp": (300, 170), "DpadDown": (300, 210),
    "DpadLeft": (280, 190), "DpadRight": (320, 190),
    "L3": (372, 190), "R3": (488, 190),
    "Menu": (415, 82), "View": (445, 82), "Steam": (430, 177),
    "A": (546, 212), "B": (569, 188), "X": (523, 188), "Y": (546, 165),
    "L4": (291, 243), "L5": (311, 265), "R4": (569, 243), "R5": (549, 265),
}

# Side label stacks, mirroring the Steam Controller screen. Rows are 26 px
# apart so all eleven fit in the 300 px canvas.
LEFT_LABELS = [
    ("LT", "LEFT TRIGGER", 24),
    ("LB", "LEFT BUMPER", 48),
    ("DpadUp", "D-PAD UP", 76),
    ("DpadLeft", "D-PAD LEFT", 100),
    ("DpadRight", "D-PAD RIGHT", 124),
    ("DpadDown", "D-PAD DOWN", 148),
    ("L3", "L STICK CLICK", 176),
    ("L4", "L4 GRIP", 200),
    ("L5", "L5 GRIP", 224),
    ("Menu", "MENU / BACK", 250),
]
RIGHT_LABELS = [
    ("RT", "RIGHT TRIGGER", 24),
    ("RB", "RIGHT BUMPER", 48),
    ("Y", "Y BUTTON", 76),
    ("X", "X BUTTON", 100),
    ("B", "B BUTTON", 124),
    ("A", "A BUTTON", 148),
    ("R3", "R STICK CLICK", 176),
    ("R4", "R4 GRIP", 200),
    ("R5", "R5 GRIP", 224),
    ("View", "VIEW / START", 248),
    ("Steam", "STEAM (\u2026)", 270),
]

ABXY_COLOURS = {"A": C["green"], "B": C["red"], "X": C["blue"], "Y": C["yellow"]}

SC_DISPLAY = {
    "A": "A", "B": "B", "X": "X", "Y": "Y", "LB": "LB", "RB": "RB",
    "L3": "L3", "R3": "R3", "Menu": "MENU", "View": "VIEW", "Steam": "STEAM",
    "L4": "L4", "L5": "L5", "R4": "R4", "R5": "R5",
    "DpadUp": "D-PAD \u2191", "DpadDown": "D-PAD \u2193",
    "DpadLeft": "D-PAD \u2190", "DpadRight": "D-PAD \u2192",
}

# What each physical input is, in plain language, shown under the controller.
INPUT_HELP = {
    "LT": "Left trigger (analogue) \u2014 can also arm the gyro.",
    "RT": "Right trigger (analogue) \u2014 can also arm the gyro.",
    "LB": "Left bumper \u2014 the shoulder button above the left pad.",
    "RB": "Right bumper \u2014 the shoulder button above the right pad.",
    "DpadUp": "D-pad up \u2014 the small cross below the left stick.",
    "DpadDown": "D-pad down \u2014 the small cross below the left stick.",
    "DpadLeft": "D-pad left \u2014 the small cross below the left stick.",
    "DpadRight": "D-pad right \u2014 the small cross below the left stick.",
    "L3": "Left stick click \u2014 press the left stick straight in.",
    "R3": "Right stick click \u2014 press the right stick straight in.",
    "Menu": "Left small centre button (SDL calls it Menu).",
    "View": "Right small centre button (SDL calls it View).",
    "Steam": "The \u201c...\u201d button under the centre.",
    "A": "Face button A \u2014 the bottom one in the right cluster.",
    "B": "Face button B \u2014 the right one in the cluster.",
    "X": "Face button X \u2014 the left one in the cluster.",
    "Y": "Face button Y \u2014 the top one in the cluster.",
    "L4": "Left back grip, upper \u2014 duplicates an existing button.",
    "L5": "Left back grip, lower \u2014 usually paired with L4.",
    "R4": "Right back grip, upper \u2014 duplicates an existing button.",
    "R5": "Right back grip, lower \u2014 usually paired with R4.",
}

TAB_HELP = {
    "buttons": "Click an input, then pick what the Xbox 360 sends.",
    "gyro": "Rotating the controller turns the right stick; the gate arms it.",
    "pad": "The right pad drives the right stick.",
    "lpad": "The left pad drives the left stick.",
    "sticks": "The controller's own sticks: dead zones, or turn them off.",
    "cal": "Trigger calibration, buttons and analog output.",
}


class Chip(tk.Label):
    """A selectable pill, used for bindings and gate sources."""

    def __init__(self, parent, text, command, *, selected=False, width=None):
        super().__init__(
            parent, text=text, bd=0, padx=7, pady=2,
            font=(UI_FONT, 9, "bold"), cursor="hand2",
        )
        if width:
            self.configure(width=width)
        self._command = command
        self._selected = selected
        self._enabled = True
        self.bind("<Button-1>", self._click)
        self.bind("<Enter>", lambda _e: self._hover(True))
        self.bind("<Leave>", lambda _e: self._hover(False))
        self.set_selected(selected)

    def _click(self, _event=None):
        if self._enabled:
            self._command(self)

    def set_selected(self, selected: bool) -> None:
        self._selected = selected
        if not self._enabled:
            self.configure(bg=C["bg2"], fg=C["muted"])
        elif selected:
            self.configure(bg=C["cyan"], fg=C["bg"])
        else:
            self.configure(bg=C["panel_hi"], fg=C["text"])

    def set_enabled(self, enabled: bool) -> None:
        self._enabled = enabled
        self.configure(cursor="hand2" if enabled else "")
        self.set_selected(self._selected)

    def _hover(self, on: bool) -> None:
        if self._selected or not self._enabled:
            return
        self.configure(bg=C["cyan_glow"] if on else C["panel_hi"])


class FlatButton(tk.Label):
    """A flat button that does not look like a 1995 Windows control."""

    def __init__(self, parent, text, command, *, primary=False):
        self._primary = primary
        super().__init__(
            parent, text=text, bd=0, padx=14, pady=5, cursor="hand2",
            font=(UI_FONT, 9, "bold"),
            bg=C["cyan"] if primary else C["panel_hi"],
            fg=C["bg"] if primary else C["text"],
        )
        self.bind("<Button-1>", lambda _e: command())
        self.bind("<Enter>", lambda _e: self.configure(
            bg=C["cyan_glow"] if not primary else "#7de3ff"))
        self.bind("<Leave>", lambda _e: self.configure(
            bg=C["cyan"] if primary else C["panel_hi"]))


class ControllerView(tk.Canvas):
    """Vector Steam Controller with clickable hotspots and callout lines."""

    W, H = 860, 288
    CX = 430

    def __init__(self, parent, on_select):
        super().__init__(parent, width=self.W, height=self.H, bg=C["bg"],
                         highlightthickness=0)
        self.on_select = on_select
        self.selected: str | None = None
        self._label_items: dict[str, int] = {}
        self._draw()

    # ---------------- drawing ----------------
    def _draw(self):
        self._draw_body()
        self._draw_pads()
        self._draw_sticks()
        self._draw_dpad()
        self._draw_abxy()
        self._draw_centre()
        self._draw_grips()
        self._draw_side_labels()
        self._selected_ring = self.create_oval(0, 0, 0, 0, outline=C["cyan"],
                                               width=2, state="hidden")
        self._callout = self.create_line(0, 0, 0, 0, fill=C["cyan"], width=1,
                                         state="hidden")
        # The strip above the controller is empty space: use it to explain
        # whatever the pointer is over, which costs no layout height.
        self._caption = self.create_text(
            self.W // 2, 16, text="Click any input on the controller or a side "
                                  "label to rebind it.", fill=C["muted"],
            font=(UI_FONT, 8), anchor="center")

    def set_caption(self, text: str, strong: bool = False) -> None:
        self.itemconfigure(self._caption, text=text,
                           fill=C["cyan"] if strong else C["muted"])


    # Solid, flat shapes: the body is one filled silhouette and every control is
    # a cut-out, rather than a collection of thin outlines.
    HOLE = "#071223"
    BODY = "#1d405a"
    RIM = "#2d6d8e"

    def _draw_body(self):
        outline = [
            310, 62, 550, 62, 574, 76, 584, 104, 584, 166,
            590, 200, 590, 232, 580, 256, 562, 270, 544, 264,
            534, 244, 530, 216, 512, 204, 460, 198, 400, 198,
            348, 204, 330, 216, 326, 244, 316, 264, 298, 270,
            280, 256, 270, 232, 270, 200, 276, 166, 276, 104,
            286, 76,
        ]
        self.create_polygon(outline, smooth=True, fill=self.BODY,
                            outline=self.RIM, width=1)

    def _draw_pads(self):
        for cx in (372, 488):
            self.create_oval(cx - 38, 92, cx + 38, 170, fill=self.HOLE, outline="")
            self.create_oval(cx - 28, 102, cx + 28, 160, fill="",
                             outline="#24536c", width=1)

    def _draw_sticks(self):
        for cx in (372, 488):
            self.create_oval(cx - 17, 173, cx + 17, 207, fill=self.HOLE, outline="")
            self.create_oval(cx - 9, 181, cx + 9, 199, fill="",
                             outline="#123449", width=1)

    def _draw_dpad(self):
        cx, cy, a, t = 300, 190, 22, 8
        pts = [
            cx - t, cy - a, cx + t, cy - a, cx + t, cy - t, cx + a, cy - t,
            cx + a, cy + t, cx + t, cy + t, cx + t, cy + a, cx - t, cy + a,
            cx - t, cy + t, cx - a, cy + t, cx - a, cy - t, cx - t, cy - t,
        ]
        self.create_polygon(pts, fill=self.HOLE, outline="")

    def _draw_abxy(self):
        for name, dx, dy in (("Y", 0, -24), ("X", -24, 0), ("B", 24, 0), ("A", 0, 24)):
            cx, cy = 546 + dx, 188 + dy
            r = 11
            self.create_oval(cx - r, cy - r, cx + r, cy + r, fill=self.HOLE,
                             outline="")
            self.create_text(cx, cy, text=name, fill=ABXY_COLOURS[name],
                             font=(UI_FONT, 8, "bold"))

    def _draw_centre(self):
        for cx, key in ((415, "Menu"), (445, "View")):
            self.create_oval(cx - 6, 76, cx + 6, 88, fill=self.HOLE, outline="",
                             tags=(f"hs_{key}",))
            self._bind_hotspot(key)
        self.create_oval(419, 166, 441, 188, fill=self.HOLE, outline="",
                         tags=("hs_Steam",))
        self.create_arc(424, 171, 436, 183, start=200, extent=140, style="arc",
                        outline=C["cyan"], tags=("hs_Steam",))
        self._bind_hotspot("Steam")

    def _draw_grips(self):
        # The four back grips are selected from the side labels; the drawing
        # stays clean like the reference icon.
        return
    def _draw_side_labels(self):
        for key, text, y in LEFT_LABELS:
            item = self.create_text(198, y, text=text, anchor="e", fill=C["muted"],
                                    font=(UI_FONT, 8, "bold"), tags=(f"hs_{key}",))
            self._label_items[key] = item
            self._bind_hotspot(key)
        for key, text, y in RIGHT_LABELS:
            item = self.create_text(662, y, text=text, anchor="w", fill=C["muted"],
                                    font=(UI_FONT, 8, "bold"), tags=(f"hs_{key}",))
            self._label_items[key] = item
            self._bind_hotspot(key)

    def _bind_hotspot(self, key):
        self.tag_bind(f"hs_{key}", "<Button-1>", lambda _e, k=key: self.on_select(k))
        self.tag_bind(f"hs_{key}", "<Enter>", lambda _e, k=key: self._hover(k, True))
        self.tag_bind(f"hs_{key}", "<Leave>", lambda _e, k=key: self._hover(k, False))

    def _hover(self, key, on):
        if key == self.selected:
            return
        item = self._label_items.get(key)
        if item is not None:
            self.itemconfigure(item, fill=C["cyan"] if on else C["muted"])
        self.configure(cursor="hand2" if on else "")
        if on:
            self.set_caption(INPUT_HELP.get(key, key))
        else:
            self.set_caption("Click any input on the controller or a side label "
                             "to rebind it.")

    def set_selected(self, key: str | None):
        previous, self.selected = self.selected, key
        for k, item in self._label_items.items():
            self.itemconfigure(item, fill=C["cyan"] if k == key else C["muted"])
        if previous is None and key is None:
            return
        if key is None or key not in HOTSPOTS:
            self.itemconfigure(self._selected_ring, state="hidden")
            self.itemconfigure(self._callout, state="hidden")
            return
        x, y = HOTSPOTS[key]
        self.coords(self._selected_ring, x - 13, y - 13, x + 13, y + 13)
        self.itemconfigure(self._selected_ring, state="normal")
        # Callout to the matching side label, exactly like the reference screen.
        for side in (LEFT_LABELS, RIGHT_LABELS):
            for k, _text, ly in side:
                if k == key:
                    lx = 206 if side is LEFT_LABELS else 654
                    self.coords(self._callout, x, y, lx, ly)
                    self.itemconfigure(self._callout, state="normal")
                    return
        self.itemconfigure(self._callout, state="hidden")


class Toggle(Chip):
    """A chip that behaves like a checkbox."""

    def __init__(self, parent, text, var: tk.BooleanVar, width=None):
        self.var = var
        super().__init__(parent, text, self._flip, selected=bool(var.get()), width=width)
        var.trace_add("write", lambda *_a: self.set_selected(bool(var.get())))

    def _flip(self, _chip):
        self.var.set(not self.var.get())
        self.set_selected(bool(self.var.get()))


class Slider(tk.Canvas):
    """A thin custom slider: tk.Scale cannot be themed to look like this."""

    PAD = 7

    def __init__(self, parent, var: tk.DoubleVar, lo: float, hi: float,
                 default: float | None = None):
        super().__init__(parent, height=18, width=140, bg=C["panel"],
                         highlightthickness=0, cursor="hand2")
        self.var, self.lo, self.hi = var, lo, hi
        self.default = default
        self.enabled = True
        self.bind("<Configure>", lambda _e: self._redraw())
        self.bind("<Button-1>", self._set)
        self.bind("<B1-Motion>", self._set)
        if default is not None:
            self.bind("<Double-Button-1>", lambda _e: var.set(default))
        var.trace_add("write", lambda *_a: self._redraw())

    def set_enabled(self, enabled: bool) -> None:
        self.enabled = enabled
        self.configure(cursor="hand2" if enabled else "")
        self._redraw()

    def _x_for(self, value: float) -> float:
        w = max(self.winfo_width(), 40)
        lo, hi = self.PAD, w - self.PAD
        t = 0.0 if self.hi <= self.lo else (value - self.lo) / (self.hi - self.lo)
        return lo + max(0.0, min(1.0, t)) * (hi - lo)

    def _redraw(self):
        self.delete("all")
        w = max(self.winfo_width(), 40)
        y = 9
        x = self._x_for(self.var.get())
        track = "#173549" if self.enabled else "#132433"
        filled = C["cyan_dim"] if self.enabled else "#2a4657"
        knob = C["cyan"] if self.enabled else "#3d6072"
        self.create_line(self.PAD, y, w - self.PAD, y, fill=track, width=3,
                         capstyle="round")
        # Notch at the stock value, so "put it back" is obvious.
        if self.default is not None:
            dx = self._x_for(self.default)
            self.create_line(dx, y - 6, dx, y + 6, fill=C["cyan_dim"], width=1)
        self.create_line(self.PAD, y, x, y, fill=filled, width=3, capstyle="round")
        self.create_oval(x - 6, y - 6, x + 6, y + 6, fill=knob, outline="")

    def _set(self, event):
        if not self.enabled:
            return
        w = max(self.winfo_width(), 40)
        lo, hi = self.PAD, w - self.PAD
        t = (event.x - lo) / max(1.0, hi - lo)
        t = max(0.0, min(1.0, t))
        self.var.set(self.lo + t * (self.hi - self.lo))


class TargetPicker(tk.Menubutton):
    """A compact dropdown of Xbox 360 buttons, themed for the dark UI."""

    def __init__(self, parent, var: tk.StringVar):
        super().__init__(parent, bg=C["panel_hi"], fg=C["text"], bd=0,
                         padx=10, pady=2, font=(UI_FONT, 9, "bold"),
                         activebackground=C["cyan_glow"], activeforeground=C["text"],
                         anchor="w", cursor="hand2", text="NONE")
        self.var = var
        menu = tk.Menu(self, tearoff=0, bg=C["panel"], fg=C["text"],
                       activebackground=C["cyan"], activeforeground=C["bg"],
                       bd=0, font=(UI_FONT, 9))
        for text, value in TARGET_CHOICES:
            menu.add_command(label=text, command=lambda v=value: var.set(v))
        self.configure(menu=menu)
        var.trace_add("write", lambda *_a: self.configure(
            text=TARGET_LABEL.get(var.get(), "NONE")))
        self.configure(text=TARGET_LABEL.get(var.get(), "NONE"))


class SliderRow(tk.Frame):
    """Label + flat slider + numeric entry, dark themed."""

    def __init__(self, parent, label, lo, hi, value, *, fmt="{:.2f}", hint=None,
                 default=None, wrap=800):
        super().__init__(parent, bg=C["panel"])
        self.fmt, self.lo, self.hi = fmt, lo, hi
        self.var = tk.DoubleVar(value=float(value))

        row = tk.Frame(self, bg=C["panel"])
        row.pack(fill="x")
        self.label_widget = tk.Label(row, text=label.upper(), bg=C["panel"],
                                     fg=C["text"], width=18, anchor="w",
                                     font=(UI_FONT, 9, "bold"))
        self.label_widget.pack(side="left")
        self.scale = Slider(row, self.var, lo, hi, default=default)
        self.scale.pack(side="left", fill="x", expand=True, padx=8)
        self.entry = tk.Entry(row, width=7, justify="right", bg=C["bg2"], fg=C["cyan"],
                              insertbackground=C["cyan"], relief="flat",
                              font=(MONO_FONT, 9))
        self.entry.pack(side="left")
        self.entry.bind("<Return>", self._from_entry)
        self.entry.bind("<FocusOut>", self._from_entry)
        self.var.trace_add("write", lambda *_a: self._sync())

        text = hint or ""
        if default is not None:
            text = (text + "  " if text else "") + \
                   f"stock {fmt.format(default)} \u00b7 double-click to reset"
        if text:
            self.hint_widget = tk.Label(self, text=text, bg=C["panel"], fg=C["muted"],
                                        font=(UI_FONT, 8), anchor="w",
                                        justify="left", wraplength=wrap)
            self.hint_widget.pack(fill="x")
        else:
            self.hint_widget = None
        self._sync()

    def set_enabled(self, enabled: bool) -> None:
        colour = C["text"] if enabled else C["muted"]
        self.label_widget.configure(fg=colour)
        self.entry.configure(state="normal" if enabled else "disabled",
                             disabledforeground=C["muted"],
                             disabledbackground=C["bg2"])
        self.scale.set_enabled(enabled)
        if self.hint_widget is not None:
            self.hint_widget.configure(fg=C["muted"] if enabled else "#41586a")

    def _sync(self, _v=None):
        self.entry.delete(0, "end")
        self.entry.insert(0, self.fmt.format(self.var.get()))

    def _from_entry(self, _e=None):
        try:
            v = float(self.entry.get())
        except ValueError:
            self._sync()
            return
        self.var.set(max(self.lo, min(self.hi, v)))
        self._sync()

    def get(self) -> float:
        return float(self.var.get())

    def clamped(self) -> float:
        return max(self.lo, min(self.hi, float(self.var.get())))

    def set(self, value) -> None:
        self.var.set(float(value))
        self._sync()


class FlashDialog(tk.Toplevel):
    """Waits for the RPI-RM2 drive while the user does the flash-mode chord."""

    def __init__(self, parent, uf2: Path, on_done):
        super().__init__(parent)
        self.uf2 = uf2
        self.on_done = on_done
        self.configure(bg=C["bg2"], highlightthickness=1,
                       highlightbackground=C["border_hi"])
        self.title("Waiting for the dongle")
        self.transient(parent)
        self.resizable(False, False)
        self.protocol("WM_DELETE_WINDOW", self._cancel)

        pad = tk.Frame(self, bg=C["bg2"], padx=22, pady=18)
        pad.pack(fill="both", expand=True)
        tk.Label(pad, text="PUT THE DONGLE IN FLASH MODE", bg=C["bg2"], fg=C["cyan"],
                 font=(UI_FONT, 11, "bold")).pack(anchor="w")
        tk.Label(pad, text="On the Steam Controller, hold  LB + RB + \u201c...\u201d  "
                           "for three seconds.",
                 bg=C["bg2"], fg=C["text"], justify="left",
                 font=(UI_FONT, 9)).pack(anchor="w", pady=(8, 0))
        tk.Label(pad, text="The RPI-RM2 drive appears and this window copies the "
                           "firmware by itself.\nThe dongle then restarts into the "
                           "new firmware. Or hold BOOT and tap RESET on the board.",
                 bg=C["bg2"], fg=C["muted"], justify="left",
                 font=(UI_FONT, 8)).pack(anchor="w", pady=(4, 0))

        self.state_label = tk.Label(pad, text="Waiting for RPI-RM2", bg=C["bg2"],
                                    fg=C["cyan_dim"], font=(MONO_FONT, 9))
        self.state_label.pack(anchor="w", pady=(16, 0))
        row = tk.Frame(pad, bg=C["bg2"])
        row.pack(fill="x", pady=(12, 0))
        FlatButton(row, "CANCEL", self._cancel).pack(side="right")

        self._after = None
        self._ticks = 0
        try:
            self.grab_set()
        except tk.TclError:
            self.after(120, self._grab)      # window not viewable yet
        self._centre(parent)
        self.lift()
        try:
            self.attributes("-topmost", True)
            self.after(1200, lambda: self.attributes("-topmost", False))
        except tk.TclError:
            pass
        self._schedule(0)

    def _grab(self):
        try:
            self.grab_set()
        except tk.TclError:
            pass

    def _centre(self, parent):
        self.update_idletasks()
        w, h = self.winfo_reqwidth(), self.winfo_reqheight()
        try:
            x = parent.winfo_rootx() + (parent.winfo_width() - w) // 2
            y = parent.winfo_rooty() + (parent.winfo_height() - h) // 3
        except tk.TclError:
            x = y = 120
        self.geometry(f"+{max(0, x)}+{max(0, y)}")

    def _schedule(self, ms):
        self._after = self.after(ms, self._poll)

    def _poll(self):
        self._ticks += 1
        try:
            drive = engine.find_uf2_drive()
        except OSError:
            drive = None
        if drive is not None:
            try:
                dest = engine.copy_to_drive(self.uf2, drive)
            except OSError as exc:
                self._finish(f"Copy failed: {exc}", ok=False)
                return
            self._finish(f"Copied {dest.name} \u2014 the dongle will restart into "
                         f"the new firmware.", ok=True)
            return
        dots = "." * (1 + self._ticks % 3)
        waited = self._ticks * 0.4
        if waited > 60:
            self._finish("Gave up waiting for RPI-RM2. The .uf2 was still written "
                         "to disk \u2014 copy it by hand.", ok=False)
            return
        self.state_label.configure(text=f"Waiting for RPI-RM2{dots:<3}")
        self._schedule(400)

    def _cancel(self):
        self._finish("Cancelled \u2014 the .uf2 is still on disk.", ok=False)

    def _finish(self, message: str, ok: bool):
        if self._after is not None:
            try:
                self.after_cancel(self._after)
            except tk.TclError:
                pass
            self._after = None
        self.grab_release()
        self.destroy()
        self.on_done(message, ok)


class App(tk.Frame):
    def __init__(self, root: tk.Tk):
        super().__init__(root, bg=C["bg"])
        self.root = root
        self.pack(fill="both", expand=True)
        self.profile_path: Path | None = None
        self.profile_name = tk.StringVar(value="Default")
        self._out_manual = False          # has the user typed their own output name?
        self._last_auto_out = ""
        self.selected: str | None = None
        self.gate_sources: set[str] = {"LT", "RT"}

        # TV mode: maximize the window and every font grows by two points.
        # Record the base size per widget/canvas item so toggling maximize on
        # and off can never compound the bump.
        self._font_base: dict[object, tuple[str, int, tuple[str, ...]]] = {}
        self._font_delta = 0
        self._max_after: str | None = None
        self.root.bind("<Configure>", self._on_root_configure, add="+")

        self._build_header()
        self._build_tabs()
        self._build_pages()
        self._build_footer()
        self._apply(engine.DEFAULT_PROFILE)

        # Toast overlay: a short "which profile is this?" banner.
        self._toast_frame: tk.Frame | None = None
        self._toast_job: str | None = None

        # Reopen whatever was in front last time. Done last so every widget the
        # profile touches already exists.
        self._restore_session()

    # ---------------- TV / maximize font bump ----------------
    def _on_root_configure(self, event):
        if event.widget is not self.root:
            return
        if self._max_after is not None:
            try:
                self.root.after_cancel(self._max_after)
            except tk.TclError:
                pass
        self._max_after = self.root.after(140, self._sync_maximized)

    def _sync_maximized(self):
        self._max_after = None
        try:
            zoomed = self.root.state() == "zoomed"
        except tk.TclError:
            zoomed = False
        delta = 2 if zoomed else 0
        if delta != self._font_delta:
            self._font_delta = delta
            try:
                self._apply_font_delta(delta)
            except tk.TclError:
                pass            # window went away mid-toggle

    def _apply_font_delta(self, delta: int):
        for widget in _walk_widgets(self.root):
            if "font" in widget.keys():
                try:
                    spec = widget.cget("font")
                except tk.TclError:
                    spec = ""
                base = self._font_base.get(widget)
                if base is None and spec:
                    base = _font_parts(spec)
                    if base is not None and base[1] > 0:
                        self._font_base[widget] = base
                if base is not None:
                    try:
                        widget.configure(font=_font_spec(base, delta))
                    except tk.TclError:
                        pass

            if isinstance(widget, tk.Canvas):
                for item in widget.find_all():
                    if widget.type(item) != "text":
                        continue
                    key = (widget, item)
                    base = self._font_base.get(key)
                    if base is None:
                        try:
                            spec = widget.itemcget(item, "font")
                        except tk.TclError:
                            continue
                        base = _font_parts(spec) if spec else None
                        if base is None or base[1] <= 0:
                            continue
                        self._font_base[key] = base
                    try:
                        widget.itemconfigure(item, font=_font_spec(base, delta))
                    except tk.TclError:
                        pass

    # ---------------- toast ----------------
    def _profile_caption(self, path: Path | None) -> str:
        """'Name · file.json', or just the file name when they say the same."""
        if path is None:
            return ""
        name = self.profile_name.get().strip()
        if not name or name == path.stem:
            return path.name
        return f"{name}   \u00b7   {path.name}"

    def toast(self, title: str, detail: str = "", ms: int = 3000):
        """A short overlay that names the profile now in front.

        Deliberately an in-window Frame rather than a Toplevel: it cannot steal
        focus, cannot end up behind the main window, and inherits the same font
        delta as everything else.
        """
        if self._toast_job is not None:
            try:
                self.root.after_cancel(self._toast_job)
            except tk.TclError:
                pass
            self._toast_job = None
        if self._toast_frame is not None:
            try:
                self._toast_frame.destroy()
            except tk.TclError:
                pass
            self._toast_frame = None

        frame = tk.Frame(self, bg=C["panel"], highlightthickness=1,
                         highlightbackground=C["cyan"])
        title_base = (UI_FONT, 9, ("bold",))
        detail_base = (UI_FONT, 9, ())
        title_lbl = tk.Label(frame, text=title, bg=C["panel"], fg=C["cyan"],
                             font=_font_spec(title_base, self._font_delta))
        title_lbl.pack(anchor="w", padx=14, pady=(8, 0))
        # Register the UNBUMPED size, so a maximize toggle while the toast is up
        # rescales it from 9 rather than from 9+delta. Same rule as every other
        # widget: the bump is never allowed to compound.
        self._font_base[title_lbl] = title_base
        if detail:
            detail_lbl = tk.Label(frame, text=detail, bg=C["panel"], fg=C["text"],
                                  font=_font_spec(detail_base, self._font_delta))
            detail_lbl.pack(anchor="w", padx=14, pady=(1, 9))
            self._font_base[detail_lbl] = detail_base
        # Bottom centre, clear of the footer, over the content area.
        frame.place(relx=0.5, rely=1.0, y=-66, anchor="s")
        frame.lift()
        self._toast_frame = frame
        self._toast_job = self.root.after(ms, self._hide_toast)

    def _hide_toast(self):
        self._toast_job = None
        if self._toast_frame is not None:
            try:
                self._toast_frame.destroy()
            except tk.TclError:
                pass
            self._toast_frame = None

    # ---------------- session memory ----------------
    def _remember_session(self):
        """Persist the open profile and base image for the next start."""
        state: dict[str, str] = {}
        try:
            loaded = json.loads(STATE_FILE.read_text(encoding="utf-8-sig"))
            if isinstance(loaded, dict):
                state = {k: str(v) for k, v in loaded.items() if v}
        except (OSError, ValueError):
            pass
        # Only overwrite the remembered profile when one was actually loaded;
        # otherwise closing the app on the default profile would forget it.
        if self.profile_path is not None:
            state["profile"] = str(self.profile_path)
        base = self.base_var.get().strip()
        if base:
            state["base"] = base
        try:
            STATE_FILE.parent.mkdir(parents=True, exist_ok=True)
            tmp = STATE_FILE.with_suffix(".tmp")
            tmp.write_text(json.dumps(state, indent=2) + "\n", encoding="utf-8")
            tmp.replace(STATE_FILE)
        except OSError:
            pass                      # a convenience, never an error

    def _restore_session(self):
        """Reopen the profile that was in front when the app last closed."""
        try:
            state = json.loads(STATE_FILE.read_text(encoding="utf-8-sig"))
        except (OSError, ValueError):
            return
        if not isinstance(state, dict):
            return

        base = str(state.get("base") or "").strip()
        if base and Path(base).is_file():
            self.base_var.set(base)
            self._check_base()

        path = Path(str(state.get("profile") or ""))
        if not path.is_file():
            return
        try:
            data = json.loads(path.read_text(encoding="utf-8-sig"))
            self._apply(data)
        except Exception:
            return                    # unreadable: stay on the default profile
        self.profile_path = path
        # Same rule as loading: the file name is the profile's identity, so a
        # stale name inside the JSON cannot surface in the header.
        self.profile_name.set(path.stem)
        self._suggest_out()
        self._status(f"restored {path.name}")
        self.root.after(220, lambda: self.toast(
            "PROFILE RESTORED", self._profile_caption(path)))

    # ---------------- chrome ----------------
    def _build_header(self):
        bar = tk.Frame(self, bg=C["bg2"])
        bar.pack(fill="x")

        title = tk.Frame(bar, bg=C["bg2"])
        title.pack(side="left", padx=16, pady=6)
        tk.Label(title, text="SCBRIDGE", bg=C["bg2"], fg=C["cyan"],
                 font=(UI_FONT, 14, "bold")).pack(side="left")
        tk.Label(title, text="  PROFILE BUILDER", bg=C["bg2"], fg=C["muted"],
                 font=(UI_FONT, 9, "bold")).pack(side="left", pady=(4, 0))

        self.profile_name.trace_add("write", lambda *_a: self._suggest_out())
        files = tk.Frame(bar, bg=C["bg2"])
        files.pack(side="right", padx=12)
        tk.Label(files, text="PROFILE", bg=C["bg2"], fg=C["muted"],
                 font=(UI_FONT, 8, "bold")).pack(side="left", padx=(0, 6))
        tk.Entry(files, textvariable=self.profile_name, width=22, bg=C["bg"],
                 fg=C["text"], insertbackground=C["cyan"], relief="flat").pack(
            side="left", ipady=3, padx=(0, 8))
        FlatButton(files, "LOAD", self._load_profile).pack(side="left", padx=2)
        FlatButton(files, "SAVE", self._save_profile).pack(side="left", padx=2)
        FlatButton(files, "SAVE AS", self._save_profile_as).pack(side="left", padx=2)

        tk.Frame(self, bg=C["border"], height=1).pack(fill="x")

    def _build_tabs(self):
        self.tabs = tk.Frame(self, bg=C["bg"])
        self.tabs.pack(fill="x", padx=12, pady=(6, 0))
        self._tab_buttons: dict[str, tuple[tk.Label, tk.Frame]] = {}
        for key, text in (("buttons", "BUTTONS"), ("gyro", "GYRO"),
                          ("pad", "TOUCHPAD"), ("lpad", "LEFT PAD"),
                          ("sticks", "STICKS"), ("cal", "TRIGGERS")):
            wrap = tk.Frame(self.tabs, bg=C["bg"])
            wrap.pack(side="left", padx=(0, 4))
            lbl = tk.Label(wrap, text=text, bg=C["bg"], fg=C["muted"], bd=0,
                           padx=12, pady=5, cursor="hand2",
                           font=(UI_FONT, 9, "bold"))
            lbl.pack()
            underline = tk.Frame(wrap, height=2, bg=C["bg"])
            underline.pack(fill="x")
            lbl.bind("<Button-1>", lambda _e, k=key: self._show_tab(k))
            self._tab_buttons[key] = (lbl, underline)

        self.lede = tk.Label(self.tabs, text="", bg=C["bg"], fg=C["muted"],
                             font=(UI_FONT, 8), anchor="e")
        self.lede.pack(side="right", padx=(0, 4))

    def _build_pages(self):
        self.pages: dict[str, tk.Frame] = {}
        self.pad_ui: dict[str, dict] = {}
        for key in ("buttons", "gyro", "pad", "lpad", "sticks", "cal"):
            self.pages[key] = tk.Frame(self, bg=C["bg"])
        self._build_buttons_page(self.pages["buttons"])
        self._build_gyro_page(self.pages["gyro"])
        self._build_pad_page(self.pages["pad"], "right")
        self._build_pad_page(self.pages["lpad"], "left")
        self._build_sticks_page(self.pages["sticks"])
        self._build_cal_page(self.pages["cal"])
        self._show_tab("buttons")

    def _show_tab(self, key):
        for frame in self.pages.values():
            frame.pack_forget()
        self.pages[key].pack(fill="both", expand=True, padx=12, pady=(4, 0))
        self.current_tab = key
        for k, (lbl, underline) in self._tab_buttons.items():
            active = k == key
            lbl.configure(fg=C["cyan"] if active else C["muted"])
            underline.configure(bg=C["cyan"] if active else C["bg"])
        self.lede.configure(text=TAB_HELP.get(key, ""))

    # ---------------- buttons page ----------------
    def _build_buttons_page(self, page):
        frame = tk.Frame(page, bg=C["panel"], highlightthickness=1,
                         highlightbackground=C["border"])
        frame.pack(fill="x", padx=0, pady=(6, 0))
        self.view = ControllerView(frame, self._select_input)
        self.view.pack(padx=1, pady=1)

        strip = tk.Frame(page, bg=C["bg"])
        strip.pack(fill="x", pady=(6, 0))
        top = tk.Frame(strip, bg=C["bg"])
        top.pack(fill="x")
        tk.Label(top, text="Select a button below to map to", bg=C["bg"],
                 fg=C["muted"], font=(UI_FONT, 9)).pack(side="left")
        self.sel_label = tk.Label(top, text="an input (click the controller)",
                                  bg=C["bg"], fg=C["cyan"],
                                  font=(UI_FONT, 9, "bold"), anchor="w")
        self.sel_label.pack(side="left", padx=(6, 0))

        self.chip_row = tk.Frame(strip, bg=C["bg"])
        self.chip_row.pack(fill="x", pady=(3, 0))
        self.chips: dict[str, Chip] = {}
        # Two rows of eight with uniform columns. A fixed character width used to
        # clip the long labels (GUIDE / START / BACK) as soon as the fonts grew;
        # uniform grid columns size every chip to the widest one instead.
        grid = tk.Frame(self.chip_row, bg=C["bg"])
        grid.pack(anchor="w")
        for c in range(8):
            grid.grid_columnconfigure(c, uniform="target_chip")
        for i, (text, value) in enumerate(TARGET_CHOICES):
            chip = Chip(grid, text, self._assign)
            chip.grid(row=i // 8, column=i % 8, padx=(0, 6), pady=(0, 3), sticky="ew")
            self.chips[value] = chip

        head = tk.Frame(page, bg=C["bg"])
        head.pack(fill="x", pady=(8, 2))
        tk.Label(head, text="CURRENT BUTTON MAPPINGS", bg=C["bg"],
                 fg=C["cyan_dim"], font=(UI_FONT, 8, "bold")).pack(side="left")
        tk.Label(head, text="   LS/RS = stick click  \u00b7  START/BACK = centre "
                            "buttons  \u00b7  click a value to edit it",
                 bg=C["bg"], fg=C["muted"], font=(UI_FONT, 8)).pack(side="left")
        self.map_box = tk.Frame(page, bg=C["bg"])
        self.map_box.pack(fill="both", expand=True, pady=(0, 0))

    def _select_input(self, key):
        self.selected = key
        self.view.set_selected(key)
        label = key
        for side in (LEFT_LABELS, RIGHT_LABELS):
            for k, text, _y in side:
                if k == key:
                    label = text
        self.sel_label.configure(text=label)
        mapping = self._current_buttons().get(key, "none")
        for value, chip in self.chips.items():
            chip.set_selected(value == mapping)
        self.view.set_caption(
            f"{INPUT_HELP.get(key, key)}  \u00b7  sends {LONG_LABEL.get(mapping, mapping)}",
            strong=True)

    def _assign(self, chip: Chip):
        if self.selected is None:
            self.view.set_caption("Pick an input on the controller first, then "
                                  "choose what it sends.", strong=True)
            return
        value = next(v for v, c in self.chips.items() if c is chip)
        self._current_buttons()[self.selected] = value
        self._refresh_buttons()

    def _current_buttons(self) -> dict[str, str]:
        # Buttons live in the profile dict so load/save stays a single path.
        return self.buttons

    def _refresh_buttons(self):
        if self.selected:
            self._select_input(self.selected)
        for child in self.map_box.winfo_children():
            child.destroy()
        entries = sorted(self.buttons.items(), key=lambda kv: engine.SC_BITS[kv[0]])
        cols = 5
        for i, (name, target) in enumerate(entries):
            cell = tk.Frame(self.map_box, bg=C["bg"])
            cell.grid(row=i // cols, column=i % cols, sticky="w", padx=(0, 14), pady=1)
            key = tk.Label(cell, text=SC_DISPLAY.get(name, name), bg=C["bg"],
                           fg=C["muted"], font=(UI_FONT, 9, "bold"), anchor="w",
                           width=8, cursor="hand2")
            key.pack(side="left")
            val = tk.Label(cell, text=LONG_LABEL.get(target, target), bg=C["panel_hi"],
                           fg=C["text"], font=(UI_FONT, 9), padx=7, pady=1,
                           cursor="hand2")
            val.pack(side="left")
            for w in (key, val, cell):
                w.bind("<Button-1>", lambda _e, n=name: self._select_input(n))
            for w in (key, val):
                w.bind("<Enter>", lambda _e, x=val: x.configure(bg=C["cyan_glow"]))
                w.bind("<Leave>", lambda _e, x=val: x.configure(bg=C["panel_hi"]))

    # ---------------- gyro page ----------------
    def _build_gyro_page(self, page):
        box = tk.Frame(page, bg=C["panel"], highlightthickness=1,
                       highlightbackground=C["border"])
        box.pack(fill="x", pady=(6, 0))
        inner = tk.Frame(box, bg=C["panel"])
        inner.pack(fill="x", padx=14, pady=10)

        tk.Label(inner, text="HOW STRONG IS THE GYRO?", bg=C["panel"], fg=C["text"],
                 font=(UI_FONT, 10, "bold"), anchor="w").pack(fill="x")
        self.g_yaw = SliderRow(inner, "Yaw gain", 20, 640, 160, fmt="{:.0f}",
                               default=160,
                               hint="How fast the view turns when you rotate left/right.")
        self.g_yaw.pack(fill="x", pady=2)
        self.g_pitch = SliderRow(inner, "Pitch gain", 20, 640, 140, fmt="{:.0f}",
                                 default=140,
                                 hint="Same, for looking up and down.")
        self.g_pitch.pack(fill="x", pady=2)
        self.g_dz = SliderRow(inner, "Deadzone (deg/s)", 0, 50, 2.5, fmt="{:.1f}",
                              default=2.5,
                              hint="Rotations slower than this are ignored. Raise it if the view drifts.")
        self.g_dz.pack(fill="x", pady=2)
        self.g_smooth = SliderRow(inner, "Smoothing", 1, 16, 4, fmt="{:.0f}",
                                   default=4,
                                   hint="Low-pass strength. 1 = raw and twitchy, 8+ = smooth but laggy.")
        self.g_smooth.pack(fill="x", pady=2)

        gate = tk.Frame(page, bg=C["panel"], highlightthickness=1,
                        highlightbackground=C["border"])
        gate.pack(fill="x", pady=(10, 0))
        inner2 = tk.Frame(gate, bg=C["panel"])
        inner2.pack(fill="x", padx=14, pady=6)
        tk.Label(inner2, text="WHEN DOES THE GYRO WORK?", bg=C["panel"],
                 fg=C["text"], font=(UI_FONT, 10, "bold"),
                 anchor="w").pack(fill="x")

        self.g_mode = tk.StringVar(value="press")
        modes = tk.Frame(inner2, bg=C["panel"])
        modes.pack(fill="x", pady=(6, 2))
        self.mode_chips: dict[str, Chip] = {}
        for value, text in (("always", "ALWAYS ON"),
                            ("press", "ON BUTTON PRESS"),
                            ("off", "OFF")):
            chip = Chip(modes, text, self._set_mode)
            chip.pack(side="left", padx=(0, 6))
            self.mode_chips[value] = chip

        self.mode_help = tk.Label(inner2, text="", bg=C["panel"], fg=C["muted"],
                                  font=(UI_FONT, 8), anchor="w", justify="left")
        self.mode_help.pack(fill="x", pady=(2, 8))

        self.gate_area = tk.Frame(inner2, bg=C["panel"])
        self.gate_area.pack(fill="x")

        self.gate_chips: dict[str, Chip] = {}
        flows = tk.Frame(self.gate_area, bg=C["panel"])
        flows.pack(fill="x")
        for text, value in [("LEFT TRIGGER", "LT"), ("RIGHT TRIGGER", "RT")]:
            chip = Chip(flows, text, self._toggle_gate, width=14)
            chip.pack(side="left", padx=(0, 6))
            self.gate_chips[value] = chip

        buttons = tk.Frame(self.gate_area, bg=C["panel"])
        buttons.pack(fill="x", pady=(6, 0))
        for i, name in enumerate(sorted(engine.SC_BITS, key=lambda n: engine.SC_BITS[n])):
            chip = Chip(buttons, SC_DISPLAY.get(name, name.upper()),
                        self._toggle_gate)
            chip.grid(row=i // 7, column=i % 7, padx=(2, 8), pady=(2, 3), sticky="w")
            self.gate_chips[name] = chip

        self.g_thresh = SliderRow(self.gate_area, "Trigger threshold", 0, 32000, 1500,
                                  fmt="{:.0f}", default=1500,
                                  hint="How far a trigger must be pulled to count as pressed (~1500 = 4.6%).")
        self.g_thresh.pack(fill="x", pady=(8, 0))

        invert = tk.Frame(inner2, bg=C["panel"])
        invert.pack(fill="x", pady=(8, 0))
        self.g_inv_yaw = tk.BooleanVar()
        self.g_inv_pitch = tk.BooleanVar()
        Toggle(invert, "INVERT YAW", self.g_inv_yaw).pack(side="left", padx=(0, 6))
        Toggle(invert, "INVERT PITCH", self.g_inv_pitch).pack(side="left")

    def _set_mode(self, chip: Chip):
        value = next(v for v, c in self.mode_chips.items() if c is chip)
        self.g_mode.set(value)
        self._refresh_mode()

    def _refresh_mode(self):
        mode = self.g_mode.get()
        for value, chip in self.mode_chips.items():
            chip.set_selected(value == mode)
        help_text = {
            "always": "The gyro always moves the right stick \u2014 nothing has to be held.",
            "press": "The gyro only works while one of the inputs below is held.",
            "off": "The gyro is switched off. Buttons and triggers behave normally.",
        }[mode]
        if mode == "press" and not self.gate_sources:
            help_text += "  Pick at least one input, or nothing will arm it."
        self.mode_help.configure(
            text=help_text, fg=C["cyan_dim"] if mode == "press" and not self.gate_sources
            else C["muted"])
        active = mode == "press"
        for chip in self.gate_chips.values():
            chip.set_enabled(active)
        self.g_thresh.set_enabled(active)

    def _toggle_gate(self, chip: Chip):
        name = next(k for k, c in self.gate_chips.items() if c is chip)
        if name in self.gate_sources:
            self.gate_sources.discard(name)
        else:
            self.gate_sources.add(name)
        chip.set_selected(name in self.gate_sources)
        self._refresh_mode()

    # ---------------- touchpad pages ----------------
    def _build_pad_page(self, page, side):
        """Build one pad page: "right" drives the right stick, "left" the left."""
        right = side == "right"
        box = tk.Frame(page, bg=C["panel"], highlightthickness=1,
                       highlightbackground=C["border"])
        box.pack(fill="x", pady=(6, 0))
        inner = tk.Frame(box, bg=C["panel"])
        inner.pack(fill="x", padx=14, pady=12)

        ui: dict = {}
        ui["mode"] = tk.StringVar(value="mouse" if right else "abs")
        if right:
            modes = (
                ("mouse", "MOUSE", "Thumb velocity moves the view, springs back. Recommended."),
                ("abs", "ABSOLUTE", "Pad position maps to stick position."),
                ("off", "OFF", "The right pad does nothing."),
            )
        else:
            modes = (
                ("mouse", "MOUSE", "Thumb velocity moves the stick, springs back."),
                ("abs", "ABSOLUTE", "Pad position maps to stick position. Recommended for movement."),
                ("off", "OFF", "The left pad does nothing."),
            )
        for value, text, hint in modes:
            row = tk.Frame(inner, bg=C["panel"])
            row.pack(fill="x", pady=2)
            tk.Radiobutton(
                row, text=text, value=value, variable=ui["mode"], width=12,
                anchor="w", bg=C["panel"], fg=C["text"], selectcolor=C["bg2"],
                activebackground=C["panel"], activeforeground=C["cyan"],
                bd=0, highlightthickness=0,
                font=(UI_FONT, 9, "bold")).pack(side="left")
            tk.Label(row, text=hint, bg=C["panel"], fg=C["muted"],
                     font=(UI_FONT, 8)).pack(side="left")

        ui["gain"] = SliderRow(inner, "Pad gain", 0.02, 2.0, 0.25, fmt="{:.2f}",
                               hint="MOUSE mode only. Stick fraction per pad width/second; the main sensitivity knob.")
        ui["gain"].pack(fill="x", pady=(12, 4))
        ui["step"] = SliderRow(inner, "Max step", 0.005, 1.0, 0.08, fmt="{:.3f}",
                               hint="MOUSE mode only. Per-sample cap on pad movement; lower = less spiky flicks.")
        ui["step"].pack(fill="x", pady=4)
        ui["smooth"] = SliderRow(inner, "Smoothing", 1, 12, 1, fmt="{:.0f}",
                                 default=1,
                                 hint="Low-pass on the pad position, used by both modes. Raise it if swipes feel gritty.")
        ui["smooth"].pack(fill="x", pady=4)
        ui["gate_lo"] = SliderRow(
            inner, "Speed gate off below", 0.0, 3.0, 0.60, fmt="{:.2f}",
            default=0.60,
            hint="MOUSE mode only. Pad widths per second: the pad's centroid "
                 "drifts even with a still thumb, and below this speed the "
                 "output is exactly zero.")
        ui["gate_lo"].pack(fill="x", pady=(12, 4))
        ui["gate_hi"] = SliderRow(
            inner, "Speed gate on above", 0.0, 3.0, 1.00, fmt="{:.2f}",
            default=1.00,
            hint="Above this speed the output is the full pad gain. It must be "
                 "at or above the off point; the gap between them is hysteresis. "
                 "Set both to 0 to disable the gate.")
        ui["gate_hi"].pack(fill="x", pady=4)

        # ABS mode maps position straight to the stick (deadzone + response
        # curve), so gain, step clamp and the speed gate do nothing there. Grey
        # them out instead of leaving live-looking sliders that have no effect,
        # which reads as "the left pad is broken" on its default page.
        def _sync_enabled(*_a):
            mode = ui["mode"].get()
            for key in ("gain", "step", "gate_lo", "gate_hi"):
                ui[key].set_enabled(mode == "mouse")
            ui["smooth"].set_enabled(mode != "off")
        ui["mode"].trace_add("write", _sync_enabled)
        ui["_sync_enabled"] = _sync_enabled
        _sync_enabled()

        self.pad_ui[side] = ui

    # ---------------- calibration page ----------------
    def _build_cal_page(self, page):
        box = tk.Frame(page, bg=C["panel"], highlightthickness=1,
                       highlightbackground=C["border"])
        box.pack(fill="both", expand=True, pady=(6, 0))
        inner = tk.Frame(box, bg=C["panel"])
        inner.pack(fill="both", expand=True, padx=14, pady=10)
        inner.columnconfigure(0, weight=1, uniform="cal")
        inner.columnconfigure(1, weight=1, uniform="cal")
        left = tk.Frame(inner, bg=C["panel"])
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 18))
        right = tk.Frame(inner, bg=C["panel"])
        right.grid(row=0, column=1, sticky="nsew")

        # ---- left: rest values ----
        tk.Label(left, text="TRIGGER CALIBRATION", bg=C["panel"], fg=C["text"],
                 font=(UI_FONT, 10, "bold"), anchor="w").pack(fill="x")
        tk.Label(left, text=(
            "At rest each trigger still reports a small number \u2014 about 0 on the "
            "left and 86 on the right. The dongle subtracts it before scaling to "
            "0\u2013255, so a wrong value leaves the trigger resting half-pressed or "
            "stops it short of 100%."),
            bg=C["panel"], fg=C["muted"], font=(UI_FONT, 8), anchor="w",
            justify="left", wraplength=400).pack(fill="x", pady=(4, 4))
        tk.Label(left, text=(
            "To measure: flash the diag build, let go of both triggers, and read "
            "L= / R= on its live line. The stock values (0 and 86) suit most units."),
            bg=C["panel"], fg=C["muted"], font=(UI_FONT, 8), anchor="w",
            justify="left", wraplength=400).pack(fill="x", pady=(0, 8))

        self.t_l = SliderRow(left, "Left rest", -200, 1000, 0, fmt="{:.0f}",
                             default=0, wrap=380, hint="Raw reading with the trigger released.")
        self.t_l.pack(fill="x", pady=3)
        self.t_r = SliderRow(left, "Right rest", -200, 1000, 86, fmt="{:.0f}",
                             default=86, wrap=380, hint="Raw reading with the trigger released.")
        self.t_r.pack(fill="x", pady=3)

        # ---- analog output toggles ----
        tk.Frame(left, bg=C["border"], height=1).pack(fill="x", pady=(12, 8))
        tk.Label(left, text="ANALOG OUTPUT", bg=C["panel"], fg=C["text"],
                 font=(UI_FONT, 10, "bold"), anchor="w").pack(fill="x")
        tk.Label(left, text=(
            "Some games only count a trigger as pressed at exactly 100%, so these "
            "two options force that at the end of the pull. Turn both off for the "
            "truest analog reading \u2014 best for racing games, where the last of "
            "the travel should be yours."),
            bg=C["panel"], fg=C["muted"], font=(UI_FONT, 8), anchor="w",
            justify="left", wraplength=400).pack(fill="x", pady=(4, 6))

        self.t_latch = tk.BooleanVar(value=True)
        row = tk.Frame(left, bg=C["panel"])
        row.pack(fill="x")
        Toggle(row, "SNAP TO 100% AT FULL PULL", self.t_latch).pack(side="left")

        self.t_clamp = tk.BooleanVar(value=True)
        row = tk.Frame(left, bg=C["panel"])
        row.pack(fill="x", pady=(6, 0))
        Toggle(row, "FULL PRESS MEANS 100%", self.t_clamp).pack(side="left")

        # ---- right: trigger buttons + sticks ----
        tk.Label(right, text="TRIGGER BUTTONS", bg=C["panel"], fg=C["text"],
                 font=(UI_FONT, 10, "bold"), anchor="w").pack(fill="x")
        tk.Label(right, text=(
            "Optional. A trigger can also press an Xbox button. It fires as soon "
            "as the trigger passes the press point, not only at full pull, and the "
            "analogue trigger keeps working normally."),
            bg=C["panel"], fg=C["muted"], font=(UI_FONT, 8), anchor="w",
            justify="left", wraplength=400).pack(fill="x", pady=(4, 8))

        self.l_btn = tk.StringVar(value="none")
        self.r_btn = tk.StringVar(value="none")
        for label, var in (("LEFT TRIGGER", self.l_btn), ("RIGHT TRIGGER", self.r_btn)):
            row = tk.Frame(right, bg=C["panel"])
            row.pack(fill="x", pady=1)
            tk.Label(row, text=label, bg=C["panel"], fg=C["muted"], width=14,
                     anchor="w", font=(UI_FONT, 8, "bold")).pack(side="left")
            TargetPicker(row, var).pack(side="left")

        self.t_pct = SliderRow(right, "Press point", 1.5, 100, 30, fmt="{:.0f}%",
                               default=30, wrap=380,
                               hint="How far the trigger must move first. 30% is a "
                                    "light pull; 95% means almost full.")
        self.t_pct.pack(fill="x", pady=(8, 0))

        tk.Frame(right, bg=C["border"], height=1).pack(fill="x", pady=(12, 8))
        tk.Label(right, text="TRIGGER TRAVEL", bg=C["panel"], fg=C["text"],
                 font=(UI_FONT, 10, "bold"), anchor="w").pack(fill="x")
        tk.Label(right, text=(
            "How far the trigger must move before it reads 100%. Lower it and the "
            "trigger becomes a hair trigger: the analogue axis reaches full scale "
            "sooner, and a button mapped to it fires sooner too. 100% is stock."),
            bg=C["panel"], fg=C["muted"], font=(UI_FONT, 8), anchor="w",
            justify="left", wraplength=400).pack(fill="x", pady=(4, 6))
        self.t_lmax = SliderRow(right, "Left full at", 20, 100, 100, fmt="{:.0f}%",
                                default=100, wrap=380,
                                hint="Where the left trigger reaches 255.")
        self.t_lmax.pack(fill="x", pady=3)
        self.t_rmax = SliderRow(right, "Right full at", 20, 100, 100, fmt="{:.0f}%",
                                default=100, wrap=380,
                                hint="Where the right trigger reaches 255.")
        self.t_rmax.pack(fill="x", pady=3)
    # ---------------- sticks page ----------------
    def _build_sticks_page(self, page):
        box = tk.Frame(page, bg=C["panel"], highlightthickness=1,
                       highlightbackground=C["border"])
        box.pack(fill="both", expand=True, pady=(6, 0))
        inner = tk.Frame(box, bg=C["panel"])
        inner.pack(fill="both", expand=True, padx=14, pady=12)
        inner.columnconfigure(0, weight=1, uniform="stk")
        inner.columnconfigure(1, weight=1, uniform="stk")
        left = tk.Frame(inner, bg=C["panel"])
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 18))
        right = tk.Frame(inner, bg=C["panel"])
        right.grid(row=0, column=1, sticky="nsew")

        tk.Label(left, text="PHYSICAL STICKS", bg=C["panel"], fg=C["text"],
                 font=(UI_FONT, 10, "bold"), anchor="w").pack(fill="x")
        tk.Label(left, text=(
            "The controller's own sticks are passed straight through. These "
            "settings apply to the sticks only \u2014 the trackpads, gyro and "
            "buttons are untouched."),
            bg=C["panel"], fg=C["muted"], font=(UI_FONT, 8), anchor="w",
            justify="left", wraplength=400).pack(fill="x", pady=(4, 10))

        tk.Label(left, text="DEAD ZONE", bg=C["panel"], fg=C["text"],
                 font=(UI_FONT, 10, "bold"), anchor="w").pack(fill="x")
        tk.Label(left, text=(
            "Movement inside this circle is ignored, which hides a stick that "
            "does not quite rest in the centre. At 100% the stick is off "
            "completely \u2014 useful when a trackpad drives that stick and you "
            "still want to click it (R3/L3) without nudging it."),
            bg=C["panel"], fg=C["muted"], font=(UI_FONT, 8), anchor="w",
            justify="left", wraplength=400).pack(fill="x", pady=(4, 6))

        self.s_dz_l = SliderRow(left, "Left dead zone", 0, 100, 0, fmt="{:.0f}%",
                                default=0, wrap=400,
                                hint="0% is stock. 100% turns the left stick off.")
        self.s_dz_l.pack(fill="x", pady=3)
        self.s_dz_r = SliderRow(left, "Right dead zone", 0, 100, 0, fmt="{:.0f}%",
                                default=0, wrap=400,
                                hint="0% is stock. 100% turns the right stick off.")
        self.s_dz_r.pack(fill="x", pady=3)

        tk.Label(right, text="DIRECTION", bg=C["panel"], fg=C["text"],
                 font=(UI_FONT, 10, "bold"), anchor="w").pack(fill="x")
        tk.Label(right, text=("Set this only if pushing a stick up makes the game "
                              "look down. It affects both sticks."),
                 bg=C["panel"], fg=C["muted"], font=(UI_FONT, 8), anchor="w",
                 justify="left", wraplength=400).pack(fill="x", pady=(4, 6))
        row = tk.Frame(right, bg=C["panel"])
        row.pack(anchor="w")
        self.s_inv_y = tk.BooleanVar()
        Toggle(row, "INVERT STICK Y", self.s_inv_y).pack(side="left")

    # ---------------- footer ----------------
    def _build_footer(self):
        tk.Frame(self, bg=C["border"], height=1).pack(fill="x", side="bottom", pady=(8, 0))
        bar = tk.Frame(self, bg=C["bg2"])
        bar.pack(fill="x", side="bottom")

        left = tk.Frame(bar, bg=C["bg2"])
        left.pack(side="left", padx=12, pady=8)
        tk.Label(left, text="BASE FIRMWARE", bg=C["bg2"], fg=C["muted"],
                 font=(UI_FONT, 8, "bold")).pack(side="left", padx=(0, 6))
        self.base_var = tk.StringVar(value=self._default_base())
        base_entry = tk.Entry(left, textvariable=self.base_var, width=34, bg=C["bg"],
                              fg=C["text"], insertbackground=C["cyan"], relief="flat")
        base_entry.pack(side="left", ipady=3)
        base_entry.bind("<KeyRelease>", lambda _e: self._check_base())
        FlatButton(left, "\u2026", self._pick_base).pack(side="left", padx=4)
        self.base_check = tk.Label(left, text="", bg=C["bg2"], fg=C["muted"],
                                   font=(UI_FONT, 8, "bold"))
        self.base_check.pack(side="left", padx=(8, 0))

        left2 = tk.Frame(bar, bg=C["bg2"])
        left2.pack(side="left", padx=(10, 0), pady=8)
        tk.Label(left2, text="OUTPUT", bg=C["bg2"], fg=C["muted"],
                 font=(UI_FONT, 8, "bold")).pack(side="left", padx=(0, 6))
        self.out_var = tk.StringVar(value=str(_out_dir() / "profile.uf2"))
        out_entry = tk.Entry(left2, textvariable=self.out_var, width=24, bg=C["bg"],
                             fg=C["text"], insertbackground=C["cyan"], relief="flat")
        out_entry.pack(side="left", ipady=3)
        out_entry.bind("<KeyPress>", lambda _e: setattr(self, "_out_manual", True))
        FlatButton(left2, "\u2026", self._pick_out).pack(side="left", padx=4)

        right = tk.Frame(bar, bg=C["bg2"])
        right.pack(side="right", padx=12, pady=8)
        self.copy_var = tk.BooleanVar(value=False)
        Toggle(right, "COPY AFTER BUILD", self.copy_var).pack(side="left", padx=(0, 8))
        FlatButton(right, "FLASH TO DONGLE", self._copy_now).pack(side="left", padx=(0, 8))
        FlatButton(right, "BUILD FIRMWARE", self._build, primary=True).pack(side="left")

        bottom = tk.Frame(self, bg=C["bg"])
        bottom.pack(fill="x", side="bottom", padx=14, pady=(2, 4))
        self.status = tk.Label(bottom, text="", bg=C["bg"], fg=C["muted"],
                               font=(UI_FONT, 8), anchor="w")
        self.status.pack(side="left")
        self.drive_label = tk.Label(bottom, text="", bg=C["bg"], fg=C["muted"],
                                    font=(UI_FONT, 8, "bold"), anchor="e")
        self.drive_label.pack(side="right")
        self._refresh_drive()
        self._check_base()
        self._drive_tick()

    # ---------------- model ----------------
    def _apply(self, profile: dict):
        p = copy.deepcopy(profile)
        self.profile_name.set(p.get("name", "Default"))
        self.buttons = {**engine.DEFAULT_PROFILE["buttons"], **p.get("buttons", {})}
        self.buttons = {k: v for k, v in self.buttons.items() if k in engine.SC_BITS}

        g = p.get("gyro", {})
        self.g_yaw.set(g.get("yaw_gain", 160))
        self.g_pitch.set(g.get("pitch_gain", 140))
        self.g_dz.set(g.get("deadzone_dps", 2.5))
        self.g_smooth.set(g.get("smoothing", 4))

        gate = g.get("gate", {})
        mode = str(g.get("mode", "")).lower()
        if mode not in ("off", "always", "press"):
            enabled = bool(gate.get("enabled", True)) if isinstance(gate, dict) else bool(gate)
            mode = "press" if enabled else "always"
        self.g_mode.set(mode)
        if isinstance(gate, dict):
            self.gate_sources = set(gate.get("buttons", ["LT", "RT"]))
            self.g_thresh.set(gate.get("threshold", 1500))
        else:
            self.gate_sources = {"LT", "RT"}
            self.g_thresh.set(g.get("gate_threshold", 1500))
        for name, chip in self.gate_chips.items():
            chip.set_selected(name in self.gate_sources)
        self._refresh_mode()

        self.g_inv_yaw.set(bool(g.get("invert_yaw", False)))
        self.g_inv_pitch.set(bool(g.get("invert_pitch", False)))
        for side, key, default_mode in (
                ("right", "touchpad", p.get("pad_mode", "mouse")),
                ("left", "left_touchpad", "abs")):
            t = p.get(key, {})
            ui = self.pad_ui[side]
            ui["mode"].set(t.get("mode", default_mode))
            ui["gain"].set(t.get("gain", 0.25))
            ui["step"].set(t.get("max_step", 0.08))
            ui["smooth"].set(t.get("smoothing", 1))
            ui["gate_lo"].set(t.get("speed_gate_lo", 0.60))
            ui["gate_hi"].set(t.get("speed_gate_hi", 1.00))
        tr = p.get("triggers", {})
        self.t_l.set(tr.get("left_rest", 0))
        self.t_r.set(tr.get("right_rest", 86))
        self.l_btn.set(tr.get("left_button", "none"))
        self.r_btn.set(tr.get("right_button", "none"))
        self.t_pct.set(tr.get("button_threshold", 30))
        self.t_lmax.set(tr.get("left_max", 100))
        self.t_rmax.set(tr.get("right_max", 100))
        self.t_latch.set(bool(tr.get("full_press_latch", True)))
        self.t_clamp.set(bool(tr.get("full_press_clamp", True)))
        st = p.get("sticks", {})
        self.s_inv_y.set(bool(st.get("invert_y", False)))
        self.s_dz_l.set(st.get("left_deadzone", 0))
        self.s_dz_r.set(st.get("right_deadzone", 0))

        self.selected = None
        self.view.set_selected(None)
        self.sel_label.configure(text="SELECT AN INPUT")
        self._refresh_buttons()

    def _pad_values(self, side):
        """Read one pad page back into the profile shape."""
        ui = self.pad_ui[side]
        lo = round(ui["gate_lo"].clamped(), 2)
        return {
            "mode": ui["mode"].get(),
            "gain": round(ui["gain"].clamped(), 2),
            "max_step": round(ui["step"].clamped(), 3),
            "smoothing": int(round(ui["smooth"].clamped())),
            "speed_gate_lo": lo,
            "speed_gate_hi": round(max(ui["gate_hi"].clamped(), lo), 2),
        }

    def _collect(self) -> dict:
        return {
            "name": self.profile_name.get().strip() or "Profile",
            "pad_mode": self.pad_ui["right"]["mode"].get(),
            "gyro": {
                "yaw_gain": int(round(self.g_yaw.clamped())),
                "pitch_gain": int(round(self.g_pitch.clamped())),
                "deadzone_dps": round(self.g_dz.clamped(), 1),
                "smoothing": int(round(self.g_smooth.clamped())),
                "mode": self.g_mode.get(),
                "gate": {
                    "threshold": int(round(self.g_thresh.clamped())),
                    "buttons": sorted(self.gate_sources,
                                      key=lambda n: (n not in ("LT", "RT"), n)),
                },
                "invert_yaw": bool(self.g_inv_yaw.get()),
                "invert_pitch": bool(self.g_inv_pitch.get()),
            },
            "touchpad": self._pad_values("right"),
            "left_touchpad": self._pad_values("left"),
            "triggers": {
                "left_rest": int(round(self.t_l.clamped())),
                "right_rest": int(round(self.t_r.clamped())),
                "left_button": self.l_btn.get(),
                "right_button": self.r_btn.get(),
                "button_threshold": round(self.t_pct.clamped(), 1),
                "left_max": int(round(self.t_lmax.clamped())),
                "right_max": int(round(self.t_rmax.clamped())),
                "full_press_latch": bool(self.t_latch.get()),
                "full_press_clamp": bool(self.t_clamp.get()),
            },
            "sticks": {"invert_y": bool(self.s_inv_y.get()),
                       "left_deadzone": int(round(self.s_dz_l.clamped())),
                       "right_deadzone": int(round(self.s_dz_r.clamped()))},
            "buttons": dict(self.buttons),
        }

    # ---------------- files ----------------
    @staticmethod
    def _safe_name(name: str) -> str:
        keep = "".join(c if c.isalnum() or c in " -_." else "_" for c in name).strip()
        return keep or "profile"

    def _suggest_out(self):
        """Keep the output filename in step with the profile name."""
        if self._out_manual:
            return
        stem = self._safe_name(self.profile_name.get())
        base_dir = (self.profile_path.parent if self.profile_path
                    else _out_dir())
        path = str(base_dir / f"{stem}.uf2")
        if path != self._last_auto_out:
            self._last_auto_out = path
            self.out_var.set(path)

    def _default_base(self) -> str:
        for cand in (
            FIRMWARE_DIR / "bridge_x360.uf2",
            REPO_ROOT / "bridge_x360.uf2",
            REPO_ROOT / "build" / "bridge" / "bridge.uf2",
            REPO_ROOT.parent / "_m1diag" / "current" / "bridge_x360.uf2",
            REPO_ROOT / "release" / "bridge_x360.uf2",
        ):
            if cand.is_file():
                return str(cand)
        return ""

    def _check_base(self):
        """Warn when the base image was built for an older profile layout."""
        path = Path(self.base_var.get().strip())
        if not path.is_file():
            self.base_check.configure(text="missing", fg=C["red"])
            return
        try:
            version = engine.read_profile(engine.Uf2Image.load(path))["_meta"]["version"]
        except Exception:
            try:
                old = b"SCBRIDG1" in path.read_bytes()
            except OSError:
                old = False
            self.base_check.configure(
                text="older layout - pick the new base" if old else "no profile blob",
                fg=C["yellow"] if old else C["red"])
            return
        if version == engine.FORMAT_VERSION:
            self.base_check.configure(text=f"v{version} OK", fg=C["cyan"])
        elif version < engine.FORMAT_VERSION:
            self.base_check.configure(
                text=f"v{version} OUTDATED \u2014 pick the new bridge_x360.uf2",
                fg=C["yellow"])
        else:
            self.base_check.configure(text=f"v{version} newer than this tool",
                                      fg=C["yellow"])

    def _pick_base(self):
        path = filedialog.askopenfilename(
            title="Base firmware", filetypes=[("UF2 firmware", "*.uf2"), ("All files", "*.*")],
            initialdir=str(Path(self.base_var.get()).parent) if self.base_var.get() else str(REPO_ROOT))
        if path:
            self.base_var.set(path)
            self._check_base()
            self._remember_session()

    def _pick_out(self):
        path = filedialog.asksaveasfilename(
            title="Output firmware", defaultextension=".uf2",
            filetypes=[("UF2 firmware", "*.uf2")],
            initialfile=f"{self.profile_name.get() or 'profile'}.uf2")
        if path:
            self._out_manual = True
            self.out_var.set(path)

    def _load_profile(self):
        path = filedialog.askopenfilename(
            title="Open profile", filetypes=[("Profile", "*.json"), ("All files", "*.*")],
            initialdir=str(PROFILE_DIR) if PROFILE_DIR.is_dir() else str(REPO_ROOT))
        if not path:
            return
        try:
            data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
        except (OSError, json.JSONDecodeError) as exc:
            messagebox.showerror("Could not read profile", str(exc))
            return
        self.profile_path = Path(path)
        try:
            self._apply(data)
        except Exception as exc:                      # never a silent no-op load
            messagebox.showerror("Could not apply profile", str(exc))
            return
        # The file on disk is the identity of the profile, always. Older files
        # can carry a stale name (it used to be written after the file name was
        # chosen), which made the header show the previous profile's name.
        self.profile_name.set(Path(path).stem)
        self._suggest_out()
        self._status(f"loaded {Path(path).name}")
        self._remember_session()
        self.toast("PROFILE LOADED", self._profile_caption(Path(path)))

    def _save_profile(self):
        self._save_profile_to(self.profile_path)

    def _save_profile_as(self):
        path = filedialog.asksaveasfilename(
            title="Save profile", defaultextension=".json",
            filetypes=[("Profile", "*.json")],
            initialfile=f"{self.profile_name.get().strip() or 'profile'}.json",
            initialdir=str(PROFILE_DIR) if PROFILE_DIR.is_dir() else str(REPO_ROOT))
        if path:
            self._save_profile_to(Path(path))

    def _save_profile_to(self, path: Path | None):
        if path is None:
            self._save_profile_as()
            return
        # Settle the name BEFORE writing: the name is stored inside the JSON, and
        # it used to be updated after the write, so the first save persisted the
        # old name and only a second save stuck. The file name is the profile's
        # identity (load uses it too), so save always adopts it.
        self.profile_name.set(path.stem)
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(self._collect(), indent=2) + "\n", encoding="utf-8")
        except OSError as exc:
            messagebox.showerror("Could not save profile", str(exc))
            return
        self.profile_path = path
        self._suggest_out()
        self._status(f"saved {path.name}")
        self._remember_session()
        self.toast("PROFILE SAVED", self._profile_caption(path))

    def _status(self, text: str):
        self.status.configure(text=text)
        self.root.update_idletasks()

    def _refresh_drive(self):
        try:
            text = engine.describe_drive()
        except Exception as exc:
            text = "drive scan failed: " + str(exc)
        self.drive_label.configure(
            text=text, fg=C["cyan"] if "not mounted" not in text else C["muted"])

    def _drive_tick(self):
        try:
            self._refresh_drive()
            self.after(1500, self._drive_tick)
        except tk.TclError:
            pass                      # window went away mid-tick

    def _copy_now(self):
        out = Path(self.out_var.get().strip())
        if not out.name.lower().endswith(".uf2"):
            out = out.with_suffix(".uf2")
            self.out_var.set(str(out))
        if not out.is_file():
            self._build()
            if not out.is_file():
                return
        self._flash_file(out)

    def _flash_file(self, out: Path):
        if not out.is_file():
            messagebox.showwarning("Nothing to flash",
                                   f"There is no build at:\n{out}\n\n"
                                   "Press BUILD FIRMWARE first.")
            return
        try:
            drive = engine.find_uf2_drive()
        except Exception as exc:
            messagebox.showerror("Drive scan failed", str(exc))
            return
        if drive is not None:
            try:
                dest = engine.copy_to_drive(out, drive)
            except OSError as exc:
                messagebox.showerror("Copy failed", f"{drive}\n{exc}")
                return
            self._status(f"copied {out.name} to {drive}")
            self._refresh_drive()
            messagebox.showinfo(
                "Flashed",
                f"Copied to {dest}.\nThe dongle restarts into the new firmware "
                "in a second.")
            return
        try:
            FlashDialog(self.winfo_toplevel(), out, self._flash_done)
            # If the main window is maximized, let the new dialog inherit the
            # same +2 points so the flash instructions stay readable too.
            self.root.after_idle(
                lambda: self._apply_font_delta(self._font_delta))
        except Exception as exc:
            messagebox.showerror(
                "Could not open the flash window",
                f"{exc}\n\nThe .uf2 is at:\n{out}\nCopy it to the RPI-RM2 drive "
                "by hand.")

    def _build(self):
        base = Path(self.base_var.get().strip())
        out = Path(self.out_var.get().strip())
        if not base.is_file():
            messagebox.showerror("No base firmware", "Choose the base .uf2 first.")
            return
        if not out.name.lower().endswith(".uf2"):
            out = out.with_suffix(".uf2")
            self.out_var.set(str(out))
        try:
            profile = self._collect()
            img = engine.Uf2Image.load(base)
            engine.apply_profile(img, profile)
            out.parent.mkdir(parents=True, exist_ok=True)
            img.save(out)
        except engine.ProfileError as exc:
            messagebox.showerror("Profile problem", str(exc))
            return
        except (ValueError, OSError, KeyError) as exc:
            messagebox.showerror("Could not build", str(exc))
            return

        self._status(f"built {out.name}")
        self._refresh_drive()
        self._check_base()
        if not self.copy_var.get():
            messagebox.showinfo("Profile built", f"Wrote {out}")
            return
        self._flash_file(out)

    def _flash_done(self, message: str, ok: bool):
        self._status(message)
        (messagebox.showinfo if ok else messagebox.showwarning)("Flash to dongle", message)

    def _on_close(self):
        self._remember_session()
        self.root.destroy()


def main():
    root = tk.Tk()
    root.title("Steam Controller Bridge \u2014 Profile Builder")
    root.configure(bg=C["bg"])
    root.minsize(880, 500)
    try:
        tkfont.nametofont("TkDefaultFont").configure(family=UI_FONT, size=9)
    except tk.TclError:
        pass
    app = App(root)
    root.protocol("WM_DELETE_WINDOW", app._on_close)
    # Size to the tallest tab and pin top-left, so switching tabs does not
    # resize the window and the footer cannot end up under the taskbar.
    best_w, best_h = 0, 0
    for key in app.pages:
        app._show_tab(key)
        root.update_idletasks()
        best_w = max(best_w, root.winfo_reqwidth())
        best_h = max(best_h, root.winfo_reqheight())
    app._show_tab("buttons")
    root.geometry(f"{best_w}x{best_h}+0+0")
    root.lift()
    root.after(250, root.focus_force)
    root.mainloop()


if __name__ == "__main__":
    main()
