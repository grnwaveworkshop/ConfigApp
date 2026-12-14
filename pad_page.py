"""The Pad tab (0.30.0): your own buttons, each running one or more actions in a row (pad.py).

Click a button to run it; right-click it to edit, move or delete it. + Add button opens the editor:
a label, the actions (one a line: seq:nod, wait 1.5, auto:on,4...), the gap between them, and a
list of the sequences in takes/<robot>/sequences.ini to put in. Stop ends the button running and
sends `stop` (the board's player holds where it is). Buttons are saved per robot in
takes/<robot>/pad.json as they change; a robot with none yet starts with the lamp configurator's
gestures that its sequences.ini has.

Robot calls run on the runner's thread (pad.PadRunner) or a short-lived one, never on the render
loop.
"""
from __future__ import annotations

import re
import threading
from collections.abc import Callable
from pathlib import Path

import dearpygui.dearpygui as dpg

import takeproc as tp
import takes
from pad import PAD_FILE, PadButton, PadRunner, default_pad, load_pad, parse_actions, save_pad

PER_ROW = 4
_SEQ_HEAD = re.compile(r"^\s*\[\s*sequence\.([^\]\s]+)\s*\]", re.I | re.M)


class _S:
    do_action: Callable[[str], tuple[bool, str]] = staticmethod(lambda c: (False, "not connected"))
    play_state: Callable[[], int | None] = staticmethod(lambda: None)
    runner: PadRunner | None = None
    folder: Path | None = None
    buttons: list[PadButton] = []
    dirty = True                    # rebuild the grid
    editing = -1                    # index being edited, len(buttons) = a new one, -1 = editor shut
    note = ""
    note_new = False
    shown_status = ""
    shown_running = ""
    durations: dict[str, float] = {}
    seq_names: list[str] = []


S = _S()


def init(do_action: Callable[[str], tuple[bool, str]], play_state: Callable[[], int | None]) -> None:
    S.do_action = do_action
    S.play_state = play_state
    S.runner = PadRunner(lambda c: S.do_action(c), lambda: S.play_state(), lambda n: S.durations.get(n))


# --------------------------------------------------------------------------- files
def _pad_path() -> Path:
    return (S.folder or takes.takes_dir()) / PAD_FILE


def _read_sequences() -> None:
    """Names and lengths of the sequences in the local sequences.ini (the editor's list; the
    runner's wait on a robot without <KJR>)."""
    p = (S.folder or takes.takes_dir()) / "sequences.ini"
    text = p.read_text(encoding="utf-8") if p.is_file() else ""
    S.seq_names = _SEQ_HEAD.findall(text)
    try:
        S.durations = {n: m.duration_ms / 1000.0 for n, m in tp.read_sequences(text).items()}
    except Exception:  # noqa: BLE001 - a file the board would refuse: names only
        S.durations = {}


def _load(folder: Path) -> None:
    S.folder = folder
    _read_sequences()
    try:
        S.buttons = load_pad(_pad_path())
    except (OSError, ValueError) as e:
        S.buttons = []
        _note(f"✗ {_pad_path().name}: {e}")
    if not S.buttons and not _pad_path().exists():
        S.buttons = default_pad(S.seq_names)
        if S.buttons:
            _save()
            _note(f"Started a pad from the gestures in sequences.ini: {_pad_path()}")
    S.editing = -1
    S.dirty = True


def _save() -> None:
    try:
        save_pad(_pad_path(), S.buttons)
    except OSError as e:
        _note(f"✗ saving {_pad_path()}: {e}")


def _note(msg: str) -> None:
    S.note = msg
    S.note_new = True


# --------------------------------------------------------------------------- actions
def _press(i: int) -> None:
    if 0 <= i < len(S.buttons) and S.runner:
        S.runner.start(S.buttons[i])


def _stop() -> None:
    if S.runner:
        S.runner.stop(join=False)

    def run() -> None:
        try:
            ok, msg = S.do_action("stop")
            _note(("" if ok else "✗ ") + (msg or "stop"))
        except Exception as e:  # noqa: BLE001
            _note(f"✗ stop: {e}")
    threading.Thread(target=run, daemon=True).start()


def _move(i: int, d: int) -> None:
    j = i + d
    if 0 <= i < len(S.buttons) and 0 <= j < len(S.buttons):
        S.buttons[i], S.buttons[j] = S.buttons[j], S.buttons[i]
        _save()
        S.dirty = True


def _delete(i: int) -> None:
    if 0 <= i < len(S.buttons):
        gone = S.buttons.pop(i)
        _save()
        S.editing = -1
        S.dirty = True
        _note(f"Deleted {gone.label}")


def _edit(i: int) -> None:
    _read_sequences()
    S.editing = i
    b = S.buttons[i] if 0 <= i < len(S.buttons) else PadButton("", [])
    dpg.set_value("pad_ed_label", b.label)
    dpg.set_value("pad_ed_actions", "\n".join(b.actions))
    dpg.set_value("pad_ed_gap", b.gap_ms)
    dpg.configure_item("pad_ed_seq", items=S.seq_names)
    if S.seq_names and dpg.get_value("pad_ed_seq") not in S.seq_names:
        dpg.set_value("pad_ed_seq", S.seq_names[0])
    dpg.set_value("pad_ed_title", "Edit button" if 0 <= i < len(S.buttons) else "New button")
    dpg.configure_item("pad_ed_delete", show=0 <= i < len(S.buttons))
    dpg.configure_item("pad_editor", show=True)


def _insert_seq() -> None:
    name = dpg.get_value("pad_ed_seq")
    if not name:
        return
    text = (dpg.get_value("pad_ed_actions") or "").rstrip()
    dpg.set_value("pad_ed_actions", (text + "\n" if text else "") + f"seq:{name}")
    if not (dpg.get_value("pad_ed_label") or "").strip():
        dpg.set_value("pad_ed_label", name.replace("_", " ").capitalize())


def _ed_save() -> None:
    label = (dpg.get_value("pad_ed_label") or "").strip()
    acts = parse_actions(dpg.get_value("pad_ed_actions") or "")
    if not label:
        _note("Give the button a label")
        return
    if not acts:
        _note("Give the button at least one action, e.g. seq:nod")
        return
    b = PadButton(label, acts, max(0, min(60000, int(dpg.get_value("pad_ed_gap") or 0))))
    if 0 <= S.editing < len(S.buttons):
        S.buttons[S.editing] = b
    else:
        S.buttons.append(b)
    _save()
    S.editing = -1
    dpg.configure_item("pad_editor", show=False)
    S.dirty = True
    _note(f"Saved {label} in {_pad_path().name}")


def _ed_cancel() -> None:
    S.editing = -1
    dpg.configure_item("pad_editor", show=False)


# --------------------------------------------------------------------------- layout
def build() -> None:
    with dpg.theme(tag="pad_theme_on"):
        with dpg.theme_component(dpg.mvButton):
            dpg.add_theme_color(dpg.mvThemeCol_Button, (40, 120, 70))
            dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (50, 145, 85))
    dpg.add_text("Your own buttons. Each runs its actions in a row: seq:NAME plays a sequence from the card and "
                 "the next waits for it to end; wait 1.5 pauses; any other action works too (auto:on,4, park). "
                 "Right-click a button to edit, move or delete it. To chain sequences with no PC, make a sequence "
                 "of sequences in sequences.ini (s1 = 0 seq nod, s2 = 6000 seq shake).",
                 wrap=900, color=(160, 160, 160))
    with dpg.group(horizontal=True):
        dpg.add_button(label="Stop", width=110, callback=lambda: _stop())
        with dpg.tooltip(dpg.last_item()):
            dpg.add_text("End the button running and send stop: the board's player holds where it is.\n"
                         "E-STOP is on the Joints tab.")
        dpg.add_button(label="+ Add button", callback=lambda: _edit(len(S.buttons)))
        dpg.add_button(label="Reload", callback=lambda: _load(S.folder or takes.takes_dir()))
        with dpg.tooltip(dpg.last_item()):
            dpg.add_text("Read pad.json and sequences.ini again (after editing them by hand)")
        dpg.add_text("", tag="pad_status", color=(150, 220, 150))
    dpg.add_text("", tag="pad_note", color=(200, 200, 140), wrap=900)
    dpg.add_separator()
    dpg.add_group(tag="pad_grid")
    dpg.add_separator()
    with dpg.group(tag="pad_editor", show=False):
        dpg.add_text("New button", tag="pad_ed_title", color=(150, 200, 255))
        with dpg.group(horizontal=True):
            dpg.add_text("Label  ")
            dpg.add_input_text(tag="pad_ed_label", width=260)
            dpg.add_text("  Gap ms")
            dpg.add_input_int(tag="pad_ed_gap", width=110, default_value=500, min_value=0, max_value=60000,
                              min_clamped=True, max_clamped=True, step=100)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("Pause between this button's actions (after a sequence ends)")
        with dpg.group(horizontal=True):
            dpg.add_text("Actions")
            dpg.add_input_text(tag="pad_ed_actions", multiline=True, width=420, height=110,
                               hint="one a line: seq:nod\nwait 1.5\nseq:shake")
            with dpg.group():
                dpg.add_text("Sequences in sequences.ini:", color=(160, 160, 160))
                dpg.add_combo([], tag="pad_ed_seq", width=220)
                dpg.add_button(label="Add to the actions", callback=lambda: _insert_seq())
        with dpg.group(horizontal=True):
            dpg.add_button(label="Save", width=100, callback=lambda: _ed_save())
            dpg.add_button(label="Cancel", width=100, callback=lambda: _ed_cancel())
            dpg.add_button(label="Delete", tag="pad_ed_delete", width=100,
                           callback=lambda: _delete(S.editing))


def _build_grid() -> None:
    dpg.delete_item("pad_grid", children_only=True)
    if not S.buttons:
        dpg.add_text("No buttons yet: + Add button. (Sequences for the pad go in sequences.ini; "
                     f"{_pad_path()} keeps the buttons.)", parent="pad_grid", color=(200, 160, 100), wrap=900)
        return
    for r in range(0, len(S.buttons), PER_ROW):
        row = dpg.add_group(horizontal=True, parent="pad_grid")
        for i in range(r, min(r + PER_ROW, len(S.buttons))):
            b = S.buttons[i]
            btn = dpg.add_button(label=f"{b.label}\n{b.summary()}", tag=f"pad_btn_{i}", parent=row,
                                 width=220, height=58, user_data=i, callback=lambda s, a, u: _press(u))
            with dpg.tooltip(btn):
                dpg.add_text("\n".join(b.actions) + (f"\n(gap {b.gap_ms} ms)" if len(b.actions) > 1 else "")
                             + "\n\nRight-click: edit, move, delete")
            with dpg.popup(btn, mousebutton=dpg.mvMouseButton_Right):
                dpg.add_menu_item(label="Edit", user_data=i, callback=lambda s, a, u: _edit(u))
                dpg.add_menu_item(label="Move earlier", user_data=i, callback=lambda s, a, u: _move(u, -1))
                dpg.add_menu_item(label="Move later", user_data=i, callback=lambda s, a, u: _move(u, 1))
                dpg.add_menu_item(label="Delete", user_data=i, callback=lambda s, a, u: _delete(u))
        dpg.add_spacer(height=4, parent="pad_grid")
    S.shown_running = None          # re-colour the running one


def update(connected: bool) -> None:
    """From the render loop (~12 times a second)."""
    folder = takes.takes_dir()
    if connected and folder != S.folder:
        _load(folder)
    if S.dirty:
        S.dirty = False
        _build_grid()
    if S.note_new:
        S.note_new = False
        dpg.set_value("pad_note", S.note)
    r = S.runner
    if r is None:
        return
    status = r.status if (r.busy() or r.status) else ""
    if status != S.shown_status:
        S.shown_status = status
        dpg.set_value("pad_status", status)
    running = r.running if r.busy() else ""
    if running != S.shown_running:
        S.shown_running = running
        for i, b in enumerate(S.buttons):
            if dpg.does_item_exist(f"pad_btn_{i}"):
                dpg.bind_item_theme(f"pad_btn_{i}", "pad_theme_on" if running and b.label == running else 0)
