"""The Motion tab (Orchestron): takes and logs on the card, AUTO, and sequences.ini.

Takes and AUTO, on firmware that says it has them in <KP> (2.50.0+, features 0x200 and 0x80):
- Recorder: Record, what a take records (rec.source), Play last, the motion log, and what the robot
  records, plays and logs now (<KJR>, asked twice a second while the tab is open, else once).
- Card: the takes and logs (<KFT>), each take with Play (play:NAME), each file with Save (<KFR>): a take
  goes to takes/<robot>/board_REC_NNN.csv, a log to takes/<robot>/logs/. The robot refuses the list
  while a take plays or is recorded.
- AUTO: the algorithms are the ones the robot lists (<KJA##>), so a new one needs no new app. The pick,
  size and pace are the settings auto.algorithm, auto.amount and auto.pace: live, Save to SD keeps them.
CanBench's takes and AUTO are on the Joints tab (board_panel.py): its messages are the same, but it has no
list of algorithms, and its joints, card and sequences work differently.

Sequences: the whole sequences.ini as text, with what the firmware would refuse (seqfile.py) and small
buttons for the usual lines. Firmware 2.31.0+, which reads and writes the file; without a robot it
edits files. What isn't edited stays as it was, byte for byte.

Everything that talks to the robot runs on a short-lived thread, one job at a time; only build(), update()
and the callbacks touch the window.
"""
from __future__ import annotations

import re
import threading
import time
from collections.abc import Callable
from pathlib import Path

import dearpygui.dearpygui as dpg

import profiles
import seqfile
import takes
from profiles.identity import FEAT_AUTO, FEAT_EVENTS, FEAT_SEQUENCES, FEAT_TAKES
from protocol import ProtocolError
from transport import BleTransport

POLL_S, POLL_HIDDEN_S, POLL_BLE_S = 0.5, 1.0, 2.0
CHECK_S = 0.3                # the text is checked this long after the last key
HOLD_S = 1.5                 # a slider keeps what was picked this long, until the robot has it
MIN_FW = 23100               # <KFR>, <KFO>
SOURCES = ["channels", "joints", "both"]                  # rec.source 0, 1, 2
MASK_NAMES = [*seqfile.SERVOS, *seqfile.JOINTS]           # bit n of a joint mask
AUTO_STATES = ("off", "still for a moment", "running", "fading out")
COL_HEAD, COL_DIM, COL_BAD, COL_WARN = (150, 200, 255), (140, 140, 140), (235, 110, 110), (230, 180, 90)
NEW_FILE = """; sequences.ini - moves and sounds the droid plays (seq:NAME)
; Written by Droid Config.  sN = start joint target [duration ms]

[sequence.wave]
end = home
s0 = 0 s1 120 400
s1 = 500 s1 60 400
s2 = 1000 s1 90 400
"""


class _State:
    def __init__(self) -> None:
        self.bot = None
        self.fw = 0
        self.has_takes = self.has_auto = self.has_files = False
        self.takes = None                       # models.BoardTakes, last polled
        self.auto = None                        # models.BoardAuto, last polled
        self.algorithms: list[tuple[int, str]] = []
        self.card: list[tuple[str, int]] | None = None      # None = not listed yet
        self.card_new = True
        self.files_seen: tuple[str, str] | None = None      # the last take and log written: list again when they change
        self.polling = False
        self.next_poll = 0.0
        self.want: dict[str, tuple[int, float]] = {}        # setting -> (picked here, until when it shows)
        self.busy = ""                          # the job running
        self.cancel = False
        self.note = ""
        # sequences.ini
        self.file = seqfile.SeqFile(NEW_FILE.replace("\n", "\r\n").encode())
        self.saved = self.file.text             # the text as it was loaded or saved
        self.where = "new"                      # "robot", a path, "new"
        self.text_new = True                    # show file.text in the editor
        self.check_at = 0.0                     # check the text then (0 = checked)
        self.found: list[seqfile.Sequence] = []
        self.problems: list[tuple[int, str]] = []
        self.drop_asked = ""                    # what was pressed once with unsaved edits


S = _State()

_get_bot: Callable[[], object] = lambda: None
_action: Callable[[str], None] = lambda command: None
_stop_now: Callable[[], None] = lambda: None
_set: Callable[[str, int], None] = lambda key, value: None
_joint_names: Callable[[], dict[str, str]] = dict
_on_sequences: Callable[[list[str]], None] = lambda names: None


def init(get_bot, action, stop_now, set_value, joint_names, on_sequences) -> None:
    """action(command): run one; stop_now(): the stop action, ahead of everything; set_value(key, value):
    a setting; joint_names() -> {"s1": "jaw"}; on_sequences(names): what the robot's file has now."""
    global _get_bot, _action, _stop_now, _set, _joint_names, _on_sequences
    _get_bot, _action, _stop_now, _set = get_bot, action, stop_now, set_value
    _joint_names, _on_sequences = joint_names, on_sequences


# --------------------------------------------------------------------------- #
# Connection (io worker)
# --------------------------------------------------------------------------- #
def on_connect(bot, fw: int, profile: str) -> None:
    S.fw = fw
    mine = profile == "Orchestron"
    S.has_files = mine and fw >= MIN_FW and profiles.shows(FEAT_EVENTS) and profiles.shows(FEAT_SEQUENCES)
    S.has_takes, S.has_auto = mine and profiles.has(FEAT_TAKES), mine and profiles.has(FEAT_AUTO)
    S.takes = S.auto = S.card = S.files_seen = None
    S.want, S.next_poll, S.card_new, S.algorithms = {}, 0.0, True, []
    if S.has_auto:
        try:
            S.algorithms = bot.auto_algorithms()
        except ProtocolError as e:
            S.note = f"AUTO's algorithms: {e}"
    S.check_at = time.time()
    S.bot = bot


def on_disconnect() -> None:
    S.bot = None
    S.cancel = True
    S.has_takes = S.has_auto = S.has_files = False
    S.takes = S.auto = S.card = None
    S.card_new = True
    S.check_at = time.time()


def shown() -> bool:
    """Whether the connected robot has anything for this tab."""
    return S.has_files or S.has_takes or S.has_auto


def _job(label: str, fn: Callable[[object], str | None]) -> None:
    """fn(bot) on a thread, one at a time; what it returns, or its error, is the note."""
    bot = _get_bot()
    if bot is None or S.bot is not bot:
        S.note = "Not connected"
        return
    if S.busy:
        S.note = f"Busy: {S.busy}"
        return
    S.busy, S.cancel = label, False

    def run() -> None:
        try:
            S.note = fn(bot) or ""
        except (ProtocolError, OSError, ValueError) as e:
            S.note = f"{label}: {e}"
        finally:
            S.busy = ""
    threading.Thread(target=run, daemon=True).start()


def _progress(label: str) -> Callable[[int, int], None]:
    def show(done: int, total: int) -> None:
        if S.cancel:
            raise ProtocolError("cancelled")
        S.busy = f"{label} {100 * done // max(total, 1)}%"
    return show


# --------------------------------------------------------------------------- #
# Takes and logs
# --------------------------------------------------------------------------- #
def list_card() -> None:
    def run(bot) -> str:
        files = bot.takes_and_logs()
        if S.bot is not bot:
            return ""                            # another robot by now
        S.card = sorted(files, key=lambda f: f[0].upper(), reverse=True)       # takes first, the newest on top
        S.card_new, S.check_at = True, time.time()
        n = sum(1 for name, _size in S.card if _is_take(name))
        return f"On the card: {n} takes, {len(S.card) - n} logs"
    _job("List the card", run)


def _is_take(name: str) -> bool:
    return name.upper().startswith("REC/")


def take_names() -> list[str] | None:
    return None if S.card is None else [Path(n).stem for n, _s in S.card if _is_take(n)]


def play_take(name: str) -> None:
    _action("play:" + Path(name).stem)
    S.next_poll = 0.0


def save_file(name: str) -> None:
    def run(bot) -> str:
        data = bot.read_file(name, _progress(f"Saving {name}"))
        if data is None:
            return f"{name} isn't on the card any more: press List"
        path = takes.download_path(name, data)
        path.write_bytes(data)
        return f"Saved {name} as {path} ({len(data) / 1024:.0f} KB)"
    _job(f"Saving {name}", run)


def _clock(ms: int) -> str:
    return f"{ms // 60000}:{ms // 1000 % 60:02d}"


def _joints(mask: int) -> str:
    names = _joint_names()
    return ", ".join(names.get(n, n) for i, n in enumerate(MASK_NAMES) if mask >> i & 1)


def play_text() -> str:
    """What plays, for the top bar: 'playing REC_003 0:05 / 0:12'; "" = nothing."""
    t = S.takes
    if t is None or not t.play_state:
        return ""
    how = "to the first pose of" if t.play_state == 2 else "playing"
    return f"{how} {t.play_name}" + (f" {_clock(t.play_ms)} / {_clock(t.play_dur_ms)}" if t.play_dur_ms else "")


def takes_text() -> str:
    t = S.takes
    if t is None:
        return "-"
    parts = []
    if t.rec_state:
        parts.append(f"recording {_clock(t.rec_ms)}" if t.rec_state == 1 else "writing the take")
    if t.play_state:
        joints = _joints(t.play_mask)
        parts.append(play_text() + (f" ({joints})" if joints else ""))
    if t.log_state:
        parts.append(f"log: {t.log_rows} rows" if t.log_state == 1 else "writing the log")
    text = ",  ".join(parts) or "nothing records or plays"
    return text + (f"     last: {t.play_msg}" if t.play_msg and not t.play_state else "")


# --------------------------------------------------------------------------- #
# AUTO
# --------------------------------------------------------------------------- #
def algorithm_label(number: int) -> str:
    name = next((name for n, name in S.algorithms if n == number), "")
    return f"{number}  {name}" if name else f"{number}  (not on this droid)"


def pick_algorithm(label: str) -> None:
    """The card's algorithm; while AUTO runs, that one from now on (auto:on also ends what a rule's
    auto:on,N asked for)."""
    pick_value("auto.algorithm", int(label.split()[0]))
    if S.auto is not None and S.auto.state in (1, 2):
        _action("auto:on")


def toggle_auto() -> None:
    _action("auto:off" if S.auto is not None and S.auto.state in (1, 2) else "auto:on")
    S.next_poll = 0.0


def auto_text() -> str:
    a = S.auto
    if a is None:
        return "-"
    if not a.state:
        return a.msg or "AUTO is off"
    state = AUTO_STATES[a.state] if a.state < len(AUTO_STATES) else str(a.state)
    return f"{state}: {algorithm_label(a.style)}, {_clock(a.ms)}   {_joints(a.mask)}"


def pick_value(key: str, value: int) -> None:
    S.want[key] = (value, time.time() + HOLD_S)
    _set(key, value)


def value_of(key: str) -> int | None:
    """A setting as it was just picked here, else as the robot has it; None if it hasn't got it."""
    picked = S.want.get(key)
    if picked and time.time() < picked[1]:
        return picked[0]
    p = getattr(S.bot, "params", {}).get(key)
    return None if p is None else p.value


# --------------------------------------------------------------------------- #
# sequences.ini
# --------------------------------------------------------------------------- #
def edited() -> bool:
    return S.file.text != S.saved


def _may_drop(what: str) -> bool:
    """Unsaved edits: the first press says so, the second goes on."""
    if not edited() or S.drop_asked == what:
        S.drop_asked = ""
        return True
    S.drop_asked = what
    S.note = f"{what} would drop your unsaved edits: press it again if that's what you want"
    return False


def _put_file(data: bytes, where: str) -> None:
    S.file = seqfile.SeqFile(data)
    S.saved, S.where, S.text_new, S.check_at = S.file.text, where, True, time.time()


def set_text(text: str) -> None:
    """The editor's text changed."""
    S.file.text = text
    S.drop_asked = ""
    S.check_at = time.time() + CHECK_S


def change(text: str) -> None:
    """The text, changed by a button: the editor shows it."""
    set_text(text)
    S.text_new, S.check_at = True, time.time()


def new_file() -> None:
    if _may_drop("New"):
        _put_file(NEW_FILE.replace("\n", "\r\n").encode(), "new")
        S.note = "A new sequences.ini: Save to robot or Save file when it's ready"


def open_file(path: str) -> None:
    try:
        data = Path(path).read_bytes()
    except OSError as e:
        S.note = f"Can't open {path}: {e}"
        return
    _put_file(data, path)
    S.note = f"Opened {path}"


def store_file(path: str) -> None:
    text = S.file.text
    try:
        Path(path).write_bytes(S.file.data())
    except OSError as e:
        S.note = f"Can't save {path}: {e}"
        return
    S.saved, S.where = text, path
    S.note = f"Saved {path}"


def load_from_robot() -> None:
    if not _may_drop("Load from robot"):
        return
    before, text = S.file, S.file.text

    def run(bot) -> str:
        data = bot.read_file("sequences.ini", _progress("Reading sequences.ini"))
        if data is None:
            return "The robot has no sequences.ini yet: Save to robot writes this one"
        if S.file is not before or S.file.text != text:
            return "You edited the text meanwhile, so it stays. Press Load from robot again"
        _put_file(data, "robot")
        names = [s.name for s in seqfile.check(S.file.text)[0]]
        _on_sequences(names)
        return f"Read sequences.ini: {len(names)} sequences, {len(data) / 1024:.1f} KB"
    _job("Reading sequences.ini", run)


def save_to_robot() -> None:
    file, text, data = S.file, S.file.text, S.file.data()

    def run(bot) -> str:
        most = bot.ini_max()
        if len(data) > most:
            return (f"sequences.ini is {len(data) / 1024:.0f} KB and this robot takes {most // 1024} KB. "
                    "Nothing was sent")
        bot.write_file("sequences.ini", data, _progress("Writing sequences.ini"))
        if S.file is file:
            S.saved, S.where = text, "robot"
        names = [s.name for s in seqfile.check(text)[0]]
        _on_sequences(names)
        said = f"Saved sequences.ini on the robot: {len(names)} sequences, {len(data) / 1024:.1f} KB"
        S.busy = "The robot is loading it"          # with events.ini, whose rules name the sequences
        try:
            bad = [t for line, t in bot.events_report(reload=True)[1] if line == 0]
        except ProtocolError as e:
            return f"{said}. It didn't say whether it loaded: {e}"
        return said + (". " + "; ".join(bad) if bad else "")
    _job("Writing sequences.ini", run)


def absent_joints() -> set[str]:
    """The joints the connected droid hasn't got, by its settings: a servo or motor that is off; the head turns
    on two motors, so pitch and roll need each other; the visor is on the head board."""
    params = getattr(S.bot, "params", {})

    def off(key: str) -> bool:
        return key in params and not params[key].value
    out = {j for j in (*seqfile.SERVOS, *seqfile.JOINTS) if off(f"joint.{j}.enabled")}
    if out & {"headPitch", "headRoll"}:
        out |= {"headPitch", "headRoll"}
    return out | ({"visor"} if off("serial.head.enabled") else set())


def check_now() -> None:
    S.check_at = 0.0
    online = S.bot is not None
    S.found, S.problems = seqfile.check(S.file.text, _joint_names() if online else None, take_names(),
                                        S.fw if online else seqfile.FW_NAMES, absent_joints())


STEPS = ["move to", "move by", "sound (A)", "sound (B)", "sequence", "take"]


def step_line(kind: str, start: int, what: str, angle: float, ms: int) -> Callable[[int], str]:
    """seqfile.add_line()'s make. what: a joint, a WAV number, a sequence or a take."""
    what = what.split()[0] if what.split() else ""
    if not what:
        raise ValueError("Pick or type a name first")
    time_ = f" {ms}" if ms > 0 else ""
    body = {"move to": f"{what} {angle:g}{time_}", "move by": f"{what} {angle:g}{time_}",
            "sound (A)": f"audioA {what}", "sound (B)": f"audioB {what}",
            "sequence": f"seq {what}", "take": f"take {what}"}[kind]
    return lambda n: f"{'r' if kind == 'move by' else 's'}{n} = {start} {body}"


# --------------------------------------------------------------------------- #
# Window
# --------------------------------------------------------------------------- #
def _tip(text: str) -> None:
    with dpg.tooltip(dpg.last_item()):
        dpg.add_text(text)


def _on_add() -> None:
    name = (dpg.get_value("mo_seq") or "").strip()
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,31}", name):
        S.note = "A sequence's name is 1-31 letters, digits, _ or -"
        return
    try:
        make = step_line(dpg.get_value("mo_kind"), dpg.get_value("mo_start"),
                         dpg.get_value("mo_what") or "", dpg.get_value("mo_angle"), dpg.get_value("mo_ms"))
    except ValueError as e:
        S.note = str(e)
        return
    change(seqfile.add_line(S.file.text, name, make))
    S.note = f"Added to [sequence.{name}]"


def _on_key(key: str, value: str) -> None:
    name = (dpg.get_value("mo_seq") or "").strip()
    if name not in [s.name for s in S.found]:
        S.note = "Pick one of the file's sequences first"
        return
    change(seqfile.set_key(S.file.text, name, key, value))


def _pick_items() -> list[str]:
    kind = dpg.get_value("mo_kind")
    if kind in ("move to", "move by"):
        names = _joint_names()
        return [f"{s}  {names[s]}" if s in names else s for s in seqfile.SERVOS] + list(seqfile.JOINTS)
    if kind == "sequence":
        return [s.name for s in S.found]
    return take_names() or [] if kind == "take" else []


def _on_kind() -> None:
    kind = dpg.get_value("mo_kind")
    move = kind in ("move to", "move by")
    dpg.configure_item("mo_pick", items=_pick_items(), show=not kind.startswith("sound"))
    dpg.set_value("mo_pick", "")
    for tag in ("mo_angle", "mo_ms"):
        dpg.configure_item(tag, show=move)
    dpg.configure_item("mo_what", hint="WAV number" if kind.startswith("sound") else "or type a name")


def build() -> None:
    with dpg.file_dialog(tag="mo_open_dlg", show=False, width=640, height=420, directory_selector=False,
                         callback=lambda s, a: open_file(a["file_path_name"])):
        dpg.add_file_extension(".ini")
        dpg.add_file_extension(".*")
    with dpg.file_dialog(tag="mo_save_dlg", show=False, width=640, height=420, directory_selector=False,
                         default_filename="sequences", callback=lambda s, a: store_file(a["file_path_name"])):
        dpg.add_file_extension(".ini")
    with dpg.group(horizontal=True):
        dpg.add_button(label="Stop", tag="mo_stop", width=70, callback=lambda: _stop_now())
        _tip("Stops everything on the robot now (action: stop)")
        dpg.add_button(label="Cancel", tag="mo_cancel", show=False, callback=lambda: setattr(S, "cancel", True))
        dpg.add_text("", tag="mo_note", wrap=950, color=COL_WARN)
    with dpg.tab_bar(tag="mo_tabs"):
        with dpg.tab(label="Takes and AUTO", tag="mo_tab_takes"):
            _build_takes()
        with dpg.tab(label="Sequences", tag="mo_tab_seq"):
            _build_sequences()


def _build_takes() -> None:
    dpg.add_text("Takes on the card, the recorder and AUTO need Orchestron 2.50.0 or newer.", tag="mo_none",
                 color=COL_DIM)
    with dpg.group(tag="mo_auto", show=False):
        dpg.add_text("AUTO", color=COL_HEAD)
        with dpg.group(horizontal=True):
            dpg.add_combo([], tag="mo_algorithm", width=200, callback=lambda s, a: pick_algorithm(a))
            _tip("What AUTO does: the droid's own list (auto.algorithm). While AUTO runs it changes at once.")
            dpg.add_button(label="Start AUTO", tag="mo_auto_btn", width=110, callback=lambda: toggle_auto())
            _tip("auto:on: the droid moves by itself. auto:off: back to CONTROL.")
            for key, label, lo, hi in (("auto.amount", "Size", 5, 200), ("auto.pace", "Pace", 30, 250)):
                dpg.add_text(label)
                dpg.add_slider_int(tag=f"mo_{key}", width=130, min_value=lo, max_value=hi, format="%d %%",
                                   default_value=100, user_data=key, callback=lambda s, a, u: pick_value(u, a))
                _tip(f"{key}, live. Save to SD on the Config tab keeps it.")
        dpg.add_text("-", tag="mo_auto_text")
        dpg.add_separator()
    with dpg.group(tag="mo_takes", show=False):
        dpg.add_text("Recorder", color=COL_HEAD)
        with dpg.group(horizontal=True):
            dpg.add_button(label="Record", tag="mo_rec", width=120, callback=lambda: _action("rec:toggle"))
            dpg.add_text("records")
            dpg.add_combo(SOURCES, tag="mo_source", width=100,
                          callback=lambda s, a: pick_value("rec.source", SOURCES.index(a)))
            _tip("rec.source, from the next take on. channels: the transmitter, so a take plays as if you were at\n"
                 "the sticks. joints: the angles the joints had. both: both.")
            dpg.add_button(label="Play last", callback=lambda: _action("play:last"))
            _tip("play:last: what was recorded last since the droid was switched on")
            dpg.add_button(label="Log", tag="mo_log", width=80, callback=lambda: _action("log:toggle"))
            _tip("log:toggle: the motion log, each joint's goal and position, to a file in LOG")
        dpg.add_text("-", tag="mo_takes_text")
        dpg.add_separator()
        with dpg.group(horizontal=True):
            dpg.add_text("On the card", color=COL_HEAD)
            dpg.add_button(label="List", callback=lambda: list_card())
            _tip("Not while a take plays or is recorded: the robot refuses it then")
        with dpg.child_window(border=False, height=-1):
            dpg.add_group(tag="mo_card")


def _build_sequences() -> None:
    with dpg.group(horizontal=True):
        dpg.add_button(label="Load from robot", tag="mo_load", callback=lambda: load_from_robot())
        dpg.add_button(label="Save to robot", tag="mo_save", callback=lambda: save_to_robot())
        _tip("Writes sequences.ini (the old one is kept as sequences.ini.bak), then the robot loads it.\n"
             "Up to 128 KB, 32 KB before Orchestron 2.50.0.")
        dpg.add_spacer(width=20)
        dpg.add_button(label="Open file...", callback=lambda: _may_drop("Open file") and dpg.show_item("mo_open_dlg"))
        dpg.add_button(label="Save file...", callback=lambda: dpg.show_item("mo_save_dlg"))
        dpg.add_button(label="New", callback=lambda: new_file())
        dpg.add_spacer(width=20)
        dpg.add_text("", tag="mo_where", color=COL_WARN)
    with dpg.group(horizontal=True):
        dpg.add_text("In")
        dpg.add_input_text(tag="mo_seq", width=150, hint="sequence")
        _tip("The sequence the buttons on this row and the next change; a new name makes a new one")
        dpg.add_text("curve")
        dpg.add_combo(["(none)", *seqfile.CURVES], tag="mo_curve", width=90, default_value="(none)",
                      callback=lambda s, a: _on_key("curve", "" if a == "(none)" else a))
        _tip("How the joints go through their steps (Orchestron 2.50.0+). pchip never goes past the angles.\n"
             "(none): step by step, as before")
        dpg.add_text("end")
        dpg.add_combo(["hold", "home"], tag="mo_end", width=80, default_value="hold",
                      callback=lambda s, a: _on_key("end", a))
    with dpg.group(horizontal=True):
        dpg.add_combo(STEPS, tag="mo_kind", width=100, default_value=STEPS[0], callback=_on_kind)
        dpg.add_combo([], tag="mo_pick", width=130, callback=lambda s, a: dpg.set_value("mo_what", a.split()[0]))
        dpg.add_input_text(tag="mo_what", width=130, hint="or type a name")
        dpg.add_input_float(tag="mo_angle", width=100, step=0, format="%.1f")
        _tip("Degrees")
        dpg.add_text("at")
        dpg.add_input_int(tag="mo_start", width=100, step=100, min_value=0, min_clamped=True)
        _tip("ms from the start of the sequence")
        dpg.add_input_int(tag="mo_ms", width=100, step=100, min_value=0, min_clamped=True, default_value=500)
        _tip("ms to get there (0 = the joint's own speed)")
        dpg.add_button(label="Add step", callback=_on_add)
    dpg.add_text("", tag="mo_problems", color=COL_BAD, wrap=1000)
    with dpg.group(horizontal=True):
        with dpg.child_window(width=400, height=-1):
            dpg.add_group(tag="mo_list")
        dpg.add_input_text(tag="mo_text", multiline=True, width=-1, height=-1, tab_input=True,
                           callback=lambda s, a: set_text(a))


# --------------------------------------------------------------------------- #
# Every frame
# --------------------------------------------------------------------------- #
def _poll(bot, with_auto: bool) -> None:
    try:
        t = bot.board_takes() if S.has_takes else None
        a = bot.board_auto() if with_auto else S.auto
        if S.bot is bot:
            S.takes, S.auto = t, a
    except ProtocolError:
        pass                                     # a missed reply: the next one says
    finally:
        S.polling = False


def _ask(visible: bool) -> None:
    now = time.time()
    if S.bot is None or not (S.has_takes or S.has_auto) or S.polling or now < S.next_poll:
        return
    slow = isinstance(getattr(S.bot, "t", None), BleTransport)
    S.polling = True
    S.next_poll = now + (POLL_BLE_S if slow else POLL_S if visible else POLL_HIDDEN_S)
    threading.Thread(target=_poll, args=(S.bot, S.has_auto and visible), daemon=True).start()


def _list_by_itself() -> None:
    """On the first look at the tab, and when the robot has written a new take or log."""
    t = S.takes
    if t is None or t.rec_state or t.play_state or S.busy or (t.rec_file, t.log_file) == S.files_seen:
        return
    S.files_seen = (t.rec_file, t.log_file)
    list_card()


def update(visible: bool) -> None:
    """visible: this tab is the one on screen."""
    _ask(visible)
    if not visible:
        return
    if S.has_takes:
        _list_by_itself()
    if S.check_at and time.time() >= S.check_at:
        check_now()
        _show_sequences()
    dpg.set_value("mo_note", S.busy or S.note)
    dpg.configure_item("mo_cancel", show=S.busy.startswith(("Saving", "Reading", "Writing")))
    dpg.configure_item("mo_none", show=not (S.has_takes or S.has_auto))
    dpg.configure_item("mo_takes", show=S.has_takes)
    dpg.configure_item("mo_auto", show=S.has_auto)
    if S.has_takes:
        _update_takes()
    if S.has_auto:
        _update_auto()
    if S.text_new:
        S.text_new = False
        dpg.set_value("mo_text", S.file.text)
    can = S.has_files and not S.busy
    dpg.configure_item("mo_load", enabled=can)
    dpg.configure_item("mo_save", enabled=can)
    dpg.set_value("mo_where", ("unsaved changes" if edited() else "") +
                  (f"   ({Path(S.where).name})" if S.where not in ("robot", "new") else ""))


def _update_takes() -> None:
    dpg.set_value("mo_takes_text", takes_text())
    source = value_of("rec.source")
    if source is not None:
        dpg.set_value("mo_source", SOURCES[source] if source < len(SOURCES) else str(source))
    t = S.takes
    if t is not None:
        dpg.configure_item("mo_rec", label="Stop recording" if t.rec_state == 1 else "Record", enabled=t.rec_state < 2)
        dpg.configure_item("mo_log", label="Stop log" if t.log_state == 1 else "Log", enabled=t.log_state < 2)
    if S.card_new:
        S.card_new = False
        _show_card(S.card)


def _show_card(files: list[tuple[str, int]] | None) -> None:
    dpg.delete_item("mo_card", children_only=True)
    if not files:
        dpg.add_text("Press List" if files is None else "No takes or logs yet", parent="mo_card", color=COL_DIM)
        return
    with dpg.table(parent="mo_card", header_row=True, row_background=True, policy=dpg.mvTable_SizingFixedFit):
        dpg.add_table_column(label="File", init_width_or_weight=260)
        dpg.add_table_column(label="KB", init_width_or_weight=70)
        dpg.add_table_column(label="", init_width_or_weight=140)
        for name, size in files:
            with dpg.table_row():
                dpg.add_text(name)
                dpg.add_text(f"{size / 1024:.1f}")
                with dpg.group(horizontal=True):
                    dpg.add_button(label="Save", small=True, user_data=name, callback=lambda s, a, u: save_file(u))
                    _tip("To the PC, in takes/" + profiles.active.NAME)
                    if _is_take(name):
                        dpg.add_button(label="Play", small=True, user_data=name,
                                       callback=lambda s, a, u: play_take(u))
                        _tip("On the droid: it goes to the first pose, then plays")


def _update_auto() -> None:
    number = value_of("auto.algorithm")
    dpg.configure_item("mo_algorithm", items=[algorithm_label(n) for n, _name in S.algorithms])
    if number is not None:
        dpg.set_value("mo_algorithm", algorithm_label(number))
    for key in ("auto.amount", "auto.pace"):
        value = value_of(key)
        if value is not None and not dpg.is_item_active(f"mo_{key}"):
            dpg.set_value(f"mo_{key}", value)
    dpg.set_value("mo_auto_text", auto_text())
    dpg.configure_item("mo_auto_btn", label="AUTO off" if S.auto and S.auto.state in (1, 2) else "Start AUTO")


def _show_sequences() -> None:
    more = len(S.problems) - 6
    dpg.set_value("mo_problems", "\n".join(f"line {n}: {t}" for n, t in S.problems[:6]) +
                  (f"\n... and {more} more" if more > 0 else ""))
    dpg.configure_item("mo_pick", items=_pick_items())
    dpg.delete_item("mo_list", children_only=True)
    for seq in S.found:
        with dpg.group(horizontal=True, parent="mo_list"):
            dpg.add_button(label="Play", small=True, user_data=seq.name, show=S.has_files,
                           callback=lambda s, a, u: _action(f"seq:{u}"))
            dpg.add_button(label=seq.name, small=True, user_data=seq, callback=lambda s, a, u: _pick_sequence(u))
            _tip("Change this one with the rows above")
        dpg.add_text(seq.describe(), parent="mo_list", color=COL_DIM, wrap=370, indent=20)
    if not S.found:
        dpg.add_text("No [sequence.NAME] in this text", parent="mo_list", color=COL_DIM)


def _pick_sequence(seq: seqfile.Sequence) -> None:
    dpg.set_value("mo_seq", seq.name)
    dpg.set_value("mo_curve", seq.curve or "(none)")
    dpg.set_value("mo_end", seq.end)
