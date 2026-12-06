"""The Joints tab's "On the board" panel (CanBench 0.7.0+): takes, logs and sequences that live
on the robot's SD card, and the PC side that turns takes into sequences.

Shown only when the robot answers <KJR> (joint_link.JointLink.board_takes). Three rows:
- Board: Record / Play last take / Log / Stop on the board itself (rec:toggle, play:last,
  log:toggle, stop) and its status (<KJR>, polled twice a second). A take is written to
  REC/REC_NNN.csv once every joint is off; a log to LOG/LOG_NNN.csv.
- Card: list the card (torque off: the board refuses a folder scan while a joint holds), download
  a take (takes/<robot>/board_REC_NNN.csv, next to the PC's own takes) or a log
  (takes/<robot>/logs/), or play a take on the board (play:REC_NNN).
- Sequence: the takes to use (Add picked = the Takes list's pick; several are joined in order),
  Smooth (low-pass Hz, 0 = off), Tolerance (deg the keys may stray from the take), Curve, Name ->
  Process (takeproc.process): writes the [sequence.NAME] into takes/<robot>/sequences.ini and
  NAME.json for Motion Studio. Import JSON brings an edited Motion Studio sequence back into
  sequences.ini. Upload sends sequences.ini to the card (torque off); Play sequence runs
  seq:NAME on the board's Sequencer (torque on).
Card and file work runs on a short-lived thread, one job at a time; its result shows under the
rows.
"""
from __future__ import annotations

import re
import threading
import time
import webbrowser
from collections.abc import Callable
from pathlib import Path

import dearpygui.dearpygui as dpg

import profiles
import takeproc as tp
import takes
from joint_link import JointLink
from protocol import ProtocolError

POLL_S = 0.5
# Trevor's Motion Studio page (RobotArm/tools/motion-studio): load NAME.json there, edit, save,
# then Import JSON here
MOTION_STUDIO_URL = "https://claude.ai/artifact/6DqxzsZSUYbhy6PbC8R8aN"
_SEQ_HEAD = re.compile(r"^\s*\[\s*sequence\.([^\]\s]+)\s*\]", re.I | re.M)


class _S:
    link: JointLink | None = None
    refresh_takes: Callable[[], None] = staticmethod(lambda: None)
    ok: bool | None = None          # None: not asked yet; False: this robot has no board takes
    st = None                       # models.BoardTakes, last polled
    next_poll = 0.0
    polling = False
    busy = ""                       # the card / file job running ("" = none)
    msg = ""
    msg_new = False
    card: dict[str, str] = {}       # combo label -> file name on the card
    card_new = False                # card listed on a thread: show it on the next update
    mix: list[str] = []             # local take files to process, in order
    seqs: list[str] = []            # [sequence.NAME]s in the local sequences.ini
    seqs_dirty = True
    files_seen: tuple[str, str] | None = None   # (last take, last log) the board wrote: list the card when they change


S = _S()


def init(link: JointLink, refresh_takes: Callable[[], None]) -> None:
    S.link = link
    S.refresh_takes = refresh_takes


def _note(msg: str) -> None:
    S.msg = msg
    S.msg_new = True


def _job(label: str, fn: Callable[[], str | None]) -> None:
    """Run fn on a thread, one at a time; its return value (or error) becomes the note."""
    if S.busy:
        _note(f"Busy: {S.busy}")
        return
    S.busy = label

    def run() -> None:
        try:
            out = fn()
            if out:
                _note(out)
        except ProtocolError as e:
            _note(f"✗ {label}: {e}")
        except (OSError, ValueError, takes.TakeError) as e:
            _note(f"✗ {label}: {e}")
        finally:
            S.busy = ""
    threading.Thread(target=run, daemon=True).start()


def _action(cmd: str) -> None:
    def run() -> str:
        ok, msg = S.link.action(cmd)
        S.next_poll = 0.0
        return ("" if ok else "✗ ") + (msg or cmd)
    _job(cmd, run)


def _local_ini() -> Path:
    return takes.takes_dir() / "sequences.ini"


def _read_local_ini() -> str:
    p = _local_ini()
    return p.read_text(encoding="utf-8") if p.is_file() else ""


def _torque_on() -> bool:
    return bool(S.link and S.link.enabled_mask)


# --------------------------------------------------------------------------- layout
def build() -> None:
    """Inside joints_page.build(), under the PC's Takes row."""
    with dpg.file_dialog(tag="bp_json_dlg", show=False, width=640, height=420, directory_selector=False,
                         callback=lambda s, a: _import_json(a["file_path_name"])):
        dpg.add_file_extension(".json")
        dpg.add_file_extension(".*")
    with dpg.group(tag="bp_group", show=False):
        with dpg.group(horizontal=True):
            dpg.add_text("Board:", color=(160, 160, 160))
            dpg.add_button(label="Record", tag="bp_rec", width=110, callback=lambda: _action("rec:toggle"))
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("The board records every joint's angle on its own SD card (no PC needed).\n"
                             "With torque off, move the arm by hand. The take is written to REC/REC_NNN.csv\n"
                             "once every joint is off (a card write can stall the CAN loop).")
            dpg.add_button(label="Play last take", tag="bp_play_last", callback=lambda: _action("play:last"))
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("The board plays the take it wrote last on the joints with torque on (CanBench\n"
                             "0.7.3+: the take's other joints are left out, and the status says which). They\n"
                             "move to its first pose, follow it and stay at its last pose. Stop, Disable,\n"
                             "E-STOP or Torque on for a playing joint end it; sliders are ignored meanwhile.")
            dpg.add_button(label="Log", tag="bp_log", width=80, callback=lambda: _action("log:toggle"))
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("Every control tick (goal, setpoint, measured angle, torque per joint) into\n"
                             "LOG/LOG_NNN.csv, written once every joint is off.")
            dpg.add_button(label="Stop", callback=lambda: _action("stop"))
            dpg.add_spacer(width=10)
            dpg.add_text("", tag="bp_status", color=(150, 200, 255))
        with dpg.group(horizontal=True):
            dpg.add_text("Card: ", color=(160, 160, 160))
            dpg.add_combo([], tag="bp_card", width=220)
            dpg.add_button(label="List", callback=_on_list)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("The takes and logs on the card. Torque off first: the board refuses a folder\n"
                             "scan while a joint holds.")
            dpg.add_button(label="Download", callback=_on_download)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("A take goes to takes/<robot>/board_REC_NNN.csv (it shows in the Takes list),\n"
                             "a log to takes/<robot>/logs/.")
            dpg.add_button(label="Play on board", callback=_on_play_card)
            dpg.add_button(label="Folder", callback=lambda: takes.open_folder(takes.takes_dir()))
        with dpg.group(horizontal=True):
            dpg.add_text("Sequence:", color=(160, 160, 160))
            dpg.add_button(label="Add picked", callback=_on_add)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("Adds the take picked in the Takes list. Several takes are joined in order\n"
                             "(1 s apart; a joint a take doesn't move holds). None added: the picked take.")
            dpg.add_button(label="Clear", callback=_on_clear)
            dpg.add_text("", tag="bp_mix", color=(200, 200, 200))
        with dpg.group(horizontal=True):
            dpg.add_spacer(width=62)
            dpg.add_text("Smooth")
            dpg.add_input_float(tag="bp_smooth", default_value=4.0, width=70, step=0, format="%.1f Hz",
                                min_value=0.0, max_value=20.0, min_clamped=True, max_clamped=True)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("Low-pass cutoff: hand wobble above it is taken out (0 = off).")
            dpg.add_text("Tolerance")
            dpg.add_input_float(tag="bp_tol", default_value=0.5, width=70, step=0, format="%.2f deg",
                                min_value=0.05, max_value=10.0, min_clamped=True, max_clamped=True)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("How far the sequence's curve may stray from the take. Larger = fewer keys.\n"
                             "The Sequencer takes 4096 steps; keys closer than 0.1 s are not used.")
            dpg.add_text("Curve")
            dpg.add_combo(list(tp.CURVES), tag="bp_curve", default_value="pchip", width=80)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("pchip: smooth, never overshoots a key (the default). natural: smoothest,\n"
                             "may overshoot. catmull, ease, linear: as in the editors.")
            dpg.add_text("Name")
            dpg.add_input_text(tag="bp_name", width=120, hint="first take's")
            dpg.add_button(label="Process", callback=_on_process)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("Smooth, cut the still start and end, simplify to keys, join: writes\n"
                             "[sequence.NAME] into takes/<robot>/sequences.ini and NAME.json (Motion Studio).")
        with dpg.group(horizontal=True):
            dpg.add_spacer(width=62)
            dpg.add_button(label="Motion Studio", callback=lambda: webbrowser.open(MOTION_STUDIO_URL))
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("Edit NAME.json there (Load), save it, then Import JSON.")
            dpg.add_button(label="Import JSON...", callback=lambda: dpg.show_item("bp_json_dlg"))
            dpg.add_button(label="Upload sequences.ini", callback=_on_upload)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("Sends takes/<robot>/sequences.ini to the card (the old one is kept as .bak).\n"
                             "Torque off first.")
            dpg.add_combo([], tag="bp_seq", width=140)
            dpg.add_button(label="Play sequence", callback=_on_play_seq)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("seq:NAME from the card's sequences.ini. Every joint it moves needs torque on:\n"
                             "they move to its start pose, play it, then hold its last pose (end = home: go home).")
        dpg.add_text("", tag="bp_msg", color=(230, 200, 120), wrap=1000)


# --------------------------------------------------------------------------- card
def _on_list(*_a) -> None:
    if _torque_on():
        _note("Torque off first: the board won't scan its card while a joint holds")
        return

    def run() -> str:
        files = S.link.card_files()
        found = [(n, size) for n, size in files if n.upper().startswith(("REC/", "LOG/"))]
        found.sort(reverse=True)                      # newest takes first, then the logs
        S.card = {f"{n}  ({size / 1024:.0f} KB)": n for n, size in found}
        S.card_new = True                             # the render thread shows it (update)
        takes_n = sum(1 for n, _ in found if n.upper().startswith("REC/"))
        return f"Card: {takes_n} takes, {len(found) - takes_n} logs" if found else "Card: no takes or logs yet"
    _job("list the card", run)


def _picked_card() -> str:
    return S.card.get(dpg.get_value("bp_card") or "", "")


def _download_path(name: str, data: bytes) -> Path:
    """Where a card file goes: a take next to the PC's (board_REC_NNN.csv), a log in logs/. A
    different file already there under that name is kept (the new one gets _2, _3...)."""
    base = Path(name).name
    folder = takes.takes_dir()
    if name.upper().startswith("LOG/"):
        folder = folder / "logs"
    else:
        base = "board_" + base
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / base
    n = 2
    while path.exists() and path.read_bytes() != data:
        path = folder / f"{Path(base).stem}_{n}{Path(base).suffix}"
        n += 1
    return path


def _on_download(*_a) -> None:
    name = _picked_card()
    if not name:
        _note("List the card and pick a file first")
        return

    def run() -> str:
        data = S.link.read_card(name)
        if data is None:
            return f"✗ {name} is not on the card any more"
        path = _download_path(name, data)
        path.write_bytes(data)
        if path.suffix.lower() == ".csv" and path.parent == takes.takes_dir():
            S.refresh_takes()
        return f"Downloaded {name} -> {path.relative_to(takes.TAKES_DIR.parent)}  ({len(data) / 1024:.0f} KB)"
    _job(f"download {name}", run)


def _on_play_card(*_a) -> None:
    name = _picked_card()
    if not name.upper().startswith("REC/"):
        _note("Pick a take (REC/...) on the card first")
        return
    _action("play:" + Path(name).stem)


# --------------------------------------------------------------------------- sequences
def _on_add(*_a) -> None:
    name = dpg.get_value("jt_take")
    if not name:
        _note("Pick a take in the Takes list first")
        return
    S.mix.append(name)
    dpg.set_value("bp_mix", " + ".join(S.mix))


def _on_clear(*_a) -> None:
    S.mix = []
    dpg.set_value("bp_mix", "")


def _save_sequence(m: tp.Motion) -> str:
    """Put m into the local sequences.ini; returns the file's name for the note."""
    path = _local_ini()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(tp.put_sequence(_read_local_ini(), tp.sequence_ini(m)), encoding="utf-8")
    S.seqs_dirty = True
    return path.name


def _on_process(*_a) -> None:
    names = list(S.mix) or ([dpg.get_value("jt_take")] if dpg.get_value("jt_take") else [])
    if not names:
        _note("Pick a take in the Takes list (or Add several) first")
        return
    cutoff, tol = float(dpg.get_value("bp_smooth")), float(dpg.get_value("bp_tol"))
    curve, name = dpg.get_value("bp_curve") or "pchip", (dpg.get_value("bp_name") or "").strip()

    def run() -> str:
        folder = takes.takes_dir()
        m = tp.process([folder / n for n in names], cutoff, tol, curve, True, 1000, name)
        ini = _save_sequence(m)
        js = folder / f"{m.name}.json"
        js.write_text(tp.motion_json(m, profiles.active.NAME), encoding="utf-8")
        keys = sum(len(k) for k in m.keys.values())
        poses = len(m.poses(tp.MIN_MOVE_MS)[0])
        out = (f"{m.name}: {m.duration_ms / 1000:.1f} s, {', '.join(f'J{j}' for j in m.joints)}; {keys} keys "
               f"({poses} poses, {m.step_count()} steps), within {m.max_err:.2f} deg of the take(s). "
               f"Saved [sequence.{m.name}] in {ini} and {js.name}.")
        if m.limited:
            out += f"  Note: {m.limited}."
        return out
    _job("process", run)


def _import_json(path: str) -> None:
    def run() -> str:
        p = Path(path)
        m = tp.motion_from_json(p.read_text(encoding="utf-8"))
        if not m.name or m.name == "take":
            m.name = tp.seq_name(p.stem)
        ini = _save_sequence(m)
        return (f"Imported {p.name}: [sequence.{m.name}] {m.duration_ms / 1000:.1f} s, "
                f"{m.step_count()} steps, into {ini}. Upload it to play it on the board.")
    _job("import", run)


def _on_upload(*_a) -> None:
    if _torque_on():
        _note("Torque off first: the board won't write its card while a joint holds")
        return
    text = _read_local_ini()
    if not text.strip():
        _note("No sequences yet: Process a take or Import JSON first")
        return

    data = text.encode("utf-8")
    if len(data) > tp.MAX_INI_BYTES:
        _note(f"sequences.ini is {len(data) / 1024:.0f} KB; the board takes {tp.MAX_INI_BYTES // 1024} KB. "
              f"Remove sequences from {_local_ini()} or raise their tolerance")
        return

    def run() -> str:
        S.link.write_card("sequences.ini", data)
        n = len(_SEQ_HEAD.findall(text))
        return f"Uploaded sequences.ini ({n} sequences, {len(data) / 1024:.1f} KB). Torque on, then Play sequence."
    _job("upload sequences.ini", run)


def _on_play_seq(*_a) -> None:
    name = dpg.get_value("bp_seq")
    if not name:
        _note("Process or import a sequence first")
        return
    _action("seq:" + name)


# --------------------------------------------------------------------------- refresh
def _poll() -> None:
    try:
        st = S.link.board_takes()
        S.ok = st is not None
        S.st = st
    except ProtocolError:
        pass                         # a missed reply: ask again next time
    finally:
        S.polling = False


def status_text(st, busy: str = "") -> str:
    """The Board row's status: recorder, player, logger, then the player's last word (why a play
    didn't start, what it left out, how it ended; CanBench 0.7.3+)."""
    return (st.summary() + (f"   ·   {st.play_msg}" if st.play_msg else "")
            + (f"   [{busy}...]" if busy else ""))


def _auto_list(st) -> None:
    """List the card once on connecting and whenever the board writes a take or a log, so the Card
    list isn't empty until List is pressed. Only with torque off (the board refuses a card scan
    while a joint holds); a missed one waits for the next new file or a List."""
    files = (st.rec_file, st.log_file)
    if files == S.files_seen or S.busy or _torque_on():
        return
    S.files_seen = files
    _on_list()


def update(connected: bool) -> None:
    """From joints_page.update() (~12 times a second)."""
    if S.link is None:
        return
    if S.msg_new:
        S.msg_new = False
        dpg.set_value("bp_msg", S.msg)
    if not connected:
        if S.ok is not None:
            S.ok, S.st, S.files_seen = None, None, None
            dpg.configure_item("bp_group", show=False)
        return
    now = time.time()
    if S.ok is not False and not S.polling and now >= S.next_poll:
        S.polling = True
        S.next_poll = now + POLL_S
        threading.Thread(target=_poll, daemon=True).start()
    if bool(S.ok) != dpg.is_item_shown("bp_group"):
        dpg.configure_item("bp_group", show=bool(S.ok))
        S.seqs_dirty = True                       # another robot: its own takes folder
    if not S.ok:
        return
    if S.card_new:
        S.card_new = False
        labels = list(S.card)
        dpg.configure_item("bp_card", items=labels)
        if dpg.get_value("bp_card") not in labels:
            dpg.set_value("bp_card", labels[0] if labels else "")
    if S.seqs_dirty:
        S.seqs_dirty = False
        names = _SEQ_HEAD.findall(_read_local_ini())
        if names != S.seqs:
            S.seqs = names
            dpg.configure_item("bp_seq", items=names)
            if names and dpg.get_value("bp_seq") not in names:
                dpg.set_value("bp_seq", names[-1])
    st = S.st
    if st is None:
        return
    _auto_list(st)
    dpg.set_value("bp_status", status_text(st, S.busy))
    dpg.configure_item("bp_rec", label="Stop recording" if st.rec_state == 1 else "Record")
    dpg.configure_item("bp_log", label="Stop log" if st.log_state == 1 else "Log")
