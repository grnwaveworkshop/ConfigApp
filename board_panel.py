"""The Joints tab's "On the board" panel (CanBench 0.7.0+): takes, logs and sequences that live
on the robot's SD card, and the PC side that turns takes into sequences.

Shown only when the robot answers <KJR> (joint_link.JointLink.board_takes). Rows:
- Board: Record / Play last take / Log / Stop on the board itself (rec:toggle, play:last,
  log:toggle, stop) and its status (<KJR>, polled twice a second). A take is written to
  REC/REC_NNN.csv once every joint is off; a log to LOG/LOG_NNN.csv.
- Auto (CanBench 0.9.0+, <KJA>): alive motion run by the board itself, no PC needed once it
  starts: the style, Start AUTO / AUTO off (auto:on,N / auto:off), Size and Pace (arm.auto.amount
  and pace, set live: the board eases to them).
- Hold (CanBench 0.10.0+): the gravity hold (hold:on / hold:off): the joints with torque on and a slip
  torque (arm.hold.jNSlip) stay up, give way to a push and stay where they are put, to pose the arm by hand.
- Card: list the card (torque off: the board refuses a folder scan while a joint holds), download
  a take (takes/<robot>/board_REC_NNN.csv, next to the PC's own takes) or a log
  (takes/<robot>/logs/), or play a take on the board (play:REC_NNN).
- Sequence: the take to use, picked in this row (a take downloaded from the card is picked by
  itself; Add joins several in order), Smooth (low-pass Hz, 0 = off), Tolerance (deg the keys may
  stray from the take), Curve, Name -> Process (takeproc.process): writes the [sequence.NAME]
  into takes/<robot>/sequences.ini (up to the board's 4096 steps) and NAME.json for Motion
  Studio (at most its 200 poses, so it may be coarser). Import JSON brings an edited Motion Studio sequence back into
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
_MIX_NONE = "(Process uses the take shown)"
_SEQ_HEAD = re.compile(r"^\s*\[\s*sequence\.([^\]\s]+)\s*\]", re.I | re.M)


class _S:
    link: JointLink | None = None
    refresh_takes: Callable[[], None] = staticmethod(lambda: None)
    on_pick: Callable[[], None] = staticmethod(lambda: None)   # the Takes row's pick changed (joints_page)
    ok: bool | None = None          # None: not asked yet; False: this robot has no board takes
    st = None                       # models.BoardTakes, last polled
    next_poll = 0.0
    polling = False
    busy = ""                       # the card / file job running ("" = none)
    msg = ""
    msg_new = False
    card: dict[str, str] = {}       # combo label -> file name on the card
    card_new = False                # card listed on a thread: show it on the next update
    card_pick = ""                  # a card file to pick once listed (a take the board just wrote)
    takes_dirty = True              # re-read the local takes for the Sequence row's list
    take_pick = ""                  # a local take to pick on the next update (just downloaded)
    mix: list[str] = []             # local take files to process, in order
    seqs: list[str] = []            # [sequence.NAME]s in the local sequences.ini
    seqs_dirty = True
    files_seen: tuple[str, str] | None = None   # (last take, last log) the board wrote: list the card when they change
    auto_ok: bool | None = None     # None: not asked yet; False: firmware without AUTO (before 0.9.0)
    auto = None                     # models.BoardAuto, last polled
    auto_seeded = False             # Size and Pace read from the robot since connecting
    auto_want: dict[str, int] = {}  # settings to send (the sliders), sent one batch at a time
    auto_sending = False


S = _S()


def init(link: JointLink, refresh_takes: Callable[[], None],
         on_pick: Callable[[], None] | None = None) -> None:
    S.link = link
    S.refresh_takes = refresh_takes
    S.on_pick = on_pick or (lambda: None)
    S.takes_dirty = True


def mark_takes_dirty() -> None:
    """The takes folder changed (joints_page: a PC take saved, Refresh): list it again."""
    S.takes_dirty = True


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
        with dpg.group(horizontal=True, tag="bp_auto_row", show=False):
            dpg.add_text("Auto: ", color=(160, 160, 160))
            dpg.add_combo(AUTO_STYLES, tag="bp_auto_style", default_value=AUTO_STYLES[3], width=170,
                          callback=_on_auto_style)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("How Max moves in AUTO (droid-libs AliveMotion, Motion Studio's Alive styles):\n"
                             "Random move and pause: each joint on its own, a smooth move, a wait (Bob's AUTO).\n"
                             "Spring: random targets chased through a soft spring, never quite still.\n"
                             "Smooth noise: every joint drifts slowly.\n"
                             "Look around: glances (turn and nod on the head joints), the base follows slowly,\n"
                             "the body breathes. Changing it while AUTO runs fades one out and the other in.")
            dpg.add_button(label="Start AUTO", tag="bp_auto_btn", width=110, callback=_on_auto)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("The board moves the joints that have torque on and a role (arm.auto.jNRole)\n"
                             "around the pose they are in now, by itself: ConfigApp and Motion Studio can be\n"
                             "closed or in the background. AUTO off fades back to that pose and holds.\n"
                             "Stop, E-STOP, Disable, Home, Park or a play end it at once (the joints hold).")
            dpg.add_text("Size")
            dpg.add_slider_int(tag="bp_auto_amount", default_value=50, min_value=5, max_value=200, width=110,
                               format="%d %%", callback=lambda s, v: _auto_set("arm.auto.amount", v))
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("arm.auto.amount: 100 % = base 24, body 7, head 15 deg each way (cut to 20 %\n"
                             "of each joint's travel). Set live: the board eases to it. Save to keep it.")
            dpg.add_text("Pace")
            dpg.add_slider_int(tag="bp_auto_pace", default_value=100, min_value=30, max_value=250, width=110,
                               format="%d %%", callback=lambda s, v: _auto_set("arm.auto.pace", v))
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("arm.auto.pace: above 100 % moves and glances come more often. Speeds stay\n"
                             "under arm.auto.maxVel and maxAcc.")
            dpg.add_spacer(width=10)
            dpg.add_text("", tag="bp_auto_status", color=(150, 200, 255))
        with dpg.group(horizontal=True, tag="bp_hold_row", show=False):
            dpg.add_text("Hold: ", color=(160, 160, 160))
            dpg.add_button(label=HOLD_START, tag="bp_hold_btn", width=150, callback=_on_hold)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("The arm holds itself up while you push it to a pose, and it stays there. Torque on\n"
                             "first. Only joints with a slip torque give way (arm.hold.jNSlip on the Config tab,\n"
                             "N.m; 0 = stiff), no faster than arm.hold.maxVel; the others hold stiff.\n"
                             "A joint too heavy for its slip torque is refused; one that is close to it can sink\n"
                             "slowly: keep a hand on the arm. Held joints ignore the sliders, unless arm.hold.auto = 1:\n"
                             "then joints go into the hold by themselves after each move, sliders, Home and Play\n"
                             "move them, and ending it here (or Stop) keeps them stiff until the next move.\n"
                             "Then: Save pose as preset (Pad tab), or Record. Ending it holds the pose stiff.\n"
                             "Stop, Home, Park, a sweep, a play, AUTO, Torque on, E-STOP or a fault end it too.")
            dpg.add_spacer(width=10)
            dpg.add_text("", tag="bp_hold_status", color=(150, 200, 255))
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
            dpg.add_combo([], tag="bp_take", width=220)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("The take to make a sequence from (takes/<robot>, newest first). A take you\n"
                             "Download from the card is picked here by itself.")
            dpg.add_button(label="Add", callback=_on_add)
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text("Adds the take shown to the list to join. Several takes are joined in order\n"
                             "(1 s apart; a joint a take doesn't move holds). None added: Process uses the\n"
                             "take shown.")
            dpg.add_button(label="Clear", callback=_on_clear)
            dpg.add_text(_MIX_NONE, tag="bp_mix", color=(200, 200, 200))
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


# --------------------------------------------------------------------------- AUTO
AUTO_STYLES = ["1 Random move and pause", "2 Spring", "3 Smooth noise", "4 Look around"]


def _style_pick() -> int:
    v = dpg.get_value("bp_auto_style") or ""
    return int(v[0]) if v[:1].isdigit() else 1


def _on_auto(*_a) -> None:
    a = S.auto
    _action("auto:off" if a is not None and a.on and a.state != 3 else f"auto:on,{_style_pick()}")


def _on_auto_style(*_a) -> None:
    a = S.auto
    if a is not None and a.on and a.style != _style_pick():
        _action(f"auto:on,{_style_pick()}")       # running: switch (fade out, fade in)


def _auto_set(key: str, value: int) -> None:
    """A slider moved: send it (RAM), the latest value only, off the render thread."""
    S.auto_want[key] = int(value)
    if S.auto_sending or S.link is None:
        return
    S.auto_sending = True

    def run() -> None:
        try:
            while S.auto_want:
                k, v = S.auto_want.popitem()
                try:
                    S.link.set_param(k, v)
                except ProtocolError as e:
                    _note(f"✗ {k}: {e}")
        finally:
            S.auto_sending = False
    threading.Thread(target=run, daemon=True).start()


def _seed_auto() -> None:
    """Size, Pace and the style from the robot's settings, once per connection."""
    for tag, key in (("bp_auto_amount", "arm.auto.amount"), ("bp_auto_pace", "arm.auto.pace")):
        p = S.link.param(key)
        if p is not None:
            dpg.set_value(tag, p[0])
    p = S.link.param("arm.auto.style")
    if p is not None and 1 <= p[0] <= len(AUTO_STYLES):
        dpg.set_value("bp_auto_style", AUTO_STYLES[p[0] - 1])
    S.auto_seeded = True


def auto_status_text(a) -> str:
    """The Auto row's status, then its last word (how it ended, a switch); not "started: ..." while
    it runs (the summary says the same)."""
    say = a.msg if a.msg and not (a.on and a.msg.startswith("started")) else ""
    return a.summary() + (f"   ·   {say}" if say else "")


# --------------------------------------------------------------------------- gravity hold
HOLD_START, HOLD_END = "Start gravity hold", "End gravity hold"


def _on_hold(*_a) -> None:
    _action("hold:off" if S.link.held_mask else "hold:on")      # refused: the robot says why


def hold_status_text(snap: dict) -> str:
    """The Hold row's status, from JointLink.snapshot()."""
    def names(js: list[dict]) -> str:
        return ", ".join(f"J{j['n']}" for j in js)
    on = [j for j in snap["joints"] if j["enabled"]]
    held = [j for j in on if j["held"]]
    if not held:
        return ("off" + (": back by itself after the next move" if snap["autoHold"] else "")) if on else \
            "off (torque on first)"
    stiff = [j for j in on if not j["held"]]
    return f"ON: push {names(held)} to a pose" + (f"; {names(stiff)} stiff" if stiff else "")


# --------------------------------------------------------------------------- card
def _on_list(*_a, pick: str = "") -> None:
    if _torque_on():
        _note("Torque off first: the board won't scan its card while a joint holds")
        return

    def run() -> str:
        files = S.link.card_files()
        found = [(n, size) for n, size in files if n.upper().startswith(("REC/", "LOG/"))]
        found.sort(reverse=True)                      # newest takes first, then the logs
        S.card = {f"{n}  ({size / 1024:.0f} KB)": n for n, size in found}
        S.card_pick = pick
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
            S.take_pick = path.name                    # picked in the Sequence row and the Takes row
            S.takes_dirty = True
            S.refresh_takes()
            return (f"Downloaded {name} -> {path.relative_to(takes.TAKES_DIR.parent)}  ({len(data) / 1024:.0f} KB). "
                    f"Picked for Process.")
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
    name = dpg.get_value("bp_take")
    if not name:
        _note("No take to add: record one, or Download one from the card")
        return
    S.mix.append(name)
    dpg.set_value("bp_mix", " + ".join(S.mix))


def _on_clear(*_a) -> None:
    S.mix = []
    dpg.set_value("bp_mix", _MIX_NONE)


def _save_sequence(m: tp.Motion) -> str:
    """Put m into the local sequences.ini; returns the file's name for the note."""
    path = _local_ini()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(tp.put_sequence(_read_local_ini(), tp.sequence_ini(m)), encoding="utf-8")
    S.seqs_dirty = True
    return path.name


def _on_process(*_a) -> None:
    names = list(S.mix) or ([dpg.get_value("bp_take")] if dpg.get_value("bp_take") else [])
    if not names:
        _note("No take to process: record one, or Download one from the card")
        return
    cutoff, tol = float(dpg.get_value("bp_smooth")), float(dpg.get_value("bp_tol"))
    curve, name = dpg.get_value("bp_curve") or "pchip", (dpg.get_value("bp_name") or "").strip()

    def run() -> str:
        folder = takes.takes_dir()
        paths = [folder / n for n in names]
        # The board takes up to 4096 steps; the editors 200 poses: Motion Studio's copy may be coarser
        m = tp.process(paths, cutoff, tol, curve, True, 1000, name, max_keys=tp.MAX_STEPS)
        ini = _save_sequence(m)
        poses = len(m.poses(tp.MIN_MOVE_MS)[0])
        mj = m if poses <= tp.MAX_POSES else tp.process(paths, cutoff, tol, curve, True, 1000, name)
        js = folder / f"{m.name}.json"
        js.write_text(tp.motion_json(mj, profiles.active.NAME), encoding="utf-8")
        keys = sum(len(k) for k in m.keys.values())
        out = (f"{m.name}: {m.duration_ms / 1000:.1f} s, {', '.join(f'J{j}' for j in m.joints)}; {keys} keys "
               f"({poses} poses, {m.step_count()} steps), within {m.max_err:.2f} deg of the take(s). "
               f"Saved [sequence.{m.name}] in {ini}")
        if m.limited:
            out += f" (note: {m.limited})"
        if mj is m:
            out += f" and {js.name}."
        else:
            out += (f". {js.name} for Motion Studio has its {tp.MAX_POSES} poses at most, so it is coarser: "
                    f"within {mj.max_err:.2f} deg. Upload uses the full one; Import JSON would replace it.")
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
def _show_takes() -> None:
    """The Sequence row's take list (newest first). A take just downloaded is picked there and in
    the Takes row; otherwise the pick stays, or the newest when it's gone."""
    names = [p.name for p in takes.list_takes(takes.takes_dir())]
    dpg.configure_item("bp_take", items=names)
    pick, S.take_pick = S.take_pick, ""
    if pick in names:
        dpg.set_value("bp_take", pick)
        if dpg.does_item_exist("jt_take") and dpg.get_value("jt_take") != pick:
            dpg.set_value("jt_take", pick)
            S.on_pick()
    elif dpg.get_value("bp_take") not in names:
        dpg.set_value("bp_take", names[0] if names else "")


def _poll() -> None:
    try:
        st = S.link.board_takes()
        S.ok = st is not None
        S.st = st
        if st is not None and S.auto_ok is not False:
            a = S.link.board_auto()
            S.auto_ok = a is not None
            S.auto = a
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
    new_take = st.rec_file if S.files_seen is None or st.rec_file != S.files_seen[0] else ""
    S.files_seen = files
    _on_list(pick=new_take)                       # a take the board just wrote: picked in the Card list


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
            S.auto_ok, S.auto, S.auto_seeded = None, None, False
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
        want = next((lab for lab, n in S.card.items() if S.card_pick and n == S.card_pick), "")
        S.card_pick = ""
        if want:
            dpg.set_value("bp_card", want)
        elif dpg.get_value("bp_card") not in labels:
            dpg.set_value("bp_card", labels[0] if labels else "")
    if S.takes_dirty:
        S.takes_dirty = False
        _show_takes()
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
    if bool(S.auto_ok) != dpg.is_item_shown("bp_auto_row"):
        dpg.configure_item("bp_auto_row", show=bool(S.auto_ok))
    a = S.auto
    if S.auto_ok and a is not None:
        if not S.auto_seeded:
            _seed_auto()
        dpg.set_value("bp_auto_status", auto_status_text(a))
        dpg.configure_item("bp_auto_btn", label="AUTO off" if a.on and a.state != 3 else "Start AUTO")
    can_hold = S.link.can_hold
    if can_hold != dpg.is_item_shown("bp_hold_row"):
        dpg.configure_item("bp_hold_row", show=can_hold)
    if can_hold:
        dpg.set_value("bp_hold_status", hold_status_text(S.link.snapshot()))
        dpg.configure_item("bp_hold_btn", label=HOLD_END if S.link.held_mask else HOLD_START)
    dpg.configure_item("bp_rec", label="Stop recording" if st.rec_state == 1 else "Record")
    dpg.configure_item("bp_log", label="Stop log" if st.log_state == 1 else "Log")
