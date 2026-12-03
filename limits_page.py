"""The Limits tab: coupled joint limits (CanBench 0.6.0+, jointlimits.ini on the robot's SD card).

One joint's range depends on another's: "elbow by shoulder" says the elbow's min and max at each
shoulder angle. The robot checks the table every control tick: moving the lead (the shoulder)
folds the follower (the elbow) out of its way, and the follower stops at the edge (envelope.py,
CanBench src/JointLimits.cpp).

The table is learned from a recording, not typed:
  1. Record (torque off): move the arm slowly through every safe pose, taking the follower out to
     its edge at each lead angle. Uses the Joints tab's take recorder; the take is saved as usual.
  2. Learn: tick the takes to use. envelope.learn() slices the lead's range, takes the follower's
     highest and lowest angle in each slice, pulls them in by the margin and keeps the points the
     edge needs. The map shows the recorded poses, the learned band and where the arm is now.
  3. Check the text (it can be edited), then Send to robot: the robot writes jointlimits.ini and
     loads it at once. Read from robot shows what it has; Remove limits sends an empty file.

The file can hold up to four tables; Learn replaces the table for the chosen pair, or adds one.
Callbacks read the inputs on the render thread; the robot and file work runs on a short-lived
thread and hands its results back to update() (S.pending_*), which touches the widgets.
"""
from __future__ import annotations

import threading
import time
from collections.abc import Callable

import dearpygui.dearpygui as dpg

import envelope
import takes
from joint_link import JointLink
from protocol import ProtocolError

REFRESH_S = 0.1
MAX_DOTS = 4000


class _S:
    link: JointLink | None = None
    recorder: Callable[[], takes.TakeRecorder | None] = staticmethod(lambda: None)
    msg = ""
    msg_new = False
    status = ""                      # what the robot says about its jointlimits.ini
    status_due = 0.0                 # ask again at this time (0 = now)
    takes_shown: list[str] = []
    takes_dirty = True
    pick_after = ""                  # a take just recorded: ticked when the list refreshes
    samples: list[tuple[float, float]] = []   # the (lead, follower) poses learned from
    pending_text: str | None = None  # new file text for the box (from a thread)
    redraw = False
    joints_shown = ""                # joint labels the pair combos were built for
    next_refresh = 0.0
    saving = False


S = _S()


def init(link: JointLink, recorder: Callable[[], takes.TakeRecorder | None]) -> None:
    S.link = link
    S.recorder = recorder


def _note(msg: str) -> None:
    S.msg = msg
    S.msg_new = True


def _bg(fn: Callable[[], str | None]) -> None:
    def run() -> None:
        try:
            out = fn()
            if out:
                _note(out)
        except (ProtocolError, takes.TakeError, OSError, ValueError) as e:
            _note(f"✗ {e}")
    threading.Thread(target=run, daemon=True).start()


# -- the pair --------------------------------------------------------------------- #
def _joint_items() -> list[str]:
    snap = S.link.snapshot() if S.link else {"joints": []}
    return [f"J{j['n']} {j['name']}" if j.get("name") else f"J{j['n']}" for j in snap.get("joints", [])]


def _picked(tag: str) -> int:
    v = dpg.get_value(tag) or ""
    return int(v[1]) if len(v) > 1 and v[1].isdigit() else 0


def _names() -> dict[int, str]:
    snap = S.link.snapshot() if S.link else {"joints": []}
    return {j["n"]: j.get("name", "") for j in snap.get("joints", [])}


# -- build ------------------------------------------------------------------------- #
def build() -> None:
    dpg.add_text("Coupled joint limits: one joint's range depends on another's (jointlimits.ini on the "
                 "robot). Moving the lead folds the follower out of its way; the follower stops at the edge.",
                 wrap=1000)
    dpg.add_text("", tag="lm_status", color=(150, 200, 255))
    with dpg.group(horizontal=True):
        dpg.add_text("Lead")
        dpg.add_combo([], tag="lm_lead", width=150, callback=lambda: setattr(S, "redraw", True))
        dpg.add_text("  Follower")
        dpg.add_combo([], tag="lm_follow", width=150, callback=lambda: setattr(S, "redraw", True))
        dpg.add_text("  Margin (deg)")
        dpg.add_input_float(tag="lm_margin", default_value=5.0, width=90, step=0.5, format="%.1f")
        dpg.add_text("  Slice (deg)")
        dpg.add_input_float(tag="lm_slice", default_value=5.0, width=90, step=1.0, format="%.1f")
    with dpg.group(horizontal=True):
        dpg.add_text("1. Record, torque off:")
        dpg.add_button(label="Record", callback=lambda: _bg(_record_start))
        dpg.add_button(label="Stop", callback=_on_record_stop)
        dpg.add_text("move the arm slowly through every safe pose, the follower out to its edge at each "
                     "lead angle", color=(150, 150, 150))
    dpg.add_text("2. Learn from these takes (newest first):")
    with dpg.group(horizontal=True):
        dpg.add_child_window(tag="lm_takes", width=330, height=110)
        with dpg.group():
            dpg.add_button(label="Learn", width=120, callback=_on_learn)
            dpg.add_button(label="Refresh list", width=120, callback=lambda: setattr(S, "takes_dirty", True))
            dpg.add_button(label="Folder", width=120, callback=lambda: takes.open_folder(takes.takes_dir()))
    dpg.add_text("", tag="lm_msg", color=(230, 200, 120), wrap=1000)
    with dpg.group(horizontal=True):
        with dpg.plot(label="Map: follower by lead", height=360, width=640, tag="lm_plot"):
            dpg.add_plot_legend()
            dpg.add_plot_axis(dpg.mvXAxis, label="lead (deg)", tag="lm_x")
            with dpg.plot_axis(dpg.mvYAxis, label="follower (deg)", tag="lm_y"):
                dpg.add_scatter_series([], [], label="recorded", tag="lm_dots")
                dpg.add_line_series([], [], label="max", tag="lm_hi")
                dpg.add_line_series([], [], label="min", tag="lm_lo")
                dpg.add_scatter_series([], [], label="now", tag="lm_now")
        with dpg.group():
            dpg.add_text("3. jointlimits.ini (you can edit it):")
            dpg.add_input_text(tag="lm_text", multiline=True, width=-1, height=290, tab_input=False,
                               callback=lambda: setattr(S, "redraw", True))
            with dpg.group(horizontal=True):
                dpg.add_button(label="Send to robot", callback=_on_send)
                dpg.add_button(label="Read from robot", callback=lambda: _bg(_read))
                dpg.add_button(label="Remove limits", callback=lambda: _bg(_remove))


# -- actions (callbacks read the widgets; threads do the work) ------------------------ #
def _record_start() -> str:
    rec = S.recorder()
    if rec is None:
        return "No recorder (no robot connected)"
    return rec.start() + ": move the arm through its safe poses, then Stop"


def _on_record_stop(*_a) -> None:
    if S.saving:
        return
    S.saving = True

    def stop() -> str:
        try:
            rec = S.recorder()
            take = rec.stop() if rec else None
        finally:
            S.saving = False
        S.takes_dirty = True
        if take is None:
            return "Nothing recorded"
        S.pick_after = take.path.name if take.path else ""
        return f"Saved {S.pick_after} ({len(take.times)} poses): it's ticked; press Learn"
    _bg(stop)


def _ticked() -> list[str]:
    return [n for n in S.takes_shown if dpg.does_item_exist(f"lm_take_{n}") and dpg.get_value(f"lm_take_{n}")]


def _on_learn(*_a) -> None:
    lead, follow = _picked("lm_lead"), _picked("lm_follow")
    names, text = _ticked(), dpg.get_value("lm_text") or ""
    slice_deg, margin = max(0.5, dpg.get_value("lm_slice")), max(0.0, dpg.get_value("lm_margin"))
    joint_names = _names()
    _bg(lambda: learn_into(lead, follow, names, text, slice_deg, margin, joint_names))


def learn_into(lead: int, follow: int, names: list[str], text: str, slice_deg: float, margin: float,
               joint_names: dict[int, str], folder=None) -> str:
    """Learn follow-by-lead from the named takes into the file text (replacing that pair's table,
    or adding one). Sets S.pending_text / S.samples. Returns what happened."""
    if not lead or not follow or lead == follow:
        return "Pick a lead and a different follower first"
    if not names:
        return "Tick at least one take"
    folder = folder or takes.takes_dir()
    samples: list[tuple[float, float]] = []
    for name in names:
        take = takes.read_take(folder / name)
        if lead not in take.joints or follow not in take.joints:
            return f"{name} has no J{lead} or J{follow} column"
        a, b = take.joints.index(lead), take.joints.index(follow)
        samples += [(row[a], row[b]) for row in take.rows]
    table = envelope.learn(samples, slice_deg=slice_deg, margin=margin)
    cur = envelope.parse(text)
    tables = [t for t in cur.tables if (t.lead, t.follower) != (lead, follow)] if cur.ok else []
    if len(tables) >= envelope.MAX_TABLES:
        return f"The file already has {envelope.MAX_TABLES} other tables"
    tables.append(envelope.Table(lead, follow, table))
    tables.sort(key=lambda t: (t.lead, t.follower))
    stamp = time.strftime("%Y-%m-%d %H:%M")
    S.samples = samples
    S.pending_text = envelope.format_ini(
        tables, f"Learned {stamp} from {', '.join(names)} (margin {margin:.1f} deg, slices {slice_deg:.1f} deg)",
        joint_names)
    return (f"Learned J{follow} by J{lead} from {len(samples)} poses: {len(table)} points, lead "
            f"{table[0][0]:.1f} to {table[-1][0]:.1f} deg. Check the map, then Send to robot")


def _on_send(*_a) -> None:
    text = dpg.get_value("lm_text") or ""
    _bg(lambda: _send(text))


def _send(text: str) -> str:
    ls = envelope.parse(text)
    if not ls.ok:
        return f"Not sent: {ls.error}"
    st = S.link.write_limits(text)
    S.status_due = 0.0
    return f"Sent: the robot has {_status_text(st)}"


def _read() -> str:
    text = S.link.read_limits()
    S.status_due = 0.0
    if text is None:
        return "The robot has no jointlimits.ini (no coupled limits)"
    S.pending_text = text
    return f"Read jointlimits.ini from the robot ({len(text)} bytes)"


def _remove() -> str:
    st = S.link.write_limits("# jointlimits.ini - no coupled limits\n")
    S.status_due = 0.0
    S.pending_text = ""
    return f"Removed: the robot has {_status_text(st)}"


def _status_text(st: tuple[int, int, str] | None) -> str:
    if st is None:
        return "no coupled limits on this firmware (CanBench 0.6.0+)"
    n, blocked, status = st
    if blocked:
        return f"jointlimits.ini {status}: EVERY JOINT BLOCKED until it's fixed or removed"
    return "no coupled limits" if status == "none" else f"jointlimits.ini {status}, {n} table(s)"


# -- the map (render thread only) ------------------------------------------------------ #
def _redraw() -> None:
    lead, follow = _picked("lm_lead"), _picked("lm_follow")
    ls = envelope.parse(dpg.get_value("lm_text") or "")
    xs: list[float] = []
    ys_hi: list[float] = []
    ys_lo: list[float] = []
    if ls.ok:
        for t in ls.tables:
            if (t.lead, t.follower) == (lead, follow):
                xs = [p[0] for p in t.points]
                ys_lo = [p[1] for p in t.points]
                ys_hi = [p[2] for p in t.points]
    dpg.set_value("lm_hi", [xs, ys_hi])
    dpg.set_value("lm_lo", [list(xs), ys_lo])
    dots = S.samples[::max(1, len(S.samples) // MAX_DOTS)]
    dpg.set_value("lm_dots", [[a for a, _ in dots], [b for _, b in dots]])
    dpg.fit_axis_data("lm_x")
    dpg.fit_axis_data("lm_y")


def _refresh_takes() -> None:
    names = [p.name for p in takes.list_takes(takes.takes_dir())][:40]
    if names == S.takes_shown and not S.pick_after:
        return
    ticked = set(_ticked()) | ({S.pick_after} - {""})
    S.pick_after = ""
    S.takes_shown = names
    dpg.delete_item("lm_takes", children_only=True)
    for n in names:
        dpg.add_checkbox(label=n, tag=f"lm_take_{n}", parent="lm_takes", default_value=n in ticked)


def update() -> None:
    """Every frame from the render loop; refreshes ~10 times a second."""
    if S.link is None or not dpg.does_item_exist("lm_status"):
        return
    if S.msg_new:
        S.msg_new = False
        dpg.set_value("lm_msg", S.msg)
    if S.pending_text is not None:
        dpg.set_value("lm_text", S.pending_text)
        S.pending_text = None
        S.redraw = True
    if S.redraw:
        S.redraw = False
        _redraw()
    now = time.monotonic()
    if now < S.next_refresh:
        return
    S.next_refresh = now + REFRESH_S
    items = _joint_items()
    if "|".join(items) != S.joints_shown:
        S.joints_shown = "|".join(items)
        for tag, default in (("lm_lead", 1), ("lm_follow", 2)):
            cur = _picked(tag)
            dpg.configure_item(tag, items=items)
            pick = next((i for i in items if cur and i.split()[0] == f"J{cur}"), None)
            if pick is None and len(items) > default:
                pick = items[default]
            if pick:
                dpg.set_value(tag, pick)
        S.redraw = True
    if S.takes_dirty:
        S.takes_dirty = False
        _refresh_takes()
    # where the arm is now, on the map
    lead, follow = _picked("lm_lead"), _picked("lm_follow")
    by_n = {j["n"]: j for j in S.link.snapshot().get("joints", [])}
    if lead in by_n and follow in by_n:
        dpg.set_value("lm_now", [[float(by_n[lead]["pos"])], [float(by_n[follow]["pos"])]])
    # the robot's own status, every few seconds
    if now >= S.status_due and S.link.attached:
        S.status_due = now + 3.0

        def ask() -> None:
            try:
                S.status = "Robot: " + _status_text(S.link.limits_status())
            except ProtocolError as e:
                S.status = f"Robot: {e}"
        threading.Thread(target=ask, daemon=True).start()
    dpg.set_value("lm_status", S.status)
