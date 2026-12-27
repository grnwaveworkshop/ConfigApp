"""The Joints tab: drive each joint from a slider, switch torque on and off, sweep, zero it.

Shown only when the connected robot answers <KJ> (joint_link.JointLink.attach): CanBench (six CAN
joints) and RX-80B 2.10.0+ (Bob: head, rings, visor, lifter, hero arm). Everything goes through
the JointLink the app owns, which the web bridge (webbridge.py) shares - so the sliders here and
the configurator in a browser drive the same robot, and both show the same state.

The robot's profile says what its joints have (profiles/base.py JOINT_*): which setting each Speed
slider sets, whether there is a CAN id column (CanBench), a torque / temperature column, a Set zero
button, and any extra buttons (CanBench: Scan buses; RX-80B: Calibrate).

Rows: label | state | Torque | Sweep | target slider (the joint's endpoints) | speed slider |
[CAN id + Set] | measured angle | [torque and temperature] | Go to Home / 0 | [Set zero]. Above the
table, in red: each joint's note (why it is off or faulted), joints with the same note on one line.
- The speed slider sets the joint's speed setting (RAM, sent once the slider rests for 0.3 s);
  Save to SD keeps it, like Set zero.
- In CanBench's gravity hold (0.10.0+, the Board rows' Hold) a joint reads "hold", its slider follows it
  as it is pushed, and Home / 0 wait until the hold ends. With arm.hold.auto = 1 (0.12.0+) the slider, Home
  and 0 move it: it leaves the hold for the move and goes back into it.
- Go to Home / 0 sends one enabled joint to its home or to 0 deg (inside its endpoints): a target
  like the slider's, so the robot's speed and acceleration limits shape the move. Set zero makes
  the angle now 0 deg and doesn't move anything.
- A slider sends targets only to an enabled joint (the robot ignores the rest), at most 25 a
  second (JointLink coalesces). While a joint is off its slider follows the real joint, so
  switching torque on never starts with a jump (the robot also starts from where it is).
- Torque on / off, the buttons and Set zero run on a short-lived thread: a robot that doesn't answer
  must not freeze the window.
- Takes (takes.py): Record keeps every joint's angle until Stop (torque off: move the arm by
  hand), saved as takes/<robot>/REC_NNN.csv in Orchestron's take format. Play moves the joints with
  torque on to the take's first pose, then plays it; Speed plays it slower.
- On the board (board_panel.py, CanBench 0.7.0+): the board's own recorder, player and logger,
  its card's takes and logs, and takes made into sequences (smoothed, simplified, joined) that
  the board's Sequencer plays.
"""
from __future__ import annotations

import threading
import time
from collections.abc import Callable

import dearpygui.dearpygui as dpg

import board_panel
import profiles
import takes
from joint_link import JointLink
from protocol import ProtocolError

STATE_COLORS = {
    0: (130, 130, 130), 1: (230, 170, 80), 2: (150, 200, 255),
    3: (120, 220, 120), 4: (240, 90, 90), 5: (240, 90, 90),
}
HELD_COLOR = (200, 170, 255)       # a joint in CanBench's gravity hold
REFRESH_S = 0.08


class _S:
    link: JointLink | None = None
    shape = ""                      # joint labels + endpoints the rows were built for
    msg = ""
    msg_new = False
    next_refresh = 0.0
    speed_pending: dict[int, tuple[int, float]] = {}   # joint -> (value, time of the last drag)
    speed_keys: dict[int, str] = {}                     # joint -> the setting its Speed slider sets
    id_seen: dict[int, int] = {}       # joint -> the canId last shown, so a typed id isn't overwritten
    sweep_pick: set[int] = set()       # joints ticked in the Sweep column (kept when the rows rebuild)
    limits: dict[int, tuple[float, float]] = {}   # joint -> (min, max) its slider was built with
    bridge_text: Callable[[], str] = staticmethod(lambda: "")
    recorder: takes.TakeRecorder | None = None
    player: takes.TakePlayer | None = None
    takes_shown: list[str] = []        # file names in the take list, newest first
    takes_dirty = True                 # re-read the takes folder on the next refresh
    take_info = ""                     # the picked take: length, frames, fastest joint
    saving = False                     # a take is being written (one save at a time)


S = _S()


def _cfg(name: str):
    """A Joints-tab setting of the connected robot's profile (profiles/base.py has the defaults)."""
    return getattr(profiles.active, name, getattr(profiles.base, name))


def init(link: JointLink, bridge_text: Callable[[], str] | None = None) -> None:
    S.link = link
    S.recorder = takes.TakeRecorder(link)
    S.player = takes.TakePlayer(link)
    board_panel.init(link, _mark_takes_dirty, _on_take_pick)
    if bridge_text:
        S.bridge_text = bridge_text


def _note(msg: str) -> None:
    S.msg = msg
    S.msg_new = True


def _bg(fn: Callable[[], str | None]) -> None:
    """Run a robot command off the render thread; its return value (or error) becomes the note."""
    def run() -> None:
        try:
            out = fn()
            if out:
                _note(out)
        except ProtocolError as e:
            _note(f"✗ {e}")
    threading.Thread(target=run, daemon=True).start()


def _estop() -> str:
    if S.player:
        S.player.stop()
    said = S.link.estop()
    if S.link.enabled_mask:         # CanBench 0.9.2+: torque stays on (it says: holding, or lowering)
        return f"E-STOP: {said or 'torque is still on'}"
    return "E-STOP: every joint off" + (f" - {said}" if said else "")


def build() -> None:
    """The tab's contents (inside a dpg.tab)."""
    with dpg.group(horizontal=True):
        dpg.add_button(label="Enable all", callback=lambda: _bg(lambda: S.link.enable()))
        dpg.add_button(label="Disable all", callback=lambda: _bg(lambda: (S.link.disable(), "torque off")[1]))
        dpg.add_button(label="E-STOP", tag="jt_estop", width=110, callback=lambda: _bg(_estop))
        with dpg.tooltip(dpg.last_item()):
            dpg.add_text(_cfg("ESTOP_HELP"))
        dpg.add_button(label="Clear faults", callback=lambda: _bg(lambda: S.link.action("clear")[1]))
        dpg.add_button(label="Home", callback=lambda: _bg(lambda: S.link.action("home")[1]))
        dpg.add_button(label="Start sweep", tag="jt_sweep_start", callback=_on_sweep_start)
        with dpg.tooltip(dpg.last_item()):
            dpg.add_text("The joints ticked in the Sweep column run back and forth between their min and max,\n"
                         "each at its own speed (the Speed sliders). They need Torque on first.\n"
                         "Ends on Stop sweep, Disable, E-STOP or any fault. Moving a joint's slider takes\n"
                         "just that joint out of the sweep.")
        dpg.add_button(label="Stop sweep", callback=lambda: _bg(lambda: S.link.sweep(False)[1]))
        dpg.add_button(label="Save to SD", callback=lambda: _bg(lambda: "Saved to SD (config.ini)" if S.link.save()
                                                               else "✗ Save failed (SD card?)"))
        with dpg.tooltip(dpg.last_item()):
            dpg.add_text("Keep speeds, zeros and every other setting over a reboot")
        dpg.add_group(tag="jt_extra", horizontal=True)        # the robot's own buttons (profile JOINT_BUTTONS)
        dpg.add_spacer(width=20)
        dpg.add_text("", tag="jt_mode")
    with dpg.theme() as stop_theme:
        with dpg.theme_component(dpg.mvButton):
            dpg.add_theme_color(dpg.mvThemeCol_Button, (170, 35, 35))
            dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (205, 50, 50))
            dpg.add_theme_color(dpg.mvThemeCol_ButtonActive, (230, 60, 60))
    dpg.bind_item_theme("jt_estop", stop_theme)
    with dpg.group(horizontal=True):
        dpg.add_text("PC takes:", color=(160, 160, 160))
        dpg.add_button(label="Record", tag="jt_rec", callback=lambda: _bg(_record_start))
        with dpg.tooltip(dpg.last_item()):
            dpg.add_text("Keeps every joint's angle until Stop. With torque off, move the arm by hand\n"
                         "(hold it up: nothing carries its weight). Saved as takes/<robot>/REC_NNN.csv.")
        dpg.add_button(label="Stop", tag="jt_rec_stop", callback=_on_record_stop)
        dpg.add_spacer(width=14)
        dpg.add_combo([], tag="jt_take", width=140, callback=_on_take_pick)
        dpg.add_button(label="Refresh", callback=_mark_takes_dirty)
        dpg.add_text("Speed")
        dpg.add_slider_float(tag="jt_play_speed", min_value=0.25, max_value=1.0, default_value=1.0,
                             width=100, format="%.2fx", clamped=True)
        dpg.add_button(label="Play", tag="jt_play", callback=lambda: _bg(_play))
        with dpg.tooltip(dpg.last_item()):
            dpg.add_text("The joints with torque on move to the take's first pose (slowly), then follow it.\n"
                         "Joints with torque off are left alone. Each joint keeps its own speed limit.\n"
                         "Stop playing, Disable or E-STOP end it.")
        dpg.add_button(label="Stop playing", callback=lambda: S.player and S.player.stop())
        dpg.add_button(label="Folder", callback=lambda: takes.open_folder(takes.takes_dir()))
    dpg.add_text("", tag="jt_take_status", color=(150, 200, 255), wrap=1000)
    board_panel.build()
    dpg.add_text("", tag="jt_bridge", color=(150, 150, 150))
    dpg.add_text("", tag="jt_msg", color=(230, 200, 120), wrap=1000)
    dpg.add_text("", tag="jt_notes", color=(240, 110, 100), wrap=1000)   # why joints are off or faulted
    dpg.add_separator()
    dpg.add_group(tag="jt_rows")
    dpg.add_spacer(height=8)
    dpg.add_text("", tag="jt_help", wrap=1000, color=(150, 150, 150))


def _build_extra_buttons() -> None:
    dpg.delete_item("jt_extra", children_only=True)
    for label, command, tip in _cfg("JOINT_BUTTONS"):
        dpg.add_button(label=label, parent="jt_extra",
                       callback=lambda s, a, u: _bg(lambda: S.link.action(u)[1]), user_data=command)
        if tip:
            with dpg.tooltip(dpg.last_item()):
                dpg.add_text(tip)


def _build_rows(joints: list[dict]) -> None:
    dpg.delete_item("jt_rows", children_only=True)
    _build_extra_buttons()
    dpg.set_value("jt_help", _cfg("JOINT_HELP"))
    speed_keys = _cfg("JOINT_SPEED_KEYS")
    id_keys = _cfg("JOINT_ID_KEYS")
    has_torque, has_zero = _cfg("JOINT_TORQUE"), _cfg("JOINT_ZERO")
    S.speed_keys = {}
    cols = [("Joint", 145), ("State", 75), ("Torque", 55), ("Sweep", 50), ("Target", 240), ("Speed", 170)]
    if id_keys:
        cols.append(("CAN id", 100))
    cols.append(("Now", 70))
    if has_torque:
        cols.append(("N.m / C", 100))
    cols.append(("Go to", 95))
    if has_zero:
        cols.append(("", 75))
    with dpg.table(parent="jt_rows", header_row=True, policy=dpg.mvTable_SizingFixedFit,
                   row_background=True, borders_innerH=True):
        for label, w in cols:
            dpg.add_table_column(label=label, init_width_or_weight=w, width_fixed=True)
        for j in joints:
            n = j["n"]
            with dpg.table_row():
                if j.get("name"):               # named (CanBench joint.jN.name): the name, then the label
                    with dpg.group():
                        dpg.add_text(j["name"])
                        dpg.add_text(j["label"], color=(150, 150, 150))
                else:
                    dpg.add_text(j["label"])
                dpg.add_text(j["stateName"], tag=f"jt_state_{n}")
                dpg.add_checkbox(tag=f"jt_on_{n}", callback=_on_torque, user_data=n)
                dpg.add_checkbox(tag=f"jt_sw_{n}", default_value=n in S.sweep_pick,
                                 callback=_on_sweep_pick, user_data=n)
                lo, hi = float(j["min"]), float(j["max"])
                if hi <= lo:
                    hi = lo + 0.1
                dpg.add_slider_float(tag=f"jt_slider_{n}", min_value=lo, max_value=hi,
                                     default_value=min(hi, max(lo, float(j["pos"]))), width=230,
                                     format="%.1f", callback=_on_slider, user_data=n, clamped=True)
                S.limits[n] = (lo, hi)
                key = speed_keys.get(n)
                sp = S.link.param(key) if S.link and key else None
                if sp is None:
                    dpg.add_text("-")
                else:
                    S.speed_keys[n] = key
                    dpg.add_slider_int(tag=f"jt_speed_{n}", min_value=max(1, sp[1]), max_value=sp[2],
                                       default_value=sp[0], width=160, clamped=True,
                                       callback=_on_speed, user_data=n)
                    with dpg.tooltip(dpg.last_item()):
                        dpg.add_text(key)
                if id_keys:
                    cid = S.link.param(id_keys[n]) if S.link and n in id_keys else None
                    with dpg.group(horizontal=True):
                        dpg.add_input_int(tag=f"jt_id_{n}", default_value=cid[0] if cid else 0, width=45, step=0,
                                          min_value=1, max_value=126, min_clamped=True, max_clamped=True)
                        dpg.add_button(label="Set", tag=f"jt_setid_{n}", user_data=n, callback=_on_set_id)
                    with dpg.tooltip(f"jt_setid_{n}"):
                        dpg.add_text("Give this joint's motor the CAN id in the box (RobStride, every joint's torque off).\n"
                                     "The motor keeps it; Save to SD so CanBench does too.\n"
                                     "Only one factory-new (id 127) motor on a bus at a time.")
                dpg.add_text("-", tag=f"jt_pos_{n}")
                if has_torque:
                    dpg.add_text("-", tag=f"jt_tq_{n}")
                with dpg.group(horizontal=True):
                    dpg.add_button(label="Home", tag=f"jt_gohome_{n}", user_data=n,
                                   callback=lambda s, a, u: _go_to(u, "home"))
                    with dpg.tooltip(dpg.last_item()):
                        dpg.add_text(_home_tip(j), tag=f"jt_gohome_tip_{n}")
                    dpg.add_button(label="0", tag=f"jt_gozero_{n}", user_data=n, width=26,
                                   callback=lambda s, a, u: _go_to(u, "zero"))
                    with dpg.tooltip(dpg.last_item()):
                        dpg.add_text("Move this joint to 0 deg (inside its endpoints) at its own speed and\n"
                                     "acceleration limits. Torque on first.")
                if has_zero:
                    dpg.add_button(label="Set zero", tag=f"jt_zero_{n}", user_data=n,
                                   callback=lambda s, a, u: _bg(lambda: f"J{u} zero = {S.link.zero(u):.1f} deg "
                                                                        "(motor); Save to SD to keep it"))
                    with dpg.tooltip(dpg.last_item()):
                        dpg.add_text("This joint's angle now becomes 0 deg (it doesn't move).\n"
                                     "Save to SD to keep it.")


def _on_torque(sender, app_data, user_data) -> None:
    n = int(user_data)
    if app_data:
        _bg(lambda: S.link.enable(1 << (n - 1)))
    else:
        _bg(lambda: (S.link.disable(1 << (n - 1)), f"J{n} torque off")[1])


def _on_speed(sender, app_data, user_data) -> None:
    S.speed_pending[int(user_data)] = (int(app_data), time.time())


def _send_speeds() -> None:
    """Speed sliders that have rested 0.3 s: send them (one <KS> each, off the render thread)."""
    now = time.time()
    for n, (v, t) in list(S.speed_pending.items()):
        if now - t < 0.3:
            continue
        del S.speed_pending[n]
        key = S.speed_keys.get(n)
        if key:
            _bg(lambda n=n, v=v, key=key: f"J{n} speed {S.link.set_param(key, v)} ({key}; Save to SD to keep it)")


def _on_sweep_pick(sender, app_data, user_data) -> None:
    (S.sweep_pick.add if app_data else S.sweep_pick.discard)(int(user_data))


def _on_sweep_start(sender=None, app_data=None, user_data=None) -> None:
    """Sweep the ticked joints. Refuses (and says which) if a ticked joint has torque off, so
    nothing starts half-way: the robot itself also only sweeps enabled joints."""
    if S.link is None:
        return
    picked = sorted(S.sweep_pick)
    if not picked:
        _note("Tick Sweep on the joints to sweep, then Start sweep")
        return
    enabled = {j["n"] for j in S.link.snapshot()["joints"] if j["enabled"]}
    off = [n for n in picked if n not in enabled]
    if off:
        _note("Torque is off on " + ", ".join(f"J{n}" for n in off) + ": tick Torque first (or untick Sweep)")
        return
    mask = sum(1 << (n - 1) for n in picked)
    _bg(lambda: S.link.sweep(True, mask)[1])


def _on_set_id(sender, app_data, user_data) -> None:
    n = int(user_data)
    new = int(dpg.get_value(f"jt_id_{n}"))
    key = _cfg("JOINT_ID_KEYS").get(n)

    def run() -> str:
        ok, msg = S.link.action(f"setid:{n},{new}")
        if ok and key:
            S.link.read_param(key)     # the robot changed it: refresh the cache
        return msg if ok else f"✗ {msg}"
    _bg(run)


def _send_target(n: int, target: float) -> float:
    """One joint's target, kept inside the endpoints its slider was built with; the others are left
    alone. Returns the target sent."""
    snap_count = S.link.snapshot()["count"] if S.link else 0
    deg: list[float | None] = [None] * max(snap_count, n)
    lo, hi = S.limits.get(n, (-1e9, 1e9))
    deg[n - 1] = min(hi, max(lo, float(target)))
    S.link.set_targets(deg)
    return deg[n - 1]


def _on_slider(sender, app_data, user_data) -> None:
    _send_target(int(user_data), float(app_data))       # Ctrl+click can type any number: kept inside


def _home_tip(j: dict) -> str:
    return (f"Move this joint to its home, {float(j['home']):.1f} deg (joint.j{j['n']}.home), at its own\n"
            "speed and acceleration limits. Torque on first.")


def go_to_target(j: dict, where: str) -> tuple[float | None, str]:
    """Where Home / 0 sends joint j (a snapshot row): (target, note). target None = don't move.
    0 deg or home, kept inside the endpoints (the note says so when it had to be)."""
    n = j["n"]
    if not j["enabled"]:
        return None, f"J{n}: tick Torque first (Home and 0 move only joints with torque on)"
    if j.get("pushOnly"):
        return None, f"J{n} is in the gravity hold: push it, or end the hold first"
    want = 0.0 if where == "zero" else j.get("home")
    if want is None:
        return None, f"J{n} has no home angle"
    lo, hi = float(j["min"]), float(j["max"])
    deg = min(hi, max(lo, float(want)))
    what = "0" if where == "zero" else "home"
    note = f"J{n} going to {what}: {deg:.1f} deg"
    if deg != float(want):
        note += f" ({what} is {float(want):.1f}, outside its endpoints {lo:.1f}..{hi:.1f})"
    return deg, note


def _go_to(n: int, where: str) -> None:
    """Home / 0 on one row: that joint's target becomes its home or 0 deg. A target like the
    slider's, so the robot's own speed and acceleration limits shape the move."""
    if S.link is None:
        return
    j = next((k for k in S.link.snapshot()["joints"] if k["n"] == n), None)
    if j is None:
        return
    deg, note = go_to_target(j, where)
    if deg is not None:
        _send_target(n, deg)
        if dpg.does_item_exist(f"jt_slider_{n}"):
            dpg.set_value(f"jt_slider_{n}", deg)
    _note(note)


def _record_start() -> str:
    if S.player and S.player.running:
        return "Stop playing first"
    return S.recorder.start()


def _record_stop() -> str:
    try:
        take = S.recorder.stop()
    finally:
        S.saving = False
    if take is None:
        return "Nothing recorded (no joint angles came in)"
    S.takes_dirty = True
    S.player.clear()
    S.take_info = _describe(take)
    return f"Saved {take.path.name}   {S.take_info}"


def _on_record_stop(*_a) -> None:
    if not S.saving:
        S.saving = True
        _bg(_record_stop)


def _describe(take: takes.Take) -> str:
    fast = max(take.peak_speeds().items(), key=lambda kv: kv[1], default=None)
    return (f"{take.duration_ms / 1000:.1f} s, {len(take.times)} frames at {take.rate_hz:.0f} Hz, "
            + ", ".join(f"J{j}" for j in take.joints)
            + (f"; fastest J{fast[0]} {fast[1]:.0f} deg/s" if fast else ""))


def _mark_takes_dirty(*_a) -> None:
    S.takes_dirty = True


def _on_take_pick(sender=None, app_data=None, user_data=None) -> None:
    name = dpg.get_value("jt_take")
    if S.player:
        S.player.clear()

    def run() -> None:
        try:
            S.take_info = name + ": " + _describe(takes.read_take(takes.takes_dir() / name))
        except (OSError, takes.TakeError) as e:
            S.take_info = f"{name}: {e}"
    threading.Thread(target=run, daemon=True).start()


def _play() -> str:
    name = dpg.get_value("jt_take")
    if not name:
        return "Record a take first (or pick one)"
    if S.recorder.recording:
        return "Stop recording first"
    try:
        take = takes.read_take(takes.takes_dir() / name)
        return S.player.play(take, float(dpg.get_value("jt_play_speed")))
    except (OSError, takes.TakeError) as e:
        return f"Can't play {name}: {e}"


def _take_status_text() -> str:
    r = S.recorder.status() if S.recorder else None
    if r and r["recording"]:
        return f"RECORDING  {r['seconds']:5.1f} s   {r['frames']} frames   {r['rateHz']:.0f} Hz   (Stop to save)"
    p = S.player.status() if S.player else None
    if p and S.player.running:
        if p["state"] == "lead-in":
            return f"PLAY {p['name']}: moving to the first pose..."
        return f"PLAYING {p['name']}  {p['seconds']:5.1f} / {p['duration']:.1f} s"
    if p and p["message"]:
        return f"{p['name']}: {p['message']}"
    return S.take_info


def _update_takes(snap: dict) -> None:
    if S.recorder is None:
        return
    st = S.recorder.status()
    stopped_itself = not st["recording"] and st["frames"] > 1          # the time limit
    if (stopped_itself or (st["recording"] and not snap["connected"])) and not S.saving:
        S.saving = True
        _bg(_record_stop)
    if S.takes_dirty:
        S.takes_dirty = False
        board_panel.mark_takes_dirty()                 # the Sequence row's list too
        names = [p.name for p in takes.list_takes(takes.takes_dir())]
        if names != S.takes_shown:
            S.takes_shown = names
            cur = dpg.get_value("jt_take")
            dpg.configure_item("jt_take", items=names)
            if names and cur not in names:
                dpg.set_value("jt_take", names[0])
                _on_take_pick()
    busy_rec, busy_play = st["recording"], bool(S.player and S.player.running)
    dpg.configure_item("jt_rec", enabled=not busy_rec and not busy_play and snap["connected"])
    dpg.configure_item("jt_play", enabled=not busy_rec and not busy_play and snap["connected"])
    dpg.set_value("jt_take_status", _take_status_text())


def notes_text(joints: list[dict]) -> str:
    """Each joint's note (why it is off or faulted), joints with the same note on one line:
    'J1, J2, J3: not calibrated...   ·   J8 FAULT: lifter fault...'."""
    groups: dict[str, list[int]] = {}
    for j in joints:
        if j.get("note") and not j["note"].startswith("gravity hold"):       # held is not a trouble
            text = ("FAULT: " if j["state"] == 4 else "") + j["note"]
            groups.setdefault(text, []).append(j["n"])
    return "   ·   ".join(", ".join(f"J{n}" for n in ns) + f" {text}" if len(ns) == 1 else
                          ", ".join(f"J{n}" for n in ns) + f": {text}" for text, ns in groups.items())


def update() -> None:
    """Call every frame from the render loop; refreshes ~12 times a second."""
    if S.link is None:
        return
    if S.msg_new:
        S.msg_new = False
        dpg.set_value("jt_msg", S.msg)
    now = time.time()
    if now < S.next_refresh:
        return
    S.next_refresh = now + REFRESH_S
    _send_speeds()
    snap = S.link.snapshot()
    dpg.set_value("jt_bridge", S.bridge_text())
    _update_takes(snap)
    board_panel.update(snap["connected"])
    if not snap["connected"] or not snap["joints"]:
        if S.shape:
            dpg.delete_item("jt_rows", children_only=True)
            S.shape = ""
        dpg.set_value("jt_mode", "not connected")
        return
    joints = snap["joints"]
    shape = profiles.active.NAME + "|" + "|".join(f"{j['n']}{j['label']}{j.get('name', '')}{j['min']}{j['max']}"
                                                  for j in joints)
    if shape != S.shape:
        _build_rows(joints)
        S.shape = shape
    age = snap["telemetryAge"]
    dpg.set_value("jt_mode", f"Mode: {snap['modeName'].upper()}" + ("" if age is not None and age < 1.0
                                                                  else "   (no telemetry: Dashboard > Apply)"))
    dpg.set_value("jt_notes", notes_text(joints))
    id_keys = _cfg("JOINT_ID_KEYS")
    any_on = any(k["enabled"] for k in joints)       # setid needs every joint off
    for j in joints:
        n = j["n"]
        if not dpg.does_item_exist(f"jt_state_{n}"):
            continue
        held = j["held"]
        dpg.set_value(f"jt_state_{n}", "hold" if held else j["stateName"])
        dpg.configure_item(f"jt_state_{n}",
                           color=HELD_COLOR if held else STATE_COLORS.get(j["state"], (200, 200, 200)))
        dpg.set_value(f"jt_on_{n}", bool(j["enabled"]))
        usable = j["state"] in (2, 3)
        dpg.configure_item(f"jt_on_{n}", enabled=usable or j["enabled"])
        if dpg.does_item_exist(f"jt_zero_{n}"):
            dpg.configure_item(f"jt_zero_{n}", enabled=j["state"] in (2, 3))
        if dpg.does_item_exist(f"jt_gohome_{n}"):
            dpg.configure_item(f"jt_gohome_{n}", enabled=bool(j["enabled"]) and not j["pushOnly"])
            dpg.configure_item(f"jt_gozero_{n}", enabled=bool(j["enabled"]) and not j["pushOnly"])
            dpg.set_value(f"jt_gohome_tip_{n}", _home_tip(j))
        dpg.set_value(f"jt_pos_{n}", f"{j['pos']:7.1f}")
        if dpg.does_item_exist(f"jt_tq_{n}"):
            tq = "-" if j["torque"] is None else f"{j['torque']:+.2f}"
            tc = "" if j["temp"] is None else f" / {j['temp']:.0f}"
            dpg.set_value(f"jt_tq_{n}", tq + tc)
        slider = f"jt_slider_{n}"
        if (not j["enabled"] or held) and not dpg.is_item_active(slider):
            lo, hi = S.limits.get(n, (float(j["min"]), float(j["max"])))
            dpg.set_value(slider, min(hi, max(lo, float(j["pos"]))))   # off or held: follow the real joint
        idbox = f"jt_id_{n}"
        if dpg.does_item_exist(idbox) and n in id_keys:
            proto = S.link.param(f"joint.j{n}.protocol")       # CanBench: setid is RobStride only
            dpg.configure_item(f"jt_setid_{n}", enabled=bool(proto and proto[0] == 1 and j["state"] == 2 and not any_on))
            cid = S.link.param(id_keys[n])
            # follow the robot only when its id changed (Config tab, a Set): never over a typed id
            if (cid is not None and not dpg.is_item_active(idbox) and dpg.get_value(idbox) != cid[0]
                    and S.id_seen.get(n) != cid[0]):
                dpg.set_value(idbox, cid[0])
            if cid is not None:
                S.id_seen[n] = cid[0]
        spd = f"jt_speed_{n}"
        key = S.speed_keys.get(n)
        if key and dpg.does_item_exist(spd) and n not in S.speed_pending and not dpg.is_item_active(spd):
            sp = S.link.param(key)                         # changed on the Config tab: follow it
            if sp is not None and dpg.get_value(spd) != sp[0]:
                dpg.set_value(spd, sp[0])
