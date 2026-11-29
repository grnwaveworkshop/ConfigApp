"""The Joints tab (CanBench): drive each joint from a slider, switch torque on and off, zero it.

Shown only when the connected robot answers <KJ> (joint_link.JointLink.attach). Everything goes
through the JointLink the app owns, which the web bridge (webbridge.py) shares - so the sliders
here and the configurator in a browser drive the same robot, and both show the same state.

Rows: label | state | Torque checkbox | target slider (the joint's endpoints) | measured angle |
torque and temperature | Zero | note (why it faulted, or its last fault: kept through Clear).
- A slider sends targets only to an enabled joint (the robot ignores the rest), at most 25 a
  second (JointLink coalesces). While a joint is off its slider follows the real joint, so
  switching torque on never starts with a jump (the robot also starts from where it is).
- Torque on / off, the buttons and Zero run on a short-lived thread: a robot that doesn't answer
  must not freeze the window.
"""
from __future__ import annotations

import threading
import time
from collections.abc import Callable

import dearpygui.dearpygui as dpg

from joint_link import JointLink
from protocol import ProtocolError

STATE_COLORS = {
    0: (130, 130, 130), 1: (230, 170, 80), 2: (150, 200, 255),
    3: (120, 220, 120), 4: (240, 90, 90), 5: (240, 90, 90),
}
REFRESH_S = 0.08


class _S:
    link: JointLink | None = None
    shape = ""                      # joint labels + endpoints the rows were built for
    msg = ""
    msg_new = False
    next_refresh = 0.0
    limits: dict[int, tuple[float, float]] = {}   # joint -> (min, max) its slider was built with
    bridge_text: Callable[[], str] = staticmethod(lambda: "")


S = _S()


def init(link: JointLink, bridge_text: Callable[[], str] | None = None) -> None:
    S.link = link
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


def build() -> None:
    """The tab's contents (inside a dpg.tab)."""
    with dpg.group(horizontal=True):
        dpg.add_button(label="Enable all", callback=lambda: _bg(lambda: S.link.enable(0x3F)))
        dpg.add_button(label="Disable all", callback=lambda: _bg(lambda: (S.link.disable(0x3F), "torque off")[1]))
        dpg.add_button(label="E-STOP", tag="jt_estop", width=110,
                       callback=lambda: _bg(lambda: (S.link.estop(), "E-STOP: every joint off")[1]))
        dpg.add_button(label="Clear faults", callback=lambda: _bg(lambda: S.link.action("clear")[1]))
        dpg.add_button(label="Home", callback=lambda: _bg(lambda: S.link.action("home")[1]))
        dpg.add_button(label="Scan buses", callback=lambda: _bg(lambda: S.link.action("scan")[1]))
        with dpg.tooltip(dpg.last_item()):
            dpg.add_text("List the motors answering on XTC1 and XTC2 (only while every joint is off)")
        dpg.add_spacer(width=20)
        dpg.add_text("", tag="jt_mode")
    with dpg.theme() as stop_theme:
        with dpg.theme_component(dpg.mvButton):
            dpg.add_theme_color(dpg.mvThemeCol_Button, (170, 35, 35))
            dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (205, 50, 50))
            dpg.add_theme_color(dpg.mvThemeCol_ButtonActive, (230, 60, 60))
    dpg.bind_item_theme("jt_estop", stop_theme)
    dpg.add_text("", tag="jt_bridge", color=(150, 150, 150))
    dpg.add_text("", tag="jt_msg", color=(230, 200, 120), wrap=1000)
    dpg.add_separator()
    dpg.add_group(tag="jt_rows")
    dpg.add_spacer(height=8)
    dpg.add_text("Sliders move enabled joints only (the robot clamps to the endpoints and limits speed). "
                 "Endpoints, speed, gains and ids are on the Config tab, page 'joint'. "
                 "Zero = this angle becomes 0 deg (Save to SD to keep it).", wrap=1000, color=(150, 150, 150))


def _build_rows(joints: list[dict]) -> None:
    dpg.delete_item("jt_rows", children_only=True)
    with dpg.table(parent="jt_rows", header_row=True, policy=dpg.mvTable_SizingFixedFit,
                   row_background=True, borders_innerH=True):
        for label, w in (("Joint", 150), ("State", 80), ("Torque", 60), ("Target (deg)", 380),
                         ("Angle", 70), ("N.m / C", 110), ("", 60), ("Note", 320)):
            dpg.add_table_column(label=label, init_width_or_weight=w, width_fixed=True)
        for j in joints:
            n = j["n"]
            with dpg.table_row():
                dpg.add_text(j["label"])
                dpg.add_text(j["stateName"], tag=f"jt_state_{n}")
                dpg.add_checkbox(tag=f"jt_on_{n}", callback=_on_torque, user_data=n)
                lo, hi = float(j["min"]), float(j["max"])
                if hi <= lo:
                    hi = lo + 0.1
                dpg.add_slider_float(tag=f"jt_slider_{n}", min_value=lo, max_value=hi,
                                     default_value=min(hi, max(lo, float(j["pos"]))), width=370,
                                     format="%.1f", callback=_on_slider, user_data=n, clamped=True)
                _S.limits[n] = (lo, hi)
                dpg.add_text("-", tag=f"jt_pos_{n}")
                dpg.add_text("-", tag=f"jt_tq_{n}")
                dpg.add_button(label="Zero", tag=f"jt_zero_{n}", user_data=n,
                               callback=lambda s, a, u: _bg(lambda: f"J{u} zero = {S.link.zero(u):.1f} deg "
                                                                    "(motor); Save to SD to keep it"))
                dpg.add_text("", tag=f"jt_note_{n}", wrap=310)


def _on_torque(sender, app_data, user_data) -> None:
    n = int(user_data)
    if app_data:
        _bg(lambda: S.link.enable(1 << (n - 1)))
    else:
        _bg(lambda: (S.link.disable(1 << (n - 1)), f"J{n} torque off")[1])


def _on_slider(sender, app_data, user_data) -> None:
    n = int(user_data)
    snap_count = S.link.snapshot()["count"] if S.link else 0
    deg: list[float | None] = [None] * max(snap_count, n)
    lo, hi = S.limits.get(n, (-1e9, 1e9))
    deg[n - 1] = min(hi, max(lo, float(app_data)))     # Ctrl+click can type any number: keep it inside
    S.link.set_targets(deg)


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
    snap = S.link.snapshot()
    dpg.set_value("jt_bridge", S.bridge_text())
    if not snap["connected"] or not snap["joints"]:
        if S.shape:
            dpg.delete_item("jt_rows", children_only=True)
            S.shape = ""
        dpg.set_value("jt_mode", "not connected")
        return
    joints = snap["joints"]
    shape = "|".join(f"{j['n']}{j['label']}{j['min']}{j['max']}" for j in joints)
    if shape != S.shape:
        _build_rows(joints)
        S.shape = shape
    age = snap["telemetryAge"]
    dpg.set_value("jt_mode", f"Mode: {snap['modeName'].upper()}" + ("" if age is not None and age < 1.0
                                                                  else "   (no telemetry: Dashboard > Apply)"))
    for j in joints:
        n = j["n"]
        if not dpg.does_item_exist(f"jt_state_{n}"):
            continue
        dpg.set_value(f"jt_state_{n}", j["stateName"])
        dpg.configure_item(f"jt_state_{n}", color=STATE_COLORS.get(j["state"], (200, 200, 200)))
        dpg.set_value(f"jt_on_{n}", bool(j["enabled"]))
        usable = j["state"] in (2, 3)
        dpg.configure_item(f"jt_on_{n}", enabled=usable or j["enabled"])
        dpg.configure_item(f"jt_zero_{n}", enabled=j["state"] in (2, 3))
        dpg.set_value(f"jt_pos_{n}", f"{j['pos']:7.1f}")
        tq = "-" if j["torque"] is None else f"{j['torque']:+.2f}"
        tc = "" if j["temp"] is None else f" / {j['temp']:.0f}"
        dpg.set_value(f"jt_tq_{n}", tq + tc)
        note = j.get("note", "")
        dpg.set_value(f"jt_note_{n}", note)
        dpg.configure_item(f"jt_note_{n}", color=(240, 90, 90) if j["state"] in (4, 5) else (160, 160, 160))
        slider = f"jt_slider_{n}"
        if not j["enabled"] and not dpg.is_item_active(slider):
            lo, hi = S.limits.get(n, (float(j["min"]), float(j["max"])))
            dpg.set_value(slider, min(hi, max(lo, float(j["pos"]))))   # off: follow the real joint
