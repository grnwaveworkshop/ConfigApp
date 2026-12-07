"""The Drive tab: drive a wheeled robot (CanBench drive, Sparky) from the laptop, no RC needed.

Talks to the board's bench mode (CanBench 0.8.0+, docs/DRIVE.md): Bench puts the drive in BENCH,
then every command is a drive:vel:vx,wz action (<KA,...>), the same twist a DroidBus CMD_VEL
carries (mm/s, mrad/s; wz + = turn left). The board reads it like the sticks and scales it down by
drive.bench.scale.

The dead-man is the stream: commands go out at 10 Hz only while a direction button is held with
the mouse, or W/A/S/D / the arrow keys are held while this tab is open. Let go and the app sends
one stop; if the app or the cable dies, the board stops the wheels by itself after
drive.auto.cmdTimeoutMs (250 ms). Space or Stop sends zero at once; Disarm leaves bench.

Every robot call runs on this page's own thread, never on the render loop: a slow answer must not
freeze the window, and a held key must not queue up commands.
"""
from __future__ import annotations

import threading
import time

import dearpygui.dearpygui as dpg

from joint_link import JointLink
from protocol import ProtocolError

SEND_HZ = 10
STATUS_S = 1.0                  # "drive" (the mode) once a second while not driving
FULL_VX = 300                   # mm/s: the board's drive.auto.maxVx default (its full command)
FULL_WZ = 1000                  # mrad/s: drive.auto.maxWz default


class _S:
    link: JointLink | None = None
    lock = threading.Lock()
    want: tuple[int, int] | None = None     # what the held controls ask for (None = nothing held)
    queued: list[str] = []                  # one-off commands (bench, disarm, clear, stop)
    reply = ""
    mode = ""
    thread: threading.Thread | None = None
    stop = threading.Event()
    active = False                          # the tab is showing and the link is up


S = _S()


def init(link: JointLink) -> None:
    S.link = link
    if S.thread is None:
        S.thread = threading.Thread(target=_worker, name="drive-page", daemon=True)
        S.thread.start()


def _run(command: str) -> str:
    try:
        ok, msg = S.link.action(command)
    except (ProtocolError, OSError, RuntimeError) as e:
        return f"✗ {command}: {e}"
    return ("" if ok else "✗ ") + msg


def _worker() -> None:
    period = 1.0 / SEND_HZ
    last_status = 0.0
    was_driving = False
    while not S.stop.is_set():
        t0 = time.monotonic()
        with S.lock:
            jobs, S.queued = S.queued, []
            want = S.want if S.active else None
        if S.link is None or not S.active:
            if was_driving and S.link is not None:
                _run("drive:vel:0,0")              # tab left while driving: stop now
            was_driving = False
            time.sleep(period)
            continue
        for c in jobs:
            r = _run(c)
            with S.lock:
                S.reply = f"{c}: {r}"
        if want is not None:
            r = _run(f"drive:vel:{want[0]},{want[1]}")
            with S.lock:
                S.reply = r
                S.mode = r.split(" ", 1)[0].lstrip("✗ ")
            was_driving = True
        elif was_driving:
            r = _run("drive:vel:0,0")               # let go: stop now, not after the timeout
            with S.lock:
                S.reply = r
            was_driving = False
        elif t0 - last_status >= STATUS_S:
            last_status = t0
            r = _run("drive")
            with S.lock:
                S.mode = r.split(" ", 1)[0].lstrip("✗ ")
        time.sleep(max(0.0, period - (time.monotonic() - t0)))


def _queue(command: str) -> None:
    with S.lock:
        S.queued.append(command)


def build() -> None:
    dpg.add_text("Drive from the laptop: Bench (no RC needed), or AUTO (RC ch4 held 1 s, full stick). Wheels off the ground first.",
                 color=(230, 180, 90))
    with dpg.group(horizontal=True):
        dpg.add_button(label="Bench", width=90, callback=lambda: _queue("drive:bench"))
        dpg.add_button(label="Disarm", width=90, callback=lambda: _queue("drive:disarm"))
        dpg.add_button(label="Clear", width=90, callback=lambda: _queue("drive:clear"))
        dpg.add_text("mode:")
        dpg.add_text("", tag="drive_mode", color=(150, 200, 255))
    dpg.add_slider_int(label="speed % of full command", tag="drive_speed", default_value=50,
                       min_value=10, max_value=100, width=300)
    dpg.add_text(f"Full command = {FULL_VX} mm/s forward, {FULL_WZ} mrad/s turning (the board's "
                 "auto.maxVx / maxWz), scaled by its drive.bench.scale.", color=(140, 140, 140))
    dpg.add_spacer(height=6)
    w = 90
    with dpg.group(horizontal=True):
        dpg.add_spacer(width=w + 8)
        dpg.add_button(label="Forward", tag="drive_fwd", width=w, height=40)
    with dpg.group(horizontal=True):
        dpg.add_button(label="Left", tag="drive_left", width=w, height=40)
        dpg.add_button(label="STOP", width=w, height=40, callback=lambda: _queue("drive:vel:0,0"))
        dpg.add_button(label="Right", tag="drive_right", width=w, height=40)
    with dpg.group(horizontal=True):
        dpg.add_spacer(width=w + 8)
        dpg.add_button(label="Back", tag="drive_back", width=w, height=40)
    dpg.add_text("Hold a button, or W/A/S/D or the arrow keys (two at once to curve). Space = stop.",
                 color=(140, 140, 140))
    dpg.add_spacer(height=6)
    dpg.add_text("", tag="drive_reply", wrap=700)


def _held() -> tuple[int, int] | None:
    """The direction the held buttons / keys ask for, as (vx mm/s, wz mrad/s); None = nothing."""
    def key(*names: str) -> bool:
        return any(dpg.is_key_down(getattr(dpg, n)) for n in names if hasattr(dpg, n))
    f = dpg.is_item_active("drive_fwd") or key("mvKey_W", "mvKey_Up")
    b = dpg.is_item_active("drive_back") or key("mvKey_S", "mvKey_Down")
    left = dpg.is_item_active("drive_left") or key("mvKey_A", "mvKey_Left")
    right = dpg.is_item_active("drive_right") or key("mvKey_D", "mvKey_Right")
    if not (f or b or left or right):
        return None
    pct = dpg.get_value("drive_speed") / 100.0
    vx = (int(f) - int(b)) * FULL_VX * pct
    wz = (int(left) - int(right)) * FULL_WZ * pct
    return int(vx), int(wz)


def update(showing: bool) -> None:
    """Every frame. showing: the tab is the selected one and the link is up."""
    want = _held() if showing else None
    if showing and dpg.is_key_pressed(dpg.mvKey_Spacebar):
        _queue("drive:vel:0,0")
        want = None
    with S.lock:
        S.active = showing
        S.want = want
        reply, mode = S.reply, S.mode
    dpg.set_value("drive_mode", mode)
    dpg.set_value("drive_reply", reply)
