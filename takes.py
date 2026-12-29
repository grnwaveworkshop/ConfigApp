"""Takes: record a robot's joint angles while you move it by hand, then play them back.

A take is Orchestron's recorder format (Orchestron src/rc/SBUSRecorder.cpp, tools/rec2seq.py):
'#' lines of key=value, the column line, then one row per frame. Orchestron's columns are SBUS
channels (ms,ch1,ch3,...); a joint take's columns are joints, in tenths of a degree:

    # app=ConfigApp-0.20.0  robot=CanBench  fw.version=0.4.0
    # rec.source=joints  rec.units=0.1deg  rec.rateHz=98
    # rec.joints=1,2,3,4,5,6
    # rec.names=J1_base_yaw,J2_shoulder,...
    # rec.min=-1800,...  rec.max=1800,...
    # rec.started=123456  rec.frames=1240  rec.end=stopped
    ms,j1,j2,j3,j4,j5,j6
    0,123,-450,...

Values never contain spaces (rec2seq reads each `key=value` with a \\S* value).

Recording (TakeRecorder) runs on the PC from the telemetry the robot already streams: torque off,
you move the arm, each frame's p1..pN is kept with the robot's own `ms`. While it records, the
stream runs at TAKE_HZ and (CanBench) loop.pollHz at POLL_HZ, so joints with torque off are read
often enough; both go back when it stops.

Playing (TakePlayer) sends the take as joint targets at PLAY_HZ through JointLink. It first moves
the enabled joints to the take's first pose at LEAD_SPEED, then follows the take's timeline
(optionally slower). Only joints with torque on move: the robot ignores targets for the rest.
The robot's own limiter still applies (joint.jN.maxVel / maxAcc on CanBench), so a hand move
faster than a joint's speed limit plays slower there: check() says which joints.
"""
from __future__ import annotations

import bisect
import math
import os
import re
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import profiles
from version import __version__

TAKE_HZ = 100            # telemetry while recording (CanBench streams up to 200)
POLL_HZ = 100            # CanBench loop.pollHz while recording: reads of joints with torque off
PLAY_HZ = 50             # target frames per second while playing
LEAD_SPEED = 20.0        # deg/s: the move to the take's first pose
LEAD_MIN_S = 1.0
MAX_TAKE_S = 600         # a take stops itself after 10 min
SPEED_WINDOW_MS = 100    # peak speed is measured over this much of the take (hand tremor is 8-12 Hz)
TAKES_DIR = Path(__file__).resolve().parent / "takes"


class TakeError(Exception):
    """A take file that can't be read."""


@dataclass
class Take:
    joints: list[int]                    # joint numbers, in column order (1 = J1)
    times: list[int]                     # ms from the take's start
    rows: list[list[float]]              # degrees per row, in column order
    meta: dict[str, str] = field(default_factory=dict)
    path: Path | None = None

    @property
    def duration_ms(self) -> int:
        return self.times[-1] - self.times[0] if self.times else 0

    @property
    def rate_hz(self) -> float:
        return (len(self.times) - 1) * 1000.0 / self.duration_ms if self.duration_ms else 0.0

    def pose_at(self, t_ms: float) -> list[float]:
        """The pose at t_ms from the start, straight lines between frames, held past either end."""
        if t_ms <= self.times[0]:
            return list(self.rows[0])
        if t_ms >= self.times[-1]:
            return list(self.rows[-1])
        i = bisect.bisect_right(self.times, t_ms)
        t0, t1 = self.times[i - 1], self.times[i]
        u = (t_ms - t0) / (t1 - t0) if t1 > t0 else 1.0
        a, b = self.rows[i - 1], self.rows[i]
        return [x + (y - x) * u for x, y in zip(a, b)]

    def peak_speeds(self, window_ms: int = SPEED_WINDOW_MS) -> dict[int, float]:
        """Each joint's fastest move in deg/s, measured over window_ms (so sensor noise and
        tremor don't count as speed)."""
        out = {j: 0.0 for j in self.joints}
        k = 0
        for i in range(len(self.times)):
            while k < len(self.times) and self.times[k] - self.times[i] < window_ms:
                k += 1
            if k >= len(self.times):
                break
            dt = (self.times[k] - self.times[i]) / 1000.0
            for c, j in enumerate(self.joints):
                out[j] = max(out[j], abs(self.rows[k][c] - self.rows[i][c]) / dt)
        return out


# ----------------------------------------------------------------------------- files
def _word(s: str) -> str:
    """A header value with no spaces or commas: 'Head pitch' -> 'Head_pitch'."""
    return re.sub(r"[\s,]+", "_", s.strip()) or "-"


def format_take(take: Take) -> str:
    m = dict(take.meta)
    lines = [
        f"# app=ConfigApp-{__version__}  robot={_word(m.get('robot', '-'))}  fw.version={_word(m.get('fw.version', '-'))}",
        f"# rec.source=joints  rec.units=0.1deg  rec.rateHz={round(take.rate_hz)}",
        "# rec.joints=" + ",".join(str(j) for j in take.joints),
    ]
    for key in ("rec.names", "rec.min", "rec.max"):
        if key in m:
            lines.append(f"# {key}={m[key]}")
    lines.append(f"# rec.started={m.get('rec.started', 0)}  rec.frames={len(take.times)}  "
                 f"rec.end={_word(m.get('rec.end', 'stopped'))}")
    lines.append("ms," + ",".join(f"j{j}" for j in take.joints))
    t0 = take.times[0] if take.times else 0
    for t, row in zip(take.times, take.rows):
        lines.append(f"{t - t0}," + ",".join(str(int(round(v * 10))) for v in row))
    return "\n".join(lines) + "\n"


def write_take(take: Take, path: Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(format_take(take), encoding="utf-8")
    take.path = path
    return path


def read_take(path: Path) -> Take:
    """A joint take: '# key=value' lines, 'ms,jN,...', rows in tenths of a degree."""
    path = Path(path)
    return parse_take(path.read_text(encoding="utf-8", errors="replace"), path)


def parse_take(text: str, path: Path | None = None) -> Take:
    """A take's text (read_take; or a file read off the robot's card). path names it in errors."""
    path = Path(path or "take.csv")
    meta: dict[str, str] = {}
    take: Take | None = None
    for n, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        if line.startswith("#"):
            for key, value in re.findall(r"([\w.]+)=(\S*)", line):
                meta[key] = value
            continue
        cells = [c.strip() for c in line.split(",")]
        if take is None:
            if cells[0] != "ms" or not all(re.fullmatch(r"j\d+", c) for c in cells[1:]) or len(cells) < 2:
                raise TakeError(f"{path.name}: line {n}: expected the column line 'ms,j1,j2,...', got {line!r}"
                                + (" (an SBUS take: convert it with Orchestron's rec2seq.py)"
                                   if cells[:1] == ["ms"] and any(c.startswith("ch") for c in cells) else ""))
            take = Take([int(c[1:]) for c in cells[1:]], [], [], meta, path)
            continue
        if len(cells) != len(take.joints) + 1:
            raise TakeError(f"{path.name}: line {n}: {len(cells)} values, expected {len(take.joints) + 1}")
        try:
            vals = [int(c) for c in cells]
        except ValueError:
            raise TakeError(f"{path.name}: line {n}: not a whole number in {line!r}") from None
        take.times.append(vals[0])
        take.rows.append([v / 10.0 for v in vals[1:]])
    if take is None or len(take.times) < 2:
        raise TakeError(f"{path.name}: fewer than two rows (is this a take?)")
    return take


def takes_dir(robot: str | None = None) -> Path:
    """Where a robot's takes go: takes/<profile name>/ next to the app."""
    return TAKES_DIR / _word(robot or profiles.active.NAME)


def download_path(name: str, data: bytes) -> Path:
    """Where a card file goes: a take next to the PC's (board_REC_NNN.csv), a log in logs/. A
    different file already there under that name is kept (the new one gets _2, _3...)."""
    base = Path(name).name
    folder = takes_dir()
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


def next_take_path(folder: Path) -> Path:
    """The first free REC_NNN.csv, as Orchestron names its takes."""
    for n in range(1000):
        p = Path(folder) / f"REC_{n:03d}.csv"
        if not p.exists():
            return p
    raise TakeError(f"{folder}: REC_000-999 are all taken")


def list_takes(folder: Path) -> list[Path]:
    """Takes in folder, newest first."""
    folder = Path(folder)
    if not folder.is_dir():
        return []
    return sorted(folder.glob("*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)


def open_folder(folder: Path) -> None:
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    if hasattr(os, "startfile"):
        os.startfile(folder)    # noqa: S606 - Windows Explorer on our own folder


# ----------------------------------------------------------------------------- recorder
def _pos_bit() -> int:
    """The telemetry group that carries p1 (CanBench 0x01, RX-80B 0x10)."""
    for _name, bit, fields in profiles.active.TELEMETRY_GROUPS:
        if "p1" in fields:
            return bit
    return 0


class TakeRecorder:
    """Keeps the joint angles of every telemetry frame between start() and stop().

    `link` is the app's JointLink: the recorder listens to its frames, and uses it to raise the
    stream rate and CanBench's poll rate for the take (and put both back)."""

    def __init__(self, link) -> None:
        self._link = link
        self._lock = threading.Lock()
        self._recording = False
        self._times: list[int] = []
        self._rows: list[list[float]] = []
        self._count = 0
        self._t_start = 0.0
        self._restore_poll: tuple[str, int] | None = None
        self._restore_stream: tuple[int, int | None] | None = None
        self._end = "stopped"
        self.last_take: Take | None = None
        link.add_listener(self._on_frame)

    @property
    def recording(self) -> bool:
        return self._recording

    def start(self) -> str:
        snap = self._link.snapshot()
        if not snap["connected"] or not snap["count"]:
            raise TakeError("no robot with joints connected")
        if self._recording:
            return "already recording"
        poll_key = getattr(profiles.active, "JOINT_POLL_KEY", None)
        self._restore_poll = None
        if poll_key:
            p = self._link.param(poll_key)
            if p is not None and p[0] < POLL_HZ:
                self._restore_poll = (poll_key, p[0])
                self._link.set_param(poll_key, min(POLL_HZ, p[2]))
        hz, mask = self._link.stream_setting
        self._restore_stream = (hz, mask)
        bit = _pos_bit()
        self._link.stream(max(hz, TAKE_HZ), None if mask is None or mask & bit else mask | bit)
        with self._lock:
            self._count = snap["count"]
            self._times, self._rows = [], []
            self._end = "stopped"
            self._t_start = time.monotonic()
            self._recording = True
        return f"Recording at {TAKE_HZ} Hz: move the joints, then Stop"

    def _on_frame(self, fr) -> None:
        if not self._recording:
            return
        raw = fr.raw
        if "p1" not in raw:
            return
        ms = raw.get("ms")
        t = int(ms) if ms is not None and ms == ms else int((time.monotonic() - self._t_start) * 1000)
        row = [float(raw.get(f"p{j}", math.nan)) for j in range(1, self._count + 1)]
        with self._lock:
            if not self._recording:
                return
            if self._times and t <= self._times[-1]:
                return                  # the same frame twice, or the robot restarted
            self._times.append(t)
            self._rows.append(row)
            if time.monotonic() - self._t_start > MAX_TAKE_S:
                self._recording = False
                self._end = "time_limit"

    def status(self) -> dict:
        with self._lock:
            n = len(self._times)
            dur = (self._times[-1] - self._times[0]) / 1000.0 if n > 1 else 0.0
            return {"recording": self._recording, "frames": n, "seconds": dur,
                    "rateHz": (n - 1) / dur if dur else 0.0, "end": self._end}

    def stop(self, folder: Path | None = None) -> Take | None:
        """End the take, put the rates back, save it. None if it caught fewer than two frames."""
        with self._lock:
            self._recording = False
            times, rows, end = self._times, self._rows, self._end
            self._times, self._rows = [], []
        self._restore()
        take = build_take(times, rows, self._link.snapshot(), end)
        if take is None:
            return None
        bot_fw = getattr(self._link, "fw_text", "")
        take.meta.update({"robot": profiles.active.NAME, "fw.version": bot_fw or "-"})
        write_take(take, next_take_path(folder or takes_dir()))
        self.last_take = take
        return take

    def _restore(self) -> None:
        try:
            if self._restore_poll:
                self._link.set_param(*self._restore_poll)
            if self._restore_stream:
                hz, mask = self._restore_stream
                self._link.stream(hz, mask)
        except Exception:      # noqa: BLE001 - a dropped link: nothing to put back
            pass
        self._restore_poll = self._restore_stream = None


def build_take(times: list[int], rows: list[list[float]], snap: dict, end: str = "stopped") -> Take | None:
    """Frames -> a Take: drops joints that never reported an angle, fills short gaps (nan) with
    the nearest reading, starts the clock at 0, and notes the joints' names and endpoints."""
    if len(times) < 2:
        return None
    count = len(rows[0])
    keep = [c for c in range(count) if any(r[c] == r[c] for r in rows)]
    if not keep:
        return None
    cols = [[r[c] for r in rows] for c in keep]
    for col in cols:
        first = next(v for v in col if v == v)
        last = first
        for i, v in enumerate(col):
            if v == v:
                last = v
            else:
                col[i] = last
    joints = [c + 1 for c in keep]
    by_n = {j["n"]: j for j in snap.get("joints", [])}
    def name_of(j: int) -> str:            # "J2_shoulder" when the robot names it, else its label
        row = by_n.get(j, {})
        return _word(f"J{j} {row['name']}" if row.get("name") else str(row.get("label", f"J{j}")))
    names = [name_of(j) for j in joints]
    lo = [str(int(round(float(by_n.get(j, {}).get("min", 0)) * 10))) for j in joints]
    hi = [str(int(round(float(by_n.get(j, {}).get("max", 0)) * 10))) for j in joints]
    meta = {"rec.names": ",".join(names), "rec.min": ",".join(lo), "rec.max": ",".join(hi),
            "rec.started": str(times[0]), "rec.end": end}
    t0 = times[0]
    return Take(joints, [t - t0 for t in times], [list(r) for r in zip(*cols)], meta)


# ----------------------------------------------------------------------------- player
class TakePlayer:
    """Plays a Take on the robot's enabled joints (a thread; stop() ends it at once)."""

    def __init__(self, link) -> None:
        self._link = link
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._state = "idle"           # idle, lead-in, playing, done, stopped, error
        self._t = 0.0
        self._dur = 0.0
        self._msg = ""
        self._name = ""

    def check(self, take: Take, speed: float = 1.0) -> tuple[list[int], list[str]]:
        """(joints that will play, warnings). A joint plays if the take has it and its torque is on."""
        enabled = self._enabled()
        play = [j for j in take.joints if j in enabled]
        notes = []
        speed_keys = getattr(profiles.active, "JOINT_SPEED_KEYS", {})
        for j, v in take.peak_speeds().items():
            if j not in play:
                continue
            key = speed_keys.get(j)
            lim = self._link.param(key) if key else None
            if lim is not None and v * speed > lim[0] * 1.05:
                notes.append(f"J{j} moves at up to {v * speed:.0f} deg/s here, its speed limit is {lim[0]}: "
                             f"it will lag (raise its Speed, or play slower)")
        skipped = [j for j in take.joints if j not in enabled]
        if skipped and play:
            notes.append("Torque off, not played: " + ", ".join(f"J{j}" for j in skipped))
        return play, notes

    def _enabled(self) -> set[int]:
        """Joints with torque on: from telemetry, or the robot's enable reply (telemetry can be a
        frame behind just after Enable)."""
        snap = self._link.snapshot()
        on = {j["n"] for j in snap.get("joints", []) if j.get("enabled")}
        mask = self._link.enabled_mask
        return on | {n for n in range(1, snap.get("count", 0) + 1) if mask & (1 << (n - 1))}

    def _held(self, joints) -> str:
        """Which of these CanBench's gravity hold keeps from playing ("J4, J5"); none with arm.hold.auto = 1."""
        return ", ".join(f"J{j}" for j in joints if self._link.push_only_mask >> (j - 1) & 1)

    def play(self, take: Take, speed: float = 1.0) -> str:
        if self.running:
            return "already playing"
        play, notes = self.check(take, speed)
        if not play:
            raise TakeError("Turn torque on for the joints to play (Enable all), then Play")
        held = self._held(play)
        if held:
            raise TakeError(f"{held} in the gravity hold: end it first, then Play")
        speed = max(0.1, min(2.0, float(speed)))
        self._stop.clear()
        with self._lock:
            self._state, self._t, self._dur = "lead-in", 0.0, take.duration_ms / 1000.0 / speed
            self._msg, self._name = "", take.path.name if take.path else "take"
        self._thread = threading.Thread(target=self._run, args=(take, play, speed), daemon=True,
                                        name="take-player")
        self._thread.start()
        return f"Playing {self._name} on " + ", ".join(f"J{j}" for j in play) + (
            "   " + "; ".join(notes) if notes else "")

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def stop(self) -> None:
        self._stop.set()

    def clear(self) -> None:
        """Forget the last play's message (a new take was picked or recorded)."""
        if not self.running:
            self._set("idle")
            with self._lock:
                self._msg = ""

    def status(self) -> dict:
        with self._lock:
            return {"state": self._state, "seconds": self._t, "duration": self._dur, "message": self._msg,
                    "name": self._name}

    def _set(self, state: str, msg: str = "") -> None:
        with self._lock:
            self._state = state
            if msg:
                self._msg = msg

    def _run(self, take: Take, play: list[int], speed: float) -> None:
        link = self._link
        old_hz = link.target_hz
        link.target_hz = PLAY_HZ
        try:
            snap = link.snapshot()
            count = snap["count"]
            now = {j["n"]: float(j["pos"]) for j in snap["joints"]}
            cols = {j: take.joints.index(j) for j in play}
            first = take.rows[0]

            def send(pose: dict[int, float]) -> None:
                deg: list[float | None] = [None] * count
                for j, v in pose.items():
                    if 1 <= j <= count:
                        deg[j - 1] = v
                link.set_targets(deg)

            def still_on() -> str:
                if not link.snapshot()["connected"]:
                    return "the robot disconnected"
                if link.estopped:
                    return "E-STOP"
                held = self._held(cols)
                if held:
                    return f"gravity hold on {held}"
                on = self._enabled()
                off = [j for j in cols if j not in on]
                return ("torque went off on " + ", ".join(f"J{n}" for n in off)) if off else ""

            # 1. lead-in: to the take's first pose, slowly, eased at both ends
            dist = max(abs(first[cols[j]] - now.get(j, first[cols[j]])) for j in play)
            lead = max(LEAD_MIN_S, dist / LEAD_SPEED)
            t0 = time.monotonic()
            while not self._stop.is_set():
                u = min(1.0, (time.monotonic() - t0) / lead)
                e = u * u * (3 - 2 * u)
                start = {j: now.get(j, first[cols[j]]) for j in play}
                send({j: start[j] + (first[cols[j]] - start[j]) * e for j in play})
                if u >= 1.0:
                    break
                why = still_on()
                if why:
                    self._set("error", f"Stopped: {why}")
                    return
                time.sleep(1.0 / PLAY_HZ)
            # 2. the take, on its own clock (slower when speed < 1)
            self._set("playing")
            t0 = time.monotonic()
            dur = take.duration_ms / 1000.0 / speed
            n = 0
            while not self._stop.is_set():
                t = time.monotonic() - t0
                with self._lock:
                    self._t = min(t, dur)
                pose = take.pose_at(take.times[0] + t * speed * 1000.0)
                send({j: pose[cols[j]] for j in play})
                if t >= dur:
                    break
                n += 1
                if n % 10 == 0:
                    why = still_on()
                    if why:
                        self._set("error", f"Stopped: {why}")
                        return
                time.sleep(max(0.0, t0 + n / PLAY_HZ - time.monotonic()))
            if self._stop.is_set():
                self._set("stopped", "Stopped: the joints hold where they got to")
            else:
                self._set("done", "Done: holding the last pose")
        except Exception as e:     # noqa: BLE001 - shown in the tab, never a crash
            self._set("error", f"Stopped: {e}")
        finally:
            link.target_hz = old_hz
