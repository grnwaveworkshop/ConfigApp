"""The Pad (0.30.0): buttons you set up yourself, each running one or more of the robot's actions
in a row. Pure logic, no UI (pad_page.py draws it).

A button is a label and a list of actions in the robot's own words (its events.ini vocabulary):
seq:nod, play:REC_005, auto:on,4, park, stop... `wait 1.5` pauses on the PC. The runner sends them
one after another; after seq: or play: it waits for the board's player to finish (<KJR>, CanBench
0.7.0+) before the next one, then waits the button's gap. A robot without <KJR> (Orchestron) gets
the sequence's length from the local sequences.ini instead, when it is there.

The other way to chain sequences needs no PC: a sequence of sequences in sequences.ini, using the
Sequencer's clips (`s1 = 0 seq nod`, `s2 = 6000 seq shake`), played with one seq:.

Buttons are kept per robot in takes/<robot>/pad.json, next to sequences.ini.

Presets (0.31.0): Save pose as preset reads the joints' angles now and writes them as a one-pose
sequence, [sequence.pose_NAME], into the local sequences.ini, with a button that plays it. The
board moves to a sequence's first pose at play.leadSpeed, so playing it goes to the pose and holds
there; it works with no PC too (seq:pose_NAME from events, RC or AUTO). The card is written only
with every joint off (CanBench), so the page uploads sequences.ini at the next park.
"""
from __future__ import annotations

import json
import re
import threading
import time
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from pathlib import Path

import takeproc as tp

PAD_FILE = "pad.json"
PAD_FORMAT = "droid-config-pad"
WAITS_FOR_PLAY = ("seq:", "play:")
START_WAIT_S = 2.0          # a play not seen starting by then: it ended at once (or was refused)
MAX_PLAY_S = 600.0          # give up waiting for one play after this long
LEAD_IN_S = 1.5             # added to a sequence's length when there is no <KJR> to ask
_WAIT = re.compile(r"^wait\s+(\d+(?:\.\d+)?)\s*s?$", re.I)
# the gestures made from the lamp configurator (RobotArm/tools/gestures), labelled
GESTURE_LABELS = {"nod": "Nod yes", "shake": "Shake no", "tilt": "Curious tilt",
                  "look_around": "Look around", "scan_desk": "Scan the desk", "wake_up": "Wake up"}


@dataclass
class PadButton:
    label: str
    actions: list[str] = field(default_factory=list)
    gap_ms: int = 500           # between this button's actions

    def summary(self) -> str:
        if not self.actions:
            return "(no actions)"
        s = ", ".join(self.actions)
        return s if len(s) <= 34 else s[:33] + "…"


def parse_actions(text: str) -> list[str]:
    """One action a line, or several on a line split by ';' (an action may hold commas: auto:on,4)."""
    out = []
    for line in text.replace("\r", "").split("\n"):
        for part in line.split(";"):
            part = part.strip()
            if part and not part.startswith("#"):
                out.append(part)
    return out


def wait_seconds(action: str) -> float | None:
    """`wait 1.5` -> 1.5 (a pause on the PC); None for a robot action."""
    m = _WAIT.match(action.strip())
    return float(m.group(1)) if m else None


def load_pad(path: Path) -> list[PadButton]:
    if not path.is_file():
        return []
    d = json.loads(path.read_text(encoding="utf-8"))
    items = d.get("buttons", []) if isinstance(d, dict) else d
    out = []
    for b in items:
        if not isinstance(b, dict) or not str(b.get("label", "")).strip():
            continue
        acts = b.get("actions", [])
        acts = parse_actions(acts) if isinstance(acts, str) else [str(a).strip() for a in acts if str(a).strip()]
        gap = b.get("gap_ms", 500)
        out.append(PadButton(str(b["label"]).strip(), acts, max(0, min(60000, int(gap) if str(gap).isdigit() else 500))))
    return out


def save_pad(path: Path, buttons: list[PadButton]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps({"format": PAD_FORMAT, "version": 1, "buttons": [asdict(b) for b in buttons]},
                              indent=1) + "\n", encoding="utf-8")
    tmp.replace(path)


def default_pad(sequence_names: list[str]) -> list[PadButton]:
    """A first pad: the configurator gestures the local sequences.ini has, then a show of them in a row."""
    have = {n.lower(): n for n in sequence_names}
    out = [PadButton(label, [f"seq:{have[n]}"]) for n, label in GESTURE_LABELS.items() if n in have]
    show = [f"seq:{have[n]}" for n in ("wake_up", "nod", "tilt", "shake") if n in have]
    if len(show) >= 2:
        out.append(PadButton("Gesture show", show, 800))
    return out


# --------------------------------------------------------------------------- presets
PRESET_PREFIX = "pose_"
PRESET_HOLD_MS = 500        # one still step after the start pose, so the sequence has a length
FRESH_S = 1.0               # telemetry older than this is not "now"


def preset_name(label: str) -> str:
    """'Look at desk' -> pose_look_at_desk (a [sequence.NAME] name; the prefix keeps presets apart
    from gestures, so a preset can't overwrite wake_up)."""
    word = re.sub(r"[^a-z0-9_-]+", "_", label.strip().lower()).strip("_")
    if not word:
        raise ValueError("Give the preset a name")
    if word.startswith(PRESET_PREFIX):
        word = word[len(PRESET_PREFIX):] or word
    return tp.seq_name(PRESET_PREFIX + word)


def pose_from_snapshot(snap: dict) -> tuple[dict[int, float], dict[int, str]]:
    """(angle of every joint, joint names) from JointLink.snapshot(); ValueError when the robot
    isn't sending live angles."""
    if not snap or not snap.get("connected"):
        raise ValueError("Not connected")
    age = snap.get("telemetryAge")
    if age is None or age > FRESH_S:
        raise ValueError("No live joint angles (telemetry off or stale): connect and wait a second")
    pose, names = {}, {}
    for j in snap.get("joints", []):
        if j.get("pos") is None or j.get("pos") != j.get("pos"):
            raise ValueError(f"J{j.get('n')} has no angle")
        pose[int(j["n"])] = round(float(j["pos"]), 1)
        if j.get("name"):
            names[int(j["n"])] = str(j["name"])
    if not pose:
        raise ValueError("The robot has no joints")
    return pose, names


def preset_section(label: str, pose: dict[int, float], names: dict[int, str] | None = None,
                   source: str = "") -> tuple[str, str]:
    """(sequence name, its [sequence.pose_NAME] section): every joint at its angle, then held."""
    name = preset_name(label)
    keys = {j: [(0, v), (PRESET_HOLD_MS, v)] for j, v in sorted(pose.items())}
    src = [source or "a pose saved on the Pad",
           "pose: " + ", ".join(f"J{j} {v:.1f}" for j, v in sorted(pose.items()))]
    m = tp.Motion(sorted(pose), keys, "pchip", name, "hold", dict(names or {}), src)
    return name, tp.sequence_ini(m)


def add_preset_button(buttons: list[PadButton], label: str, name: str) -> bool:
    """A button that plays seq:NAME, unless one already plays exactly that. True = added."""
    act = f"seq:{name}"
    if any(b.actions == [act] for b in buttons):
        return False
    buttons.append(PadButton(label.strip(), [act]))
    return True


class PadRunner:
    """Runs one button's actions in a row on a thread. Starting another button, or stop(), ends
    the one running (between actions, or while it waits; a play already on the board is the
    board's: send `stop` to end it, as the page's Stop does).

    do_action(cmd) -> (ok, message): send one action to the robot.
    play_state() -> the board's player state (0 idle, else playing) or None when the robot can't
    say (no <KJR>); then a seq:'s length comes from durations_s(name), if it knows it.
    """

    def __init__(self, do_action: Callable[[str], tuple[bool, str]],
                 play_state: Callable[[], int | None],
                 durations_s: Callable[[str], float | None] | None = None,
                 poll_s: float = 0.1) -> None:
        self._do = do_action
        self._state = play_state
        self._dur = durations_s or (lambda _n: None)
        self._poll = poll_s
        self._lock = threading.Lock()
        self._cancel = threading.Event()
        self._thread: threading.Thread | None = None
        self._token = 0
        self.status = ""            # what it is doing, for the page
        self.running = ""           # the button's label, "" = idle
        self.log: list[str] = []    # actions sent, in order (tests, and the page's last line)

    def start(self, button: PadButton) -> None:
        self.stop()
        with self._lock:
            self._cancel = threading.Event()
            cancel = self._cancel
            self.running = button.label
            self._token += 1
            self._thread = threading.Thread(target=self._run, args=(button, cancel, self._token), daemon=True)
            self._thread.start()

    def stop(self, join: bool = True) -> None:
        with self._lock:
            self._cancel.set()
            t = self._thread
        if join and t is not None and t is not threading.current_thread():
            t.join(timeout=2.0)

    def wanted(self) -> bool:
        """False once stop() was called: an action that still waits for the link then isn't sent."""
        return not self._cancel.is_set()

    def busy(self) -> bool:
        t = self._thread
        return t is not None and t.is_alive()

    def _sleep(self, s: float, cancel: threading.Event) -> bool:
        """Wait s seconds; False if cancelled."""
        return not cancel.wait(max(0.0, s))

    def _wait_play(self, action: str, cancel: threading.Event) -> bool:
        """After seq:/play:, until the board's player is idle again. False if cancelled."""
        try:
            st = self._state()
        except Exception:  # noqa: BLE001 - a missed reply: treat as unknown
            st = None
        if st is None:
            name = action.split(":", 1)[1].strip()
            d = self._dur(name) if action.lower().startswith("seq:") else None
            return self._sleep(d + LEAD_IN_S, cancel) if d else True
        t0 = time.monotonic()
        seen = st != 0
        while True:
            if cancel.is_set():
                return False
            if time.monotonic() - t0 > MAX_PLAY_S:
                return True
            try:
                st = self._state()
            except Exception:  # noqa: BLE001
                st = None
            if st:
                seen = True
            elif st == 0 and (seen or time.monotonic() - t0 > START_WAIT_S):
                return True
            if not self._sleep(self._poll, cancel):
                return False

    def _run(self, b: PadButton, cancel: threading.Event, token: int) -> None:
        n = len(b.actions)
        try:
            for i, act in enumerate(b.actions):
                if cancel.is_set():
                    self.status = f"{b.label}: stopped"
                    return
                step = f"{b.label} ({i + 1}/{n}): {act}" if n > 1 else f"{b.label}: {act}"
                w = wait_seconds(act)
                if w is not None:
                    self.status = step
                    if not self._sleep(w, cancel):
                        self.status = f"{b.label}: stopped"
                        return
                    continue
                self.status = step
                self.log.append(act)
                try:
                    ok, msg = self._do(act)
                except Exception as e:  # noqa: BLE001 - the link went down, a timeout
                    ok, msg = False, str(e)
                if not ok:
                    self.status = f"✗ {b.label}: {act}: {msg or 'refused'}"
                    return
                if act.lower().startswith(WAITS_FOR_PLAY):
                    self.status = step + " (playing)"
                    if not self._wait_play(act, cancel):
                        self.status = f"{b.label}: stopped"
                        return
                if i < n - 1 and not self._sleep(b.gap_ms / 1000.0, cancel):
                    self.status = f"{b.label}: stopped"
                    return
            self.status = f"✓ {b.label}: done"
        finally:
            with self._lock:
                if token == self._token:
                    self.running = ""
