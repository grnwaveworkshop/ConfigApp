"""Data models: param descriptors + telemetry, shared across the robot family.

Wire values are raw integers (each firmware's x10/x100/x1000 storage
conventions where they apply). The display scale comes from the firmware itself
when its <KN> descriptor carries one (6th field, BallBot v0.6.83+); only older
firmware falls back to the per-profile SCALE table. Telemetry field layout is
read from `profiles.active` (see profiles/__init__.py), which client.py sets
after a param sweep auto-detects which robot is connected.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import profiles


# Scales reported by the firmware in the last param sweep, keyed by config key.
# Filled by client.refresh_params(); authoritative over profiles.active.SCALE.
FW_SCALE: dict[str, int] = {}


def scale_for_key(key: str) -> int:
    s = FW_SCALE.get(key)
    if s is not None:
        return s
    return profiles.active.SCALE.get(key, 1)   # legacy firmware without a scale field


@dataclass
class ParamInfo:
    id: int
    key: str
    vmin: int
    vmax: int
    value: int
    fw_scale: int | None = None     # from the firmware's <KN> descriptor, if it sends one

    @property
    def group(self) -> str:
        """Top-level key prefix - the only thing the UI needs to page params;
        see pages.py. Purely derived from the key string, so a new prefix in
        any project's ConfigParams.def shows up automatically with no app change."""
        return self.key.split(".")[0]

    @property
    def scale(self) -> int:
        return self.fw_scale if self.fw_scale else scale_for_key(self.key)

    def human(self, raw: int | None = None) -> float:
        v = self.value if raw is None else raw
        return v / self.scale


@dataclass
class TextInfo:
    """A text key (<KX##>, BallBot 0.7.9+): a name, not a number, e.g. ctrl.policy.file. `choices`
    are the values the firmware offers (the app shows a dropdown); empty = free text. `status` is
    what the firmware did with the value (loaded, waiting for the disarm, refused and why)."""
    id: int
    key: str
    value: str
    status: str = ""
    description: str = ""
    choices: list[str] = field(default_factory=list)

    @property
    def group(self) -> str:
        return self.key.split(".")[0]


@dataclass
class TelemetryFrame:
    raw: dict[str, float] = field(default_factory=dict)

    @classmethod
    def parse(cls, args: list[str]) -> "TelemetryFrame":
        """Walk profiles.active.TELEMETRY_GROUPS in order, consuming
        len(fields) args per group whose bit is set in the mask (3rd field)."""
        def as_float(s: str) -> float:
            try:
                return float(s)
            except ValueError:
                return float("nan")

        d: dict[str, float] = {}
        if len(args) < 3:
            return cls(raw=d)
        d["ms"] = as_float(args[0])
        d["mode"] = as_float(args[1])
        mask = int(as_float(args[2]))
        d["mask"] = mask

        idx = 3
        for _name, bit, fields in profiles.active.TELEMETRY_GROUPS:
            if not (mask & bit):
                continue
            for f in fields:
                if idx < len(args):
                    d[f] = as_float(args[idx])
                idx += 1
        return cls(raw=d)

    def get(self, name: str, default: float = 0.0) -> float:
        return self.raw.get(name, default)

    @property
    def mode_name(self) -> str:
        return profiles.active.MODE_NAMES.get(int(self.raw.get("mode", -1)), "?")

    @property
    def status(self) -> int | None:
        """What the droid is doing (Orchestron 2.47.0+, telemetry 0x40000); None = not in the frame."""
        v = self.raw.get(getattr(profiles.active, "STATUS_FIELD", ""))
        return None if v is None or v != v else int(v)


@dataclass
class ProfilerStatus:
    """<KQ> (Orchestron 2.34+): the loop profiler and the audio interrupt's load."""
    sections: int
    enabled: bool
    auto_report: bool           # the robot prints a report on its console every 5 s
    audio_cpu: float = 0.0      # % of the CPU in the audio interrupt, now and the max
    audio_cpu_max: float = 0.0
    blocks: int = 0             # audio memory blocks in use, the max, and how many there are
    blocks_max: int = 0
    blocks_total: int = 0


@dataclass
class ProfileSection:
    """<KQ##>: one part of the robot's main loop. Times in microseconds; 0 = no data yet."""
    id: int
    name: str
    calls: int
    dur_min: int
    dur_avg: int
    dur_max: int
    period_min: int
    period_avg: int
    period_max: int


@dataclass
class JointInfo:
    """<KJ#> (CanBench): one joint. Angles in joint degrees."""
    n: int
    label: str              # "J2 RS00 XTC1#2", "J1 off", "J4 EL05 sim"
    state: int              # 0 off, 1 no reply, 2 ready, 3 enabled, 4 fault, 5 bad config
    pos: float
    vmin: float
    vmax: float
    home: float
    goal: float
    note: str = ""          # fault / bad-config reason, else "last fault: ..." (CanBench 0.1.0+ after 2026-11-28)
    name: str = ""          # joint.jN.name from <KJN> (CanBench 0.5.0+), "" = none


@dataclass
class BoardAuto:
    """<KJA> (CanBench 0.9.0+): AUTO, alive motion on the board."""
    state: int              # 0 off, 1 entering, 2 running, 3 fading out
    style: int              # 1 random, 2 spring, 3 noise, 4 look around; 0 when off
    mask: int               # the joints it moves
    ms: int                 # since it started
    amount: int             # arm.auto.amount (%)
    pace: int               # arm.auto.pace (%)
    msg: str = ""           # its last word: how it started, how it ended

    STATES = ("off", "entering", "running", "fading out")
    STYLES = {1: "Random move and pause", 2: "Spring", 3: "Smooth noise", 4: "Look around"}

    @property
    def on(self) -> bool:
        return self.state != 0

    def summary(self) -> str:
        if not self.state:
            return "AUTO off"
        st = self.STATES[self.state] if 0 <= self.state < 4 else str(self.state)
        joints = " ".join(f"J{k}" for k in range(1, 7) if self.mask & (1 << (k - 1)))
        return f"AUTO {st}: {self.STYLES.get(self.style, self.style)} on {joints}, {self.ms // 1000} s"


@dataclass
class BoardTakes:
    """<KJR> (CanBench 0.7.0+, Orchestron 2.50.0+): the board's recorder, player and logger."""
    rec_state: int          # 0 idle, 1 recording, 2 waiting for every joint off to write, 3 writing
    rec_frames: int
    rec_ms: int
    rec_file: str           # the last take written, "REC/REC_005.csv", "" = none since power-up
    play_state: int         # 0 idle, 1 loading (CanBench), 2 lead-in, 3 playing
    play_name: str          # "REC_005.csv" (Orchestron: "REC_005") or a sequence's name, "" = idle
    play_ms: int
    play_dur_ms: int
    play_mask: int
    log_state: int          # as rec_state
    log_rows: int
    log_file: str
    play_msg: str = ""      # the player's last word (CanBench 0.7.3+): why a play didn't start, how it ended

    REC_STATES = ("idle", "recording", "waiting for torque off to write", "writing")
    PLAY_STATES = ("idle", "loading", "lead-in", "playing")

    def summary(self) -> str:
        rec = self.REC_STATES[self.rec_state] if 0 <= self.rec_state < 4 else str(self.rec_state)
        play = self.PLAY_STATES[self.play_state] if 0 <= self.play_state < 4 else str(self.play_state)
        log = self.REC_STATES[self.log_state] if 0 <= self.log_state < 4 else str(self.log_state)
        parts = [f"rec {rec}" + (f" {self.rec_frames} frames ({self.rec_ms / 1000:.1f} s)" if self.rec_state else "")]
        parts.append(f"play {play}" + (f" {self.play_name} {self.play_ms / 1000:.1f}/{self.play_dur_ms / 1000:.1f} s"
                                       if self.play_state else ""))
        parts.append(f"log {log}" + (f" {self.log_rows} rows" if self.log_state else ""))
        return ", ".join(parts)
