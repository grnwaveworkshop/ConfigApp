"""Take processing on the PC: smooth a recorded take, simplify it to keyframes, merge takes, and
write the result as a sequence the board plays or the sequence editor loads.

A take (takes.py: REC_NNN.csv, recorded on the board or by ConfigApp) is every joint's angle 100
times a second. Most of that is redundant: a hand move is a few smooth swings, so a curve through
a few keyframes redraws it to within a fraction of a degree. The pipeline:

    take --smooth--> take --trim_still--> take --simplify--> Motion --concat / layer / retime-->
         Motion --> sequences.ini section (the board: seq:NAME)
                --> Motion Studio JSON (edit, then back again: motion_from_json)
                --> a take again (to_take: play it as a take, or compare)

Curves are the ones the board (CanBench KeyTrack), the lamp configurator and Motion Studio draw:
linear, ease, catmull, pchip, natural, through each joint's keys, resting (speed 0) at the ends
and next to a pause. Track below is the same maths as KeyTrack.cpp, so what simplify measures is
what the board plays.

A Motion is keyframes for each joint on one timeline; each joint keeps only the keys its own
move needs. In sequences.ini each joint gets a step for each move it makes: `sN = start jN
target duration`, the target reached at start + duration; a joint that doesn't move between two
of its keys gets no step (the board holds it). The first steps (`s = 0 jN angle 0`) are the start
pose: the board eases there at play.leadSpeed before the sequence starts. The editors' poses are
every joint at the union of the key times. Sequencer 1.2 takes up to 4096 steps a sequence and
CanBench a sequences.ini of up to 128 KB; Motion Studio up to 200 poses, each move at least 0.1 s.

Command line:
    py takeproc.py takes/CanBench/REC_005.csv --smooth 4 --tol 0.5 --name wave --ini sequences.ini --json wave.json
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path

from takes import Take, TakeError, read_take
from version import __version__

CURVES = ("linear", "ease", "catmull", "pchip", "natural")
MAX_STEPS = 4096             # droid-libs Sequencer 1.2: steps a sequence (was 256)
MAX_INI_BYTES = 131072       # CanBench 0.7.1: the largest sequences.ini it reads or takes (was 32 KB)
MAX_STEP_MS = 65535          # a step's duration is 16 bits
MAX_POSES = 200              # Motion Studio and the lamp configurator load up to 200 poses
MIN_MOVE_MS = 100            # their shortest move (0.1 s)
NAME_LEN = 31                # [sequence.NAME]: 31 characters


# ----------------------------------------------------------------------------- curves
class Track:
    """One joint's curve through its keys (ms, degrees): CanBench KeyTrack, in Python."""

    def __init__(self, times, values, curve: str = "pchip") -> None:
        if curve not in CURVES:
            raise ValueError(f"curve must be one of {', '.join(CURVES)}, not {curve!r}")
        self.t = [float(x) for x in times]
        self.v = [float(x) for x in values]
        if not self.t or len(self.t) != len(self.v):
            raise ValueError("a track needs keys, one value each")
        if any(not b > a for a, b in zip(self.t, self.t[1:])):
            raise ValueError("key times must increase")
        self.curve = curve
        self.m = self._slopes()

    def _seg(self, i: int) -> float:
        return (self.v[i + 1] - self.v[i]) / (self.t[i + 1] - self.t[i])

    def _pinned(self, i: int) -> bool:
        """At rest here: an end, or next to a segment where the joint doesn't move."""
        n = len(self.t)
        return i == 0 or i + 1 >= n or self._seg(i - 1) == 0.0 or self._seg(i) == 0.0

    def _slopes(self) -> list[float]:
        n, t = len(self.t), self.t
        m = [0.0] * n
        if self.curve in ("linear", "ease") or n < 3:
            return m
        if self.curve == "natural":
            # each run of unpinned keys: m[k-1]/h0 + 2 m[k] (1/h0 + 1/h1) + m[k+1]/h1 = 3 (d0/h0 + d1/h1)
            k = 1
            while k + 1 < n:
                if self._pinned(k):
                    k += 1
                    continue
                s = k
                while k + 1 < n and not self._pinned(k):
                    k += 1
                e = k - 1
                cp = [0.0] * n
                for q in range(s, e + 1):
                    h0, h1 = t[q] - t[q - 1], t[q + 1] - t[q]
                    a = 0.0 if q == s else 1.0 / h0
                    b = 2.0 * (1.0 / h0 + 1.0 / h1)
                    c = 0.0 if q == e else 1.0 / h1
                    r = 3.0 * (self._seg(q - 1) / h0 + self._seg(q) / h1)
                    c_prev = 0.0 if q == s else cp[q - 1]
                    d_prev = 0.0 if q == s else m[q - 1]
                    den = b - a * c_prev
                    cp[q] = c / den
                    m[q] = (r - a * d_prev) / den
                for q in range(e - 1, s - 1, -1):
                    m[q] -= cp[q] * m[q + 1]
            return m
        for i in range(1, n - 1):
            if self._pinned(i):
                continue
            h0, h1 = t[i] - t[i - 1], t[i + 1] - t[i]
            d0, d1 = self._seg(i - 1), self._seg(i)
            if self.curve == "catmull":
                m[i] = (h0 * d0 + h1 * d1) / (h0 + h1)
            elif (d0 > 0) == (d1 > 0):          # PCHIP (Fritsch-Butland); 0 where the joint turns back
                m[i] = (3 * h0 + 3 * h1) / ((2 * h1 + h0) / d0 + (h1 + 2 * h0) / d1)
        return m

    @property
    def duration(self) -> float:
        return self.t[-1] - self.t[0]

    def segment(self, t: float) -> int:
        return max(0, min(len(self.t) - 2, bisect.bisect_right(self.t, t) - 1))

    def eval_in(self, i: int, t: float) -> float:
        """The value at t, in segment i (t[i] <= t <= t[i+1])."""
        A, B = self.v[i], self.v[i + 1]
        h = self.t[i + 1] - self.t[i]
        u = (t - self.t[i]) / h
        if self.curve == "linear":
            return A + (B - A) * u
        if self.curve == "ease":
            return A + (B - A) * u * u * (3 - 2 * u)
        u2 = u * u
        u3 = u2 * u
        return ((2 * u3 - 3 * u2 + 1) * A + (u3 - 2 * u2 + u) * h * self.m[i]
                + (-2 * u3 + 3 * u2) * B + (u3 - u2) * h * self.m[i + 1])

    def eval(self, t: float) -> float:
        if len(self.t) == 1 or t <= self.t[0]:
            return self.v[0]
        if t >= self.t[-1]:
            return self.v[-1]
        return self.eval_in(self.segment(t), t)

    def rate(self, t: float) -> float:
        """deg/s at t."""
        n = len(self.t)
        if n < 2 or t <= self.t[0] or t >= self.t[-1]:
            return 0.0
        i = self.segment(t)
        A, B = self.v[i], self.v[i + 1]
        h = self.t[i + 1] - self.t[i]
        u = (t - self.t[i]) / h
        u2 = u * u
        if self.curve == "linear":
            per_ms = (B - A) / h
        elif self.curve == "ease":
            per_ms = (B - A) * 6 * u * (1 - u) / h
        else:
            per_ms = ((6 * u2 - 6 * u) * A + (3 * u2 - 4 * u + 1) * h * self.m[i]
                      + (-6 * u2 + 6 * u) * B + (3 * u2 - 2 * u) * h * self.m[i + 1]) / h
        return per_ms * 1000.0


# ----------------------------------------------------------------------------- the motion
Key = tuple[int, float]       # (ms, degrees)


@dataclass
class Motion:
    """Keyframes for each joint on one timeline: keys[j] = [(ms, deg), ...], times increasing.
    Each joint keeps only the keys its own move needs (that is what costs steps); the editors'
    poses are every joint at the union of the key times (poses())."""
    joints: list[int]
    keys: dict[int, list[Key]]
    curve: str = "pchip"
    name: str = "take"
    end: str = "hold"
    names: dict[int, str] = field(default_factory=dict)
    source: list[str] = field(default_factory=list)       # how it was made, for the file comments
    max_err: float = 0.0                                  # simplify: worst distance from the take (deg)
    limited: str = ""                                     # simplify: why it stopped before the tolerance

    @property
    def duration_ms(self) -> int:
        return max((ks[-1][0] for ks in self.keys.values() if ks), default=0)

    @property
    def times(self) -> list[int]:
        """Every joint's key times, together."""
        return sorted({t for ks in self.keys.values() for t, _v in ks})

    def track(self, j: int) -> Track:
        ks = self.keys[j]
        return Track([t for t, _ in ks], [v for _, v in ks], self.curve)

    def tracks(self) -> dict[int, Track]:
        return {j: self.track(j) for j in self.joints}

    def pose_at(self, t_ms: float) -> list[float]:
        trs = self.tracks()
        return [trs[j].eval(t_ms) for j in self.joints]

    def poses(self, min_gap_ms: int = 0) -> tuple[list[int], list[list[float]]]:
        """All joints at the key times (closer than min_gap_ms: the later dropped, the last kept)."""
        times = self.times
        if min_gap_ms > 0 and len(times) > 2:
            kept = [times[0]]
            for t in times[1:]:
                if t - kept[-1] >= min_gap_ms:
                    kept.append(t)
            if kept[-1] != times[-1]:
                if len(kept) > 1 and times[-1] - kept[-2] >= min_gap_ms:
                    kept[-1] = times[-1]
                else:
                    kept.append(times[-1])
            times = kept
        trs = self.tracks()
        return times, [[_r1(trs[j].eval(t)) for j in self.joints] for t in times]

    def step_count(self) -> int:
        """Steps in sequences.ini: the start pose, then one per joint per move it makes."""
        return len(self.joints) + sum(_moves(ks) for ks in self.keys.values())

    def to_take(self, rate_hz: float = 100.0) -> Take:
        """The curves sampled as a take (tenths of a degree when written)."""
        trs = self.tracks()
        dur = self.duration_ms
        n = max(1, int(round(dur * rate_hz / 1000.0)))
        times = [int(round(dur * i / n)) for i in range(n + 1)]
        rows = [[_r1(trs[j].eval(t)) for j in self.joints] for t in times]
        meta = {"robot": "CanBench", "rec.end": "processed",
                "rec.names": ",".join(_word(self.names.get(j, f"J{j}")) for j in self.joints)}
        return Take(list(self.joints), times, rows, meta)

    def copy(self, **changes) -> "Motion":
        m = Motion(list(self.joints), {j: list(ks) for j, ks in self.keys.items()}, self.curve, self.name,
                   self.end, dict(self.names), list(self.source), self.max_err, self.limited)
        for k, v in changes.items():
            setattr(m, k, v)
        return m


def _moves(ks: list[Key]) -> int:
    return sum(1 for (_a, x), (_b, y) in zip(ks, ks[1:]) if x != y)


def _r1(v: float) -> float:
    return round(v * 10.0) / 10.0


def _word(s: str) -> str:
    return re.sub(r"[\s,]+", "_", str(s).strip()) or "-"


def seq_name(s: str) -> str:
    """A [sequence.NAME] name: letters, digits, _ and -, up to 31."""
    return (re.sub(r"[^A-Za-z0-9_-]", "_", str(s or "").strip()) or "take")[:NAME_LEN]


def _names_of(take: Take) -> dict[int, str]:
    names = take.meta.get("rec.names", "")
    parts = names.split(",") if names else []
    return {j: parts[c] for c, j in enumerate(take.joints) if c < len(parts) and parts[c] not in ("", "-")}


def _tidy(ks: list[Key]) -> list[Key]:
    """Keys rounded to 0.1 deg, times increasing (a later key at the same time wins), and the
    keys inside a still stretch dropped (only its ends shape the curve: it rests there anyway)."""
    out: list[Key] = []
    for t, v in sorted(ks, key=lambda k: k[0]):
        v = _r1(v)
        if out and t <= out[-1][0]:
            out[-1] = (out[-1][0], v)
            continue
        out.append((int(t), v))
    i = 1
    while i < len(out) - 1:
        if out[i - 1][1] == out[i][1] == out[i + 1][1]:
            del out[i]
        else:
            i += 1
    return out


# ----------------------------------------------------------------------------- take processing
def clean(take: Take) -> Take:
    """Times from 0, rows whose time doesn't move on dropped (a duplicate frame)."""
    if not take.times:
        raise TakeError("an empty take")
    t0 = take.times[0]
    times, rows = [], []
    for t, row in zip(take.times, take.rows):
        if times and t - t0 <= times[-1]:
            continue
        times.append(t - t0)
        rows.append(list(row))
    if len(times) < 2:
        raise TakeError("fewer than two frames")
    return Take(list(take.joints), times, rows, dict(take.meta), take.path)


def smooth(take: Take, cutoff_hz: float = 4.0) -> Take:
    """Hand tremor and sensor noise out, the move kept: each frame becomes a Gaussian-weighted
    straight-line fit of the frames around it. Zero phase (no lag), and an end keeps its trend.
    cutoff_hz is where the response is down 3 dB (sigma = 0.1325 / cutoff_hz); hand moves are
    under 2-3 Hz, tremor 8-12 Hz. 0 = unchanged."""
    take = clean(take)
    if cutoff_hz <= 0:
        return take
    sigma = 0.1325 / cutoff_hz * 1000.0      # ms
    reach = 3.0 * sigma
    T, R, n, nj = take.times, take.rows, len(take.times), len(take.joints)
    out = []
    lo = hi = 0
    for i in range(n):
        ti = T[i]
        while T[lo] < ti - reach:
            lo += 1
        while hi < n and T[hi] <= ti + reach:
            hi += 1
        sw = swx = swxx = 0.0
        swy = [0.0] * nj
        swxy = [0.0] * nj
        for k in range(lo, hi):
            x = T[k] - ti
            w = math.exp(-0.5 * (x / sigma) ** 2)
            sw += w
            swx += w * x
            swxx += w * x * x
            row = R[k]
            for c in range(nj):
                swy[c] += w * row[c]
                swxy[c] += w * x * row[c]
        den = sw * swxx - swx * swx
        if den > 1e-9 * sw * sw:
            out.append([(swxx * swy[c] - swx * swxy[c]) / den for c in range(nj)])
        else:
            out.append([swy[c] / sw for c in range(nj)])
    meta = dict(take.meta)
    meta["proc.smooth"] = f"{cutoff_hz:g}Hz"
    return Take(list(take.joints), list(T), out, meta, take.path)


def trim_still(take: Take, speed: float = 3.0, keep_ms: int = 250) -> Take:
    """Cut the still time at the start and the end (before the hand moved the arm, after it let
    go): frames where every joint is under `speed` deg/s, keeping keep_ms of it at each end."""
    take = clean(take)
    T, R = take.times, take.rows

    def moving(i: int) -> bool:
        dt = (T[i + 1] - T[i]) / 1000.0
        return any(abs(b - a) / dt > speed for a, b in zip(R[i], R[i + 1]))

    first = next((i for i in range(len(T) - 1) if moving(i)), None)
    if first is None:
        return take
    last = next(i for i in range(len(T) - 2, -1, -1) if moving(i)) + 1
    t_start = max(0, T[first] - keep_ms)
    t_end = min(T[-1], T[last] + keep_ms)
    keep = [i for i in range(len(T)) if t_start <= T[i] <= t_end]
    if len(keep) < 2 or (keep[0] == 0 and keep[-1] == len(T) - 1):
        return take
    t0 = T[keep[0]]
    meta = dict(take.meta)
    meta["proc.trim"] = f"{T[keep[0]]}-{T[keep[-1]]}ms"
    return Take(list(take.joints), [T[i] - t0 for i in keep], [list(R[i]) for i in keep], meta, take.path)


@dataclass
class _Lane:
    """simplify: one joint's keys (frame numbers), their values and each segment's
    (worst error, frame to split at or -1, that frame's error)."""
    joint: int
    col: int
    keys: list[int]
    vals: list[float]
    tr: Track | None = None
    segs: list = field(default_factory=list)


def simplify(take: Take, tol: float = 0.5, curve: str = "pchip", min_gap_ms: int = MIN_MOVE_MS,
             max_keys: int = MAX_POSES, max_steps: int = MAX_STEPS, max_gap_ms: int = 60000,
             name: str = "", keep_still: bool = False) -> Motion:
    """The fewest keyframes whose curves stay within tol degrees of the take.

    Each joint starts with its first and last frames and gets the frame furthest from its curve
    added, worst joint first, until every joint is within tol, or the poses (the key times of all
    joints together) would pass max_keys (the editors' 200), or the steps would pass max_steps
    (the Sequencer's 256). Keys are at least min_gap_ms apart, and a key near one another joint
    already has (within min_gap_ms / 2) goes at that same time, so the poses stay few. Keys are
    frames, rounded to 0.1 deg as sequences.ini writes them, measured on the curve the board
    plays (natural picks its keys with pchip: its slopes reach along a whole run).

    A joint whose angle never changes in the take (not connected, or off) is left out unless
    keep_still: the board would refuse a sequence that names a joint with torque off."""
    if curve not in CURVES:
        raise ValueError(f"curve must be one of {', '.join(CURVES)}")
    take = clean(take)
    T, R, n, nj = take.times, take.rows, len(take.times), len(take.joints)
    pick = "pchip" if curve == "natural" else curve
    cols = [c for c in range(nj) if keep_still or len({R[k][c] for k in range(n)}) > 1]
    if not cols:
        raise TakeError("no joint moves in this take")
    lanes: list[_Lane] = []
    for c in cols:
        keys = [0, n - 1]
        i = 0
        while i < len(keys) - 1:                     # no move longer than a step's 16-bit duration
            a, b = keys[i], keys[i + 1]
            if T[b] - T[a] > max_gap_ms and b - a > 1:
                m = max(a + 1, min(b - 1, bisect.bisect_right(T, T[a] + max_gap_ms) - 1))
                keys.insert(i + 1, m)
            i += 1
        lanes.append(_Lane(take.joints[c], c, keys, [_r1(R[k][c]) for k in keys]))
    used: dict[int, int] = {}                        # frame -> how many joints have a key there
    for L in lanes:
        for k in L.keys:
            used[k] = used.get(k, 0) + 1

    def seg_eval(L: _Lane, s: int) -> tuple[float, int, float]:
        a, b, c = L.keys[s], L.keys[s + 1], L.col
        worst, split, split_err = 0.0, -1, -1.0
        ta, tb = T[a], T[b]
        for k in range(a + 1, b):
            e = abs(L.tr.eval_in(s, T[k]) - R[k][c])
            if e > worst:
                worst = e
            if e > split_err and T[k] - ta >= min_gap_ms and tb - T[k] >= min_gap_ms:
                split, split_err = k, e
        worst = max(worst, abs(L.vals[s] - R[a][c]), abs(L.vals[s + 1] - R[b][c]))
        return worst, split, split_err

    def rebuild(L: _Lane, lo: int = 0, hi: int | None = None) -> None:
        L.tr = Track([T[k] for k in L.keys], L.vals, pick)
        hi = len(L.keys) - 1 if hi is None else hi
        for s in range(max(0, lo), min(len(L.keys) - 1, hi)):
            L.segs[s] = seg_eval(L, s)

    for L in lanes:
        L.segs = [None] * (len(L.keys) - 1)
        rebuild(L)
    steps = len(lanes) + sum(_moves(list(zip(L.keys, L.vals))) for L in lanes)
    limited = ""
    while True:
        best, bs, be = None, -1, tol
        for L in lanes:
            for s, sg in enumerate(L.segs):
                if sg[1] >= 0 and sg[2] > be:
                    best, bs, be = L, s, sg[2]
        if best is None:
            break
        L, s = best, bs
        k = L.segs[s][1]
        a, b = L.keys[s], L.keys[s + 1]
        near = [q for q in used if abs(T[q] - T[k]) * 2 <= min_gap_ms and T[q] - T[a] >= min_gap_ms
                and T[b] - T[q] >= min_gap_ms and q != k]
        if near and k not in used:                   # another joint's key time, close by: share it
            q = min(near, key=lambda q: abs(T[q] - T[k]))
            if abs(L.tr.eval_in(s, T[q]) - R[q][L.col]) >= 0.5 * be:
                k = q
        if k not in used and len(used) >= max_keys:
            limited = f"stopped at {max_keys} poses"
            break
        before = _moves(list(zip(L.keys, L.vals)))
        L.keys.insert(s + 1, k)
        L.vals.insert(s + 1, _r1(R[k][L.col]))
        after = _moves(list(zip(L.keys, L.vals)))
        if steps - before + after > max_steps:
            del L.keys[s + 1], L.vals[s + 1]
            limited = f"stopped at {max_steps} steps"
            break
        steps += after - before
        used[k] = used.get(k, 0) + 1
        L.segs[s:s + 1] = [None, None]
        rebuild(L, s - 1, s + 3)                     # a key moves its neighbours' slopes
    keys = {L.joint: _tidy([(T[k], v) for k, v in zip(L.keys, L.vals)]) for L in lanes}
    joints = [L.joint for L in lanes]
    motion = Motion(joints, keys, curve, seq_name(name or (take.path.stem if take.path else "take")), "hold",
                    {j: v for j, v in _names_of(take).items() if j in keys})
    if curve == "natural":
        trs = motion.tracks()
        motion.max_err = max(abs(trs[L.joint].eval(T[k]) - R[k][L.col]) for L in lanes for k in range(n))
    else:
        motion.max_err = max(sg[0] for L in lanes for sg in L.segs)
    if not limited and motion.max_err > tol + 0.05:
        L, sg = max(((L, sg) for L in lanes for sg in L.segs), key=lambda x: x[1][0])
        s = L.segs.index(sg)
        a, b = L.keys[s], L.keys[s + 1]
        speed = abs(R[b][L.col] - R[a][L.col]) / max(1, T[b] - T[a]) * 1000.0
        limited = (f"keys {min_gap_ms} ms apart: J{L.joint}'s {speed:.0f} deg/s swing stays within "
                   f"{motion.max_err:.1f} deg")
    motion.limited = limited
    src = take.path.name if take.path else "a take"
    procs = [take.meta[k] for k in ("proc.smooth", "proc.trim") if k in take.meta]
    dropped = [take.joints[c] for c in range(nj) if c not in cols]
    motion.source.append(f"{src}{' (' + ', '.join(procs) + ')' if procs else ''}: {n} frames -> "
                         f"{len(motion.times)} poses, {motion.step_count()} steps, within {motion.max_err:.2f} deg "
                         f"({curve})" + (f"; {limited}" if limited else ""))
    if dropped:
        motion.source.append("left out (never moved): " + ", ".join(f"J{j}" for j in dropped))
    return motion


# ----------------------------------------------------------------------------- editing
def retime(m: Motion, speed: float) -> Motion:
    """Faster (speed > 1) or slower (< 1): every key's time divided by speed."""
    if speed <= 0:
        raise ValueError("speed must be above 0")
    keys = {}
    for j, ks in m.keys.items():
        out: list[Key] = []
        for t, v in ks:
            t2 = int(round(t / speed))
            if out and t2 <= out[-1][0]:
                t2 = out[-1][0] + 1
            out.append((t2, v))
        keys[j] = out
    return m.copy(keys=keys, source=m.source + [f"retimed x{speed:g}"])


def trim(m: Motion, start_ms: int, end_ms: int | None = None) -> Motion:
    """The part between start_ms and end_ms (keys on the curve at the cuts), from 0 again."""
    end_ms = m.duration_ms if end_ms is None else min(end_ms, m.duration_ms)
    if not 0 <= start_ms < end_ms:
        raise ValueError("trim: start must be before the end")
    keys = {}
    for j in m.joints:
        tr = m.track(j)
        ks = [(start_ms, tr.eval(start_ms))] + [k for k in m.keys[j] if start_ms < k[0] < end_ms] + [(end_ms, tr.eval(end_ms))]
        keys[j] = _tidy([(t - start_ms, v) for t, v in ks])
    return m.copy(keys=keys, source=m.source + [f"trimmed {start_ms}-{end_ms} ms"])


def _framed(m: Motion) -> dict[int, list[Key]]:
    """Each joint with a key at 0 and at the end, so it holds still until then (not drift toward
    whatever comes next)."""
    dur = m.duration_ms
    out = {}
    for j, ks in m.keys.items():
        ks = list(ks)
        if ks[0][0] > 0:
            ks.insert(0, (0, ks[0][1]))
        if ks[-1][0] < dur:
            ks.append((dur, ks[-1][1]))
        out[j] = ks
    return out


def concat(parts: list[Motion], gap_ms: int = 1000, name: str = "") -> Motion:
    """One after another, gap_ms to move from each one's last pose to the next one's first. A
    joint some parts don't move holds still through them (before its first part: at that part's
    start)."""
    if not parts:
        raise ValueError("nothing to join")
    if gap_ms < 1:
        raise ValueError("the gap must be at least 1 ms")
    joints = sorted({j for p in parts for j in p.joints})
    first: dict[int, float] = {}
    for p in parts:                                  # a joint's first angle anywhere: where it waits
        for j in p.joints:
            first.setdefault(j, p.keys[j][0][1])
    keys: dict[int, list[Key]] = {j: [] for j in joints}
    names: dict[int, str] = {}
    offset = 0
    for p in parts:
        names.update(p.names)
        fr, dur = _framed(p), p.duration_ms
        for j in joints:
            if j in fr:
                keys[j] += [(t + offset, v) for t, v in fr[j]]
            else:
                v = keys[j][-1][1] if keys[j] else first[j]
                keys[j] += [(offset, v)] + ([(offset + dur, v)] if dur else [])
        offset += dur + gap_ms
    src = [f"joined {len(parts)}: " + ", ".join(p.name for p in parts) + f" ({gap_ms} ms between)"]
    for p in parts:
        src += [f"  {p.name}: {s}" for s in p.source]
    return Motion(joints, {j: _tidy(ks) for j, ks in keys.items()}, parts[0].curve,
                  seq_name(name or "_".join(p.name for p in parts)), parts[-1].end, names, src)


def layer(base: Motion, other: Motion, joints: list[int] | None = None, offset_ms: int = 0, name: str = "") -> Motion:
    """base with some joints' moves taken from other (all of other's by default), other starting
    at offset_ms (before that those joints wait at other's first pose)."""
    take_j = set(other.joints if joints is None else joints) & set(other.keys)
    if not take_j:
        raise ValueError("layer: none of those joints are in the other motion")
    keys = {j: list(ks) for j, ks in base.keys.items() if j not in take_j}
    for j in take_j:
        tr = other.track(j)
        ks = [(t + offset_ms, v) for t, v in other.keys[j] if t + offset_ms > 0]
        keys[j] = _tidy([(0, tr.eval(-offset_ms))] + ks)
    names = {j: v for j, v in base.names.items() if j in keys}
    names.update({j: other.names[j] for j in take_j if j in other.names})
    src = list(base.source) + [f"J{', J'.join(str(j) for j in sorted(take_j))} from {other.name}"
                               + (f" at {offset_ms} ms" if offset_ms else "")]
    return Motion(sorted(keys), keys, base.curve, seq_name(name or base.name), base.end, names, src)


# ----------------------------------------------------------------------------- sequences.ini
def sequence_steps(m: Motion) -> list[tuple[int, int, float, int]]:
    """(start ms, joint, target deg, duration ms): the start pose at 0/0, then a step for every
    move a joint makes between two of its keys."""
    steps = [(0, j, _r1(m.keys[j][0][1]), 0) for j in m.joints]
    moves = []
    for j in m.joints:
        ks = m.keys[j]
        for (ta, va), (tb, vb) in zip(ks, ks[1:]):
            if _r1(va) != _r1(vb):
                if tb - ta > MAX_STEP_MS:
                    raise ValueError(f"{m.name}: J{j} has a {tb - ta} ms move, over a step's {MAX_STEP_MS} ms")
                moves.append((ta, j, _r1(vb), tb - ta))
    # a still stretch at the end still counts (end = home waits for it): one step that stays put
    last = max((s + d for s, _j, _v, d in moves), default=0)
    if m.joints and m.duration_ms > last:
        j = m.joints[0]
        v = _r1(m.keys[j][-1][1])
        while last < m.duration_ms:
            d = min(MAX_STEP_MS, m.duration_ms - last)
            moves.append((last, j, v, d))
            last += d
    return steps + sorted(moves)


def _num(v: float) -> str:
    s = f"{v:.1f}"
    return s[:-2] if s.endswith(".0") else s


def sequence_ini(m: Motion) -> str:
    """The [sequence.NAME] section for sequences.ini (droid-libs Sequencer 1.2, CanBench 0.7.1)."""
    steps = sequence_steps(m)
    if len(steps) > MAX_STEPS:
        raise ValueError(f"{m.name}: {len(steps)} steps, over the Sequencer's {MAX_STEPS}: raise the tolerance, "
                         f"trim it or split it")
    lines = [f"; {m.name}: {m.duration_ms / 1000:.1f} s, {len(steps)} steps, from ConfigApp {__version__}"]
    lines += [f";   {s}" for s in m.source]
    names = [f"j{j} = {m.names[j]}" for j in m.joints if j in m.names]
    if names:
        lines.append(";   " + ", ".join(names))
    lines += [f"[sequence.{m.name}]", f"end = {m.end}", f"curve = {m.curve}"]
    width = len(str(m.duration_ms))
    for i, (start, j, target, dur) in enumerate(steps, 1):
        note = "    ; start pose" if i <= len(m.joints) else ""
        lines.append(f"s{i} = {start:>{width}} j{j} {_num(target)} {dur}{note}")
    return "\n".join(lines) + "\n"


_SECTION = re.compile(r"^\s*\[\s*sequence\.([^\]\s]+)\s*\]\s*$", re.I)


def put_sequence(ini_text: str, section: str) -> str:
    """sequences.ini with this [sequence.NAME] put in: replacing one of that name (and the
    comment lines just above it), else added at the end."""
    head = next((mt for ln in section.splitlines() if (mt := _SECTION.match(ln))), None)
    if not head:
        raise ValueError("no [sequence.NAME] line in the section")
    name = head.group(1).lower()
    lines = ini_text.splitlines()
    start = next((i for i, ln in enumerate(lines) if (mt := _SECTION.match(ln)) and mt.group(1).lower() == name), None)
    if start is None:
        body = ini_text.rstrip("\n")
        return (body + "\n\n" if body else "") + section
    end = start + 1
    while end < len(lines) and not lines[end].lstrip().startswith("["):
        end += 1
    if end < len(lines):                           # the next section's comments stay with it
        while end > start + 1 and (not lines[end - 1].strip() or lines[end - 1].lstrip().startswith(";")):
            end -= 1
    top = start
    while top > 0 and lines[top - 1].lstrip().startswith(";"):
        top -= 1
    out = lines[:top] + section.rstrip("\n").splitlines() + lines[end:]
    return "\n".join(out) + "\n"


def read_sequences(ini_text: str, here: dict[int, float] | None = None,
                   speed: dict[int, float] | None = None) -> dict[str, Motion]:
    """Every [sequence.NAME] whose steps move jN joints, as the board builds it (Playback.cpp):
    each joint's steps are keyframes, the target at the step's end, held until its next step
    starts; a first step at 0 taking 0 ms is the start pose. Clips, audio, relative steps and
    named motors are left out (and noted in .source). As on the board, a joint with no start pose
    starts where it is (here[j], else at its first target), and a step taking 0 ms moves at the
    joint's speed (speed[j] deg/s, else at once)."""
    out: dict[str, Motion] = {}
    cur: dict | None = None

    def close() -> None:
        if cur is not None:
            m = _motion_from_steps(cur, here or {}, speed or {})
            if m is not None:
                out[m.name] = m

    for raw in ini_text.splitlines():
        line = re.split(r"[;#]", raw, maxsplit=1)[0].strip()
        if not line:
            continue
        mt = _SECTION.match(line)
        if mt:
            close()
            cur = {"name": mt.group(1), "steps": [], "curve": "linear", "end": "hold", "skipped": 0}
            continue
        if line.startswith("["):                     # another kind of section
            close()
            cur = None
            continue
        if cur is None:
            continue
        key, _, val = line.partition("=")
        key, val = key.strip().lower(), val.strip()
        if key == "curve":
            cur["curve"] = val.lower() if val.lower() in CURVES else cur["curve"]
        elif key == "end":
            cur["end"] = "home" if val.lower() == "home" else "hold"
        elif re.fullmatch(r"[sr]\d+", key):
            parts = val.split()
            mj = re.fullmatch(r"[jJ](\d)", parts[1]) if len(parts) >= 3 else None
            if key[0] != "s" or not mj or not parts[0].isdigit():
                cur["skipped"] += 1
                continue
            try:
                target = float(parts[2].rstrip("°"))
                dur = int(parts[3]) if len(parts) > 3 else 0
            except ValueError:
                cur["skipped"] += 1
                continue
            cur["steps"].append((int(parts[0]), int(mj.group(1)), target, dur))
    close()
    return out


def _motion_from_steps(cur: dict, here: dict[int, float], speed: dict[int, float]) -> Motion | None:
    steps = sorted(cur["steps"], key=lambda s: s[0])          # stable: file order within a time
    joints = sorted({s[1] for s in steps})
    if not joints:
        return None
    keys: dict[int, list[Key]] = {}
    for j in joints:
        ks: list[tuple[float, float]] = []
        last_t, last_v = 0.0, None
        for start, _j, target, dur in (s for s in steps if s[1] == j):
            if last_v is None and start == 0 and dur == 0:
                last_v = target                     # the start pose
                continue
            if last_v is None:
                last_v = here.get(j, target)        # no start pose: from where it is
            if not ks:
                ks.append((0.0, last_v))
            ts = max(float(start), last_t)
            if ts > last_t:
                ks.append((ts, last_v))
            if dur <= 0 and speed.get(j, 0) > 0:
                dur = abs(target - last_v) / speed[j] * 1000.0
            te = max(ts + max(0.0, dur), ks[-1][0] + 1.0)
            ks.append((te, target))
            last_t, last_v = te, target
        keys[j] = _tidy([(int(round(t)), v) for t, v in ks] or [(0, last_v if last_v is not None else 0.0)])
    m = Motion(joints, keys, cur["curve"], seq_name(cur["name"]), cur["end"])
    m.source.append("from sequences.ini" + (f" ({cur['skipped']} steps left out: not jN moves)" if cur["skipped"] else ""))
    return m


# ----------------------------------------------------------------------------- the editors' JSON
def motion_json(m: Motion, robot: str = "", lead_s: float = 1.0) -> str:
    """Motion Studio's sequence JSON ("motion-studio-sequence"): a pose at each key time by joint
    name (j1..j6, the Max URDF's names), move = seconds from the last pose, the same pose twice =
    a pause. The first pose's move is the editor's lead-in to it. Poses closer than the editor's
    0.1 s are merged."""
    times, values = m.poses(MIN_MOVE_MS)
    poses: list[dict] = []
    k = 0
    while k < len(times):
        pose = {"j": {f"j{j}": values[k][c] for c, j in enumerate(m.joints)},
                "move": round(lead_s if k == 0 else (times[k] - times[k - 1]) / 1000.0, 3), "hold": 0}
        if k + 1 < len(times) and values[k] == values[k + 1]:
            pose["hold"] = round((times[k + 1] - times[k]) / 1000.0, 3)
            k += 1                                   # the pause's end is the same pose
        poses.append(pose)
        k += 1
    if len(poses) > MAX_POSES:
        raise ValueError(f"{m.name}: {len(poses)} poses, over the editor's {MAX_POSES}: raise the tolerance or trim it")
    head = {"format": "motion-studio-sequence", "version": 1, "robot": robot or "CanBench",
            "units": "degrees for revolute and continuous joints, millimetres for prismatic ones",
            "name": m.name, "loop": False, "curve": m.curve}
    body = ",\n".join(f"    {json.dumps(p)}" for p in poses)
    return json.dumps(head, indent=2)[:-2] + ',\n  "poses": [\n' + body + "\n  ]\n}\n"


def motion_from_json(text: str) -> Motion:
    """A Motion Studio sequence (or project) back: poses by joint name jN (or a list j1..j6), a
    pause = the pose twice. A looping sequence gets its move back to the first pose."""
    d = json.loads(text)
    if isinstance(d, dict) and d.get("format") == "motion-studio-project":
        d = d.get("sequence") or {}
    poses = d.get("poses") if isinstance(d, dict) else None
    if not poses:
        raise ValueError("no poses in that JSON")
    if d.get("format") == "robot-lamp-sequence":
        raise ValueError("a lamp configurator sequence uses its slider joints: load it in Motion Studio on the "
                         "Max robot and save it from there")

    def angles(p) -> dict[int, float]:
        j = p.get("j") if isinstance(p, dict) else None
        if isinstance(j, list):
            return {i + 1: float(v) for i, v in enumerate(j[:6]) if v is not None}
        if isinstance(j, dict):
            return {int(mt.group(1)): float(v) for k, v in j.items() if (mt := re.fullmatch(r"[jJ](\d)", str(k)))}
        return {}

    joints = sorted({j for p in poses for j in angles(p)})
    if not joints:
        raise ValueError("none of the poses name joints j1..j6")
    last = {j: 0.0 for j in joints}
    keys: dict[int, list[Key]] = {j: [] for j in joints}
    t = 0
    seq = list(poses) + ([poses[0]] if d.get("loop") and len(poses) > 1 else [])
    for i, p in enumerate(seq):
        last.update(angles(p))
        if i:
            t += max(1, int(round(float(p.get("move", 1)) * 1000)))
        for j in joints:
            keys[j].append((t, last[j]))
        hold = float(p.get("hold", 0) or 0) if i < len(poses) else 0.0
        if hold > 0:
            t += int(round(hold * 1000))
            for j in joints:
                keys[j].append((t, last[j]))
    curve = d.get("curve") if d.get("curve") in CURVES else "pchip"
    m = Motion(joints, {j: _tidy(ks) for j, ks in keys.items()}, curve, seq_name(d.get("name", "sequence")))
    m.source.append(f"from the editor's JSON ({len(poses)} poses{', looped once' if d.get('loop') else ''})")
    return m


# ----------------------------------------------------------------------------- command line
def prepare(path: Path, cutoff_hz: float = 4.0, cut_still: bool = True) -> Take:
    """A take file, smoothed, its still ends cut."""
    take = read_take(path)
    if cutoff_hz > 0:
        take = smooth(take, cutoff_hz)
    if cut_still:
        take = trim_still(take)
    return take


def process(paths: list[Path], cutoff_hz: float = 4.0, tol: float = 0.5, curve: str = "pchip",
            cut_still: bool = True, gap_ms: int = 1000, name: str = "",
            max_keys: int = MAX_POSES) -> Motion:
    """Take files -> smoothed -> still ends cut -> simplified -> joined in order. Joined, each
    take gets a share of the Sequencer's steps (MAX_STEPS) by its length. max_keys caps the poses
    of each take: the editors' 200 (MAX_POSES) by default; the board alone takes up to its
    4096 steps (pass MAX_STEPS)."""
    takes = [prepare(p, cutoff_hz, cut_still) for p in paths]
    total = sum(t.times[-1] for t in takes) or 1
    parts = []
    for p, t in zip(paths, takes):
        budget = MAX_STEPS if len(takes) == 1 else max(len(t.joints) + 2, int(MAX_STEPS * t.times[-1] / total) - 6)
        parts.append(simplify(t, tol, curve, max_keys=max_keys, max_steps=budget, name=Path(p).stem))
    m = parts[0] if len(parts) == 1 else concat(parts, gap_ms)
    if name:
        m.name = seq_name(name)
    return m


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Smooth and simplify takes into a sequence (sequences.ini, JSON).")
    ap.add_argument("takes", nargs="+", type=Path, help="take files (REC_NNN.csv); several are joined in order")
    ap.add_argument("--smooth", type=float, default=4.0, help="low-pass cutoff in Hz (0 = off; default 4)")
    ap.add_argument("--tol", type=float, default=0.5, help="degrees the keys' curve may stray from the take")
    ap.add_argument("--curve", default="pchip", choices=CURVES)
    ap.add_argument("--no-trim", action="store_true", help="keep the still time at the start and end")
    ap.add_argument("--gap", type=int, default=1000, help="ms between joined takes")
    ap.add_argument("--speed", type=float, default=1.0, help="play faster (>1) or slower (<1)")
    ap.add_argument("--name", default="", help="the sequence's name (default: the first take's)")
    ap.add_argument("--end", choices=("hold", "home"), default="hold")
    ap.add_argument("--ini", type=Path, help="put the sequence into this sequences.ini (made if missing)")
    ap.add_argument("--json", type=Path, help="write Motion Studio JSON here")
    ap.add_argument("--take", type=Path, help="write the simplified curves back as a take here")
    a = ap.parse_args(argv)
    m = process(a.takes, a.smooth, a.tol, a.curve, not a.no_trim, a.gap, a.name)
    if a.speed != 1.0:
        m = retime(m, a.speed)
    m.end = a.end
    print("\n".join(m.source))
    print(f"{m.name}: {len(m.times)} poses, {m.duration_ms / 1000:.1f} s, {m.step_count()} steps")
    if a.ini:
        old = a.ini.read_text(encoding="utf-8") if a.ini.exists() else ""
        a.ini.write_text(put_sequence(old, sequence_ini(m)), encoding="utf-8")
        print(f"[sequence.{m.name}] -> {a.ini}")
    if a.json:
        a.json.write_text(motion_json(m), encoding="utf-8")
        print(f"JSON -> {a.json}")
    if a.take:
        from takes import write_take
        write_take(m.to_take(), a.take)
        print(f"take -> {a.take}")
    if not (a.ini or a.json or a.take):
        print(sequence_ini(m), end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
