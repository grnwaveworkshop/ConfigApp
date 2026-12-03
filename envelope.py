"""Coupled joint limits: CanBench 0.6.0's jointlimits.ini.

A table says, for one joint pair, the follower's min and max at each angle of the lead, with
straight lines between the points ("elbow by shoulder"). This module:

  parse() / format_ini()   the file, exactly as the firmware reads it (src/JointLimits.cpp)
  learn()                  a table from recorded (lead, follower) poses: the arm hand-guided
                           through its safe poses, torque off (the Limits tab)
  apply()                  the rule the firmware runs every control tick, used by the simulated
                           board; JointLimits::Apply in the firmware is a line-for-line port

The rule, per table: the lead may move only as far as the follower's current angle allows (hold);
the follower is kept inside the band at the lead's angle (hold); with push, the follower is also
kept inside the band along the lead's path to its goal, so moving the lead folds the follower out
of its way. A pair already outside the band (enabled there) may only move back in, and push waits
until it is inside. Nothing here ever turns torque off. Angles are joint degrees.
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field

FILE_NAME = "jointlimits.ini"
MAX_TABLES = 4
MAX_POINTS = 32
JOINTS = 6
EPS = 0.05                  # deg: slack on "inside", so a pose on the edge isn't stuck there


@dataclass
class Table:
    lead: int
    follower: int
    points: list[tuple[float, float, float]] = field(default_factory=list)  # (lead, f min, f max)
    push: bool = True

    # -- the band -------------------------------------------------------------- #
    def _clamp_x(self, x: float) -> float:
        return min(max(x, self.points[0][0]), self.points[-1][0])

    def band(self, x: float) -> tuple[float, float]:
        """The follower's (min, max) at lead angle x; held past either end of the table."""
        p = self.points
        x = self._clamp_x(x)
        for (xa, la, ha), (xb, lb, hb) in zip(p, p[1:]):
            if x <= xb:
                u = (x - xa) / (xb - xa)
                return la + (lb - la) * u, ha + (hb - ha) * u
        return p[-1][1], p[-1][2]

    def violation(self, x: float, f: float) -> float:
        """How far (deg) follower angle f is outside the band at lead angle x; 0 inside."""
        lo, hi = self.band(x)
        return max(0.0, lo - f, f - hi)

    def lead_interval(self, x0: float, f: float, c: float) -> tuple[float, float]:
        """The lead angles reachable from x0 without the follower (held at f) getting more than c
        outside the band: one connected interval, inside the table's lead range (or from x0 back
        toward it, if x0 is outside)."""
        p = self.points
        xf, xl = p[0][0], p[-1][0]
        # right
        if x0 >= xl:
            right = x0
        else:
            start = max(x0, xf)
            right = start
            for (xa, la, ha), (xb, lb, hb) in zip(p, p[1:]):
                if xb <= start:
                    continue
                lim = _seg_limit(xa, la, ha, xb, lb, hb, f, c, +1)
                if lim < xb:
                    right = max(start, lim)
                    break
                right = start = xb
        # left
        if x0 <= xf:
            left = x0
        else:
            start = min(x0, xl)
            left = start
            for (xa, la, ha), (xb, lb, hb) in reversed(list(zip(p, p[1:]))):
                if xa >= start:
                    continue
                lim = _seg_limit(xa, la, ha, xb, lb, hb, f, c, -1)
                if lim > xa:
                    left = min(start, lim)
                    break
                left = start = xa
        return left, right

    def path_band(self, a: float, b: float) -> tuple[float, float]:
        """The tightest (min, max) over every lead angle from a to b: what keeps the follower
        inside the band the whole way. min > max if no follower angle does."""
        x0, x1 = sorted((self._clamp_x(a), self._clamp_x(b)))
        lo0, hi0 = self.band(x0)
        lo1, hi1 = self.band(x1)
        lo, hi = max(lo0, lo1), min(hi0, hi1)
        for x, l, h in self.points:
            if x0 < x < x1:
                lo, hi = max(lo, l), min(hi, h)
        return lo, hi


def _seg_limit(xa, la, ha, xb, lb, hb, f, c, direction) -> float:
    """Within one segment, the farthest lead angle (toward xb if direction > 0, else toward xa)
    where lo(x) - f <= c and f - hi(x) <= c still hold. The band is straight here, so each
    condition gives one bound."""
    w = xb - xa
    sl, sh = (lb - la) / w, (hb - ha) / w
    if direction > 0:
        lim = xb
        if sl > 0:              # min rising toward f
            lim = min(lim, xa + (f + c - la) / sl)
        if sh < 0:              # max falling toward f
            lim = min(lim, xa + (ha - (f - c)) / -sh)
        return lim
    lim = xa
    if sl < 0:                  # min rising toward f, going left
        lim = max(lim, xa + (f + c - la) / sl)
    if sh > 0:                  # max falling toward f, going left
        lim = max(lim, xa + (f - c - ha) / sh)
    return lim


@dataclass
class LimitSet:
    tables: list[Table] = field(default_factory=list)
    blocked: int = 0            # joints refused (bit 0 = J1): a bad file blocks every joint
    error: str = ""             # "line 7: ..." for a bad file, else ""

    @property
    def ok(self) -> bool:
        return not self.error


# -- the file ------------------------------------------------------------------ #
_NUM = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)"


def parse(text: str) -> LimitSet:
    """jointlimits.ini, as the firmware reads it. Any error rejects the whole file and blocks
    every joint (they won't enable, and enabled ones hold) until it is fixed or removed."""
    tables: list[Table] = []
    cur: Table | None = None
    cur_line = 0

    def bad(n: int, why: str) -> LimitSet:
        return LimitSet([], (1 << JOINTS) - 1, f"line {n}: {why}")

    def close(n: int) -> str:
        if cur is None:
            return ""
        if not cur.lead or not cur.follower:
            return "the table needs lead = and follower ="
        if cur.lead == cur.follower:
            return "lead and follower are the same joint"
        if len(cur.points) < 2:
            return "the table needs at least 2 points"
        return ""

    for n, raw in enumerate(text.splitlines(), 1):
        line = re.split(r"[#;]", raw, maxsplit=1)[0].strip()
        if not line:
            continue
        m = re.fullmatch(r"\[\s*limit\.(\d+)\s*\]", line)
        if m:
            why = close(n)
            if why:
                return bad(cur_line, why)
            if len(tables) >= MAX_TABLES:
                return bad(n, f"more than {MAX_TABLES} tables")
            cur = Table(0, 0)
            cur_line = n
            tables.append(cur)
            continue
        if line.startswith("["):
            return bad(n, f"unknown section {line} (use [limit.N])")
        if cur is None:
            return bad(n, "before the first [limit.N]")
        m = re.fullmatch(r"(\w+)\s*=\s*(\S+)", line)
        if m:
            key, val = m.group(1).lower(), m.group(2)
            if not re.fullmatch(r"\d+", val):
                return bad(n, f"{key} = {val} is not a whole number")
            v = int(val)
            if key in ("lead", "follower"):
                if not 1 <= v <= JOINTS:
                    return bad(n, f"{key} = {v}: joints are 1-{JOINTS}")
                setattr(cur, key, v)
            elif key == "push":
                if v not in (0, 1):
                    return bad(n, "push = 0 or 1")
                cur.push = v == 1
            else:
                return bad(n, f"unknown key {key}")
            continue
        nums = re.split(r"[\s,]+", line)
        if len(nums) != 3 or not all(re.fullmatch(_NUM, s) for s in nums):
            return bad(n, "a point is three numbers: lead angle, follower min, follower max")
        x, lo, hi = (float(s) for s in nums)
        if lo > hi:
            return bad(n, "follower min is above max")
        if cur.points and x <= cur.points[-1][0]:
            return bad(n, "lead angles must rise down the table")
        if len(cur.points) >= MAX_POINTS:
            return bad(n, f"more than {MAX_POINTS} points")
        cur.points.append((x, lo, hi))
    why = close(cur_line)
    if why:
        return bad(cur_line, why)
    return LimitSet(tables)


def _fmt(v: float) -> str:
    return f"{v:.1f}".rstrip("0").rstrip(".") if v != int(v) else str(int(v))


def format_ini(tables: list[Table], header: str = "", names: dict[int, str] | None = None) -> str:
    """The file text. names (joint -> name) only labels the comments."""
    names = names or {}
    lines = ["# jointlimits.ini - coupled joint limits for CanBench (0.6.0+). Joint degrees.",
             "# [limit.N]: the follower's min and max at each angle of the lead, straight lines",
             "# between points. Moving the lead pushes the follower out of the way (push = 1);",
             "# the follower stops at the edge. Lead angles outside the table aren't allowed."]
    if header:
        lines += [f"# {h}" for h in header.splitlines()]
    for i, t in enumerate(tables, 1):
        ln, fn = names.get(t.lead, ""), names.get(t.follower, "")
        lines += ["", f"[limit.{i}]",
                  f"lead = {t.lead}" + (f"        ; {ln}" if ln else ""),
                  f"follower = {t.follower}" + (f"    ; {fn}" if fn else "")]
        if not t.push:
            lines.append("push = 0")
        lines.append("; lead   follower min   follower max")
        lines += [f"{_fmt(x):>6} {_fmt(lo):>8} {_fmt(hi):>8}" for x, lo, hi in t.points]
    return "\n".join(lines) + "\n"


# -- learning -------------------------------------------------------------------- #
def _interp(pts: list[tuple[float, float]], x: float) -> float:
    if x <= pts[0][0]:
        return pts[0][1]
    for (xa, ya), (xb, yb) in zip(pts, pts[1:]):
        if x <= xb:
            return ya + (yb - ya) * (x - xa) / (xb - xa) if xb > xa else yb
    return pts[-1][1]


def learn(samples: list[tuple[float, float]], slice_deg: float = 5.0, margin: float = 5.0,
          max_points: int = 16, tol: float = 1.0) -> list[tuple[float, float, float]]:
    """A table from recorded (lead, follower) poses. Cut the lead's range into slices; in each,
    the highest and lowest follower angle reached (at the lead angle where it was reached); join
    them and pull each in by margin. The lead's range is what was visited, less margin at each
    end. Then drop points the edge doesn't need: only where the straight line stays inside the
    learned edge (never outside it) and within tol of it. Raises ValueError if too little was
    recorded."""
    pts = [(float(a), float(b)) for a, b in samples if a == a and b == b]
    if len(pts) < 2:
        raise ValueError("nothing recorded")
    x_min, x_max = min(p[0] for p in pts), max(p[0] for p in pts)
    lo_x, hi_x = x_min + margin, x_max - margin
    if hi_x - lo_x < slice_deg:
        raise ValueError(f"the lead moved only {x_max - x_min:.1f} deg: record its whole range")
    bins: dict[int, list[tuple[float, float]]] = {}
    for x, f in pts:
        bins.setdefault(int(math.floor(x / slice_deg)), []).append((x, f))
    tops, bots = [], []
    for k in sorted(bins):
        b = bins[k]
        tx, tf = max(b, key=lambda p: p[1])
        bx, bf = min(b, key=lambda p: p[1])
        tops.append((tx, tf - margin))
        bots.append((bx, bf + margin))
    tops.sort()
    bots.sort()
    xs = sorted({x for x, _ in tops + bots if lo_x < x < hi_x} | {lo_x, hi_x})
    table = []
    for x in xs:
        lo, hi = _interp(bots, x), _interp(tops, x)
        if lo > hi:                          # the margins crossed: a single safe angle
            lo = hi = (lo + hi) / 2
        table.append((round(x, 1), round(lo, 1), round(hi, 1)))
    # merge points that rounded onto the same lead angle (keep the tighter one)
    merged: list[tuple[float, float, float]] = []
    for x, lo, hi in table:
        if merged and x <= merged[-1][0]:
            px, plo, phi = merged[-1]
            merged[-1] = (px, max(plo, lo), min(phi, hi))
        else:
            merged.append((x, lo, hi))
    return simplify(merged, min(max_points, MAX_POINTS), tol)


def simplify(table: list[tuple[float, float, float]], max_points: int = 16,
             tol: float = 1.0) -> list[tuple[float, float, float]]:
    """Drop points the edge doesn't need. A point goes only if, without it, the straight lines
    are never outside the original edge (max never higher, min never lower) and within tol of it
    at every original point. If more than max_points remain, tol grows until they fit."""
    orig = list(table)
    keep = list(range(len(orig)))

    def ok(i0: int, i1: int, t: float) -> bool:
        xa, la, ha = orig[i0]
        xb, lb, hb = orig[i1]
        for x, lo, hi in orig[i0 + 1:i1]:
            u = (x - xa) / (xb - xa)
            l, h = la + (lb - la) * u, ha + (hb - ha) * u
            if h > hi + 1e-6 or l < lo - 1e-6 or hi - h > t or l - lo > t:
                return False
        return True

    t = tol
    while True:
        changed = True
        while changed:
            changed = False
            for k in range(1, len(keep) - 1):
                if ok(keep[k - 1], keep[k + 1], t):
                    del keep[k]
                    changed = True
                    break
        if len(keep) <= max_points or t > 180:
            break
        t *= 1.5
    if len(keep) > max_points:              # can't stay inside with fewer: take every n-th
        step = math.ceil(len(keep) / max_points)
        keep = keep[::step][:max_points - 1] + [keep[-1]]
    return [orig[i] for i in keep]


# -- the per-tick rule (JointLimits::Apply) ------------------------------------------ #
@dataclass
class JointIn:
    active: bool                # enabled and following targets (not off, not releasing)
    sp: float                   # setpoint (or the measured angle when off)
    goal: float                 # where it's asked to go
    lo: float                   # its own endpoints (widened to include sp if it's outside)
    hi: float
    known: bool = True          # its angle is known; if not, the other joint of a table holds


@dataclass
class JointOut:
    lo: float
    hi: float
    lo_table: int = 0           # the table (1-based) that set lo / hi, 0 = the endpoints
    hi_table: int = 0
    lo_push: bool = False
    hi_push: bool = False

    def goal(self, j: JointIn) -> tuple[float, int, bool]:
        """Where the joint heads this tick, the table that moved it there (0 = none) and
        whether that was a push. No room at all: it holds where it is."""
        if self.lo > self.hi:
            return j.sp, max(self.lo_table, self.hi_table), False
        if j.goal < self.lo:
            return self.lo, self.lo_table, self.lo_push
        if j.goal > self.hi:
            return self.hi, self.hi_table, self.hi_push
        return j.goal, 0, False


def apply(ls: LimitSet, js: dict[int, JointIn]) -> dict[int, JointOut]:
    out = {n: JointOut(j.lo, j.hi) for n, j in js.items()}

    def narrow(n: int, lo: float, hi: float, t: int, push: bool) -> None:
        o = out[n]
        if lo > o.lo:
            o.lo, o.lo_table, o.lo_push = lo, t, push
        if hi < o.hi:
            o.hi, o.hi_table, o.hi_push = hi, t, push

    for n, j in js.items():
        if ls.blocked >> (n - 1) & 1:
            out[n] = JointOut(j.sp, j.sp, -1, -1)
    for t, tb in enumerate(ls.tables, 1):
        L, F = js.get(tb.lead), js.get(tb.follower)
        if L is None or F is None:
            continue
        lx, fx = L.sp, F.sp
        if not L.known or not F.known:     # can't check the pair: both hold
            narrow(tb.lead, lx, lx, t, False)
            narrow(tb.follower, fx, fx, t, False)
            continue
        v = tb.violation(lx, fx)
        a, b = tb.lead_interval(lx, fx, v + EPS)
        narrow(tb.lead, a, b, t, False)
        lo, hi = tb.band(lx)
        narrow(tb.follower, min(lo, fx), max(hi, fx), t, False)
        if tb.push and v <= 0.0 and L.active and F.active:
            g = min(max(L.goal, L.lo), L.hi)
            plo, phi = tb.path_band(lx, g)
            if plo <= phi:
                narrow(tb.follower, plo, phi, t, True)
    return out
