"""A pretend RX-80B (Bob): a Transport that answers the <K...> protocol the way RX-80B 2.10.0 does
(src/CommandProtocol.cpp, JointControl.cpp, Actions.cpp), with its ten joints simulated.

Use it to try the Joints tab and the web bridge for Bob with no robot, and in the tests:

    py bridge.py --sim rx80b
    bot = RobotClient(SimRx80b())

The settings come from RX-80B's own ConfigParams.def when it is where it lives on this PC
(D:\\OneDrive\\Projects\\DJ-R3X\\Software\\RX-80B\\src), so the Config tab shows the real keys;
otherwise a built-in subset. What it mirrors from the firmware:
  - modes 0 IDLE, 1 MANUAL, 2 CONTROL, 3 AUTO. Enabling a joint takes IDLE to MANUAL; disabling
    the last one, or E-STOP, goes back to IDLE. In CONTROL / AUTO (set_mode(), as the RC switch)
    enabling is refused and the host's joints are forgotten.
  - pitch and roll come on and off together; the RMD joints and the lifter need a calibration
    (`calibrated`, the Calibrate action); the visor has no feedback (its position is its target).
  - targets clamp to the endpoints; 0.5 s without one holds the joints where they are.
"""
from __future__ import annotations

import re
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from transport import Transport

FW_INT = 21000          # 2.10.0
JOINTS = 10
IDLE, MANUAL, CONTROL, AUTO = 0, 1, 2, 3
MODE_NAMES = {IDLE: "IDLE", MANUAL: "MANUAL", CONTROL: "CONTROL", AUTO: "AUTO"}
HOST_TIMEOUT_S = 0.5
_DEF = Path(r"D:\OneDrive\Projects\DJ-R3X\Software\RX-80B\src\ConfigParams.def")
_PARAM_RE = re.compile(r'^PARAM\(\s*(\w+)\s*,\s*"([^"]+)"\s*,\s*(\w+)\s*,\s*([-\w]+)\s*,\s*([-\w]+)\s*,'
                       r'\s*([-\w]+)\s*,\s*"(.*)"\)')

# (label, kind, speed key) in JointControl.cpp's order
_JOINTS = [("Head pitch", "pitch", "jog.pitchSpeed"), ("Head roll", "roll", "jog.rollSpeed"),
           ("Head yaw", "motor", "jog.yawSpeed"), ("Top ring", "motor", "jog.topRingSpeed"),
           ("Mid ring", "motor", "jog.midRingSpeed"), ("Lower ring", "motor", "jog.lowerRingSpeed"),
           ("Visor", "visor", None), ("Lifter (counts)", "lifter", None),
           ("Elbow", "servo", "jog.elbowSpeed"), ("Wrist", "servo", "jog.wristSpeed")]
_MOTOR_KEYS = {3: "m.hYaw", 4: "m.tRing", 5: "m.mRing", 6: "m.lRing"}
ACTIONS = [("Joints", "Enable all", "enable"), ("Joints", "Disable all", "disable"),
           ("Joints", "E-STOP", "estop"), ("Joints", "Clear faults", "clear"), ("Joints", "Home", "home"),
           ("Joints", "Sweep test", "sweep"), ("Joints", "Stop", "stop"), ("Joints", "Calibrate", "calibrate"),
           ("Joints", "Joint status", "status")]
_MOTOR_MARGIN = 1.0
_ROLL_MIX = 0.7
_LIFTER_SPEED = 100.0   # counts/s
_VISOR_SPEED = 60.0     # deg/s, the head module's easing


@dataclass
class _Param:
    key: str
    default: int
    vmin: int
    vmax: int
    desc: str
    value: int = 0


def _builtin_params() -> list[_Param]:
    ps = [_Param("hero.elbowHome", 90, 0, 180, "Elbow home"), _Param("hero.wristHome", 90, 0, 180, "Wrist home"),
          _Param("visor.minDegrees", 70, 0, 180, "Visor min"), _Param("visor.maxDegrees", 100, 0, 180, "Visor max"),
          _Param("lift.encoder.min", 0, -32000, 32000, "Lifter min"), _Param("lift.encoder.max", 475, -32000, 32000, "Lifter max")]
    for pre, lo, hi in (("m.headR", -64, 64), ("m.headL", -64, 64), ("m.hYaw", -120, 120), ("m.tRing", -550, 225),
                        ("m.mRing", -190, 190), ("m.lRing", -291, 291)):
        ps += [_Param(pre + ".minDegrees", lo, -1800, 1800, "min"), _Param(pre + ".maxDegrees", hi, -1800, 1800, "max")]
    for _label, _kind, key in _JOINTS:
        if key:
            ps.append(_Param(key, 30 if "elbow" in key or "wrist" in key else 60, 1,
                             90 if "elbow" in key or "wrist" in key else 500, "jog speed"))
    return ps


def load_params() -> list[_Param]:
    if _DEF.exists():
        ps = []
        for line in _DEF.read_text(encoding="utf-8").splitlines():
            m = _PARAM_RE.match(line.strip())
            if m:
                _e, key, _t, d, lo, hi, desc = m.groups()
                ps.append(_Param(key, int(d, 0), int(lo, 0), int(hi, 0), desc))
        if ps:
            return ps
    return _builtin_params()


@dataclass
class _Joint:
    pos: float = 0.0
    goal: float = 0.0
    enabled: bool = False
    sweep: int = 0          # +1 to max, -1 to min


@dataclass
class SimRx80b(Transport):
    calibrated: bool = True          # ResetHome() done since power-up (gbInitMotorsComplete, lifter homed)
    params: list[_Param] = field(default_factory=load_params)

    def __post_init__(self) -> None:
        Transport.__init__(self)
        for p in self.params:
            p.value = p.default
        self.j = [_Joint() for _ in range(JOINTS + 1)]
        self.j[7].pos = self.j[7].goal = 85.0                     # visor default 85.0
        self.j[9].pos = self.j[9].goal = float(self._val("hero.elbowHome", 90))
        self.j[10].pos = self.j[10].goal = float(self._val("hero.wristHome", 90))
        self.op_mode = IDLE
        self.rc_switch_idle = True       # where the RC mode switch is (E-STOP warns when it isn't IDLE)
        self.lifter_fault = False
        self._open = False
        self._lock = threading.RLock()
        self._tele_hz = 0
        self._tele_mask = 0xBD
        self._t_last = time.monotonic()
        self._host_s = 0.0
        self._live = False
        self._thread: threading.Thread | None = None
        self.sent: list[str] = []
        self.t0 = time.monotonic()

    # -- Transport ---------------------------------------------------------- #
    def open(self) -> None:
        self._open = True
        self._failed = False
        self._opened()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._open = False

    @property
    def is_open(self) -> bool:
        return self._open

    def describe(self) -> str:
        return "simulated RX-80B"

    def write(self, data: bytes) -> None:
        for body in re.findall(r"<([^<>]*)>", data.decode("ascii", "replace")):
            self.sent.append(body)
            with self._lock:
                self._advance()
                self._handle(body)

    # -- settings ------------------------------------------------------------- #
    def _val(self, key: str, default: int = 0) -> int:
        for p in self.params:
            if p.key == key:
                return p.value
        return default

    def _speed(self, k: int) -> float:
        key = _JOINTS[k - 1][2]
        return float(self._val(key, 60)) if key else 0.0

    def limits(self, k: int) -> tuple[float, float]:
        kind = _JOINTS[k - 1][1]
        if kind == "pitch":
            lo = max(self._val("m.headR.minDegrees", -64) + _MOTOR_MARGIN, -(self._val("m.headL.maxDegrees", 64) - _MOTOR_MARGIN))
            hi = min(self._val("m.headR.maxDegrees", 64) - _MOTOR_MARGIN, -(self._val("m.headL.minDegrees", -64) + _MOTOR_MARGIN))
            return lo, hi
        if kind == "roll":
            lo = max(self._val("m.headR.minDegrees", -64), self._val("m.headL.minDegrees", -64)) + _MOTOR_MARGIN
            hi = min(self._val("m.headR.maxDegrees", 64), self._val("m.headL.maxDegrees", 64)) - _MOTOR_MARGIN
            return lo / _ROLL_MIX, hi / _ROLL_MIX
        if kind == "motor":
            pre = _MOTOR_KEYS[k]
            return self._val(pre + ".minDegrees") + _MOTOR_MARGIN, self._val(pre + ".maxDegrees") - _MOTOR_MARGIN
        if kind == "visor":
            return float(self._val("visor.minDegrees", 70)), float(self._val("visor.maxDegrees", 100))
        if kind == "lifter":
            return self._val("lift.encoder.min", 0) + 10.0, self._val("lift.encoder.max", 475) - 10.0
        return 0.0, 180.0

    def home(self, k: int) -> float:
        lo, hi = self.limits(k)
        kind = _JOINTS[k - 1][1]
        h = {"visor": (lo + hi) / 2, "lifter": self._val("lift.encoder.min", 0) + 20.0,
             "servo": float(self._val("hero.elbowHome" if k == 9 else "hero.wristHome", 90))}.get(kind, 0.0)
        return max(lo, min(hi, h))

    # -- joints ------------------------------------------------------------- #
    def enabled_mask(self) -> int:
        if self.op_mode != MANUAL:
            return 0
        return sum(1 << (k - 1) for k in range(1, JOINTS + 1) if self.j[k].enabled)

    def state_note(self, k: int) -> tuple[int, str]:
        kind = _JOINTS[k - 1][1]
        lo, hi = self.limits(k)
        if lo > hi:
            return 5, "its endpoints cross: check the motor limits (m.*)"
        if kind == "lifter" and self.lifter_fault:
            return 4, "lifter fault (stall or bottom switch): Calibrate re-homes it"
        if self.enabled_mask() & (1 << (k - 1)):
            return 3, ""
        if self.op_mode in (CONTROL, AUTO):
            return 0, f"the RC mode switch has Bob in {MODE_NAMES[self.op_mode]}: set it to IDLE"
        if kind in ("pitch", "roll", "motor") and not self.calibrated:
            return 0, "not calibrated since power-up: Calibrate (in IDLE) first"
        if kind == "lifter" and not self.calibrated:
            return 0, "not homed: Calibrate (in IDLE) first"
        return 2, ""

    def _forget(self) -> None:
        for k in range(1, JOINTS + 1):
            self.j[k].enabled = False
            self.j[k].sweep = 0
        self._live = False

    def _go_idle(self) -> None:
        self._forget()
        self.op_mode = IDLE

    def _enable(self, mask: int) -> tuple[int, str]:
        mask &= (1 << JOINTS) - 1
        if mask & 0x3:
            mask |= 0x3
        if self.op_mode != MANUAL:
            self._forget()
        why = ""
        want = 0
        for k in range(1, JOINTS + 1):
            bit = 1 << (k - 1)
            if not mask & bit or self.enabled_mask() & bit:
                continue
            st, note = self.state_note(k)
            if st != 2:
                why = why or f"J{k} {_JOINTS[k - 1][0]}: {note}"
                continue
            want |= bit
        if want & 0x3 and want & 0x3 != 0x3:
            want &= ~0x3
        if want:
            self.op_mode = MANUAL
            for k in range(1, JOINTS + 1):
                if want & (1 << (k - 1)):
                    J = self.j[k]
                    J.enabled, J.goal, J.sweep = True, J.pos, 0
        return self.enabled_mask(), why

    def _disable(self, mask: int) -> None:
        if self.op_mode != MANUAL:
            self._forget()
            return
        if mask & 0x3:
            mask |= 0x3
        for k in range(1, JOINTS + 1):
            if mask & (1 << (k - 1)):
                self.j[k].enabled = False
                self.j[k].sweep = 0
        if not self.enabled_mask():
            self._go_idle()

    def _advance(self) -> None:
        now = time.monotonic()
        dt = min(0.1, now - self._t_last)
        self._t_last = now
        if self.op_mode != MANUAL and any(self.j[k].enabled for k in range(1, JOINTS + 1)):
            self._forget()
        if self._live and now - self._host_s > HOST_TIMEOUT_S:
            self._live = False
            for k in range(1, JOINTS + 1):
                if self.j[k].enabled and not self.j[k].sweep:
                    self.j[k].goal = self.j[k].pos          # hold where it has got to
        for k in range(1, JOINTS + 1):
            J = self.j[k]
            if not J.enabled:
                continue
            kind = _JOINTS[k - 1][1]
            lo, hi = self.limits(k)
            if J.sweep and abs(J.pos - (hi if J.sweep > 0 else lo)) < 0.5:
                J.sweep = -J.sweep
                J.goal = hi if J.sweep > 0 else lo
            v = {"lifter": _LIFTER_SPEED, "visor": _VISOR_SPEED}.get(kind, self._speed(k))
            step = v * dt
            err = J.goal - J.pos
            J.pos = J.goal if abs(err) <= step else J.pos + (step if err > 0 else -step)

    def _telemetry(self) -> str:
        ms = int((time.monotonic() - self.t0) * 1000)
        m = self._tele_mask
        r = range(1, JOINTS + 1)
        f = [f"KT,{ms},{self.op_mode},{m}"]
        if m & 0x01: f += [f"{self.j[9].pos:.1f}", f"{self.j[10].pos:.1f}"]
        if m & 0x04: f += ["992"] * 12
        if m & 0x08: f += ["0", "1"]
        if m & 0x10: f += [f"{self.j[k].pos:.1f}" for k in r]
        if m & 0x20: f += [f"{self.j[k].goal:.1f}" for k in r] + [str(self.state_note(k)[0]) for k in r]
        if m & 0x80: f += ["200000"]
        return ",".join(f)

    def _run(self) -> None:
        last = 0.0
        while self._open:
            time.sleep(0.005)
            with self._lock:
                self._advance()
                hz = self._tele_hz
                if hz and time.monotonic() - last >= 1.0 / hz:
                    last = time.monotonic()
                    self._reply(self._telemetry())

    def _reply(self, body: str) -> None:
        self._emit(f"<{body}>\r\n".encode())

    def _handle(self, b: str) -> None:  # noqa: C901 - mirrors the firmware's switch
        if not b.startswith("K") or len(b) < 2:
            return
        c, rest = b[1], b[2:]
        n = len(self.params)
        num = re.match(r"(-?\d+)", rest)
        if c == "P":
            return self._reply(f"KP,{FW_INT}")
        if c == "C":
            return self._reply(f"KC,{n}")
        if c in "NG" and num:
            i = int(num.group(1))
            if not 0 <= i < n:
                return self._reply(f"KE{i},1")
            p = self.params[i]
            if c == "N":
                return self._reply(f"KN{i},{p.vmin},{p.vmax},{p.value},{p.key}")
            return self._reply(f"KG{i},{p.value}")
        if c == "S":
            m = re.match(r"(\d+),(-?\d+)$", rest)
            if not m:
                return self._reply("KE0,2")
            i, v = int(m.group(1)), int(m.group(2))
            if not 0 <= i < n:
                return self._reply(f"KE{i},1")
            p = self.params[i]
            if not p.vmin <= v <= p.vmax:
                return self._reply(f"KE{i},2")
            p.value = v
            return self._reply(f"KS{i},{v}")
        if c == "W":
            return self._reply("KW,1")
        if c == "L":
            if self.enabled_mask():
                self._disable((1 << JOINTS) - 1)
            return self._reply("KL,1")
        if c == "T":
            return self._reply(self._telemetry())
        if c == "R":
            m = re.match(r"(\d+)(?:,(\d+))?", rest)
            if m:
                self._tele_hz = min(100, int(m.group(1)))
                if m.group(2) is not None:
                    self._tele_mask = int(m.group(2)) & 0xFF
            return self._reply(f"KR{self._tele_hz},{self._tele_mask}")
        if c == "M":
            return self._reply("KM,0")
        if c == "A":
            if rest == "":
                return self._reply(f"KA,{len(ACTIONS)}")
            if rest.startswith(","):
                ok, msg = self._action(rest[1:])
                return self._reply(f"KA,{1 if ok else 0},{msg}")
            if num and 0 <= int(num.group(1)) < len(ACTIONS):
                g, lbl, cmd = ACTIONS[int(num.group(1))]
                return self._reply(f"KA{int(num.group(1))},{g},{lbl},{cmd}")
            return self._reply("KE0,1")
        if c == "J":
            return self._joints(rest)
        return self._reply("KE0,1")

    def _joints(self, rest: str) -> None:
        if rest == "":
            return self._reply(f"KJ,{JOINTS},{self.enabled_mask()},{self.op_mode}")
        if rest[0].isdigit():
            k = int(rest)
            if not 1 <= k <= JOINTS:
                return self._reply("KE0,1")
            lo, hi = self.limits(k)
            st, note = self.state_note(k)
            J = self.j[k]
            return self._reply(f"KJ{k},{_JOINTS[k - 1][0]},{st},{round(J.pos * 10)},{round(lo * 10)},"
                               f"{round(hi * 10)},{round(self.home(k) * 10)},{round(J.goal * 10)},{note}")
        sub, args = rest[0], rest[1:].lstrip(",")
        if sub == "P":
            fields = rest[2:].split(",") if rest.startswith("P,") else []
            took = 0
            for k, s in enumerate(fields[:JOINTS], start=1):
                if s.strip() == "" or not self.enabled_mask() & (1 << (k - 1)):
                    continue
                lo, hi = self.limits(k)
                self.j[k].goal = max(lo, min(hi, int(s) / 10.0))
                self.j[k].sweep = 0
                took |= 1 << (k - 1)
            if took:
                self._live = True
                self._host_s = time.monotonic()
            return self._reply(f"KJP,{took}")
        if sub in "ED":
            mask = int(args) if args.isdigit() else (1 << JOINTS) - 1
            if sub == "E":
                on, why = self._enable(mask)
                return self._reply(f"KJE,{on},{why}")
            self._disable(mask)
            return self._reply(f"KJD,{self.enabled_mask()}")
        if sub == "X":
            self._go_idle()
            warn = "" if self.rc_switch_idle else "the RC mode switch is not at IDLE and takes Bob back: set it to IDLE"
            return self._reply(f"KJX,1,{warn}")
        if sub == "Z":
            return self._reply("KE0,2")
        return self._reply("KE0,1")

    def _action(self, cmd: str) -> tuple[bool, str]:
        m = re.match(r"(enable|disable)(?::(\d+))?$", cmd)
        if m:
            mask = (1 << JOINTS) - 1 if not m.group(2) or m.group(2) == "0" else 1 << (int(m.group(2)) - 1)
            if m.group(1) == "enable":
                on, why = self._enable(mask)
                return bool(on & mask), f"enabled mask {on}" + (f" - {why}" if why else "")
            self._disable(mask)
            return True, f"enabled mask {self.enabled_mask()}"
        if cmd == "estop":
            self._go_idle()
            return True, "every joint off, Bob IDLE"
        if cmd == "clear":
            return True, "0 motor(s) answering again" + ("; the lifter fault needs Calibrate" if self.lifter_fault else "")
        if cmd == "home":
            on = self.enabled_mask()
            for k in range(1, JOINTS + 1):
                if on & (1 << (k - 1)):
                    self.j[k].goal, self.j[k].sweep = self.home(k), 0
            self._live = False
            return bool(on), f"homing mask {on}" if on else "no joint enabled"
        m = re.match(r"sweep(?::(\d+))?$", cmd)
        if m:
            want = int(m.group(1)) if m.group(1) and int(m.group(1)) > 0 else (1 << JOINTS) - 1
            for k in range(1, JOINTS + 1):
                J = self.j[k]
                if want & self.enabled_mask() & (1 << (k - 1)) and not J.sweep:
                    lo, hi = self.limits(k)
                    J.sweep = 1 if J.pos - lo < hi - J.pos else -1
                    J.goal = hi if J.sweep > 0 else lo
            on = sum(1 << (k - 1) for k in range(1, JOINTS + 1) if self.j[k].sweep)
            self._live = False
            return bool(on), (f"sweeping mask {on} between each joint's endpoints; stop to end" if on
                              else "none of those joints is enabled")
        if cmd == "stop":
            for k in range(1, JOINTS + 1):
                if self.j[k].sweep:
                    self.j[k].sweep, self.j[k].goal = 0, self.j[k].pos
            return True, "stopped: holding"
        if cmd == "calibrate":
            if self.enabled_mask() or self.op_mode != IDLE:
                return False, "Calibrate runs in IDLE: switch every joint off (and the RC mode switch to IDLE) first"
            self.calibrated, self.lifter_fault = True, False
            for k in range(1, 7):
                self.j[k].pos = self.j[k].goal = 0.0
            return True, "calibrating, as the RC home switch does"
        if cmd == "status":
            return True, "printed on the console"
        return False, "unknown action"

    # -- test helpers --------------------------------------------------------- #
    def set_mode(self, mode: int) -> None:
        """As the RC mode switch (or the menu): CONTROL / AUTO take Bob from the host."""
        with self._lock:
            if mode != MANUAL:
                self._forget()
            self.op_mode = mode
