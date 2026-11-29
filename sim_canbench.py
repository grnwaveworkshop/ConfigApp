"""A pretend CanBench board: a Transport that answers the <K...> and <KJ...> protocol the way
the firmware does (CanBench src/CommandProtocol.cpp, Joints.cpp), with six simulated joints.

Use it to try the Joints tab and the web bridge with no board at all, and in the tests:

    py bridge.py --sim                 # configurator / test page against the pretend robot
    bot = RobotClient(SimCanBench())   # in code

The settings come from CanBench's own ConfigParams.def when it is next to ConfigApp
(Software/CanBench/src), so the Config tab shows the real keys; otherwise a built-in subset.
The "sim-bench" preset (the default) turns all six joints on as simulated joints with the
configurator's slider ranges, like CanBench's SDCard/examples/sim-bench.ini.
"""
from __future__ import annotations

import math
import re
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from transport import Transport

FW_INT = 100            # 0.1.0
JOINTS = 6
_DEF = Path(__file__).resolve().parent.parent / "CanBench" / "src" / "ConfigParams.def"
_PARAM_RE = re.compile(
    r'^PARAM\(\s*(\w+)\s*,\s*"([^"]+)"\s*,\s*(\w+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(\d+)\s*,\s*"(.*)"\)')
CONFIGURATOR_RANGES = {1: (-180, 180), 2: (-20, 200), 3: (-165, 120), 4: (-150, 150), 5: (-80, 80), 6: (-170, 170)}

ACTIONS = [("Motors", "Enable all", "enable"), ("Motors", "Disable all", "disable"),
           ("Motors", "E-STOP", "estop"), ("Motors", "Clear faults", "clear"), ("Motors", "Home", "home"),
           ("Motors", "Sweep test", "sweep"), ("Motors", "Stop", "stop"),
           ("Bus", "Scan buses", "scan"), ("System", "Status", "status")]


@dataclass
class _Param:
    key: str
    default: int
    vmin: int
    vmax: int
    scale: int
    desc: str
    value: int = 0


def _builtin_params() -> list[_Param]:
    ps = [_Param("none", 0, 0, 0, 1, "Placeholder for id 0, not a setting"),
          _Param("loop.rateHz", 200, 50, 1000, 1, "Command rate while enabled (Hz)"),
          _Param("safety.hostTimeoutMs", 500, 0, 10000, 1, "Streamed targets stop: hold (ms)")]
    for j in range(1, JOINTS + 1):
        p = f"joint.j{j}."
        ps += [_Param(p + "enabled", 0, 0, 1, 1, "1 = this joint has a motor"),
               _Param(p + "protocol", 1, 0, 9, 1, "Protocol"),
               _Param(p + "model", 1, 0, 3, 1, "Motor type"),
               _Param(p + "min", -300, -3600, 3600, 10, "Endpoint low (deg)"),
               _Param(p + "max", 300, -3600, 3600, 10, "Endpoint high (deg)"),
               _Param(p + "home", 0, -3600, 3600, 10, "Home (deg)"),
               _Param(p + "maxVel", 60, 1, 1440, 1, "Speed limit (deg/s)"),
               _Param(p + "maxAcc", 240, 0, 10000, 1, "Acceleration limit (deg/s^2)")]
    return ps


def load_params() -> list[_Param]:
    if _DEF.exists():
        ps = []
        for line in _DEF.read_text(encoding="utf-8").splitlines():
            m = _PARAM_RE.match(line.strip())
            if m:
                _e, key, _t, d, lo, hi, sc, desc = m.groups()
                ps.append(_Param(key, int(d), int(lo), int(hi), int(sc), desc))
        if ps:
            return ps
    return _builtin_params()


@dataclass
class _Joint:
    pos: float = 0.0        # measured, deg
    vel: float = 0.0
    sp: float = 0.0         # profile setpoint
    spv: float = 0.0
    goal: float = 0.0
    enabled: bool = False
    faulted: bool = False
    why: str = ""           # the fault reason; kept as last_fault through clear (like the firmware)
    last_fault: str = ""


@dataclass
class SimCanBench(Transport):
    preset: str = "sim-bench"
    params: list[_Param] = field(default_factory=load_params)

    def __post_init__(self) -> None:
        Transport.__init__(self)
        for p in self.params:
            p.value = p.default
        if self.preset == "sim-bench":
            for j, (lo, hi) in CONFIGURATOR_RANGES.items():
                pre = f"joint.j{j}."
                self._set_key(pre + "enabled", 1)
                self._set_key(pre + "protocol", 9)
                self._set_key(pre + "min", lo * 10)
                self._set_key(pre + "max", hi * 10)
                self._set_key(pre + "maxVel", 180)
                self._set_key(pre + "maxAcc", 720)
        self.j = [_Joint() for _ in range(JOINTS + 1)]
        self._open = False
        self._lock = threading.RLock()
        self._tele_hz = 0
        self._tele_mask = 0xFF
        self._t_last = time.monotonic()
        self._host_ms = 0.0
        self._streaming = False
        self._sweeping = False
        self._sweep_mask = 0
        self._thread: threading.Thread | None = None
        self.sent: list[str] = []          # every frame body received, for tests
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
        return "simulated CanBench"

    def write(self, data: bytes) -> None:
        for body in re.findall(r"<([^<>]*)>", data.decode("ascii", "replace")):
            self.sent.append(body)
            with self._lock:
                self._advance()
                self._handle(body)

    # -- the pretend firmware ------------------------------------------------- #
    def _reply(self, body: str) -> None:
        self._emit(f"<{body}>\r\n".encode())

    def _key(self, key: str) -> _Param:
        return next(p for p in self.params if p.key == key)

    def _set_key(self, key: str, v: int) -> None:
        try:
            self._key(key).value = v
        except StopIteration:
            pass

    def _get(self, j: int, name: str, default: int = 0) -> int:
        try:
            return self._key(f"joint.j{j}.{name}").value
        except StopIteration:
            return default

    def used(self, j: int) -> bool:
        return self._get(j, "enabled") == 1

    def limits(self, j: int) -> tuple[float, float]:
        lo, hi = self._get(j, "min", -300) / 10.0, self._get(j, "max", 300) / 10.0
        return (lo, hi) if lo <= hi else (hi, lo)

    def label(self, j: int) -> str:
        return f"J{j} sim" if self.used(j) else f"J{j} off"

    def state(self, j: int) -> int:
        J = self.j[j]
        if not self.used(j):
            return 0
        if J.faulted:
            return 4
        return 3 if J.enabled else 2

    def mode(self) -> int:
        if any(self.j[k].faulted for k in range(1, JOINTS + 1)):
            return 3
        if not any(self.j[k].enabled for k in range(1, JOINTS + 1)):
            return 0
        if self._sweeping:
            return 4
        return 2 if self._streaming else 1

    def hand_move(self, j: int, deg: float) -> None:
        """Tests: someone moves joint j by hand (torque off), like holding the real arm."""
        with self._lock:
            J = self.j[j]
            if not J.enabled:
                J.pos = J.sp = J.goal = float(deg)

    def enabled_mask(self) -> int:
        return sum(1 << (k - 1) for k in range(1, JOINTS + 1) if self.j[k].enabled)

    def _advance(self) -> None:
        """Run the joints' motion limiter and a first-order 'motor' up to now."""
        now = time.monotonic()
        dt = min(0.1, now - self._t_last)
        self._t_last = now
        host_to = 0.5
        try:
            host_to = self._key("safety.hostTimeoutMs").value / 1000.0
        except StopIteration:
            pass
        if self._streaming and host_to and now - self._host_ms > host_to:
            self._streaming = False
            for k in range(1, JOINTS + 1):
                if self.j[k].enabled:
                    self.j[k].goal = self.j[k].sp
        steps = max(1, int(dt / 0.005))
        h = dt / steps
        for k in range(1, JOINTS + 1):
            J = self.j[k]
            if not self.used(k):
                continue
            vmax, amax = float(self._get(k, "maxVel", 60)), float(self._get(k, "maxAcc", 240))
            for _ in range(steps):
                if J.enabled and self._sweeping and self._sweep_mask & (1 << (k - 1)) and J.sp == J.goal and J.spv == 0.0:
                    lo, hi = self.limits(k)       # sweep: at one endpoint, head for the other
                    J.goal = lo if J.goal >= hi else hi
                if J.enabled:
                    err = J.goal - J.sp
                    hh = 0.5 * amax * h
                    vdes = min(vmax, -hh + math.sqrt(hh * hh + 2 * amax * abs(err))) if amax > 0 else vmax
                    vdes = math.copysign(vdes, err)
                    if abs(vdes) * h > abs(err):
                        vdes = err / h
                    dv = vdes - J.spv
                    if amax > 0:
                        dv = max(-amax * h, min(amax * h, dv))
                    J.spv += dv
                    J.sp += J.spv * h
                    if abs(J.goal - J.sp) < 1e-3 and abs(J.spv) <= 2 * amax * h:
                        J.sp, J.spv = J.goal, 0.0
                    # the motor follows the setpoint with a 40 ms lag
                    new = J.pos + (J.sp - J.pos) * min(1.0, h / 0.04)
                    J.vel = (new - J.pos) / h
                    J.pos = new
                else:
                    J.vel *= 0.9
                    J.sp, J.goal = J.pos, J.pos

    def _telemetry(self) -> str:
        ms = int((time.monotonic() - self.t0) * 1000)
        m = self._tele_mask
        f = [f"KT,{ms},{self.mode()},{m}"]
        r = range(1, JOINTS + 1)
        if m & 0x01: f += [f"{self.j[k].pos:.1f}" for k in r]
        if m & 0x02: f += [f"{self.j[k].sp:.1f}" for k in r]
        if m & 0x04: f += [f"{self.j[k].vel:.1f}" for k in r]
        if m & 0x08: f += [f"{(self.j[k].sp - self.j[k].pos) * 0.02:.2f}" for k in r]
        if m & 0x10: f += ["31.5" if self.used(k) else "nan" for k in r]
        if m & 0x20: f += [str(self.state(k)) for k in r] + ["0"] * JOINTS
        if m & 0x40: f += ["0", "0", "0", "0", "0", "0"]
        if m & 0x80: f += ["200", str(int((time.monotonic() - self._host_ms) * 1000)) if self._host_ms else "0", "0"]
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
        if c in "NDG" and num:
            i = int(num.group(1))
            if not 0 <= i < n:
                return self._reply(f"KE{i},1")
            p = self.params[i]
            if c == "N":
                return self._reply(f"KN{i},{p.vmin},{p.vmax},{p.value},{p.key},{p.scale}")
            if c == "D":
                return self._reply(f"KD{i},{p.desc}")
            return self._reply(f"KG{i},{p.value}")
        if c == "S":
            m = re.match(r"(\d+),(-?\d+)$", rest)
            if not m:
                return self._reply("KE0,2")
            i, v = int(m.group(1)), int(m.group(2))
            if not 0 < i < n:
                return self._reply(f"KE{i},1")
            p = self.params[i]
            if not p.vmin <= v <= p.vmax:
                return self._reply(f"KE{i},2")
            p.value = v
            return self._reply(f"KS{i},{v}")
        if c == "W":
            return self._reply("KW,1")
        if c == "L":
            return self._reply("KL,1")
        if c == "T":
            return self._reply(self._telemetry())
        if c == "R":
            m = re.match(r"(\d+)(?:,(\d+))?", rest)
            if m:
                self._tele_hz = min(200, int(m.group(1)))
                if m.group(2) is not None:
                    self._tele_mask = int(m.group(2))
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
            return self._reply(f"KJ,{JOINTS},{self.enabled_mask()},{self.mode()}")
        if rest[0].isdigit():
            k = int(rest)
            if not 1 <= k <= JOINTS:
                return self._reply("KE0,1")
            lo, hi = self.limits(k)
            J = self.j[k]
            return self._reply(f"KJ{k},{self.label(k)},{self.state(k)},{round(J.pos * 10)},"
                               f"{round(lo * 10)},{round(hi * 10)},{self._get(k, 'home')},{round(J.goal * 10)},"
                               f"{J.why if J.faulted else (('last fault: ' + J.last_fault) if J.last_fault else '')}")
        sub, args = rest[0], rest[1:].lstrip(",")
        if sub == "P":
            fields = rest[2:].split(",") if rest.startswith("P,") else []
            took = 0
            for k, s in enumerate(fields[:JOINTS], start=1):
                if s.strip() == "" or not self.j[k].enabled:
                    continue
                lo, hi = self.limits(k)
                self.j[k].goal = max(lo, min(hi, int(s) / 10.0))
                took |= 1 << (k - 1)
            if took:
                self._host_ms = time.monotonic()
                self._streaming = True
                self._sweep_mask &= ~took          # a target takes only its joints out of a sweep
                self._sweeping = self._sweeping and bool(self._sweep_mask & self.enabled_mask())
            return self._reply(f"KJP,{took}")
        if sub in "ED":
            mask = int(args) if args.isdigit() else 0x3F
            if sub == "E":
                ok, msg = self._enable(mask)
                return self._reply(f"KJE,{self.enabled_mask()},{msg}")
            for k in range(1, JOINTS + 1):
                if mask & (1 << (k - 1)):
                    self.j[k].enabled = False
            if not self.enabled_mask():
                self._streaming = False
                self._sweeping = False
            return self._reply(f"KJD,{self.enabled_mask()}")
        if sub == "X":
            for k in range(1, JOINTS + 1):
                self.j[k].enabled = False
            self._streaming = False
            self._sweeping = False
            return self._reply("KJX,1")
        if sub == "Z":
            k = int(args) if args.isdigit() else 0
            if not 1 <= k <= JOINTS or not self.used(k):
                return self._reply("KE0,2")
            J = self.j[k]
            z = self._get(k, "zero") + round(J.pos * 10)
            self._set_key(f"joint.j{k}.zero", z)
            J.goal -= J.pos
            J.sp -= J.pos
            J.pos = 0.0
            return self._reply(f"KJZ,{k},{z}")
        return self._reply("KE0,1")

    def _enable(self, mask: int) -> tuple[bool, str]:
        why = []
        for k in range(1, JOINTS + 1):
            if not mask & (1 << (k - 1)) or self.j[k].enabled:
                continue
            if not self.used(k):
                if mask != 0x3F:
                    why.append(f"J{k} is off (joint.enabled = 0)")
                continue
            if self.j[k].faulted:
                why.append(f"J{k} has a fault: clear it first")
                continue
            J = self.j[k]
            J.enabled, J.goal, J.sp, J.spv = True, J.pos, J.pos, 0.0
        return bool(self.enabled_mask() & mask), "; ".join(why)

    def _action(self, cmd: str) -> tuple[bool, str]:
        m = re.match(r"(enable|disable)(?::(\d))?$", cmd)
        if m:
            mask = 0x3F if m.group(2) is None else 1 << (int(m.group(2)) - 1)
            if m.group(1) == "enable":
                ok, why = self._enable(mask)
                return ok, f"enabled mask {self.enabled_mask()}" + (f" - {why}" if why else "")
            for k in range(1, JOINTS + 1):
                if mask & (1 << (k - 1)):
                    self.j[k].enabled = False
            return True, f"enabled mask {self.enabled_mask()}"
        if cmd == "estop":
            self._joints("X")
            return True, "every joint disabled"
        if cmd == "clear":
            n = sum(1 for k in range(1, JOINTS + 1) if self.j[k].faulted)
            for k in range(1, JOINTS + 1):
                self.j[k].faulted = False
            return True, f"{n} fault(s) cleared"
        if cmd == "home":
            took = 0
            for k in range(1, JOINTS + 1):
                if self.j[k].enabled:
                    lo, hi = self.limits(k)
                    self.j[k].goal = max(lo, min(hi, self._get(k, "home") / 10.0))
                    took |= 1 << (k - 1)
            self._streaming = False
            self._sweeping = False
            return bool(took), f"homing mask {took}" if took else "no joint enabled"
        m = re.match(r"setid:(\d),(\d+)$", cmd)
        if m:                                  # as the firmware's Joints::SetMotorId
            k, new = int(m.group(1)), int(m.group(2))
            if not 1 <= k <= JOINTS or not self.used(k) or self._get(k, "protocol") != 1:
                return False, f"J{k} is not a RobStride joint"
            if self.enabled_mask():
                return False, "disable every joint first (setid waits for the motor's answer)"
            if not 1 <= new <= 126:
                return False, "new id must be 1-126"
            old = self._get(k, "canId")
            if new == old:
                return False, f"J{k}'s motor already has id {new}"
            for o in range(1, JOINTS + 1):
                if o != k and self.used(o) and self._get(o, "bus") == self._get(k, "bus") and self._get(o, "canId") == new:
                    return False, f"J{o} already uses id {new} on that bus"
            self._set_key(f"joint.j{k}.canId", new)
            return True, f"J{k} motor id {old} changed to {new} (the motor answered); Save to SD so CanBench keeps it"
        if cmd == "scan":
            return True, "XTC1: nothing | XTC2: nothing (simulated joints only)"
        m = re.match(r"sweep(?::(\d+))?$", cmd)
        if m:                                  # sweep or sweep:MASK, like the firmware
            want = int(m.group(1)) if m.group(1) and int(m.group(1)) > 0 else 0x3F
            took = 0
            for k in range(1, JOINTS + 1):
                if not self.j[k].enabled:
                    continue
                if not want & (1 << (k - 1)):
                    self.j[k].goal = self.j[k].sp      # enabled but not chosen: hold
                    continue
                self.j[k].goal = self.limits(k)[1]
                took |= 1 << (k - 1)
            self._sweeping = bool(took)
            self._sweep_mask = took
            self._streaming = False
            return bool(took), (f"sweeping mask {took} between each joint's endpoints; stop to end" if took
                                else "none of those joints has torque on")
        if cmd == "stop":
            self._sweeping = False
            for k in range(1, JOINTS + 1):
                if self.j[k].enabled:
                    self.j[k].goal = self.j[k].sp
            return True, "stopped: holding"
        if cmd == "status":
            return True, "printed on the console"
        return False, "unknown action"

    # -- test helpers --------------------------------------------------------- #
    def fault(self, j: int, why: str = "test fault") -> None:
        with self._lock:
            self.j[j].faulted = True
            self.j[j].why = self.j[j].last_fault = why
            self._sweeping = False
            if any(self.j[k].enabled for k in range(1, JOINTS + 1)):
                for k in range(1, JOINTS + 1):
                    self.j[k].enabled = False
            self._streaming = False
