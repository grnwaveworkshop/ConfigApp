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

import envelope
import takeproc
import takes
from transport import Transport

FW_INT = 1200           # 0.12.0: arm.hold.auto (into the hold by itself after a move); 0.11.0: arm.hold.armVel (the pretend arm weighs nothing); 0.10.0: gravity hold (hold:on/off, mode 9); 0.9.2: E-STOP holds, <KL> lets go softly, motor settings locked; 0.9.0: AUTO (auto:on/off, <KJA>); 0.7.3: a board play leaves out joints with torque off
JOINTS = 6


def _hash1(i: int, s: int) -> float:
    """droid-libs AliveMotion / Motion Studio hash1 (uint32 arithmetic)."""
    h = (i * 374761393 + s * 668265263) & 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    return (h ^ (h >> 16)) / 4294967295 * 2 - 1


def _noise1(x: float, s: int) -> float:
    i = math.floor(x)
    f = x - i
    w = f * f * f * (f * (f * 6 - 15) + 10)
    return 2 * (_hash1(i, s) * f * (1 - w) + _hash1(i + 1, s) * (f - 1) * w)


def _fbm(x: float, s: int) -> float:
    return (_noise1(x, s) + 0.5 * _noise1(2.03 * x, s + 17) + 0.25 * _noise1(4.07 * x, s + 31)) / 1.75
NAME_MAX = 15
PARK_STALL_S = 1.0      # as Joints.cpp kParkStallMs
PARK_SETTLE_S = 0.3     # as Joints.cpp kParkSettleMs, kStillDegS, kStillMaxMs
STILL_DEG_S = 3.0
STILL_MAX_S = 2.0
ESTOP_REPRESS_S = 0.3   # EStopLatch.hpp kRepressMs (0.9.3)
ESTOP_LOWER_S = 1.0     # EStopLatch.hpp kLowerMs: the second press's ramp (0.9.3)
MOTOR_KEYS = ("enabled", "protocol", "model", "bus", "canId")     # Joints::IsMotorSettingLocked
_NAME_DESC = "Joint name: 0-15 letters, digits, - _ . (no spaces), shown beside J1..J6; empty = none"
_PHASE_NOTES = {"park_move": "parking: going home", "park_settle": "parking: settling at home",
                "release": "releasing: stiffness fading", "release_still": "releasing: waiting until still"}
_DEF = Path(__file__).resolve().parent.parent / "CanBench" / "src" / "ConfigParams.def"
_PARAM_RE = re.compile(
    r'^PARAM\(\s*(\w+)\s*,\s*"([^"]+)"\s*,\s*(\w+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(\d+)\s*,\s*"(.*)"\)')
CONFIGURATOR_RANGES = {1: (-180, 180), 2: (-20, 200), 3: (-165, 120), 4: (-150, 150), 5: (-80, 80), 6: (-170, 170)}

ACTIONS = [("Motors", "Enable all", "enable"), ("Motors", "Disable all", "disable"),
           ("Motors", "E-STOP", "estop"), ("Motors", "Clear faults", "clear"), ("Motors", "Home", "home"),
           ("Motors", "Park", "park"), ("Motors", "Sweep test", "sweep"), ("Motors", "Stop", "stop"),
           ("Joints", "Set home here", "sethome"), ("Joints", "Show limits", "limits"),
           ("Takes", "Record start/stop", "rec:toggle"), ("Takes", "Play last take", "play:last"),
           ("Takes", "Log start/stop", "log:toggle"), ("Takes", "List files", "files"),
           ("Bus", "Scan buses", "scan"), ("System", "Status", "status")]
FOLLOW_TAU = 0.03       # FollowStep.hpp kFollowTau: a playing joint's setpoint closes on its goal in 30 ms
CATCH_UP_SHARE = 0.5    # FollowStep.hpp kCatchUpShare: of maxAcc, for slowing the catch-up (0.9.4)
MIN_LEAD_S = 0.3        # Playback.cpp kMinLeadMs
# FileTransfer::Allowed: read these; write the first two kinds only
_READ_NAMES = re.compile(r"(jointlimits\.ini|sequences\.ini|config\.ini|REC/REC_\d+\.csv|LOG/LOG_\d+\.csv)$", re.I)
_WRITE_NAMES = re.compile(r"(jointlimits\.ini|sequences\.ini|REC/REC_\d+\.csv)$", re.I)


def follow_step(pos: float, vel: float, goal: float, rate: float, vmax: float, amax: float,
                lo: float, hi: float, h: float) -> tuple[float, float]:
    """FollowStep.hpp (CanBench 0.9.4): one tick of a joint following a curve -> (vel, pos)."""
    err = goal - pos
    catch_up = err / FOLLOW_TAU
    if amax > 0:
        a = CATCH_UP_SHARE * amax
        d_lin = a * FOLLOW_TAU * FOLLOW_TAU
        if abs(err) > d_lin:
            catch_up = math.copysign(math.sqrt(2 * a * (abs(err) - 0.5 * d_lin)), err)
    v = rate + catch_up
    v = max(-vmax, min(vmax, v))
    if amax > 0 and h > 0:
        v = vel + max(-amax * h, min(amax * h, v - vel))
        stop_hi, stop_lo = max(hi, pos), min(lo, pos)
        if rate == 0.0:
            if pos <= goal < stop_hi:
                stop_hi = goal
            if stop_lo < goal <= pos:
                stop_lo = goal
        if v > 0:
            d = stop_hi - pos
            vb = math.sqrt(2 * amax * d)
            vb = d / h if vb * h > d else vb
            v = min(v, vb)
        elif v < 0:
            d = pos - stop_lo
            vb = math.sqrt(2 * amax * d)
            vb = d / h if vb * h > d else vb
            v = max(v, -vb)
    return v, pos + v * h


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
    phase: str = "run"      # run, park_move, park_settle, release, release_still (Joints.cpp Phase)
    phase_t: float = 0.0    # when the phase began (monotonic s)
    release_s: float = 0.0  # release: the stiffness ramp (park.releaseMs, or E-STOP's 1 s)
    eff: float = 0.0        # goal inside the coupled limits (jointlimits.ini)
    lim_table: int = 0      # the table holding / pushing it, 0 none, -1 bad file
    lim_push: bool = False
    stall_t: float = 0.0    # park: stopped short of home since
    follow: bool = False    # the player drives it (Joints.cpp bFollow)
    follow_rate: float = 0.0
    firm: bool = False      # arm.hold.auto: stiff until the next command (Joints.cpp bFirm)
    still_t: float = 0.0    # arm.hold.auto: at rest at its goal since
    target: int = 0         # the last host target (deg x10) and when
    target_t: float = 0.0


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
        self.names = [""] * JOINTS          # joint.jN.name, text keys 0..5 (<KX>)
        self.files: dict[str, bytes] = {}   # the pretend SD card (<KF>): jointlimits.ini
        self.limit_set = envelope.LimitSet()
        self.limits_status = "none"
        self._upload: tuple[str, int, bytearray] | None = None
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
        self._rec: dict = {"state": 0, "frames": [], "joints": [], "file": "", "end": "stopped"}
        self._log: dict = {"state": 0, "rows": [], "joints": [], "file": "", "end": "stopped"}
        self._play: dict | None = None     # Playback.cpp: name, lanes, lead, times, end
        self._play_msg = ""                    # Playback::LastMessage(), <KJR>'s last field
        self._guide = 0                    # the gravity hold's joints (BeginGuide, CanBench 0.10.0)
        self._auto: dict | None = None     # Auto.cpp: state, style, rest pose, fade (motion: smooth noise)
        self._auto_msg = ""                    # Auto::LastMessage(), <KJA>'s last field
        self._estop = False                # EStopLatch: holding until clear
        self._estop_t = 0.0                # the last press (monotonic s), 0 = none
        self._reload = False               # <KL> waiting for the joints to let go
        self.console: list[str] = []       # what the board would print (Serial), for tests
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
        return "simulated CanBench" + (f" ({self.ini_name})" if self.ini_name else "")

    ini_name = ""

    def load_ini(self, path: Path) -> int:
        """Take a CanBench config.ini's settings (`key = value`, raw integers as on the SD card;
        `[section]`, `#` and `;` lines skipped), e.g. a copy of the real board's, so the sim has its
        endpoints, speed limits and joints on/off. `sim.jN.pos = <tenths of a degree>` sets where
        joint N starts. Unknown keys are ignored. Returns how many lines were used."""
        used = 0
        for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
            nm = re.match(r"\s*joint\.j(\d)\.name\s*=\s*([^\s;#]*)\s*(?:[;#].*)?$", line)
            if nm and 1 <= int(nm.group(1)) <= JOINTS:
                if self.set_name(int(nm.group(1)) - 1, nm.group(2)) is None:
                    used += 1
                continue
            m = re.match(r"\s*([\w.]+)\s*=\s*(-?\d+)\s*(?:[;#].*)?$", line)
            if not m:
                continue
            key, v = m.group(1), int(m.group(2))
            p = re.fullmatch(r"sim\.j(\d)\.pos", key)
            if p and 1 <= int(p.group(1)) <= JOINTS:
                J = self.j[int(p.group(1))]
                J.pos = J.sp = J.goal = v / 10.0
                used += 1
                continue
            if any(q.key == key for q in self.params):
                self._set_key(key, v)
                used += 1
        self.ini_name = Path(path).name
        return used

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

    def set_name(self, t: int, value: str) -> str | None:
        """Text key t (joint t+1's name), as ConfigManager::SetText. None = taken, else why not."""
        if not 0 <= t < JOINTS:
            return "no such text key"
        if len(value) > NAME_MAX:
            return "at most 15 characters"
        if not re.fullmatch(r"[A-Za-z0-9_.-]*", value):
            return "letters, digits, - _ . only (no spaces)"
        if value and any(i != t and n.lower() == value.lower() for i, n in enumerate(self.names)):
            return "another joint has that name"
        self.names[t] = value
        return None

    def _key_ms(self, key: str, default: int) -> int:
        try:
            return self._key(key).value
        except StopIteration:
            return default

    def _start_release(self, J: _Joint, now: float, ramp_s: float) -> None:
        J.phase, J.phase_t, J.release_s = "release", now, ramp_s
        J.goal = J.sp

    def _soft_disable(self, mask: int, ramp_s: float | None = None) -> None:
        """Joints::Disable / releaseJoints: the soft release over ramp_s (default park.releaseMs),
        or off at once when it is 0."""
        now = time.monotonic()
        if ramp_s is None:
            ramp_s = self._key_ms("park.releaseMs", 0) / 1000.0
        soft = ramp_s > 0
        for k in range(1, JOINTS + 1):
            J = self.j[k]
            if not mask & (1 << (k - 1)) or not J.enabled:
                continue
            if not soft:
                J.enabled, J.phase = False, "run"
            elif J.phase not in ("release", "release_still"):
                self._start_release(J, now, ramp_s)
        running = [self.j[k] for k in range(1, JOINTS + 1) if self.j[k].enabled and self.j[k].phase == "run"]
        if not running:
            self._streaming = False
            self._sweeping = False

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
        if self._estop:
            return 8
        if any(self.j[k].enabled and self.j[k].phase != "run" for k in range(1, JOINTS + 1)):
            return 5
        if self._sweeping:
            return 4
        if self._auto:
            return 7
        if any(self.j[k].enabled and self.j[k].follow for k in range(1, JOINTS + 1)):
            return 6
        if self._guide_mask():
            return 9
        return 2 if self._streaming else 1

    def hand_move(self, j: int, deg: float) -> None:
        """Tests: someone moves joint j by hand (torque off), like holding the real arm."""
        with self._lock:
            J = self.j[j]
            if not J.enabled:
                J.pos = J.sp = J.goal = float(deg)
            elif self._guide_mask() >> (j - 1) & 1:     # the gravity hold: it stays where it is put
                lo, hi = self.limits(j)
                J.pos = J.sp = J.goal = max(lo, min(hi, float(deg)))

    def _guide_mask(self) -> int:
        """Joints::GuideMask: letting go, a fault, an e-stop, a play or AUTO ends the gravity hold."""
        for k in range(1, JOINTS + 1):
            J = self.j[k]
            if not J.enabled or J.phase != "run" or J.follow or self._blocked_why():
                self._guide &= ~(1 << (k - 1))
        return self._guide

    def _auto_hold(self, now: float) -> None:
        """arm.hold.auto (0.12.0): a joint at rest at its goal goes into the gravity hold by itself. The
        pretend arm weighs nothing, so none is refused as too heavy."""
        for k in range(1, JOINTS + 1):
            J = self.j[k]
            if not self._key_ms("arm.hold.auto", 0) or self._key_ms(f"arm.hold.j{k}Slip", 0) <= 0 or not J.enabled \
                    or J.phase != "run" or J.follow or J.firm or self._sweeping or self._blocked_why() \
                    or J.spv or J.sp != J.goal or self._guide >> (k - 1) & 1:
                J.still_t = 0.0
            elif not J.still_t:
                J.still_t = now
            elif now - J.still_t >= 0.4:
                self._guide |= 1 << (k - 1)

    def _hold_action(self, cmd: str) -> tuple[bool, str]:
        """Actions.cpp hold: hold, hold:on[,MASK], hold:off, hold:toggle."""
        on = self._guide_mask()
        if cmd == "hold":
            return True, f"gravity hold on, mask {on}" if on else "gravity hold off"
        if cmd == "hold:off" or (cmd == "hold:toggle" and on):
            self._guide = 0
            self._firm()
            return True, "gravity hold off: every joint holds stiff here" if on else "gravity hold is off: every joint holds stiff"
        m = re.match(r"hold:(?:on(?:,(\w+))?|toggle)$", cmd)
        if not m:
            return False, "use hold:on, hold:on,MASK, hold:off, hold:toggle or hold"
        if self._blocked_why():
            return False, self._blocked_why()
        want = int(m.group(1), 0) & 0x3F if m.group(1) else 0x3F
        self._firm(want, False)
        took = sum(1 << (k - 1) for k in range(1, JOINTS + 1) if want >> (k - 1) & 1 and self.j[k].enabled
                   and self.j[k].phase == "run" and not self.j[k].follow and not self._sweeping
                   and self._key_ms(f"arm.hold.j{k}Slip", 0) > 0 and self._get(k, "kp") > 0)
        if not took:
            return False, "no joint has torque on and a slip torque (arm.hold.jNSlip)"
        self._guide |= took
        self._streaming = False
        return True, f"gravity hold on, mask {took}: push those joints to a pose"

    def _firm(self, mask: int = 0x3F, on: bool = True) -> None:
        """Joints.cpp bFirm / commanded(): Stop, hold:off, E-STOP and a fault keep joints stiff until a command."""
        for k in range(1, JOINTS + 1):
            if mask >> (k - 1) & 1:
                self.j[k].firm, self.j[k].still_t = on and self.j[k].enabled, 0.0

    def enabled_mask(self) -> int:
        return sum(1 << (k - 1) for k in range(1, JOINTS + 1) if self.j[k].enabled)

    def _holding(self) -> bool:
        """Joints::HoldingMask: torque on and not letting go."""
        return any(self.j[k].enabled and not self.j[k].phase.startswith("release") for k in range(1, JOINTS + 1))

    def _blocked_why(self) -> str:
        """Joints::BlockedWhy: why no joint may start moving."""
        if self._estop:
            return "E-STOP is on: clear it first"
        return "a fault is latched: clear it first" if any(self.j[k].faulted for k in range(1, JOINTS + 1)) else ""

    def _estop_press(self) -> str:
        """Joints::EStop + EStopLatch: hold first; a press 0.3 s or more after the last lowers, over 1 s."""
        now = time.monotonic()
        same = self._estop_t and now - self._estop_t < ESTOP_REPRESS_S
        self._estop_t = now
        if not self._holding():
            return "the joints are already releasing" if self.enabled_mask() else "no joint has torque on"
        if not self._estop:
            self._estop = True
            self._firm()
            self._guide = 0
            for k in range(1, JOINTS + 1):             # holdAll
                J = self.j[k]
                if not J.enabled or J.phase.startswith("release"):
                    continue
                J.phase, J.follow = "run", False
                amax = float(self._get(k, "maxAcc", 240))
                lo, hi = self.limits(k)
                J.goal = max(min(lo, J.sp), min(max(hi, J.sp), J.sp + (J.spv * abs(J.spv) / (2 * amax) if amax > 0 else 0.0)))
            self._streaming = False
            self._sweeping = False
            return "holding with torque on. E-STOP again lowers the joints softly; Clear lets them move"
        if same:
            return "already holding. Press again a moment later to lower the joints softly"
        self._soft_disable(0x3F, ESTOP_LOWER_S)
        return "lowering: the joints release over 1 s, then torque off"

    def _service_reload(self) -> None:
        """CommandProtocol_ServiceReload: <KL> answers once every joint has let go."""
        if not self._reload:
            return
        if self._holding():
            self._reload = False
            self._reply("KL,0,a joint was enabled again: not reloaded")
        elif not self.enabled_mask():
            self._reload = False
            self.load_limits()
            self._reply("KL,1")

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
                if self.j[k].enabled and self.j[k].phase == "run" and not self.j[k].follow:
                    self.j[k].goal = self.j[k].sp
        self._play_tick(now)
        self._auto_tick(now)
        steps = max(1, int(dt / 0.005))
        h = dt / steps
        ks = [k for k in range(1, JOINTS + 1) if self.used(k)]
        vmaxs = {k: float(self._get(k, "maxVel", 60)) for k in ks}
        amaxs = {k: float(self._get(k, "maxAcc", 240)) for k in ks}
        for k in ks:
            J = self.j[k]
            # park and the soft release (Joints.cpp controlJoint), once per advance
            if J.enabled and J.phase == "park_move":
                vmaxs[k] = min(vmaxs[k], float(self._key_ms("park.speed", 30)))
                stopped = J.sp == J.eff and J.spv == 0.0      # home, or stopped short by a limit
                if not stopped:
                    J.stall_t = 0.0
                elif not J.stall_t:
                    J.stall_t = now
                if stopped and (J.eff == J.goal or now - J.stall_t >= PARK_STALL_S):
                    J.phase, J.phase_t = "park_settle", now
            elif J.enabled and J.phase == "park_settle" and now - J.phase_t >= PARK_SETTLE_S:
                self._start_release(J, now, self._key_ms("park.releaseMs", 0) / 1000.0)
            elif J.enabled and J.phase == "release" and now - J.phase_t >= J.release_s:
                J.phase, J.phase_t = "release_still", now
            elif J.enabled and J.phase == "release_still" and (abs(J.vel) < STILL_DEG_S or now - J.phase_t >= STILL_MAX_S):
                J.enabled, J.phase = False, "run"
        for _ in range(steps):
            self._apply_limits()                  # every step, from where all the joints are
            for k in ks:
                J = self.j[k]
                vmax, amax = vmaxs[k], amaxs[k]
                goal = J.goal if J.phase.startswith("release") else J.eff
                if J.enabled and self._sweeping and self._sweep_mask & (1 << (k - 1)) and J.sp == goal and J.spv == 0.0:
                    lo, hi = self.limits(k)       # sweep: at one end (or a limit), head for the other
                    J.goal = lo if J.goal >= hi else hi
                    goal = J.sp
                if J.enabled and J.follow and J.phase == "run":
                    # FollowStep.hpp (0.9.1): track the moving goal, its speed fed forward, and brake
                    # so it can stop at the endpoints and at a goal that stands still
                    rate = J.follow_rate if goal == J.goal else 0.0
                    lo, hi = self.limits(k)
                    J.spv, J.sp = follow_step(J.sp, J.spv, goal, rate, vmax, amax, lo, hi, h)
                    new = J.pos + (J.sp - J.pos) * min(1.0, h / 0.04)
                    J.vel = (new - J.pos) / h
                    J.pos = new
                elif J.enabled:
                    err = goal - J.sp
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
                    if abs(goal - J.sp) < 1e-3 and abs(J.spv) <= 2 * amax * h:
                        J.sp, J.spv = goal, 0.0
                    # the motor follows the setpoint with a 40 ms lag
                    new = J.pos + (J.sp - J.pos) * min(1.0, h / 0.04)
                    J.vel = (new - J.pos) / h
                    J.pos = new
                else:
                    J.vel *= 0.9
                    J.sp, J.goal = J.pos, J.pos
                    J.follow = False
        self._auto_hold(now)
        self._rec_tick(now)
        self._log_tick(now)
        if not self.enabled_mask():                # card writes wait for every joint off
            self._estop = False
            self._rec_write()
            self._log_write()

    def _apply_limits(self) -> None:
        """Joints.cpp applyLimits(): each joint's goal inside this step's coupled limits."""
        js = {}
        for k in range(1, JOINTS + 1):
            J = self.j[k]
            lo, hi = self.limits(k)
            sp = J.sp if J.enabled else J.pos
            js[k] = envelope.JointIn(J.enabled and not J.phase.startswith("release"), sp, J.goal,
                                     min(lo, sp), max(hi, sp), J.enabled or self.used(k))
        out = envelope.apply(self.limit_set, js)
        for k, o in out.items():
            J = self.j[k]
            if js[k].active:
                J.eff, J.lim_table, J.lim_push = o.goal(js[k])
            else:
                J.eff, J.lim_table, J.lim_push = J.goal, 0, False

    def load_limits(self) -> str:
        """Joints::LoadLimits: (re)read jointlimits.ini from the pretend SD card."""
        data = self.files.get(envelope.FILE_NAME)
        if data is None:
            self.limit_set, self.limits_status = envelope.LimitSet(), "none"
            return "none (no file): no coupled limits"
        self.limit_set = envelope.parse(data.decode("utf-8", "replace"))
        if not self.limit_set.ok:
            self.limits_status = self.limit_set.error
            return f"{self.limit_set.error}: every joint blocked until it's fixed or removed"
        self.limits_status = "ok" if self.limit_set.tables else "none"
        return f"{len(self.limit_set.tables)} table(s)"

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
                self._service_reload()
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
            mk = re.match(r"joint\.j(\d)\.(\w+)$", p.key)
            if mk and mk.group(2) in MOTOR_KEYS and self.j[int(mk.group(1))].enabled and v != p.value:
                return self._reply(f"KE{i},3,J{mk.group(1)} has torque on: turn it off first")
            p.value = v
            return self._reply(f"KS{i},{v}")
        if c == "W":
            return self._reply("KW,1")
        if c == "L":
            self._soft_disable(0x3F)
            self._reload = True
            return self._service_reload()
        if c == "F":
            err = self._file(b)
            if err:
                self._reply(f"KE0,{err}")
            return None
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
        if c == "X":                               # text keys: the joint names (CommandProtocol handleText)
            if rest == "":
                return self._reply(f"KX,{JOINTS}")
            m = re.match(r"S(\d+),(.*)$", rest)
            if m:
                t = int(m.group(1))
                why = self.set_name(t, m.group(2))
                if why:
                    return self._reply(f"KE{t},{1 if why == 'no such text key' else 2},{why}")
                return self._reply(f"KXS{t},1,{self.names[t]},")
            if rest.startswith("O"):
                return self._reply("KE0,1")
            if num and 0 <= int(num.group(1)) < JOINTS:
                t = int(num.group(1))
                return self._reply(f"KX{t},joint.j{t + 1}.name,{self.names[t]},0,,{_NAME_DESC}")
            return self._reply("KE0,1")
        return self._reply("KE0,1")

    @staticmethod
    def _canon(name: str) -> str:
        """The card's file names are any case (FAT): one spelling for the pretend card."""
        m = re.fullmatch(r"(rec|log)/(rec|log)_(\d+)\.csv", name, re.I)
        return f"{m.group(1).upper()}/{m.group(2).upper()}_{m.group(3)}.csv" if m else name.lower()

    def card_listing(self) -> list[tuple[str, int]]:
        """SdFiles::List: the root's .ini files, then REC/ and LOG/."""
        out = [(n, len(self.files[n])) for n in (envelope.FILE_NAME, "sequences.ini") if n in self.files]
        out.append(("config.ini", len(self._config_text())))
        for d in ("REC", "LOG"):
            out += sorted((n, len(v)) for n, v in self.files.items() if n.startswith(d + "/"))
        return out[:64]

    def _config_text(self) -> bytes:
        return "".join(f"{p.key} = {p.value}\n" for p in self.params[1:]).encode()

    def _file(self, b: str) -> int:
        """FileCommands.cpp: <KFR> <KFO> <KFW> <KFC> <KFX> <KFL>. 0 = replied, else an error code.
        Uploads and the listing are refused (4) while a joint has torque on."""
        op, args = (b[2] if len(b) > 2 else ""), (b[4:] if len(b) > 3 and b[3] == "," else "")
        name, _, rest = args.partition(",")
        torque = bool(self.enabled_mask())
        if op == "L":
            if b[3:] == "":
                if torque:
                    return 4
                self._listing = self.card_listing()
                self._reply(f"KFL,{len(self._listing)}")
                return 0
            i = int(b[3:]) if b[3:].isdigit() else -1
            listing = getattr(self, "_listing", [])
            if not 0 <= i < len(listing):
                return 1
            self._reply(f"KFL{i},{listing[i][0]},{listing[i][1]}")
            return 0
        if op == "R":
            if not _READ_NAMES.fullmatch(name) or not rest.lstrip("-").isdigit():
                return 3
            key = self._canon(name)
            if key == "config.ini":
                data = self._config_text()
            elif key in self.files:
                data = self.files[key]
            else:
                self._reply("KFR,0,-1,")
                return 0
            off = int(rest)
            self._reply(f"KFR,{off},{len(data)},{data[off:off + 96].hex()}")
            return 0
        if op == "O":
            self._upload = None
            if torque:
                return 4
            if not _WRITE_NAMES.fullmatch(name):
                return 3
            if not rest.isdigit() or int(rest) > takeproc.MAX_INI_BYTES:
                return 5
            self._upload = (self._canon(name), int(rest), bytearray())
            self._reply(f"KFO,{rest}")
            return 0
        if op == "W":
            try:
                chunk = bytes.fromhex(args)
            except ValueError:
                chunk = None
            if self._upload is None or chunk is None or len(self._upload[2]) + len(chunk) > self._upload[1]:
                self._upload = None
                return 5
            self._upload[2].extend(chunk)
            self._reply(f"KFW,{len(self._upload[2])}")
            return 0
        if op == "C":
            up, self._upload = self._upload, None
            if torque:
                return 4
            import zlib
            if up is None or len(up[2]) != up[1] or f"{zlib.crc32(bytes(up[2])):08x}" != args.lower():
                return 5
            self.files[up[0]] = bytes(up[2])
            if up[0] == envelope.FILE_NAME:
                self.load_limits()
            self._reply(f"KFC,{up[1]}")
            return 0
        if op == "X":
            self._upload = None
            self._reply("KFX")
            return 0
        return 1

    def _joints(self, rest: str) -> None:
        if rest == "":
            return self._reply(f"KJ,{JOINTS},{self.enabled_mask()},{self.mode()}")
        if rest[0].isdigit():
            k = int(rest)
            if not 1 <= k <= JOINTS:
                return self._reply("KE0,1")
            lo, hi = self.limits(k)
            J = self.j[k]
            note = J.why if J.faulted else self._note(J)
            return self._reply(f"KJ{k},{self.label(k)},{self.state(k)},{round(J.pos * 10)},"
                               f"{round(lo * 10)},{round(hi * 10)},{self._get(k, 'home')},{round(J.goal * 10)},"
                               f"{note}")
        sub, args = rest[0], rest[1:].lstrip(",")
        if sub == "N":
            return self._reply("KJN," + ",".join(self.names))
        if sub == "L":
            ls = self.limit_set
            return self._reply(f"KJL,{len(ls.tables)},{ls.blocked},{self.limits_status}")
        if sub == "R":
            r, lg, pl = self._rec, self._log, self._play
            rec_ms = int((time.monotonic() - r["t0"]) * 1000) if r["state"] == 1 else 0
            pstate = pl["state"] if pl else 0
            pname = pl["name"] if pl else ""
            pms = int(pl["elapsed"] * 1000) if pl and pl["state"] == 3 else 0
            pdur = int(pl["dur"] * 1000) if pl else 0
            pmask = pl["mask"] if pl else 0
            return self._reply(f"KJR,{r['state']},{len(r['frames'])},{rec_ms},{r['file']},{pstate},{pname},{pms},"
                               f"{pdur},{pmask},{lg['state']},{len(lg['rows'])},{lg['file']},{self._play_msg}")
        if sub == "A":
            a = self._auto
            ms = int((time.monotonic() - a["t0"]) * 1000) if a else 0
            return self._reply(f"KJA,{a['state'] if a else 0},{a['style'] if a else 0},{a['mask'] if a else 0},{ms},"
                               f"{self._key_ms('arm.auto.amount', 50)},{self._key_ms('arm.auto.pace', 100)},{self._auto_msg}")
        if sub == "P":
            fields = rest[2:].split(",") if rest.startswith("P,") else []
            took = 0
            if self._blocked_why():
                fields = []
            for k, s in enumerate(fields[:JOINTS], start=1):
                J, auto = self.j[k], bool(self._key_ms("arm.hold.auto", 0))
                held = self._guide_mask() >> (k - 1) & 1
                if s.strip() == "" or not J.enabled or J.phase != "run" or J.follow or (held and not auto):
                    continue
                now = time.monotonic()                 # the same target again is a keep-alive, not a command
                repeat = J.target_t and int(s) == J.target and now - J.target_t < 0.5
                J.target, J.target_t = int(s), now
                if auto and repeat:
                    took |= 0 if held else 1 << (k - 1)
                    continue
                self._guide &= ~(1 << (k - 1))
                self._firm(1 << (k - 1), False)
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
            self._soft_disable(mask)
            return self._reply(f"KJD,{self.enabled_mask()}")
        if sub == "X":
            return self._reply(f"KJX,1,{self._estop_press()}")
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

    def _note(self, J: _Joint) -> str:
        """Joints::Note without a fault: a phase, the coupled limits, else the last fault."""
        if J.enabled and J.phase not in ("run", "park_move"):
            return _PHASE_NOTES[J.phase]
        if J.enabled and self._estop:
            return "E-STOP: holding. Clear to move; E-STOP again to lower"
        if J.enabled and J.lim_table:
            if J.lim_table < 0:
                return "holding: jointlimits.ini has an error"
            return (("parking: " if J.phase == "park_move" else "") +
                    f"{'folded' if J.lim_push else 'held'} by limit.{J.lim_table}")
        if J.enabled and J.phase == "park_move":
            return _PHASE_NOTES["park_move"]
        if J.enabled and any(J is self.j[k] and self._guide_mask() >> (k - 1) & 1 for k in range(1, JOINTS + 1)):
            return "gravity hold: push it to a pose"
        return ("last fault: " + J.last_fault) if J.last_fault else ""

    def _enable(self, mask: int) -> tuple[bool, str]:
        why = []
        self._firm(mask, False)
        if not self._key_ms("arm.hold.auto", 0):
            self._guide &= ~mask                   # out of the gravity hold: it holds stiff
        for k in range(1, JOINTS + 1):
            J = self.j[k]
            if mask & (1 << (k - 1)) and J.enabled and J.follow:
                J.follow = False                   # taken back from the player: holding
                J.goal = J.sp
            if mask & (1 << (k - 1)) and J.enabled and J.phase != "run":
                # parking or releasing: taken back, holding (Joints::Enable)
                if J.phase.startswith("park"):
                    J.goal = J.sp
                else:
                    J.goal, J.sp, J.spv = J.pos, J.pos, 0.0
                J.phase = "run"
            if not mask & (1 << (k - 1)) or self.j[k].enabled:
                continue
            if not self.used(k):
                if mask != 0x3F:
                    why.append(f"J{k} is off (joint.enabled = 0)")
                continue
            if self.j[k].faulted:
                why.append(f"J{k} has a fault: clear it first")
                continue
            if self._estop:
                why.append(f"J{k} stays off: E-STOP is on, clear it first")
                continue
            if self.limit_set.blocked >> (k - 1) & 1:
                why.append(f"J{k} is blocked: jointlimits.ini has an error (limits)")
                continue
            J = self.j[k]
            J.enabled, J.goal, J.sp, J.spv, J.phase, J.eff = True, J.pos, J.pos, 0.0, "run", J.pos
            J.firm, J.still_t, J.target_t = False, 0.0, 0.0
        return bool(self.enabled_mask() & mask), "; ".join(why)

    def _action(self, cmd: str) -> tuple[bool, str]:
        if cmd == "hold" or cmd.startswith("hold:"):
            return self._hold_action(cmd)
        m = re.match(r"(park|home|stop|sweep)(?::(\d+))?$", cmd)
        if m:                                  # these take joints out of the gravity hold
            one = m.group(1) == "park" and int(m.group(2) or 0)
            self._guide &= ~(1 << (one - 1)) if one else 0
            self._firm(1 << (one - 1) if one else 0x3F, m.group(1) == "stop")
        m = re.match(r"(enable|disable)(?::(\d))?$", cmd)
        if m:
            mask = 0x3F if m.group(2) is None else 1 << (int(m.group(2)) - 1)
            if m.group(1) == "enable":
                ok, why = self._enable(mask)
                return ok, f"enabled mask {self.enabled_mask()}" + (f" - {why}" if why else "")
            self._soft_disable(mask)
            return True, f"enabled mask {self.enabled_mask()}"
        if cmd == "estop":
            return True, self._estop_press() + "; the wheels stopped"
        if cmd == "clear":
            n = sum(1 for k in range(1, JOINTS + 1) if self.j[k].faulted)
            for k in range(1, JOINTS + 1):
                self.j[k].faulted = False
            was, self._estop = self._estop, False
            return True, f"{n} fault(s) cleared" + (", E-STOP off: the joints may move again" if was else "")
        if re.match(r"(home|park(:\d)?|sweep(:\d+)?)$", cmd) and self._blocked_why():
            return False, self._blocked_why()
        if cmd == "home":
            took = 0
            for k in range(1, JOINTS + 1):
                if self.j[k].enabled and not self.j[k].phase.startswith("release"):
                    lo, hi = self.limits(k)
                    self.j[k].goal = max(lo, min(hi, self._get(k, "home") / 10.0))
                    self.j[k].phase = "run"
                    self.j[k].follow = False
                    took |= 1 << (k - 1)
            self._streaming = False
            self._sweeping = False
            return bool(took), f"homing mask {took}" if took else "no joint enabled"
        m = re.match(r"park(?::(\d))?$", cmd)
        if m:                                  # Joints::Park
            mask = 0x3F if not m.group(1) or m.group(1) == "0" else 1 << (int(m.group(1)) - 1)
            took = 0
            for k in range(1, JOINTS + 1):
                J = self.j[k]
                if not mask & (1 << (k - 1)) or not J.enabled or J.phase.startswith("release"):
                    continue
                lo, hi = self.limits(k)
                J.goal = max(lo, min(hi, self._get(k, "home") / 10.0))
                J.phase = "park_move"
                J.follow = False
                took |= 1 << (k - 1)
            if took:
                self._streaming = False
                self._sweeping = False
            return bool(took), (f"parking mask {took}: to home, then a soft release and torque off" if took
                                else "no joint enabled")
        m = re.match(r"sethome(?::(\d))?$", cmd)
        if m:                                  # Joints::SetHomeHere
            mask = 0x3F if not m.group(1) or m.group(1) == "0" else 1 << (int(m.group(1)) - 1)
            parts, took = [], 0
            for k in range(1, JOINTS + 1):
                if not mask & (1 << (k - 1)):
                    continue
                jn = f"J{k} {self.names[k - 1]}" if self.names[k - 1] else f"J{k}"
                if not self.used(k):
                    if mask != 0x3F:
                        parts.append(f"{jn} is off")
                    continue
                lo, hi = self.limits(k)
                p = self.j[k].pos
                if not lo <= p <= hi:
                    parts.append(f"{jn} at {p:.1f} is outside its endpoints")
                    continue
                self._set_key(f"joint.j{k}.home", round(p * 10))
                parts.append(f"{jn} home {p:.1f}")
                took |= 1 << (k - 1)
            if took:
                parts.append("Save to SD to keep it")
            return bool(took), "; ".join(parts) or "no joint is on"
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
                if not self.j[k].enabled or self.j[k].phase.startswith("release"):
                    continue
                if not want & (1 << (k - 1)):
                    if self.j[k].phase == "run":
                        self.j[k].goal = self.j[k].sp  # enabled but not chosen: hold
                    continue
                self.j[k].phase = "run"
                self.j[k].follow = False
                self.j[k].goal = self.limits(k)[1]
                took |= 1 << (k - 1)
            self._sweeping = bool(took)
            self._sweep_mask = took
            self._streaming = False
            return bool(took), (f"sweeping mask {took} between each joint's endpoints; stop to end" if took
                                else "none of those joints has torque on")
        if cmd == "stop":
            self._play_stop("stopped")
            self._auto_end("stopped: holding")
            self._sweeping = False
            for k in range(1, JOINTS + 1):
                if self.j[k].enabled and not self.j[k].phase.startswith("release"):
                    self.j[k].goal = self.j[k].sp
                    self.j[k].phase = "run"
            return True, "stopped: holding"
        if cmd == "status":
            return True, "printed on the console"
        took = self._auto_action(cmd)
        if took is not None:
            return took
        took = self._takes_action(cmd)
        if took is not None:
            return took
        if cmd == "limits":
            ls = self.limit_set
            return ls.blocked == 0, f"jointlimits.ini: {self.limits_status}, {len(ls.tables)} table(s) (printed on the console)"
        return False, "unknown action"

    # -- takes on the board (Recorder.cpp, Playback.cpp, Logger.cpp) ---------------------- #
    def _print(self, line: str) -> None:
        self.console.append(line)

    def _takes_action(self, cmd: str) -> tuple[bool, str] | None:
        """Actions.cpp: rec:, play:, seq:, log:, files. None = not one of these."""
        if cmd.startswith("rec:"):
            a = cmd[4:]
            on = self._rec["state"] == 1
            if a == "stop" or (a == "toggle" and on):
                if not on:
                    return False, "not recording"
                self._rec_stop("stopped")
                return True, f"take over: {len(self._rec['frames'])} frames; written to REC/ once every joint is off"
            if a.startswith("start") or a == "toggle":
                mask = int(a[6:], 0) if a.startswith("start,") else 0
                return self._rec_start(mask & 0x3F)
            return False, "use rec:start, rec:start,MASK, rec:stop or rec:toggle"
        if cmd.startswith("play:"):
            name = cmd[5:]
            if name == "last":
                name = self._rec["file"]
                if not name:
                    return False, "no take written since power-up: name one (play:REC_005)"
            self._auto_end("a take started: AUTO off")
            return self._play_take(name)
        if cmd.startswith("seq:"):
            self._auto_end("a sequence started: AUTO off")
            return self._play_sequence(cmd[4:])
        if cmd.startswith("log:"):
            a = cmd[4:]
            on = self._log["state"] == 1
            if a == "stop" or (a == "toggle" and on):
                if not on:
                    return False, "not logging"
                self._log_stop("stopped")
                return True, f"log over: {len(self._log['rows'])} rows; written to LOG/ once every joint is off"
            if a in ("start", "toggle"):
                return self._log_start()
            return False, "use log:start, log:stop or log:toggle"
        if cmd == "files":
            if self.enabled_mask():
                return False, "turn every joint off first (a folder scan can stall the joints)"
            listing = self.card_listing()
            for n, size in listing:
                self._print(f"  {n:<22} {size:8}")
            return True, f"{len(listing)} file(s) (printed on the console)"
        return None

    def _next_name(self, d: str) -> str:
        nums = [int(m.group(1)) for n in self.files if (m := re.fullmatch(rf"{d}/{d}_(\d+)\.csv", n))]
        return f"{d}/{d}_{max(nums, default=0) + 1:03d}.csv"

    # recorder
    def _rec_start(self, mask: int) -> tuple[bool, str]:
        r = self._rec
        if r["state"] == 1:
            return False, "already recording"
        if r["state"]:
            return False, "still writing the last take: turn every joint off first"
        if self._play:
            return False, f"playing {self._play['name']}: stop it first"
        joints = [k for k in range(1, JOINTS + 1) if self.used(k) and (not mask or mask & (1 << (k - 1)))]
        if not joints:
            return False, "no joints to record"
        hz = self._key_ms("rec.rateHz", 100)
        r.update(state=1, frames=[], joints=joints, t0=time.monotonic(), next=time.monotonic(), period=1.0 / hz,
                 hz=hz, cap=self._key_ms("rec.maxSeconds", 120) * hz, file="", end="stopped")
        msg = f"recording J{', J'.join(map(str, joints))} at {hz} Hz, up to {self._key_ms('rec.maxSeconds', 120)} s"
        self._print("REC " + msg)
        return True, msg

    def _rec_stop(self, why: str) -> None:
        r = self._rec
        if r["state"] != 1:
            return
        r["end"] = why.replace(" ", "_")
        r["state"] = 2 if len(r["frames"]) >= 2 else 0

    def _rec_tick(self, now: float) -> None:
        r = self._rec
        if r["state"] != 1 or now < r["next"]:
            return
        r["next"] += r["period"]
        if now - r["next"] > r["period"]:
            r["next"] = now + r["period"]
        r["frames"].append((int((now - r["t0"]) * 1000), [round(self.j[k].pos * 10) for k in r["joints"]]))
        if len(r["frames"]) >= r["cap"]:
            self._rec_stop("full")

    def _rec_write(self) -> None:
        r = self._rec
        if r["state"] != 2:
            return
        name = self._next_name("REC")
        names = ",".join(f"J{k}" + (f"_{self.names[k - 1]}" if self.names[k - 1] else "") for k in r["joints"])
        fw = f"{FW_INT // 10000}.{FW_INT // 100 % 100}.{FW_INT % 100}"
        lines = [f"# app=CanBench-{fw}  robot=CanBench  fw.version={fw}",
                 f"# rec.source=joints  rec.units=0.1deg  rec.rateHz={r['hz']}  rec.frames={len(r['frames'])}  "
                 f"rec.end={r['end']}",
                 "# rec.joints=" + ",".join(map(str, r["joints"])) + "  rec.names=" + names,
                 "ms," + ",".join(f"j{k}" for k in r["joints"])]
        t0 = r["frames"][0][0]
        lines += [f"{ms - t0}," + ",".join(map(str, row)) for ms, row in r["frames"]]
        self.files[name] = ("\n".join(lines) + "\n").encode()
        r.update(state=0, file=name)
        self._print(f"REC {name} written: {len(r['frames'])} frames")

    # player
    def _say(self, msg: str) -> None:
        """Playback.cpp say(): the player's last word, kept for <KJR> and printed."""
        self._play_msg = msg
        self._print("Play " + msg)

    def _play_busy(self) -> str:
        if self._play:
            return f"already playing {self._play['name']}: stop it first"
        if self._rec["state"] == 1:
            return "recording: stop the take first"
        if self._blocked_why():
            return self._blocked_why()
        if not self.enabled_mask():
            return "no joint has torque on: tick Torque first"
        return ""

    def _play_take(self, name: str) -> tuple[bool, str]:
        ok, msg = self._play_take_inner(name)
        if not ok and msg != self._play_msg:
            self._say(msg)
        return ok, msg

    def _play_take_inner(self, name: str) -> tuple[bool, str]:
        why = self._play_busy()
        if why:
            return False, why
        n = name.strip()
        if n.upper().startswith("REC/"):
            n = n[4:]
        if not n or "/" in n:
            return False, "use play:REC_005 or play:5"
        path = f"REC/REC_{int(n):03d}.csv" if n.isdigit() else self._canon("REC/" + (n if n.lower().endswith(".csv") else n + ".csv"))
        data = self.files.get(self._canon(path))
        if data is None:
            return False, f"no take {path} on the card"
        try:
            take = takes.parse_take(data.decode("utf-8", "replace"), Path(path))
        except takes.TakeError as e:
            return False, str(e)
        lanes = {}
        for c, k in enumerate(take.joints):
            if 1 <= k <= JOINTS and self.used(k):                  # a joint that isn't set up: left out
                lanes[k] = takeproc.Track(take.times, [row[c] for row in take.rows], "pchip")
        if not lanes:
            return False, f"{path.split('/')[-1]}: none of its joints is set up"
        return self._play_start(path.split("/")[-1], lanes, "hold")

    def _play_sequence(self, name: str) -> tuple[bool, str]:
        ok, msg = self._play_sequence_inner(name)
        if not ok and msg != self._play_msg:
            self._say(msg)
        return ok, msg

    def _play_sequence_inner(self, name: str) -> tuple[bool, str]:
        why = self._play_busy()
        if why:
            return False, why
        text = self.files.get("sequences.ini")
        if text is None:
            return False, "no sequences.ini on the card"
        if len(text) + 1 > takeproc.MAX_INI_BYTES:            # Playback.cpp kMaxSequenceFile
            return False, "sequences.ini is over 128 KB"
        src = text.decode("utf-8", "replace")
        for t, n in enumerate(self.names):        # named joints, as the board's resolver takes them
            if n:
                src = re.sub(rf"(?im)^(\s*[sr]\d+\s*=\s*\d+\s+){re.escape(n)}(\s)", rf"\g<1>j{t + 1}\g<2>", src)
        here = {k: self.j[k].sp for k in range(1, JOINTS + 1)}
        speed = {k: float(self._get(k, "maxVel", 60)) for k in range(1, JOINTS + 1)}
        seqs = {m.lower(): v for m, v in takeproc.read_sequences(src, here, speed).items()}
        m = seqs.get(name.lower())
        if m is None:
            return False, f"no [sequence.{name}] in sequences.ini"
        lanes = {k: m.track(k) for k in m.joints if 1 <= k <= JOINTS and self.used(k)}
        if not lanes:
            return False, f"[sequence.{name}] moves no joint that is set up"
        return self._play_start(name, lanes, m.end)

    def _play_start(self, name: str, lanes: dict, end: str) -> tuple[bool, str]:
        # Playback.cpp startLanes (0.7.3): joints with torque off are left out
        left = [k for k in lanes if not self.j[k].enabled]
        lanes = {k: tr for k, tr in lanes.items() if self.j[k].enabled}
        left_txt = " ".join(f"J{k}" for k in left)
        if not lanes:
            msg = f"{name}: none of its joints has torque on ({left_txt}): tick Torque first"
            self._say(msg)
            return False, msg
        if self._blocked_why():
            msg = f"{name}: {self._blocked_why()}"
            self._say(msg)
            return False, msg
        for k in lanes:
            J = self.j[k]
            if J.phase != "run":
                msg = f"{name}: J{k} is parking or releasing"
                self._say(msg)
                return False, msg
        lead_speed = float(self._key_ms("play.leadSpeed", 20))
        lead = MIN_LEAD_S
        for k, tr in lanes.items():
            J = self.j[k]
            J.follow, J.goal, J.follow_rate = True, J.sp, 0.0
            lead = max(lead, abs(tr.v[0] - J.sp) / lead_speed)
        self._streaming = False
        self._sweeping = False
        dur = max(tr.t[-1] for tr in lanes.values()) / 1000.0
        mask = sum(1 << (k - 1) for k in lanes)
        self._play = {"name": name, "lanes": lanes, "from": {k: self.j[k].sp for k in lanes}, "lead": lead,
                      "t0": time.monotonic(), "dur": dur, "mask": mask, "end": end, "state": 2, "elapsed": 0.0,
                      "left": left_txt}
        if self._key_ms("log.auto", 0) and self._log["state"] == 0:
            self._play["logging"] = self._log_start()[0]
        msg = f"{name}: lead-in {lead:.1f} s, then {dur:.1f} s" + (f"; left out, torque off: {left_txt}" if left else "")
        self._say(msg)
        return True, msg

    def _play_stop(self, why: str, arrive: bool = False) -> None:
        """Playback finish(): the joints stop where they can, or (arrive: it ran to its end) go
        on to its last pose (Joints::EndFollow)."""
        pl, self._play = self._play, None
        if not pl:
            return
        for k in pl["lanes"]:
            J = self.j[k]
            if J.follow:
                J.follow = False
                if not arrive:                     # stopPoint: where the setpoint can stop
                    amax = float(self._get(k, "maxAcc", 240))
                    J.goal = J.sp + (J.spv * abs(J.spv) / (2 * amax) if amax > 0 else 0.0)
        if pl.get("logging"):
            self._log_stop("play ended")
        self._say(f"{pl['name']}: {why}" + (f" (left out, torque off: {pl['left']})" if pl.get("left") else ""))

    def _play_tick(self, now: float) -> None:
        pl = self._play
        if not pl:
            return
        if any(not (self.j[k].enabled and self.j[k].follow) for k in pl["lanes"]):
            self._play_stop("a joint stopped following: the others hold")
            return
        t = now - pl["t0"]
        if pl["state"] == 2:
            if t < pl["lead"]:
                u = t / pl["lead"]
                s, ds = u * u * (3 - 2 * u), 6 * u * (1 - u) / pl["lead"]
                for k, tr in pl["lanes"].items():
                    span = tr.v[0] - pl["from"][k]
                    self._follow_goal(k, pl["from"][k] + span * s, span * ds)
                return
            pl["state"] = 3
            pl["t0"] += pl["lead"]
            self._say(f"{pl['name']}: playing" + (f" (left out, torque off: {pl['left']})" if pl.get("left") else ""))
            t -= pl["lead"]
        pl["elapsed"] = t
        if t >= pl["dur"]:
            for k, tr in pl["lanes"].items():
                self._follow_goal(k, tr.v[-1], 0.0)
            home = pl["end"] == "home"
            self._play_stop("done", arrive=True)
            if home:
                self._action("home")
            return
        for k, tr in pl["lanes"].items():
            self._follow_goal(k, tr.eval(t * 1000.0), tr.rate(t * 1000.0))

    def _follow_goal(self, k: int, goal: float, rate: float) -> None:
        """Joints::SetFollowGoal: clamped to the endpoints (no speed fed when clamped)."""
        J = self.j[k]
        lo, hi = self.limits(k)
        J.goal = max(lo, min(hi, goal))
        J.follow_rate = rate if J.goal == goal else 0.0

    # AUTO (Auto.cpp, droid-libs AliveMotion). The sim moves every style with smooth noise
    # (AliveMotion's STYLE_NOISE) so the state, the fades and the panel can be tried here
    AUTO_STYLES = {1: "random", 2: "spring", 3: "noise", 4: "look around"}
    AUTO_AMP = {1: 24.0, 2: 7.0, 3: 15.0}          # Alive::DefaultAmp by role
    AUTO_ENTER_S = 0.6                              # Auto.cpp kEnterUs

    def _auto_say(self, msg: str) -> None:
        self._auto_msg = msg
        self._print("Auto " + msg)

    def _auto_action(self, cmd: str) -> tuple[bool, str] | None:
        """Actions.cpp: auto, auto:on[,STYLE], auto:off. None = not one of these."""
        if cmd == "auto":
            a = self._auto
            st = ("off", "entering", "running", "fading out")[a["state"] if a else 0]
            name = f" {self.AUTO_STYLES[a['style']]}" if a else ""
            return True, f"{st}{name}, mask {a['mask'] if a else 0}; last: {self._auto_msg}"
        if not cmd.startswith("auto:"):
            return None
        arg = cmd[5:]
        if arg == "off":
            a = self._auto
            if not a:
                return True, "AUTO is off"
            a["pending"] = 0
            if a["state"] == 1:
                self._auto_end("off: holding", arrive=True)
                return True, "off: holding"
            a["state"], a["fade_rate"] = 3, -1.0 / max(1e-3, self._key_ms("arm.auto.fadeMs", 1500) / 1000.0)
            self._auto_say("fading out to the pose it started from")
            return True, "fading out to the pose it started from"
        m = re.match(r"on(?:,(\d+))?$", arg)
        if not m:
            return False, "use auto:on, auto:on,STYLE (1 random, 2 spring, 3 noise, 4 look around), auto:off or auto"
        style = int(m.group(1)) if m.group(1) else self._key_ms("arm.auto.style", 1)
        if style not in self.AUTO_STYLES:
            return False, f"style {style}: use 1 random, 2 spring, 3 noise or 4 look around"
        a = self._auto
        if a:
            if style == a["style"] and a["state"] != 3:
                return True, f"already running {self.AUTO_STYLES[style]}"
            a["pending"] = style
            a["state"], a["fade_rate"] = 3, -1.0 / max(1e-3, self._key_ms("arm.auto.fadeMs", 1500) / 1000.0)
            self._auto_say(f"switching to {self.AUTO_STYLES[style]}")
            return True, f"switching to {self.AUTO_STYLES[style]}"
        if self._play:
            return False, "a take or sequence is playing: stop it first"
        if self._blocked_why():
            return False, self._blocked_why()
        ks = [k for k in range(1, JOINTS + 1) if self.j[k].enabled and self.j[k].phase == "run"
              and self._key_ms(f"arm.auto.j{k}Role", 0) != 0]
        if not ks:
            return False, "no joint has torque on and a role (arm.auto.jNRole): tick Torque first"
        now = time.monotonic()
        for k in ks:
            J = self.j[k]
            J.follow, J.goal, J.follow_rate = True, J.sp, 0.0
        self._streaming = False
        self._auto = {"state": 1, "style": style, "pending": 0, "mask": sum(1 << (k - 1) for k in ks),
                      "rest": {k: self.j[k].sp for k in ks}, "t0": now, "phase_t": now, "last": now,
                      "fade": 0.0, "fade_rate": 0.0, "amt": self._key_ms("arm.auto.amount", 50) / 100.0,
                      "ph": {k: 7.0 * k for k in ks}}
        names = " ".join(f"J{k}" for k in ks)
        msg = f"{self.AUTO_STYLES[style]} on {names}, {self._key_ms('arm.auto.amount', 50)} %"
        self._auto_say("started: " + msg)
        return True, msg

    def _auto_end(self, why: str, arrive: bool = False) -> None:
        a, self._auto = self._auto, None
        if not a:
            return
        for k in a["rest"]:
            J = self.j[k]
            if J.follow:
                J.follow = False
                if not arrive:
                    amax = float(self._get(k, "maxAcc", 240))
                    J.goal = J.sp + (J.spv * abs(J.spv) / (2 * amax) if amax > 0 else 0.0)
        self._auto_say(why)

    def _auto_tick(self, now: float) -> None:
        a = self._auto
        if not a:
            return
        if any(not (self.j[k].enabled and self.j[k].follow) for k in a["rest"]):
            self._auto_end("a joint stopped following: the others hold")
            return
        dt, a["last"] = now - a["last"], now
        if a["state"] == 1:
            for k, r in a["rest"].items():
                self._follow_goal(k, r, 0.0)
            if now - a["phase_t"] < self.AUTO_ENTER_S:
                return
            a["state"], a["phase_t"] = 2, now
            a["fade_rate"] = 1.0 / max(1e-3, self._key_ms("arm.auto.fadeMs", 1500) / 1000.0)
        target = self._key_ms("arm.auto.amount", 50) / 100.0
        a["amt"] = min(target, a["amt"] + 0.4 * dt) if a["amt"] < target else max(target, a["amt"] - 0.4 * dt)
        a["fade"] = max(0.0, min(1.0, a["fade"] + a["fade_rate"] * dt))
        f = a["fade"]
        g = a["amt"] * f * f * (3 - 2 * f)
        pace = self._key_ms("arm.auto.pace", 100) / 100.0
        for k, r in a["rest"].items():
            role = self._key_ms(f"arm.auto.j{k}Role", 0)
            lo, hi = self.limits(k)
            amp = min(self.AUTO_AMP.get(role, 0.0), 0.2 * (hi - lo)) if hi > lo else self.AUTO_AMP.get(role, 0.0)
            a["ph"][k] += dt * pace * (0.16 + 0.025 * ((k - 1) % 7))
            off = g * amp * 1.7 * _fbm(a["ph"][k], (k - 1) * 101 + 7)
            self._follow_goal(k, r + off, 0.0)
        if a["state"] == 3 and a["fade"] <= 0.0:
            if a["pending"]:
                a["style"], a["pending"], a["state"], a["phase_t"], a["fade_rate"] = a["pending"], 0, 1, now, 0.0
                self._auto_say(f"now {self.AUTO_STYLES[a['style']]}")
                return
            for k, r in a["rest"].items():
                self._follow_goal(k, r, 0.0)
            self._auto_end("off: back at the pose it started from, holding", arrive=True)

    # logger
    def _log_start(self) -> tuple[bool, str]:
        lg = self._log
        if lg["state"] == 1:
            return False, "already logging"
        if lg["state"]:
            return False, "still writing the last log: turn every joint off first"
        joints = [k for k in range(1, JOINTS + 1) if self.used(k)]
        if not joints:
            return False, "no joints to log"
        hz = self._key_ms("log.rateHz", 100)
        lg.update(state=1, rows=[], joints=joints, t0=time.monotonic(), next=time.monotonic(), period=1.0 / hz,
                  hz=hz, cap=self._key_ms("log.maxSeconds", 30) * hz, file="", end="stopped")
        msg = f"logging {len(joints)} joint(s) at {hz} Hz, up to {self._key_ms('log.maxSeconds', 30)} s"
        self._print("LOG " + msg)
        return True, msg

    def _log_stop(self, why: str) -> None:
        lg = self._log
        if lg["state"] != 1:
            return
        lg["end"] = why.replace(" ", "_")
        lg["state"] = 2 if lg["rows"] else 0

    def _log_tick(self, now: float) -> None:
        lg = self._log
        if lg["state"] != 1 or now < lg["next"]:
            return
        lg["next"] += lg["period"]
        if now - lg["next"] > lg["period"]:
            lg["next"] = now + lg["period"]
        follow = sum(1 << (k - 1) for k in range(1, JOINTS + 1) if self.j[k].follow)
        age = int((now - self._host_ms) * 1000) if self._host_ms else 0
        row = [int((now - lg["t0"]) * 1000), 5000, self.mode(), follow, min(age, 65535)]
        for k in lg["joints"]:
            J = self.j[k]
            row += [round(J.goal, 1), round(J.eff, 1), round(J.sp, 1), round(J.spv), round(J.pos, 1), round(J.vel),
                    round((J.sp - J.pos) * 0.02, 2), self.state(k), 0]     # glitch: the sim's readings don't jump
        lg["rows"].append(row)
        if len(lg["rows"]) >= lg["cap"]:
            self._log_stop("full")

    def _log_write(self) -> None:
        lg = self._log
        if lg["state"] != 2:
            return
        name = self._next_name("LOG")
        cols = "ms,tickUs,mode,follow,hostAgeMs" + "".join(
            f",j{k}.goal,j{k}.eff,j{k}.sp,j{k}.spVel,j{k}.pos,j{k}.vel,j{k}.tau,j{k}.state,j{k}.glitch"
            for k in lg["joints"])
        lines = [f"# app=CanBench-sim  robot=CanBench  log.rateHz={lg['hz']}  log.rows={len(lg['rows'])}  log.end={lg['end']}",
                 cols] + [",".join(map(str, r)) for r in lg["rows"]]
        self.files[name] = ("\n".join(lines) + "\n").encode()
        lg.update(state=0, file=name)
        self._print(f"LOG {name} written: {len(lg['rows'])} rows")

    # -- test helpers --------------------------------------------------------- #
    def fault(self, j: int, why: str = "test fault") -> None:
        with self._lock:
            self.j[j].faulted = True
            self.j[j].why = self.j[j].last_fault = why
            self._sweeping = False
            if any(self.j[k].enabled for k in range(1, JOINTS + 1)):
                for k in range(1, JOINTS + 1):
                    self.j[k].enabled = False
                    self.j[k].phase = "run"
            self._streaming = False
