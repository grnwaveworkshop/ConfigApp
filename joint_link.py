"""JointLink: the joints of a connected robot (CanBench, RX-80B 2.10.0+), for the Joints tab and
the web bridge. The count comes from the robot (<KJ>): CanBench has six, RX-80B ten.

Owns no connection: attach() it to a RobotClient that is already open. It keeps
  - the joint table (<KJ#>: label, state, endpoints, home), refreshed every couple of seconds,
  - the newest telemetry frame (feed it with on_telemetry()),
  - one pending set of targets: set_targets() from a slider or the browser only REPLACES it, and
    a worker thread sends the newest one at most every 1/TARGET_HZ, so dragging never floods
    the link and the robot always gets the latest pose,
  - the last pose sent, sent again every KEEPALIVE_S while a joint is enabled. The robot holds
    where it has got to when targets stop for safety.hostTimeoutMs (500 ms), which would otherwise
    stop a long move partway once the slider stops; now only a dead ConfigApp or USB link does.
Enable clears both, so a pose from before can never move a joint that was just switched on.
In CanBench's gravity hold (0.10.0+) the joints it has take no targets: they are pushed by hand. None is
kept for them either, or the keep-alive would take them back to it once the hold ends (held_mask).
With arm.hold.auto = 1 (CanBench 0.12.0+) joints go into the hold by themselves after each move, and a new
target takes them out for the next one. The robot takes a target repeated within 0.5 s for the keep-alive it
is and leaves a held joint where it was pushed; later than that it is a command. So a joint's stored target
goes as soon as the robot doesn't take it, and one not sent for REPEAT_S goes out only after asking which
joints are held.
Listeners (add_listener) get every telemetry frame: takes.TakeRecorder records from them. The
target rate is `target_hz` (TARGET_HZ; takes.TakePlayer raises it while it plays), and the
telemetry rate the app last asked for is kept (note_stream / stream_setting) so a take can put
it back.
Enable / disable / e-stop / zero go straight out on the caller's thread (RobotClient requests are
serialised by Protocol's lock, so this is safe next to the app's own io worker).
"""
from __future__ import annotations

import threading
import time
from collections.abc import Callable

import profiles
from client import RobotClient
from models import JointInfo, TelemetryFrame
from protocol import ProtocolError

TARGET_HZ = 25              # most target frames per second (the robot's limiter smooths between)
KEEPALIVE_S = 0.2           # resend the last pose this often while enabled (robot host timeout 0.5 s)
TABLE_REFRESH_S = 2.0
MODE_ESTOP = "e-stop"       # CanBench 0.9.2+: holding with torque on until Clear faults
MODE_HOLD = "hold"          # CanBench 0.10.0+: gravity hold, some joints give way to a push and stay there
HOLD_KEY = "arm.hold.maxVel"    # a robot with this setting has the gravity hold
HOLD_AUTO_KEY = "arm.hold.auto"     # CanBench 0.12.0+: 1 = into the hold by itself, out of it for a target
REPEAT_S = 0.35             # a target sent again within this is a keep-alive to the robot (its limit: 0.5 s)
STATES = {0: "off", 1: "no reply", 2: "ready", 3: "enabled", 4: "fault", 5: "bad config"}
MODES = {0: "idle", 1: "enabled", 2: "live", 3: "fault", 4: "sweep", 5: "park", 6: "play", 7: "auto",
         8: "e-stop", 9: "hold"}   # CanBench's; others: the profile's


def _setting(bot: RobotClient | None, key: str | None) -> float | None:
    """A setting in its display units (raw / the firmware's scale), as last read; None if unknown."""
    p = bot.params.get(key) if bot is not None and key else None
    return None if p is None else p.value / (p.fw_scale or 1)


class JointLink:
    def __init__(self, on_status: Callable[[str], None] | None = None) -> None:
        self._bot: RobotClient | None = None
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._pending: list[float | None] | None = None
        self._last_pose: list[float | None] | None = None   # the pose the robot has, for keep-alive
        self._send_lock = threading.Lock()    # worker's take-and-send vs enable
        self._last_sent = 0.0
        self._sent: dict[int, tuple[int, float]] = {}   # joint index -> its last target (deg x10), when
        self._table: list[JointInfo] = []
        self._count = 0
        self._mask = 0
        self._mode = 0
        self._held = 0                # joints in the gravity hold (bit 0 = joint 1), as last asked
        self._held_known = True       # False from the hold starting until the robot has said which joints
        self._changes = 0             # counts mode changes and actions: a table read across one is old
        self._frame: TelemetryFrame | None = None
        self._frame_t = 0.0
        self._table_t = 0.0
        self._states: tuple[int, ...] = ()
        self._modes: dict[int, str] = MODES
        self._on_status = on_status or (lambda _m: None)
        self._listeners: list[Callable[[TelemetryFrame], None]] = []
        self._stream: tuple[int, int | None] = (0, None)     # (Hz, mask) the app last asked for
        self.target_hz = TARGET_HZ
        self.fw_text = ""            # the robot's firmware version, for take files (the app sets it)
        self.last_error = ""
        self.targets_sent = 0
        self.keepalives_sent = 0
        self._running = True
        self._thread = threading.Thread(target=self._worker, daemon=True, name="joint-link")
        self._thread.start()

    # -- connection ------------------------------------------------------------ #
    def attach(self, bot: RobotClient) -> bool:
        """Learn the joints of a just-connected robot. False = it has none (no <KJ>)."""
        info = bot.joints()
        if info is None:
            self.detach()
            return False
        prof = profiles.active
        with self._lock:
            self._bot = bot
            self._count, self._mask, self._mode = info
            self._pending = None
            self._last_pose = None
            self._held, self._held_known = 0, True
            # CanBench's modes are its own (enabled, live, sweep...); another robot with joints
            # reports its operating mode (RX-80B: idle, manual, control, auto)
            own = hasattr(prof, "JOINTS") and prof.NAME != "CanBench"
            self._modes = {k: v.lower() for k, v in prof.MODE_NAMES.items()} if own else MODES
            self._held_known = self._modes.get(self._mode) != MODE_HOLD
        self.refresh_table()
        return True

    @property
    def all_mask(self) -> int:
        """Every joint of this robot (bit 0 = joint 1)."""
        with self._lock:
            return (1 << self._count) - 1 if self._count else 0

    @property
    def enabled_mask(self) -> int:
        """Joints with torque on, as the robot last said (<KJ>, an enable or disable reply).
        Telemetry can lag it by a frame right after an enable."""
        with self._lock:
            return self._mask

    @property
    def estopped(self) -> bool:
        """The robot holds an e-stop with torque on (CanBench 0.9.2+) and takes no targets until Clear."""
        with self._lock:
            return self._modes.get(self._mode) == MODE_ESTOP

    @property
    def can_hold(self) -> bool:
        """The robot has the gravity hold (CanBench 0.10.0+)."""
        with self._lock:
            return self._bot is not None and HOLD_KEY in self._bot.params

    @property
    def held_mask(self) -> int:
        """Joints in the gravity hold (bit 0 = joint 1). Not the mode's to say: with J1 parking the mode is
        "park" while J5 is still held."""
        with self._lock:
            return self._held

    @property
    def auto_hold(self) -> bool:
        """arm.hold.auto = 1: joints go into the gravity hold by themselves, and a target moves a held one."""
        with self._lock:
            p = self._bot.params.get(HOLD_AUTO_KEY) if self._bot is not None else None
            return p is not None and p.value != 0

    @property
    def push_only_mask(self) -> int:
        """Held joints that no target moves (bit 0 = joint 1): all of them, unless arm.hold.auto = 1."""
        with self._lock:
            return 0 if self.auto_hold else self._held

    def _set_mode(self, mode: int) -> None:
        """Under self._lock. The gravity hold starting (from here, the Pad, a button on the robot) drops
        the poses: a joint pushed somewhere else must not go back to one when the hold ends. With
        arm.hold.auto it starts after every move, maybe while another joint still moves: only the held
        joints' targets go, once the robot has said which (_ask_held)."""
        if mode == self._mode:
            return
        self._mode = mode
        if self.auto_hold:
            self._held_known = False
            self._changes += 1
            self._wake.set()
            return
        if self._modes.get(mode) == MODE_HOLD:
            self._pending = None
            self._last_pose = None
            self._held_known = False
        elif not self._held:
            return
        self._changes += 1
        self._table_t = 0.0
        self._wake.set()

    def _got_held(self, held: int, last: list[float | None] | None) -> None:
        """Under self._lock: the robot said which joints are held; what they were sent before is void.
        `last` is the pose from before asking."""
        if not self.auto_hold:
            poses = [self._pending, self._last_pose]
        else:       # one not sent yet is a new command, and so is a pose sent since asking
            poses = [self._last_pose] if self._last_pose is last else []
        for pose in poses:
            for i in range(len(pose or [])):
                if held >> i & 1:
                    pose[i] = None
        self._held, self._held_known = held, True

    def _ask_held(self, bot: RobotClient) -> bool:
        """Ask only which joints are held (the worker, arm.hold.auto). False = still not known."""
        with self._lock:
            changes, last = self._changes, self._last_pose
        try:
            held = bot.gravity_hold()
        except ProtocolError as e:
            self.last_error = str(e)
            return False
        with self._lock:
            if self._bot is not bot or changes != self._changes:
                return False
            self._got_held(held, last)
        return True

    def _stale(self) -> bool:
        """The next keep-alive has a target the robot would take for a new command (arm.hold.auto)."""
        with self._lock:
            return (self.auto_hold and self._pending is None and self._last_pose is not None and self._mask != 0
                    and any(d is not None and not self._repeats(i, d) for i, d in enumerate(self._last_pose)))

    def _repeats(self, i: int, deg: float) -> bool:
        """Under self._lock: to the robot this target only repeats joint index i's last one."""
        d10, t = self._sent.get(i, (0, 0.0))
        return d10 == round(deg * 10) and time.time() - t <= REPEAT_S

    def _touch(self) -> None:
        """Something was asked of the joints: read the table again, now."""
        with self._lock:
            self._changes += 1
            self._table_t = 0.0
        self._wake.set()

    def detach(self) -> None:
        with self._lock:
            self._bot = None
            self._held, self._held_known = 0, True
            self._table = []
            self._count = 0
            self._frame = None
            self._pending = None
            self._last_pose = None

    @property
    def attached(self) -> bool:
        with self._lock:
            return self._bot is not None and self._bot.is_open

    def close(self) -> None:
        self._running = False
        self._wake.set()

    # -- data in --------------------------------------------------------------- #
    def on_telemetry(self, fr: TelemetryFrame) -> None:
        with self._lock:
            self._frame = fr
            self._frame_t = time.time()
            self._set_mode(int(fr.raw.get("mode", self._mode)))
            states = tuple(int(fr.raw.get(f"st{k}", -1)) for k in range(1, self._count + 1))
            changed = states != self._states
            self._states = states
            listeners = list(self._listeners)
        if changed:                 # a fault or a state change: fetch the table (its notes) now
            self._table_t = 0.0
            self._wake.set()
        for cb in listeners:
            cb(fr)

    def add_listener(self, cb: Callable[[TelemetryFrame], None]) -> None:
        """cb(frame) for every telemetry frame, on the reader thread (keep it short)."""
        with self._lock:
            self._listeners.append(cb)

    # -- telemetry rate ----------------------------------------------------------- #
    def note_stream(self, hz: int, mask: int | None = None) -> None:
        """The app changed the stream (Dashboard Apply, auto stream on connect): remember it."""
        with self._lock:
            self._stream = (int(hz), mask if mask is not None else self._stream[1])

    @property
    def stream_setting(self) -> tuple[int, int | None]:
        """(Hz, mask) of the stream as last set; mask None = unknown (the robot's own)."""
        with self._lock:
            return self._stream

    def stream(self, hz: int, mask: int | None = None) -> None:
        """<KR>: set the telemetry stream (and remember it)."""
        self._need().stream(hz, mask)
        self.note_stream(hz, mask)

    def refresh_table(self) -> None:
        with self._lock:
            bot, n = self._bot, self._count
            changes, last = self._changes, self._last_pose
        if bot is None:
            return
        try:
            head = bot.joints()
            rows = [bot.joint(i) for i in range(1, n + 1)]
            # <KJN> only where the profile says the robot has it (RX-80B would time out on it)
            names = bot.joint_names() if getattr(profiles.active, "JOINT_NAMES", False) else []
            held = bot.gravity_hold() if HOLD_KEY in bot.params else 0
        except ProtocolError as e:
            self.last_error = str(e)
            return
        for r in rows:
            r.name = names[r.n - 1] if r.n <= len(names) else ""
        with self._lock:
            if self._bot is not bot:
                return
            self._table = rows
            if changes != self._changes:        # the mode changed, or an action went out, meanwhile
                self._table_t = 0.0             # read it again
                self._wake.set()
                return
            if head:
                self._count, self._mask = head[0], head[1]
                self._set_mode(head[2])
            self._got_held(held, last)
            self._table_t = time.time()

    # -- commands -------------------------------------------------------------- #
    def set_targets(self, degrees: list[float | None]) -> None:
        """Newest pose wins: replaces any pose not sent yet. None = leave that joint alone. A joint in the
        gravity hold takes none, unless arm.hold.auto = 1: then it leaves the hold for the move."""
        with self._lock:
            if self._bot is None:
                return
            if self.estopped:           # the robot refuses them; kept here, they would move it at Clear
                self._pending = None
                self._last_pose = None
                return
            if self.auto_hold:
                moved = self._held & sum(1 << i for i, d in enumerate(degrees)
                                         if d is not None and not self._repeats(i, d))
                if moved:
                    self._held &= ~moved
                    self._changes += 1          # an answer already on its way still has them held
                held = 0
            else:
                held = self._held if self._held_known else -1   # which ones isn't known yet: none moves
            if held:
                degrees = [None if held >> i & 1 else d for i, d in enumerate(degrees)]
                if all(d is None for d in degrees):
                    return
            if self._pending is None:
                self._pending = list(degrees)
            else:   # merge: a joint not mentioned now keeps its still-unsent value
                self._pending = [d if d is not None else p for d, p in zip(degrees, self._pending)]
        self._wake.set()

    def enable(self, mask: int | None = None) -> str:
        """Torque on for the joints in mask (None = all). Returns why any didn't come on."""
        bot = self._need()
        mask = self.all_mask if mask is None else mask & self.all_mask
        with self._send_lock:       # no target from before may land after the enable
            with self._lock:
                self._pending = None
                self._last_pose = None
            on, why = bot.joint_enable(mask)
        with self._lock:
            self._mask = on
        self._table_t = 0.0
        self._wake.set()
        return why or f"enabled mask {on}"

    def disable(self, mask: int | None = None) -> None:
        """Torque off for the joints in mask (None = all)."""
        bot = self._need()
        every = self.all_mask
        mask = every if mask is None else mask & every
        with self._lock:
            self._pending = None
            if mask == every:
                self._last_pose = None
        on = bot.joint_disable(mask)
        with self._lock:
            self._mask = on
        self._table_t = 0.0

    def estop(self) -> str:
        """E-stop. CanBench 0.9.2+ holds with torque on, then lowers on a later press; other robots turn
        every joint off. Returns what the robot says (RobotClient.joint_estop); enabled_mask then says
        which joints still have torque."""
        with self._lock:            # never waits for the send lock: e-stop goes out at once
            self._pending = None
            self._last_pose = None
            bot = self._bot
        warning = ""
        if bot is not None:
            warning = bot.joint_estop()
            head = bot.joints()
            with self._lock:
                self._pending = None        # one sent between the two locks
                self._last_pose = None
                self._mask, self._mode = (head[1], head[2]) if head else (0, self._mode)
        self._table_t = 0.0
        return warning

    def zero(self, n: int) -> float:
        bot = self._need()
        with self._send_lock:       # the joint's frame moves: an old target would now mean a move
            self._drop_pose()
            z = bot.joint_zero(n)
        self._table_t = 0.0
        self._wake.set()
        return z

    def _drop_pose(self) -> None:
        with self._lock:
            self._pending = None
            self._last_pose = None

    def sweep(self, on: bool = True, mask: int | None = None) -> tuple[bool, str]:
        """Start (or stop) the robot's sweep test for the enabled joints in `mask` (None = all;
        action() drops the keep-alive pose first: resent as a host target it would end the sweep)."""
        mask = self.all_mask if mask is None else mask & self.all_mask
        return self.action(f"sweep:{mask}" if on else "stop")

    # Actions that only read: everything else changes what the joints do (home, sweep, stop,
    # zero, enable, clear...), so the keep-alive must not resend the last slider pose after them
    # ("hold" alone reads too, but hold:on and hold:off don't: see action())
    _READ_ONLY_ACTIONS = ("status", "scan", "dump", "param", "crash", "send",
                          "drive")     # the wheels (drive_page.py): leave the joints' pose alone

    def action(self, command: str) -> tuple[bool, str]:
        bot = self._need()
        if command == "hold" or command.startswith(self._READ_ONLY_ACTIONS):
            ok, msg = bot.run_action(command)
            self._table_t = 0.0
            self._wake.set()
        else:
            # under the send lock, so a keep-alive the worker already took can't land after it
            with self._send_lock:
                self._drop_pose()
                ok, msg = bot.run_action(command)
            self._touch()
        return ok, msg

    def param(self, key: str) -> tuple[int, int, int] | None:
        """(value, min, max) of a setting as last read or set, raw firmware units; None if unknown."""
        with self._lock:
            bot = self._bot
        p = bot.params.get(key) if bot is not None else None
        return None if p is None else (p.value, p.vmin, p.vmax)

    def read_param(self, key: str) -> int:
        """<KG> one setting, refreshing the cached value (the robot changed it itself, e.g. setid)."""
        return self._need().get(key)

    def set_param(self, key: str, value: int) -> int:
        """<KS> one setting (RAM); returns what the robot took."""
        return self._need().set(key, int(value))

    def save(self) -> bool:
        """<KW>: write config.ini to the SD card."""
        return self._need().save()

    def settings(self) -> list[dict]:
        """Every setting as last read (<KN>) or set, in the robot's order: key, value and range in display
        units (raw / scale) and raw (the web bridge's /api/config). [] without a robot."""
        with self._lock:
            bot = self._bot
        if bot is None:
            return []
        out = []
        for p in sorted(bot.params.values(), key=lambda q: q.id):
            s = p.scale or 1
            out.append({"key": p.key, "value": p.value / s, "min": p.vmin / s, "max": p.vmax / s,
                        "raw": p.value, "scale": s})
        return out

    # -- coupled limits (CanBench 0.6.0, jointlimits.ini) --------------------------- #
    def limits_status(self) -> tuple[int, int, str] | None:
        """<KJL>: (tables, blocked joint mask, "ok" / "none" / "line N: why"); None without limits."""
        return self._need().joint_limits()

    def read_limits(self) -> str | None:
        """jointlimits.ini from the robot's SD card (<KFR>); None if there is none."""
        data = self._need().read_file("jointlimits.ini")
        return None if data is None else data.decode("utf-8", "replace")

    def write_limits(self, text: str) -> tuple[int, int, str] | None:
        """Write jointlimits.ini (<KFO>/<KFW>/<KFC>); the robot loads it at once. Returns its status."""
        bot = self._need()
        bot.write_file("jointlimits.ini", text.encode("utf-8"))
        self._table_t = 0.0
        self._wake.set()
        return bot.joint_limits()

    # -- takes, sequences and logs on the board (CanBench 0.7.0) --------------------- #
    def board_takes(self):
        """<KJR>: the board's recorder, player and logger (models.BoardTakes); None without them."""
        return self._need().board_takes()

    def board_auto(self):
        """<KJA>: AUTO on the board (models.BoardAuto); None without it (before CanBench 0.9.0)."""
        return self._need().board_auto()

    def card_files(self) -> list[tuple[str, int]]:
        """<KFL>: (name, bytes) of the files on the card ConfigApp may read. Refused (ProtocolError)
        while a joint has torque on."""
        return self._need().card_files()

    def read_card(self, name: str) -> bytes | None:
        """One file from the card (<KFR>); None if it isn't there."""
        return self._need().read_file(name)

    def write_card(self, name: str, data: bytes) -> None:
        """Upload a file (<KFO>/<KFW>/<KFC>): sequences.ini, jointlimits.ini or a REC/REC_NNN.csv.
        Refused (ProtocolError) while a joint has torque on."""
        self._need().write_file(name, data)

    def _need(self) -> RobotClient:
        with self._lock:
            bot = self._bot
        if bot is None:
            raise ProtocolError("no robot with joints connected")
        return bot

    # -- data out -------------------------------------------------------------- #
    def snapshot(self) -> dict:
        """Everything a UI needs, as plain data (also the web bridge's /api/state JSON)."""
        with self._lock:
            fr, rows, mode, count = self._frame, list(self._table), self._mode, self._count
            age = time.time() - self._frame_t if self._frame_t else None
            connected = self._bot is not None and self._bot.is_open
            modes = self._modes
            held = self._held
            bot = self._bot
        prof = profiles.active
        vel_keys = getattr(prof, "JOINT_SPEED_KEYS", {})
        acc_keys = getattr(prof, "JOINT_ACC_KEYS", {})
        joints = []
        push_only = self.push_only_mask
        for r in rows:
            j = {"n": r.n, "label": r.label, "name": r.name, "state": r.state, "stateName": STATES.get(r.state, "?"),
                 "held": bool(held >> (r.n - 1) & 1),           # gravity hold: it gives way to a push
                 "pushOnly": bool(push_only >> (r.n - 1) & 1),  # ... and no target moves it
                 "pos": r.pos, "sp": r.goal, "goal": r.goal, "min": r.vmin, "max": r.vmax, "home": r.home,
                 "note": r.note,
                 "torque": None, "temp": None,
                 # the robot's own limiter, as last read (deg/s, deg/s^2; maxAcc 0 = none; None = unknown)
                 "maxVel": _setting(bot, vel_keys.get(r.n)), "maxAcc": _setting(bot, acc_keys.get(r.n))}
            if fr is not None and age is not None and age < 1.0:
                raw = fr.raw
                if f"p{r.n}" in raw:
                    j["pos"] = raw[f"p{r.n}"]
                if f"s{r.n}" in raw:
                    j["sp"] = raw[f"s{r.n}"]
                if f"st{r.n}" in raw:
                    j["state"] = int(raw[f"st{r.n}"])
                    j["stateName"] = STATES.get(j["state"], "?")
                if f"t{r.n}" in raw and raw[f"t{r.n}"] == raw[f"t{r.n}"]:
                    j["torque"] = raw[f"t{r.n}"]
                if f"c{r.n}" in raw and raw[f"c{r.n}"] == raw[f"c{r.n}"]:
                    j["temp"] = raw[f"c{r.n}"]
            j["enabled"] = j["state"] == 3
            joints.append(j)
        return {"connected": connected, "count": count, "mode": mode, "modeName": modes.get(mode, "?"),
                "autoHold": self.auto_hold, "telemetryAge": age, "joints": joints, "error": self.last_error}

    # -- worker ---------------------------------------------------------------- #
    def _worker(self) -> None:
        while self._running:
            self._wake.wait(timeout=KEEPALIVE_S / 2)
            self._wake.clear()
            if not self._running:
                return
            with self._lock:
                bot = self._bot
            if bot is None or not bot.is_open:
                continue
            gap = 1.0 / max(1, self.target_hz) - (time.time() - self._last_sent)
            if gap > 0:
                time.sleep(gap)
            with self._send_lock:
                if self._stale() and not self._ask_held(bot):
                    continue                # pushed meanwhile? Not known: nothing is sent again yet
                with self._lock:
                    pose, self._pending = self._pending, None
                    keepalive = False
                    if pose is not None:   # merge: joints not in this pose keep their last target
                        last = self._last_pose or [None] * len(pose)
                        self._last_pose = [d if d is not None else o for d, o in zip(pose, last)]
                    elif (self._last_pose is not None and self._mask
                          and time.time() - self._last_sent >= KEEPALIVE_S):
                        if any(d is not None for d in self._last_pose):
                            pose, keepalive = list(self._last_pose), True
                        else:
                            self._last_pose = None      # every joint in it was held since
                    if pose is not None:
                        now = time.time()
                        self._sent.update((i, (round(d * 10), now)) for i, d in enumerate(pose) if d is not None)
                if pose is not None:
                    try:
                        took = bot.joint_targets(pose)
                        self._not_taken(pose, took)
                        if keepalive:
                            self.keepalives_sent += 1
                        else:
                            self.targets_sent += 1
                        self._last_sent = time.time()
                        self.last_error = ""
                    except ProtocolError as e:
                        self.last_error = str(e)
            with self._lock:
                ask = self.auto_hold and not self._held_known
            if time.time() - self._table_t > TABLE_REFRESH_S:
                self.refresh_table()
            elif ask:
                self._ask_held(bot)

    def _not_taken(self, pose: list[float | None], took: int) -> None:
        """arm.hold.auto: a joint that didn't take its target is held (or parking, off, e-stopped). The
        target goes: sent again later, it would pull the joint back from where it was pushed."""
        with self._lock:
            if not self.auto_hold or self._last_pose is None:
                return
            for i, d in enumerate(pose):
                if d is not None and not took >> i & 1:
                    self._last_pose[i] = None
                    if not self._held >> i & 1:
                        self._held_known = False
