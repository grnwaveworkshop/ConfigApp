"""Generic robot client over the <K...> protocol - works against RX-80B,
Orchestron, T4-IMU or CanBench without knowing which in advance.

    bot = RobotClient(SerialTransport("COM5"))
    bot.open(); bot.ping()
    bot.refresh_params()               # {key: ParamInfo} via <KC> + <KN##> sweep,
                                        # also auto-detects the robot profile
    bot.who                            # what <KP> said: version, and format, name, board,
                                        # features from firmware of the new kind
    bot.set("hero.elbowHome", 95)      # live - takes effect immediately, no reboot
    bot.save()                         # <KW> -> config.ini on SD

See profiles/__init__.py: refresh_params() sets `profiles.active` from what the
robot says in <KP> (Orchestron 2.47.0+) or else from which key prefixes are present,
so models.py decodes telemetry/scale correctly without the caller having to say
which robot this is.
"""
from __future__ import annotations

import re
import zlib
from collections.abc import Callable

import compat
import models
import profiles
from models import BoardAuto, BoardTakes, JointInfo, ParamInfo, ProfilerStatus, ProfileSection, TelemetryFrame, TextInfo
from profiles.identity import FRAME_MAX, WRITE_CHUNK, WRITE_CHUNK_OLD, Identity
from protocol import CATEGORY, Protocol, ProtocolError, split_frame
from transport import Transport

_ERR = CATEGORY + "E"

# <KE0,code> codes for the file / events commands (Orchestron CommandProtocol.hpp)
FILE_ERRORS = {
    1: "this firmware has no file commands",
    3: "the robot doesn't allow that file",
    4: "the SD card is busy (no card, MTP mode, a take playing or recorded, or CanBench: a joint has torque on)",
    5: "the upload was refused (too big, or it arrived damaged)",
    6: "writing the SD card failed (the old file was kept)",
}
INI_MAX, INI_MAX_OLD = 131072, 32768      # an upload: Orchestron 2.50.0+ (and CanBench), and before
RELOAD_TIMEOUT_S = 14.0 # <KL>: CanBench answers once every joint has let go (releaseMs <= 10 s, + 2 s until still)
KI_CHANNELS = 24        # channel values in a <KI> reply; 2.36.0+ sends the buttons held after them


class RobotClient:
    def __init__(self, transport: Transport) -> None:
        self.t = transport
        self.proto = Protocol(transport)
        self.params: dict[str, ParamInfo] = {}
        self.params_by_id: dict[int, ParamInfo] = {}
        self.who: Identity | None = None        # from ping()

    # -- lifecycle ---------------------------------------------------------- #
    def open(self) -> None:
        self.t.open()

    def close(self) -> None:
        self.t.close()

    @property
    def is_open(self) -> bool:
        return self.t.is_open

    # -- primitives --------------------------------------------------------- #
    def ping(self) -> int:
        """Returns the firmware version as a compact int: 2.7.0 -> 20700. The rest of <KP>
        goes to `who`, and sets how long a frame to this robot may be."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}P"))
        if not tag.startswith(CATEGORY + "P") or not args:
            raise ProtocolError(f"bad ping reply: {tag},{args}")
        try:
            self.who = Identity.parse(args)
        except ValueError as e:
            raise ProtocolError(f"bad ping reply: {tag},{args}") from e
        self._set_frame_max()
        return self.who.version

    def _set_frame_max(self) -> None:
        """The longest frame this robot reads. Older firmware: its profile's, once known; None
        (CanBench, RX-80B, T4-IMU) = not checked."""
        new = self.who is not None and self.who.new_kind
        self.proto.frame_max = FRAME_MAX if new else getattr(profiles.active, "FRAME_MAX", None)

    def count(self) -> int:
        tag, args = split_frame(self.proto.request(f"{CATEGORY}C"))
        if not tag.startswith(CATEGORY + "C") or not args:
            raise ProtocolError(f"bad count reply: {tag},{args}")
        return int(args[0])

    def describe(self, key_id: int) -> ParamInfo:
        tag, args = split_frame(self.proto.request(f"{CATEGORY}N{key_id}"))
        if tag.startswith(_ERR):
            raise ProtocolError(f"describe {key_id} failed: {tag},{args}")
        # KN##,min,max,val,key[,scale] - scale is optional (older firmware omits it)
        vmin, vmax, val = int(args[0]), int(args[1]), int(args[2])
        key = args[3]
        fw_scale = None
        if len(args) > 4:
            try:
                fw_scale = max(1, int(args[4]))
            except ValueError:
                pass
        return ParamInfo(id=key_id, key=key, vmin=vmin, vmax=vmax, value=val,
                         fw_scale=fw_scale)

    def describe_text(self, key_id: int) -> str | None:
        """<KD##> - the key's one-line description, for a tooltip (BallBot T4-IMU v0.6.94+).
        None when the firmware doesn't support it: it answers an unknown sub-command with an
        error frame, so the caller can stop asking after the first try."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}D{key_id}"))
        if not tag.startswith(CATEGORY + "D"):
            return None
        text = ",".join(args).strip()   # the description may itself contain commas
        return text or None

    def get(self, key_or_id: str | int) -> int:
        kid = self._to_id(key_or_id)
        tag, args = split_frame(self.proto.request(f"{CATEGORY}G{kid}"))
        if tag.startswith(_ERR):
            raise ProtocolError(f"get {key_or_id} failed: {tag},{args}")
        val = int(args[0])
        if kid in self.params_by_id:
            self.params_by_id[kid].value = val
        return val

    def set(self, key_or_id: str | int, value: int) -> int:
        kid = self._to_id(key_or_id)
        tag, args = split_frame(self.proto.request(f"{CATEGORY}S{kid},{int(value)}"))
        if tag.startswith(_ERR):
            code = args[0] if args else "?"
            # CanBench 0.9.2+ says why after the code (3: a motor setting of a joint with torque on)
            why = ",".join(args[1:]).strip() or f"code {code}"
            raise ProtocolError(f"set {key_or_id}={value} rejected ({why})")
        val = int(args[0])
        if kid in self.params_by_id:
            self.params_by_id[kid].value = val
        return val

    def save(self) -> bool:
        """<KW> - write config.ini to the SD card (the config of record)."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}W"))
        return tag.startswith(CATEGORY + "W") and bool(int(args[0]))

    def reload(self) -> dict[str, ParamInfo]:
        """<KL> - discard RAM edits, re-read config.ini from SD. CanBench 0.9.2+ lets joints with
        torque on go softly first (park.releaseMs, at most 10 s, then up to 2 s until still) and
        answers after that, or <KL,0,why> if it didn't reload. Other requests go out while it waits
        (request_apart), so an E-STOP is never held up behind a reload."""
        _tag, args = split_frame(self.proto.request_apart(f"{CATEGORY}L", timeout=RELOAD_TIMEOUT_S))
        if len(args) > 1 and args[0] == "0":
            raise ProtocolError(",".join(args[1:]).strip())
        return self.refresh_params()

    # -- MTP mode ------------------------------------------------------------ #
    def mtp_status(self) -> bool:
        """<KM> - query whether MTP/mass-storage mode is currently active."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}M"))
        if tag.startswith(_ERR):
            raise ProtocolError(f"mtp_status failed: {tag},{args}")
        return bool(int(args[0]))

    def mtp_enter(self) -> bool:
        """<KM1> - enter MTP mode (SD card exposed to the host via USB)."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}M1"))
        if tag.startswith(_ERR):
            raise ProtocolError(f"mtp_enter failed: {tag},{args}")
        return bool(int(args[0]))

    def mtp_exit(self) -> bool:
        """<KM0> - exit MTP mode, resume normal operation."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}M0"))
        if tag.startswith(_ERR):
            raise ProtocolError(f"mtp_exit failed: {tag},{args}")
        return bool(int(args[0]))

    # -- actions (Orchestron 2.27.2+) ------------------------------------------ #
    def actions(self) -> list[tuple[str, str, str]]:
        """<KA> + <KA##> sweep - the firmware's action catalogue as (group, label, command).
        Empty when the firmware has no <KA> (it answers with an error frame)."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}A"))
        if tag != CATEGORY + "A" or not args:
            return []
        out: list[tuple[str, str, str]] = []
        for i in range(int(args[0])):
            tag, args = split_frame(self.proto.request(f"{CATEGORY}A{i}"))
            if tag.startswith(_ERR) or len(args) < 3:
                continue
            out.append((args[0], args[1], args[2]))
        return out

    def command_for(self, command: str) -> str:
        """An action in this robot's words: mode:manual is mode:test from Orchestron 2.47.0 on, and
        servo.* settings are joint.*. A pin or a Pad button may hold either."""
        return compat.command_for(command.strip(), getattr(profiles.active, "MODE_WORD", None), self.params)

    def run_action(self, command: str, wanted: Callable[[], bool] | None = None) -> tuple[bool, str]:
        """<KA,command> - run one action, in the robot's events.ini vocabulary
        ("rec:toggle", "seq:wave", "mode:control", "stop", "wavA:12" ...).
        Returns (ok, message), e.g. (True, "REC 0:00 / 10:00"). wanted: see Protocol.request()."""
        command = self.command_for(command)
        if not command or any(c in command for c in "<>"):
            raise ProtocolError("an action can't be empty or contain < >")
        tag, args = split_frame(self.proto.request(f"{CATEGORY}A,{command}", timeout=3.0, wanted=wanted))
        if tag != CATEGORY + "A" or not args:
            raise ProtocolError(f"action not supported by this firmware: {tag},{args}")
        return args[0] == "1", ",".join(args[1:]).strip()

    # -- joints (<KJ...>: CanBench, RX-80B 2.10.0+) -------------------------------- #
    # Enable, disable and e-stop get 3 s: RX-80B changes operating mode on them (MANUAL / IDLE),
    # which stops, reads and resets its motors over RS-485 before it answers.
    ALL_JOINTS = 0xFFFF     # "every joint" as a mask: each firmware keeps only its own bits

    def joints(self) -> tuple[int, int, int] | None:
        """<KJ> -> (count, enabled mask, mode). None on firmware without joints (error frame)."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}J"))
        if tag != CATEGORY + "J" or len(args) < 3:
            return None
        return int(args[0]), int(args[1]), int(args[2])

    def joint(self, n: int) -> JointInfo:
        """<KJ#> -> one joint's label, state, angle, endpoints, home, goal (degrees) and note (why it
        faulted, or its last fault; older firmware sends none)."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}J{n}"))
        if tag != f"{CATEGORY}J{n}" or len(args) < 7:
            raise ProtocolError(f"joint {n}: {tag},{args}")
        return JointInfo(n=n, label=args[0], state=int(args[1]), pos=int(args[2]) / 10.0,
                         vmin=int(args[3]) / 10.0, vmax=int(args[4]) / 10.0,
                         home=int(args[5]) / 10.0, goal=int(args[6]) / 10.0,
                         note=",".join(args[7:]).strip())

    def joint_names(self) -> list[str]:
        """<KJN> -> each joint's name (joint.jN.name, "" = none). [] from firmware without names
        (CanBench before 0.5.0, RX-80B), which answers with an error frame."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}JN"))
        if tag != CATEGORY + "JN":
            return []
        return [a.strip() for a in args]

    def joint_limits(self) -> tuple[int, int, str] | None:
        """<KJL> -> (tables, blocked joint mask, status): jointlimits.ini as the robot loaded it.
        status is "ok", "none" or "line N: why" (then every joint is blocked). None from firmware
        without coupled limits (CanBench before 0.6.0)."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}JL"))
        if tag != CATEGORY + "JL" or len(args) < 3:
            return None
        return int(args[0]), int(args[1]), ",".join(args[2:]).strip()

    def joint_targets(self, degrees: list[float | None]) -> int:
        """<KJP,...> - goals in degrees for J1..Jn (None = leave that joint alone). Returns the
        mask of enabled joints that took one; the robot clamps each to its endpoints."""
        fields = ["" if d is None else str(int(round(d * 10))) for d in degrees]
        tag, args = split_frame(self.proto.request(f"{CATEGORY}JP," + ",".join(fields)))
        if tag != CATEGORY + "JP" or not args:
            raise ProtocolError(f"targets: {tag},{args}")
        return int(args[0])

    def joint_enable(self, mask: int = ALL_JOINTS) -> tuple[int, str]:
        """<KJE,mask> - torque on (each starts where it is). Returns (enabled mask, why not)."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}JE,{mask}", timeout=3.0))
        if tag != CATEGORY + "JE" or not args:
            raise ProtocolError(f"enable: {tag},{args}")
        return int(args[0]), ",".join(args[1:]).strip()

    def joint_disable(self, mask: int = ALL_JOINTS) -> int:
        """<KJD,mask> - torque off. Returns the mask still enabled."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}JD,{mask}", timeout=3.0))
        if tag != CATEGORY + "JD" or not args:
            raise ProtocolError(f"disable: {tag},{args}")
        return int(args[0])

    def joint_estop(self) -> str:
        """<KJX> - e-stop. Returns what the robot says about it. CanBench 0.9.2+: the first press
        holds every joint with torque on, another 0.3 s or more later lowers them, and it says
        which; before 0.9.2 every joint went off at once and it said nothing. RX-80B: every joint
        off, with a warning if its RC mode switch would take it back."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}JX", timeout=3.0))
        if tag != CATEGORY + "JX":
            raise ProtocolError(f"estop: {tag},{args}")
        return ",".join(args[1:]).strip()

    def joint_zero(self, n: int) -> float:
        """<KJZ,n> - joint n's current angle becomes 0 deg (RAM until save()). Returns the new
        joint.jN.zero in motor degrees."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}JZ,{n}"))
        if tag != CATEGORY + "JZ" or len(args) < 2:
            raise ProtocolError(f"zero J{n} refused (no position from the motor?)")
        return int(args[1]) / 10.0

    # -- text keys (BallBot 0.7.9+) ------------------------------------------- #
    def texts(self) -> list[TextInfo]:
        """<KX> + text(id) for each: every text key with its choices. [] on firmware without them
        (it answers <KX> with an error frame)."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}X"))
        if tag != CATEGORY + "X" or not args:
            return []
        return [self.text(i) for i in range(int(args[0]))]

    def text(self, text_id: int) -> TextInfo:
        """<KX##> (the robot rescans the key's choices, e.g. the policy files on its SD card), then
        <KXO##,i> for each choice."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}X{text_id}"))
        if tag != f"{CATEGORY}X{text_id}" or len(args) < 4:
            raise ProtocolError(f"bad <KX{text_id}> reply: {tag},{args}")
        # KX##,key,value,choices,status,description - the description may itself contain commas
        info = TextInfo(text_id, args[0], args[1], status=args[3], description=",".join(args[4:]).strip())
        for i in range(int(args[2])):
            t, a = split_frame(self.proto.request(f"{CATEGORY}XO{text_id},{i}"))
            if t == f"{CATEGORY}XO{text_id}" and len(a) >= 2:
                info.choices.append(a[1])
        return info

    def set_text(self, text_id: int, value: str) -> tuple[bool, str, str]:
        """<KXS##,value> - set a text key (live, RAM only; save() writes it). Returns (applied,
        value, status): applied is False when the robot stored it but could not apply it yet, e.g.
        a policy that loads at the disarm or a file it refused; the status says which."""
        value = value.strip()
        if any(c in value for c in "<>,"):
            raise ProtocolError("a text value can't contain < > or ,")
        tag, args = split_frame(self.proto.request(f"{CATEGORY}XS{text_id},{value}", timeout=3.0))
        if tag.startswith(_ERR):
            # CanBench says why after the code (KE##,2,why); BallBot sends the code only
            why = ",".join(args[1:]).strip() or "letters, digits, - _ . only, at most 31"
            raise ProtocolError(f"{value!r} refused ({why})")
        if tag != f"{CATEGORY}XS{text_id}" or len(args) < 2:
            raise ProtocolError(f"bad <KXS{text_id}> reply: {tag},{args}")
        return args[0] == "1", args[1], ",".join(args[2:]).strip()

    # -- events.ini editor (Orchestron 2.31.0+) ------------------------------- #
    def _file_request(self, body: str, timeout: float = 1.5) -> list[str]:
        tag, args = split_frame(self.proto.request(body, timeout=timeout))
        if tag.startswith(_ERR):
            code = int(args[0]) if args and args[0].isdigit() else 0
            raise ProtocolError(FILE_ERRORS.get(code, f"error {code}"))
        return [tag] + args

    def inputs(self) -> tuple[bool, int, list[int]]:
        """<KI> - (link up, pad button held 0-14, channels 1-24 in microseconds)."""
        up, pad, us, _held = self.inputs_and_buttons()
        return up, pad, us

    def inputs_and_buttons(self) -> tuple[bool, int, list[int], int | None]:
        """<KI> - as inputs(), then the named buttons held now (Orchestron 2.36.0+): a bitmask,
        bit i = the i-th [buttons] line the robot loaded, in file order. None from older
        firmware, which doesn't send it."""
        reply = self._file_request(f"{CATEGORY}I")
        if reply[0] != CATEGORY + "I" or len(reply) < 3:
            raise ProtocolError(f"bad <KI> reply: {reply}")
        values = [int(v) for v in reply[3:]]
        held = values[KI_CHANNELS] if len(values) > KI_CHANNELS else None
        return reply[1] == "1", int(reply[2]), values[:KI_CHANNELS], held

    def wav_files(self) -> list[str]:
        """<KFL> + <KFL##> - the WAV files on the SD card (for wavA: / wavB: actions)."""
        reply = self._file_request(f"{CATEGORY}FL")
        out = []
        for i in range(int(reply[1])):
            r = self._file_request(f"{CATEGORY}FL{i}")
            out.append(",".join(r[1:]))
        return out

    def card_files(self) -> list[tuple[str, int]]:
        """<KFL> + <KFL##> (CanBench 0.7.0+): the files ConfigApp may read on the card, as (name,
        bytes): REC/REC_NNN.csv takes, LOG/LOG_NNN.csv logs, the .ini files. CanBench refuses the
        listing (ProtocolError, "busy") while a joint has torque on: a folder scan can stall it."""
        reply = self._file_request(f"{CATEGORY}FL")
        out = []
        for i in range(int(reply[1])):
            r = self._file_request(f"{CATEGORY}FL{i}")
            if len(r) >= 3 and r[-1].isdigit():
                out.append((",".join(r[1:-1]), int(r[-1])))
        return out

    def takes_and_logs(self) -> list[tuple[str, int]]:
        """<KFT> + <KFT##> (Orchestron 2.50.0+, feature 0x200): the takes and logs on the card as (name,
        bytes), REC/REC_003.csv, in the card's order; read_file() takes the names. Refused
        (ProtocolError, "busy") while a take plays or is recorded. The robot forgets the list after a
        minute without a question, so a slow link asks once more."""
        for last in (False, True):
            out = []
            for i in range(int(self._file_request(f"{CATEGORY}FT", timeout=5.0)[1])):
                tag, args = split_frame(self.proto.request(f"{CATEGORY}FT{i}"))
                if tag != f"{CATEGORY}FT{i}" or len(args) < 2 or not args[-1].isdigit():
                    break
                out.append((",".join(args[:-1]), int(args[-1])))
            else:
                return out
            if last:
                raise ProtocolError(f"the list of takes ended after {len(out)}: {tag},{','.join(args)}")
        return []

    def auto_algorithms(self) -> list[tuple[int, str]]:
        """<KJA0>, <KJA1>, ... until an error (Orchestron 2.50.0+, feature 0x80): what AUTO can do, as
        (number, name). The number is what auto.algorithm and auto:on,N take. [] from a robot that
        has no list (CanBench: BoardAuto.STYLES)."""
        out: list[tuple[int, str]] = []
        while len(out) < 256:
            tag, args = split_frame(self.proto.request(f"{CATEGORY}JA{len(out)}"))
            if tag != f"{CATEGORY}JA{len(out)}" or len(args) < 2 or not args[0].isdigit():
                break
            out.append((int(args[0]), ",".join(args[1:]).strip()))
        return out

    def ini_max(self) -> int:
        """The largest events.ini or sequences.ini an Orchestron takes, in bytes."""
        return INI_MAX if self.who is not None and self.who.version >= 25000 else INI_MAX_OLD

    def board_takes(self) -> BoardTakes | None:
        """<KJR> (CanBench 0.7.0+, Orchestron 2.50.0+): the board's recorder, player and logger. None from firmware
        without them (an error frame)."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}JR"))
        if tag != CATEGORY + "JR" or len(args) < 12:
            return None
        n = [int(a) if a.lstrip("-").isdigit() else 0 for a in args]
        # the player's last word (0.7.3+) runs to the end: it may hold commas
        return BoardTakes(n[0], n[1], n[2], args[3], n[4], args[5], n[6], n[7], n[8], n[9], n[10], args[11],
                          ",".join(args[12:]).strip())

    def board_auto(self) -> BoardAuto | None:
        """<KJA> (CanBench 0.9.0+, Orchestron 2.50.0+): AUTO on the board. None from firmware without it."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}JA"))
        if tag != CATEGORY + "JA" or len(args) < 6:
            return None
        n = [int(a) if a.lstrip("-").isdigit() else 0 for a in args[:6]]
        return BoardAuto(n[0], n[1], n[2], n[3], n[4], n[5], ",".join(args[6:]).strip())

    def gravity_hold(self) -> int:
        """The `hold` action (CanBench 0.10.0+): the joints in the gravity hold, as a mask (0 = off)."""
        ok, msg = self.run_action("hold")
        m = re.search(r"\bmask (\d+)", msg)
        return int(m.group(1)) if ok and m else 0

    def read_file(self, name: str, progress: Callable[[int, int], None] | None = None) -> bytes | None:
        """<KFR> in 96-byte chunks. None if the file doesn't exist on the card."""
        data = bytearray()
        while True:
            r = self._file_request(f"{CATEGORY}FR,{name},{len(data)}")
            total = int(r[2])
            if total < 0:
                return None
            chunk = bytes.fromhex(r[3]) if len(r) > 3 else b""
            data += chunk
            if progress:
                progress(len(data), total)
            if len(data) >= total or not chunk:
                return bytes(data[:total])

    def write_file(self, name: str, data: bytes, progress: Callable[[int, int], None] | None = None) -> None:
        """<KFO> / <KFW>... / <KFC>: upload a file. The robot keeps it in RAM until all of it has
        arrived with the right CRC, then writes it (keeping the old one as NAME.bak). Raises
        ProtocolError if anything goes wrong - the file on the card is then unchanged."""
        chunk = WRITE_CHUNK if self.who is not None and self.who.new_kind else WRITE_CHUNK_OLD
        self._file_request(f"{CATEGORY}FO,{name},{len(data)}")
        try:
            for i in range(0, len(data), chunk):
                self._file_request(f"{CATEGORY}FW,{data[i:i + chunk].hex()}")
                if progress:
                    progress(min(i + chunk, len(data)), len(data))
            self._file_request(f"{CATEGORY}FC,{zlib.crc32(data):08x}", timeout=5.0)
        except ProtocolError:
            try:
                self.proto.request(f"{CATEGORY}FX")
            except ProtocolError:
                pass
            raise

    def events_report(self, reload: bool = False) -> tuple[int, list[tuple[int, str]]]:
        """<KU> (<KUR> reloads events.ini first) + <KU##>: (rules loaded, [(line, problem)]).
        Line 0 means the problem isn't one line (no SD card, a sequence that didn't load)."""
        r = self._file_request(f"{CATEGORY}U{'R' if reload else ''}", timeout=5.0 if reload else 1.5)
        rules, count = int(r[1]), int(r[2])
        problems = []
        for i in range(min(count, 16)):
            p = self._file_request(f"{CATEGORY}U{i}")
            problems.append((int(p[1]), ",".join(p[2:]).strip()))
        if count > 16:
            problems.append((0, f"... and {count - 16} more (see the robot's console)"))
        return rules, problems

    def rule_notices(self, on: bool) -> None:
        """<KV1> / <KV0> - the robot sends <KV,line> each time an events.ini rule fires."""
        self._file_request(f"{CATEGORY}V{1 if on else 0}")

    def set_notice_handler(self, cb: Callable[[int], None] | None) -> None:
        """cb(line) for each rule-fired notice; runs on the transport's reader thread."""
        if cb is None:
            self.proto.set_notice_handler(None)
            return

        def _wrap(frame: str) -> None:
            _tag, args = split_frame(frame)
            if args and args[0].isdigit():
                cb(int(args[0]))

        self.proto.set_notice_handler(_wrap)

    def set_console_handler(self, cb: Callable[[str], None] | None) -> None:
        """cb(text) for what the robot prints on its console (USB), in chunks as it arrives;
        runs on the transport's reader thread. Set it before open() to catch the first lines."""
        self.proto.set_console_handler(cb)

    # -- loop profiler (Orchestron 2.34+) ------------------------------------ #
    def profiler(self, command: str = "") -> ProfilerStatus | None:
        """<KQ>: the profiler's state. command "R" resets it first, "E1" / "E0" switches it
        on / off first. None when the firmware has no profiler command."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}Q{command}"))
        if tag != CATEGORY + "Q" or len(args) < 3:
            return None
        nums = [float(a) for a in args[3:8]] + [0.0] * (5 - len(args[3:8]))
        return ProfilerStatus(int(args[0]), args[1] == "1", args[2] == "1", nums[0], nums[1],
                              int(nums[2]), int(nums[3]), int(nums[4]))

    def profiler_section(self, section: int) -> ProfileSection:
        """<KQ##>: one section's statistics."""
        tag, args = split_frame(self.proto.request(f"{CATEGORY}Q{section}"))
        if tag != f"{CATEGORY}Q{section}" or len(args) < 8:
            raise ProtocolError(f"bad <KQ{section}> reply: {tag},{args}")
        return ProfileSection(section, args[0], *(int(a) for a in args[1:8]))

    def profiler_sections(self, status: ProfilerStatus) -> list[ProfileSection]:
        """Every section, in the robot's order."""
        return [self.profiler_section(i) for i in range(status.sections)]

    # -- param map ---------------------------------------------------------- #
    def refresh_params(self) -> dict[str, ParamInfo]:
        """Sweep <KN0..N-1> and auto-detect the robot profile from <KP>, or on
        older firmware from the key prefixes seen (see profiles.detect()). Can
        take a moment on a slow link with ~200+ keys - the app should show
        progress rather than appear hung."""
        if self.who is None:
            self.ping()              # joint.* alone would make a 2.47 Orchestron a CanBench
        n = self.count()
        params: dict[str, ParamInfo] = {}
        by_id: dict[int, ParamInfo] = {}
        for i in range(n):
            try:
                info = self.describe(i)
            except ProtocolError:
                if not self.is_open:
                    raise                # the link died: not a short list of settings
                try:
                    info = self.describe(i)    # a reply lost or late: once more
                except ProtocolError:
                    continue
            params[info.key] = info
            by_id[i] = info
        self.params = params
        self.params_by_id = by_id
        models.FW_SCALE.clear()
        models.FW_SCALE.update({k: p.fw_scale for k, p in params.items() if p.fw_scale})
        profiles.active = profiles.detect({p.group for p in params.values()}, self.who)
        self._set_frame_max()
        return params

    # -- telemetry ---------------------------------------------------------- #
    def snapshot(self) -> TelemetryFrame:
        """<KT> - one frame, all implemented groups. It goes to the caller, not to the telemetry
        handler (with a stream running, it is the stream's next frame)."""
        _tag, args = split_frame(self.proto.request_telemetry())
        return TelemetryFrame.parse(args)

    def stream(self, hz: int, mask: int | None = None) -> None:
        """Start/stop the telemetry stream. `mask` selects which field groups to
        include (profiles.active.TELEMETRY_GROUPS); omit to leave the
        firmware's current mask unchanged."""
        self.proto.send(f"{CATEGORY}R{hz}" if mask is None else f"{CATEGORY}R{hz},{mask}")

    def set_telemetry_handler(self, cb: Callable[[TelemetryFrame], None] | None) -> None:
        if cb is None:
            self.proto.set_telemetry_handler(None)
            return

        def _wrap(frame: str) -> None:
            _tag, args = split_frame(frame)
            cb(TelemetryFrame.parse(args))

        self.proto.set_telemetry_handler(_wrap)

    # -- helpers ------------------------------------------------------------ #
    def _to_id(self, key_or_id: str | int) -> int:
        if isinstance(key_or_id, int):
            return key_or_id
        name = compat.find_key(key_or_id, self.params)
        info = self.params.get(name) if name is not None else None
        if info is None:
            raise ProtocolError(f"unknown key '{key_or_id}' (refresh_params first?)")
        return info.id
