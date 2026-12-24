"""A pretend Orchestron: a Transport that answers the <K...> protocol as firmware 2.46.0 or 2.47.0
does (Orchestron-unified src/serial/CommandProtocol.cpp and FileCommands.cpp, src/ModeRules.cpp,
src/events/EventRulesParse.cpp; 2.46.0 is that repository's commit 0f0bb5a). For the tests, and to
look at the app with no board:

    bot = RobotClient(SimOrchestron("2.47.0"))

What the two do differently: 2.46.0 answers <KP> with its version only, calls the servo settings
servo.*, knows the modes idle manual control auto, has no text settings, keeps the lowest 8 bits of
a telemetry mask, and reads frames of 63 characters. 2.47.0: see its docs/UNIFIED_LINK.md.

who=... replaces <KP>'s fields after the version (another format, name or feature set).

The settings come from the firmware's own ConfigParams.def when it is next to ConfigApp
(Software/Orchestron-unified/src), otherwise a built-in few. Their numbers and order are the same
in both versions. Not pretended: sounds, the profiler (<KQ> is refused), MTP, real motion.
"""
from __future__ import annotations

import re
import threading
import time
import zlib
from pathlib import Path

from transport import Transport

SRC = Path(__file__).resolve().parent.parent / "Orchestron-unified" / "src"
_PARAM = re.compile(r'^PARAM\(\s*\w+\s*,\s*"([^"]+)"\s*,\s*\w+\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*,'
                    r'\s*(\d+)\s*,\s*"(.*)"\)')
VERSIONS = {"2.46.0": 24600, "2.47.0": 24700}
IDLE, TEST, CONTROL, AUTO, AUTONOMOUS = range(5)
OLD_WORDS = ["idle", "manual", "control", "auto"]
NEW_WORDS = ["idle", "test", "control", "auto", "autonomous"]
WAVS = ["1001-hello-0.wav", "2001-happy-0.wav"]
NAME_DESC = "Joint name: 0-15 letters, digits, - _ . (no spaces), no two alike; empty = none"
EVENTS_INI = (b"; what the switches do\r\n[settings]\r\ndeadband = 50\r\n\r\n[inputs]\r\npad = none\r\n\r\n"
              b"[modifiers]\r\nshift = ch7 high\r\n\r\n[events]\r\nlink.lost        = stopseq\r\n"
              b"ch13 low         = mode:idle\r\nch13 high        = mode:auto\r\n"
              b"pad.1            = seq:wave, when=mode.manual|control\r\nmode.manual      = stopseq\r\n"
              b"pad.2            = set:servo.s1.home=80\r\n\r\n[preset.calm]\r\nservo.s1.easingSpeed = 20\r\n")
SEQUENCES_INI = b"[sequence.wave]\r\ns1 = 0 90\r\n[sequence.nod]\r\ns1 = 0 80\r\n"


def _builtin() -> list[list]:
    rows = [["audio.mode", 1, 0, 1, 1, "0 = passthrough, 1 = effects chain"],
            ["audio.mix.master", 100, 0, 100, 1, "Master volume (0-100)"],
            ["fx.pitch.amount", 140, 50, 300, 100, "Pitch (x0.01)"],
            ["rc.sbus.min", 172, 0, 2047, 1, "SBUS low end"], ["rc.sbus.max", 1811, 0, 2047, 1, "SBUS high end"],
            ["joint.releaseEaseMs", 500, 0, 5000, 1, "Ease after a sequence (ms)"]]
    for n in range(1, 9):
        rows += [[f"joint.s{n}.enabled", 1, 0, 1, 1, "Servo on"], [f"joint.s{n}.home", 90, 0, 180, 1, "Home (deg)"],
                 [f"joint.s{n}.easingSpeed", 60, 0, 1000, 1, "Easing speed (deg/s)"]]
    return rows + [["react.jaw.servo", 0, 0, 8, 1, "The jaw's servo"],
                   ["pin.servo.s1.enabled", 1, 0, 1, 1, "Pin used"], ["button.deadband", 20, 1, 200, 1, "Width"]]


def load_settings(new: bool) -> list[list]:
    """[key, value, min, max, scale, description] in the firmware's order."""
    rows = []
    path = SRC / "ConfigParams.def"
    if path.exists():
        for line in path.read_text(encoding="utf-8").splitlines():
            m = _PARAM.match(line)
            if m:
                rows.append([m.group(1), *(int(m.group(i)) for i in (2, 3, 4, 5)), m.group(6)])
    rows = rows or _builtin()
    if not new:
        for r in rows:
            r[0] = re.sub(r"^joint\.", "servo.", r[0])
    return rows


class SimOrchestron(Transport):
    def __init__(self, version: str = "2.47.0", who: str | None = None) -> None:
        super().__init__()
        self.version = VERSIONS[version]
        self.new = self.version >= 24700
        self.who = who if who is not None else "1,Orchestron,T4VOC-301 R3.1.D,127,8" if self.new else ""
        self.settings = load_settings(self.new)
        self.names = [""] * 8                       # joint.sN.name
        self.files = {"events.ini": EVENTS_INI, "sequences.ini": SEQUENCES_INI}
        self.mode = CONTROL                         # the mode at power-up
        self.playing = ""                           # a sequence moving servos
        self.status: int | None = None              # to send another status number
        self.rec = 0
        self.stream_hz, self.mask = 0, 0x400FD if self.new else 0xFF
        self.frame_max = 127 if self.new else 63
        self.sent: list[str] = []                   # every frame it read
        self.dropped: list[str] = []                # those too long for it
        self.actions_run: list[str] = []
        self.answers = True                         # False: it hangs, nothing comes back
        self._upload: tuple[str, int, bytearray] | None = None
        self._problems: list[tuple[int, str]] = []
        self._rules = 0
        self._open = False
        self._t0 = time.monotonic()
        self._load_events()

    # -- Transport ------------------------------------------------------------ #
    def open(self) -> None:
        self._open = True
        self._failed = False
        self._opened()
        threading.Thread(target=self._streamer, daemon=True).start()

    def close(self) -> None:
        self._open = False

    @property
    def is_open(self) -> bool:
        return self._open

    def describe(self) -> str:
        return f"simulated Orchestron {self.version // 10000}.{self.version // 100 % 100}.{self.version % 100}"

    def write(self, data: bytes) -> None:
        for body in re.findall(r"<([^<>]*)>", data.decode("ascii")):
            if not self.answers:
                continue
            if len(body) > self.frame_max:
                self.dropped.append(body)
                continue
            self.sent.append(body)
            self._handle(body)

    def _reply(self, body: str) -> None:
        self._emit(f"<{body}>\r\n".encode())

    def _streamer(self) -> None:
        while self._open:
            hz = self.stream_hz
            time.sleep(1.0 / hz if hz else 0.05)
            if hz and self._open and self.answers:
                self._telemetry(self.mask)

    # -- the radio ------------------------------------------------------------ #
    def radio_mode(self, mode: int) -> bool:
        """The transmitter's mode switch. TEST ignores it (2.47.0)."""
        if self.new and self.mode == TEST:
            return False
        self.mode = mode
        return True

    # -- telemetry ------------------------------------------------------------ #
    def droid_status(self) -> int:
        if self.status is not None:
            return self.status
        if self.playing:
            return 6
        return 7 if self.mode == AUTO else 0 if self.mode == IDLE else 1

    def _telemetry(self, mask: int) -> None:
        mask &= 0x400DD if self.new else 0xDD
        f = [f"KT,{int((time.monotonic() - self._t0) * 1000)},{self.mode},{mask}"]
        for bit, values in ((0x01, ["120.0"] + ["90.0"] * 7), (0x04, ["992"] * 12), (0x08, ["1", "1", "0.80"]),
                            (0x10, ["0"] * 8), (0x40, [str(self.rec), "0", "0", "0", "0"]), (0x80, ["300000"]),
                            (0x40000, [str(self.droid_status())])):
            if mask & bit:
                f += values
        self._reply(",".join(f))

    # -- messages ------------------------------------------------------------- #
    def _error(self, n: int, code: int, why: str = "") -> None:
        self._reply(f"KE{n},{code}" + (f",{why}" if why else ""))

    def _handle(self, body: str) -> None:
        op, rest = body[:2], body[2:]
        num = int(m.group()) if (m := re.match(r"\d+", rest)) else 0
        arg = rest.partition(",")[2]
        if op == "KP":
            self._reply(f"KP,{self.version}" + (f",{self.who}" if self.who else ""))
        elif op == "KC":
            self._reply(f"KC,{len(self.settings)}")
        elif op in ("KN", "KD", "KG", "KS"):
            if num >= len(self.settings):
                return self._error(num, 1)
            key, value, lo, hi, scale, desc = self.settings[num]
            if op == "KN":
                self._reply(f"KN{num},{lo},{hi},{value},{key},{scale}")
            elif op == "KD":
                self._reply(f"KD{num},{desc}")
            elif op == "KG":
                self._reply(f"KG{num},{value}")
            elif not arg or not lo <= int(arg) <= hi:
                self._error(num, 2)
            else:
                self.settings[num][1] = int(arg)
                self._reply(f"KS{num},{arg}")
        elif op in ("KW", "KL"):
            self._reply(f"{op},1")
        elif op == "KM":
            self._reply("KM,0")
        elif op == "KT":
            self._telemetry(0xFFFFFFFF)
        elif op == "KR":
            if "," in rest:
                self.mask = int(arg) if self.new else int(arg) & 0xFF
            self.stream_hz = min(num, 100)
            self._reply(f"KR{self.stream_hz},{self.mask}" if self.stream_hz else "KR0")
        elif op == "KA":
            self._action(rest)
        elif op == "KI":
            self._reply("KI,1,0," + ",".join(["1500"] * 24) + ",0")
        elif op == "KX" and self.new:
            self._text(rest)
        elif op == "KF":
            self._file(rest)
        elif op == "KU":
            if rest == "R":
                self._load_events()
            if rest in ("", "R"):
                self._reply(f"KU,{self._rules},{len(self._problems)}")
            elif num < len(self._problems):
                self._reply(f"KU{num},{self._problems[num][0]},{self._problems[num][1]}")
            else:
                self._error(num, 1)
        elif op == "KV":
            self._reply(f"KV{1 if num else 0}")
        else:
            self._error(0, 1)

    def _text(self, rest: str) -> None:
        if not rest:
            return self._reply("KX,8")
        m = re.fullmatch(r"(S?)(\d+)(?:,(.*))?", rest)
        if not m or int(m.group(2)) >= 8 or (m.group(1) and m.group(3) is None):
            return self._error(0, 1)
        n, value = int(m.group(2)), m.group(3)
        if not m.group(1):
            return self._reply(f"KX{n},joint.s{n + 1}.name,{self.names[n]},0,,{NAME_DESC}")
        if not re.fullmatch(r"[A-Za-z0-9_.-]{0,15}", value):
            return self._error(n, 2, "a name is 0-15 letters digits - _ .")
        if value and any(i != n and o.lower() == value.lower() for i, o in enumerate(self.names)):
            return self._error(n, 2, "another joint has that name")
        self.names[n] = value
        self._reply(f"KXS{n},1,{value},")

    # -- actions -------------------------------------------------------------- #
    def catalogue(self) -> list[tuple[str, str, str]]:
        word = "test" if self.new else "manual"
        rows = [("Recorder", "Record (start or stop)", "rec:toggle"), ("Recorder", "Start recording", "rec:start"),
                ("Recorder", "Stop recording", "rec:stop"),
                ("Recorder", "Record WAV (start or stop)", "recwav:toggle"),
                ("Recorder", "Play the last WAV recording", "recwav:play"), ("Robot", "Stop everything", "stop"),
                ("Robot", "Home servos", "home"), ("Robot", "Mode IDLE", "mode:idle"),
                ("Robot", f"Mode {word.upper()}", f"mode:{word}"), ("Robot", "Mode CONTROL", "mode:control"),
                ("Robot", "Mode AUTO", "mode:auto"), ("Audio", "Stop audio", "stopaudio"),
                ("Audio", "Random sounds on", "audio:random"), ("Audio", "Random sounds off", "audio:norandom"),
                ("Audio", "Music on", "audio:music"), ("Audio", "Music off", "audio:nomusic"),
                ("Sequences", "Stop sequences", "stopseq"), ("System", "Reboot", "reboot"),
                ("System", "Pitch bench status", "pitchtest")]
        names = re.findall(rb"\bseq:(\w+)", self.files.get("events.ini", b""))
        return rows + [("Sequences", n, f"seq:{n}") for n in dict.fromkeys(b.decode() for b in names)]

    def _action(self, rest: str) -> None:
        if not rest.startswith(","):
            rows = self.catalogue()
            if not rest:
                return self._reply(f"KA,{len(rows)}")
            n = int(rest)
            return self._reply(f"KA{n}," + ",".join(rows[n])) if n < len(rows) else self._error(n, 1)
        why = self.run(rest[1:])
        self._reply(f"KA,0,{why.replace(',', ' ')}" if why and not why.startswith("+") else f"KA,1,{(why or 'ok').lstrip('+')}")

    def run(self, text: str) -> str:
        """One action from the link: "" = ok, "+text" = ok and what it says, else why not."""
        why = self._check_action(text, link=True)
        if why:
            return why
        self.actions_run.append(text)
        word, _c, arg = text.partition(":")
        word = word.lower()
        if word == "mode":
            mode = self._mode(arg)
            if mode == AUTONOMOUS:
                return "AUTONOMOUS needs a link to an outside computer"
            self.mode = mode
            if mode == IDLE:
                self.playing = ""
        elif word in ("stop", "stopseq"):
            self.playing = ""
        elif word == "seq":
            if self.mode == IDLE:
                return f"{arg} didn't start (see console)"
            self.playing = arg
        elif word == "rec":
            self.rec = {"start": 1, "stop": 0, "toggle": 1 - self.rec, "status": self.rec}[arg]
            return "+REC 0:00 / 10:00" if self.rec else "+idle"
        elif word == "set":
            m = re.fullmatch(r"([\w.]+)([+-]?=)(\d+)", arg)
            row = self._setting(m.group(1))
            v = int(m.group(3))
            row[1] = v if m.group(2) == "=" else max(row[2], min(row[3], row[1] + (v if m.group(2) == "+=" else -v)))
        return ""

    def _mode(self, word: str) -> int:
        word = word.lower()
        if self.new:
            return NEW_WORDS.index(word) if word in NEW_WORDS else TEST if word == "manual" else -1
        return OLD_WORDS.index(word) if word in OLD_WORDS else -1

    def _setting(self, key: str) -> list | None:
        if self.new:
            key = re.sub(r"^servo\.", "joint.", key)          # it takes both names
        return next((r for r in self.settings if r[0] == key), None)

    def _modes_text(self) -> str:
        return "idle, test, control, auto or autonomous" if self.new else "idle, manual, control or auto"

    def _check_action(self, text: str, link: bool = False) -> str:
        """Why events.ini (or <KA,...>) refuses an action, "" if it doesn't."""
        word, _c, arg = text.strip().partition(":")
        if word.lower() == "mode":
            mode = self._mode(arg)
            if mode < 0:
                return f"mode must be {self._modes_text()}: {arg}"
            if self.new and mode == TEST and not link:
                return f"TEST is chosen over the serial link only: mode:{arg}"
        elif word.lower() == "set":
            m = re.fullmatch(r"([\w.]+)[+-]?=\d+", arg)
            if not m or self._setting(m.group(1)) is None:
                return f"no setting called {m.group(1) if m else arg}"
        return ""

    # -- files ---------------------------------------------------------------- #
    def _load_events(self) -> None:
        """events.ini as the firmware loads it, as far as the modes and the settings' names go."""
        self._rules, self._problems, section = 0, [], ""
        for n, raw in enumerate(self.files.get("events.ini", b"").decode().splitlines(), 1):
            line = re.split(r"[;#]", raw)[0].strip()
            if line.startswith("["):
                section = line.strip("[]").lower()
                continue
            if "=" not in line:
                continue
            key, value = (s.strip() for s in line.split("=", 1))
            why = ""
            if section.startswith("preset.") and self._setting(key) is None:
                why = f"no setting called {key}"
            elif section == "events" or section.startswith("activity."):
                body, _w, when = value.partition("when=") if section == "events" else \
                    ((value, "", "") if key == "play" else ("", "", value if key == "when" else ""))
                if key.lower().startswith("mode.") and self._mode(key[5:]) < 0:
                    why = f"mode must be {self._modes_text()}: {key}"
                for item in when.split("+"):
                    if item.strip().lower().startswith("mode."):
                        for w in item.strip()[5:].split("|"):
                            if self._mode(w.strip().removeprefix("mode.")) < 0:
                                why = why or f"when=: mode must be {self._modes_text()}: {w}"
                for a in re.sub(r"^cycle\(|\)", "", body.strip()).split(","):
                    why = why or self._check_action(a)
            if why:
                self._problems.append((n, why.replace(",", " ")))
            elif section == "events":
                self._rules += 1

    def _file(self, rest: str) -> None:
        op, arg = rest[:1], rest.partition(",")[2]
        if op == "L":
            if rest == "L":
                return self._reply(f"KFL,{len(WAVS)}")
            n = int(rest[1:])
            return self._reply(f"KFL{n},{WAVS[n]}") if n < len(WAVS) else self._error(n, 1)
        if op == "R":
            name, offset = arg.split(",")
            data, off = self.files.get(name), int(offset)
            return self._reply("KFR,0,-1," if data is None else f"KFR,{off},{len(data)},{data[off:off + 96].hex()}")
        if op == "O":
            name, size = arg.split(",")
            if name not in ("events.ini", "sequences.ini"):
                return self._error(0, 3)
            if int(size) > 32768:
                return self._error(0, 5)
            self._upload = (name, int(size), bytearray())
            return self._reply(f"KFO,{size}")
        if op == "W" and self._upload:
            piece = bytes.fromhex(arg)
            if len(piece) > (61 if self.new else 29):
                return self._error(0, 5)
            self._upload[2].extend(piece)
            return self._reply(f"KFW,{len(self._upload[2])}")
        if op == "C" and self._upload:
            (name, size, got), self._upload = self._upload, None
            if len(got) != size or zlib.crc32(bytes(got)) != int(arg, 16):
                return self._error(0, 5)
            self.files[name] = bytes(got)
            return self._reply(f"KFC,{size}")
        if op == "X":
            self._upload = None
            return self._reply("KFX")
        self._error(0, 5 if op in ("W", "C") else 1)
