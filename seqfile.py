"""An Orchestron's sequences.ini as text that keeps its bytes, and what the firmware would make of it
(droid-libs Sequencer 1.3, Orchestron-unified src/motion/JointNames.cpp). No UI, no I/O.

    [sequence.look]
    curve = pchip                     2.50.0+: linear, ease, catmull, pchip or natural
    s0 = 0 headYaw 20 800             start ms, joint, angle, ms to get there
    r1 = 900 topRing -40 500          relative: by, not to
    s2 = 0 audioA 1001                a WAV on player A / B
    s3 = 1500 seq nod 2x 50%          another sequence from here
    s4 = 3000 take REC_003            2.50.0+: a recording
    end = home                        or hold

SeqFile holds the file: text for an editor (LF), data() for the card or the disk. Unedited, data() is
the file as it came, byte for byte; an edit keeps its line ends and its encoding.

check() says what the firmware would refuse or read as something else, sequence by sequence. It warns
only: the robot has the last word (its console says why a sequence didn't load).
takeproc.py is the other half: CanBench's jN sequences, made from takes.
"""
from __future__ import annotations

import re
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field

CURVES = ("linear", "ease", "catmull", "pchip", "natural")
JOINTS = ("headPitch", "headRoll", "headYaw", "topRing", "midRing", "lowerRing", "lifter", "visor")   # numbers 8 to 15
SERVOS = tuple(f"s{n}" for n in range(1, 9))                                                            # 0 to 7
MAX_STEPS, MAX_CLIPS, MAX_DEPTH = 4096, 16, 4
NAME_LEN, JOINT_LEN, LINE_LEN = 31, 15, 255
FW_NAMES = 25000             # curve =, take, and joints by name
NOBODY_HAS = frozenset({"", "lifter"})     # "": j1 to j6. Left out by every 2.50.0 droid

_HEADER = re.compile(r"\s*\[([^\]]*)\]?")
_STEP = re.compile(r"([sr])\d+(?=[= \t])")
_NUMBER = re.compile(r"[+-]?(\d+\.?\d*|\.\d+)")


def _plain(name: str) -> str:
    return name.replace("_", "").lower()


_JOINT_BY_NAME = {_plain(n): n for n in JOINTS}


def joint_of(word: str, own: dict[str, str] | None = None, version: int = FW_NAMES) -> str | None:
    """The joint a step's name means: 's1' for s1, servo0, 0 and the servo's own name (own: {'s1':
    'jaw'}); 'headYaw' for head_yaw. '' for j1 to j6 (another droid's: left out), None if unknown."""
    if m := re.fullmatch(r"(?:servo)?([0-7])", word, re.IGNORECASE):
        return f"s{int(m.group(1)) + 1}"
    if re.fullmatch(r"s[1-8]", word, re.IGNORECASE):
        return word.lower()
    if version < FW_NAMES:
        return None
    for servo, name in (own or {}).items():
        if name and name.lower() == word.lower():
            return servo
    if _plain(word) in _JOINT_BY_NAME:
        return _JOINT_BY_NAME[_plain(word)]
    return "" if re.fullmatch(r"j[1-6]", word, re.IGNORECASE) else None


class SeqFile:
    def __init__(self, data: bytes = b"") -> None:
        self._data = data
        try:
            text, self.encoding = data.decode("utf-8"), "utf-8"
        except UnicodeDecodeError:
            text, self.encoding = data.decode("latin-1"), "latin-1"       # any byte, and back
        self.eol = "\r\n" if text.count("\r\n") * 2 > text.count("\n") or not data else "\n"
        self._first = self.text = text.replace("\r\n", "\n")

    @property
    def edited(self) -> bool:
        return self.text != self._first

    def data(self) -> bytes:
        if not self.edited:
            return self._data
        text = self.text.replace("\r\n", "\n").replace("\n", self.eol)
        try:
            return text.encode(self.encoding)
        except UnicodeEncodeError:
            return text.encode("utf-8")


@dataclass
class Clip:
    start: int
    name: str
    speed: float = 1.0
    line: int = 0


@dataclass
class Sequence:
    name: str
    line: int = 0
    steps: int = 0                      # its own: joints, sounds, takes
    left_out: int = 0                   # of those: moves of joints that aren't on the droid
    end_ms: int = 0                     # when the last of its own steps ends (takes: when they start)
    joints: list[str] = field(default_factory=list)
    takes: list[str] = field(default_factory=list)
    clips: list[Clip] = field(default_factory=list)
    sounds: int = 0
    curve: str = ""
    end: str = "hold"

    def describe(self) -> str:
        n = self.steps + len(self.clips)
        parts = [f"{n} step{'' if n == 1 else 's'}"]
        if self.end_ms:
            parts.append(f"{self.end_ms / 1000:.1f} s")
        if self.joints:
            parts.append(", ".join(self.joints))
        if self.sounds:
            parts.append(f"{self.sounds} sound{'' if self.sounds == 1 else 's'}")
        if self.clips:
            parts.append("plays " + ", ".join(dict.fromkeys(c.name for c in self.clips)))
        if self.takes:
            parts.append("take " + ", ".join(self.takes))
        if self.curve:
            parts.append(f"{self.curve} curve")
        return "   ".join(parts) + ("   then home" if self.end == "home" else "")


def _name_in(header: str) -> str | None:
    """'[sequence.wave]' -> 'wave'; None for another section. Capitals count, as in the firmware."""
    m = _HEADER.match(header)
    name = m.group(1).strip() if m else ""
    return name[9:] if name.startswith("sequence.") else None


class _Check:
    def __init__(self, own, takes, version, absent) -> None:
        self.own, self.takes, self.version = own, takes, version
        self.absent = NOBODY_HAS | set(absent) if version >= FW_NAMES else frozenset()
        self.problems: list[tuple[int, str]] = []
        self.found: dict[str, Sequence] = {}

    def say(self, line: int, text: str) -> None:
        self.problems.append((line, text))

    def step(self, seq: Sequence, n: int, text: str, relative: bool) -> None:
        _label, eq, rest = text.partition("=")
        words = re.split(r"[;#]", rest)[0].split()
        if not eq or len(words) < 3 or not words[0][0].isdigit():
            return self.say(n, "a step is  sN = start joint target [duration]")
        start = int(re.match(r"\d+", words[0]).group())
        if not words[0].isdigit():
            self.say(n, f"start '{words[0]}' is read as {start} ms")
        what, target, more = words[1], words[2], words[3:]
        kind = what.lower()
        if kind == "seq":
            return self.clip(seq, n, start, target, more, relative)
        if kind == "take":
            return self.take(seq, n, target, more, relative, start)
        if kind in ("audioa", "audiob", "!wava", "!wavb"):
            if not target.isdigit():
                self.say(n, f"{what} needs a WAV number, not '{target}'")
            seq.sounds += 1
            seq.steps += 1
            seq.end_ms = max(seq.end_ms, start)
            return None
        joint = joint_of(what, self.own, self.version)
        if joint is None:
            if self.version < FW_NAMES and joint_of(what, self.own) is not None:
                self.say(n, f"joint names need Orchestron 2.50.0: {what} (use s1 to s8)")
            elif what.lower() not in (j.lower() for j in seq.joints):        # once for each name
                self.say(n, f"no joint called {what}, so the robot refuses this sequence" if self.own is not None else
                         f"{what} works only if a servo on the robot has that name")
        if not _NUMBER.fullmatch(target.removesuffix("°")):
            self.say(n, f"'{target}' isn't an angle")
        if more and not more[0].isdigit():
            self.say(n, f"duration '{more[0]}' isn't a number of ms")
        ms = int(more[0]) if more and more[0].isdigit() else 0
        seq.steps += 1
        seq.left_out += joint in self.absent
        seq.end_ms = max(seq.end_ms, start + ms)
        if (joint or what) not in seq.joints and joint != "":
            seq.joints.append(joint or what)

    def clip(self, seq: Sequence, n: int, start: int, name: str, more: list[str], relative: bool) -> None:
        clip = Clip(start, name, 1.0, n)
        if relative:
            self.say(n, "write a sequence in a sequence as sN = start seq NAME")
        for word in more[:2]:
            value = _NUMBER.fullmatch(word[:-1])
            unit = word[-1].lower() if value else ""
            v = float(word[:-1]) if value else 0.0
            if unit == "x" and 0 < v <= 10:
                clip.speed = v
            elif not (unit == "%" and -400 <= v <= 400):
                self.say(n, f"after seq {name}: a speed up to 10x or a size up to 400%, not '{word}'")
        seq.clips.append(clip)

    def take(self, seq: Sequence, n: int, name: str, more: list[str], relative: bool, start: int) -> None:
        if self.version < FW_NAMES:
            self.say(n, "a take in a sequence needs Orchestron 2.50.0")
        elif relative or more:
            self.say(n, "write a take as  sN = start take NAME, nothing after it")
        elif len(name) > JOINT_LEN:
            self.say(n, f"a take's name is at most {JOINT_LEN} characters: {name}")
        elif self.takes is not None and not self._has_take(name):
            self.say(n, f"no take called {name} on the card")
        seq.takes.append(name)
        seq.steps += 1
        seq.end_ms = max(seq.end_ms, start)

    def _has_take(self, name: str) -> bool:
        want = f"REC_{int(name):03d}" if name.isdigit() else name
        return want.lower() in (t.lower() for t in self.takes)

    def setting(self, seq: Sequence, n: int, text: str) -> None:
        key, _eq, value = text.partition("=")
        key, value = key.strip(), re.split(r"[ ;]", value.strip(), maxsplit=1)[0].lower()
        if key == "end":
            if value not in ("hold", "home"):
                self.say(n, f"end is hold or home, not '{value}'")
            else:
                seq.end = value
        elif key == "curve":
            if value not in CURVES:
                self.say(n, f"curve is {', '.join(CURVES[:-1])} or {CURVES[-1]}, not '{value}'")
            elif self.version < FW_NAMES:
                self.say(n, "curve = needs Orchestron 2.50.0: this one plays it step by step")
            else:
                seq.curve = value

    def clips(self, seq: Sequence, path: tuple[str, ...]) -> int:
        """Its steps with those of the sequences in it, as the robot counts them (without the left out ones);
        says what is wrong with those once."""
        total = seq.steps - seq.left_out
        if len(seq.clips) > MAX_CLIPS and len(path) == 1:
            self.say(seq.line, f"at most {MAX_CLIPS} seq steps in one sequence")
        for c in seq.clips:
            child = self.found.get(c.name)
            why = f"no [sequence.{c.name}] in this file" if child is None else \
                f"{c.name} plays {path[0]} again: an endless loop" if c.name in path else \
                f"sequences in sequences go at most {MAX_DEPTH} deep" if len(path) > MAX_DEPTH else ""
            if not why and c.speed != 1.0 and self._plays_take(child, path):
                why = f"{c.name} plays a take, which can only go at 1x"
            if why:
                if len(path) == 1:
                    self.say(c.line, why)
                continue
            total += self.clips(child, (*path, c.name))
        return total

    def _any(self, seq: Sequence, path: tuple[str, ...], has: Callable[[Sequence], bool]) -> bool:
        """has() for it or for a sequence in it."""
        return has(seq) or any(self._any(self.found[c.name], (*path, c.name), has)
                               for c in seq.clips if c.name in self.found and c.name not in path
                               and len(path) <= MAX_DEPTH)

    def _plays_take(self, seq: Sequence, path: tuple[str, ...]) -> bool:
        return self._any(seq, path, lambda s: bool(s.takes))

    def whole(self, seq: Sequence) -> None:
        """What only shows with the sequences in it."""
        if not seq.steps and not seq.clips:
            return self.say(seq.line, f"[sequence.{seq.name}] has no steps")
        total = self.clips(seq, (seq.name,))
        if total > MAX_STEPS:
            self.say(seq.line, f"[sequence.{seq.name}] has more than {MAX_STEPS} steps")
        if not total and self._any(seq, (seq.name,), lambda s: s.left_out > 0):
            self.say(seq.line, f"[sequence.{seq.name}] only moves joints that aren't on this droid, so the robot refuses it")
        return None


def check(text: str, own: dict[str, str] | None = None, takes: Iterable[str] | None = None,
          version: int = FW_NAMES, absent: Iterable[str] = ()) -> tuple[list[Sequence], list[tuple[int, str]]]:
    """(the sequences, [(line, problem)]) of a sequences.ini. own: the servos' own names, {'s1': 'jaw'}
    (None = no robot to ask); takes: the names on the card (None = not known, then any passes); version: the robot's firmware;
    absent: joints this droid hasn't got ('s4', 'visor'): it leaves their moves out."""
    c = _Check(own, None if takes is None else list(takes), version, absent)
    seqs: list[Sequence] = []
    seq: Sequence | None = None
    for n, raw in enumerate(text.replace("\r\n", "\n").split("\n"), 1):
        line = raw.strip(" \t\r")
        if not line or line[0] in ";#":
            continue
        if len(raw) > LINE_LEN:
            c.say(n, f"longer than {LINE_LEN} characters: the robot skips this line")
            continue
        if line.startswith("["):
            name = _name_in(line)
            seq = None
            if name is None:
                continue
            if name in c.found:
                c.say(n, f"[sequence.{name}] is there already (line {c.found[name].line}): only the first plays")
                seq = Sequence(name, n)           # read, not counted
                continue
            if not 1 <= len(name) <= NAME_LEN:
                c.say(n, f"a sequence's name is 1-{NAME_LEN} characters")
            seq = c.found[name] = Sequence(name, n)
            seqs.append(seq)
        elif seq is not None and (m := _STEP.match(line)):
            c.step(seq, n, line, m.group(1) == "r")
        elif seq is not None and "=" in line:
            c.setting(seq, n, line)
    for seq in seqs:
        c.whole(seq)
    return seqs, sorted(set(c.problems))


# --------------------------------------------------------------------------- #
# Small edits for the editor's buttons; everything else in the text stays as it is
# --------------------------------------------------------------------------- #
def _section(lines: list[str], name: str) -> tuple[int, int] | None:
    """[start, end) of [sequence.name]: its header, then up to its last line that isn't blank or a
    comment (the ones after it belong to the next sequence)."""
    start = next((i for i, l in enumerate(lines) if l.lstrip().startswith("[") and _name_in(l) == name), None)
    if start is None:
        return None
    end = start + 1
    for i in range(start + 1, len(lines)):
        line = lines[i].strip()
        if line.startswith("["):
            break
        if line and line[0] not in ";#":
            end = i + 1
    return start, end


def add_line(text: str, name: str, make: Callable[[int], str]) -> str:
    """make(N) at the end of [sequence.name], a new section if there is none; N: the next step number."""
    lines = text.split("\n")
    at = _section(lines, name)
    if at is None:
        while lines and not lines[-1].strip():
            lines.pop()
        lines += [""] * bool(lines) + [f"[sequence.{name}]", make(0), ""]
        return "\n".join(lines)
    start, end = at
    used = [int(m.group(1)) for l in lines[start:end] if (m := re.match(r"\s*[sr](\d+)\s*=", l))]
    lines.insert(end, make(max(used, default=-1) + 1))
    return "\n".join(lines)


def set_key(text: str, name: str, key: str, value: str) -> str:
    """key = value in [sequence.name] (curve, end), right under its header if it isn't there yet;
    value "" takes the line out."""
    lines = text.split("\n")
    at = _section(lines, name)
    if at is None:
        return text
    start, end = at
    for i in range(start + 1, end):
        m = re.match(rf"(\s*{key}\s*=\s*)([^\s;]*)(.*)$", lines[i])
        if m:
            lines[i:i + 1] = [m.group(1) + value + m.group(3)] if value else []
            return "\n".join(lines)
    if value:
        lines.insert(start + 1, f"{key} = {value}")
    return "\n".join(lines)
