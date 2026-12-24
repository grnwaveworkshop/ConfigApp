"""<K...> protocol layer: request/reply correlation + telemetry routing.

Sits on a Transport, runs a FrameReader on the incoming byte stream, and splits
frames into telemetry (<KT,...>, dispatched to a handler) vs command replies
(returned to the caller of request()). One request is outstanding at a time,
which is plenty for a config app / dashboard.

Anything that isn't a <K...> frame is the robot's console: the text it prints,
and the query replies it echoes there (<QPA1> when WAV A starts). That goes to the
console handler (the Terminal tab), never to request(): a <QPA1> arriving while
a request waits would otherwise be taken as its reply.

Shared across the whole robot family - RX-80B, Orchestron, T4-IMU, CanBench all speak
this same protocol under the same category letter (see profiles/ for what
differs: telemetry field layout and scale table per project).
"""
from __future__ import annotations

import queue
import re
import threading
import time
from collections import deque
from collections.abc import Callable

from framing import FRAME, FrameReader
from transport import Transport, TransportError

# Category letter. Must match kCmdCategory in each project's CommandProtocol.hpp.
# 'K' for "keys" (config keys) - deliberately not a project name, since one
# client drives the whole family.
CATEGORY = "K"

# Frames whose payload starts with this are telemetry, not a command reply.
_TELEMETRY_TAG = CATEGORY + "T"
# Rule-fired notices (Orchestron 2.31.0, after <KV1>): <KV,line>. Also not a reply - the
# reply to <KV1> itself is <KV1>, without the comma.
_NOTICE_TAG = CATEGORY + "V,"
# What the firmware sends after each frame (printf("<...>\r\n"))
_FRAME_EOL = "\r\n"
# A reply about one key, by its id: <KN12,...>, <KG12,...>, <KS12,...>, <KD12,...>
_KEY_REPLY = re.compile(CATEGORY + r"[NGSD]\d+")


class ProtocolError(Exception):
    """A <KE##,code> error reply, or a malformed/missing reply."""


class NotSent(ProtocolError):
    """request(wanted=...): it wasn't wanted any more when its turn came, so it never went out."""


def is_protocol_frame(frame: str) -> bool:
    """A <K...> reply, telemetry or notice: the category letter, then a capital (KP, KT, KE).
    "<K...>" in a help text and the other sets' frames (QPA1) are not."""
    return len(frame) >= 2 and frame[0] == CATEGORY and frame[1].isupper()


def split_frame(frame: str) -> tuple[str, list[str]]:
    """'KG44,880' -> ('KG44', ['880']); 'KP,20401' -> ('KP', ['20401'])."""
    parts = frame.split(",")
    return parts[0], parts[1:]


class Protocol:
    def __init__(self, transport: Transport) -> None:
        self.t = transport
        self._reader = FrameReader()
        self._lock = threading.Lock()
        self._resp: "queue.Queue[str]" = queue.Queue()
        # request_apart(): its reply, by tag, goes to its own queue; and a tag once asked apart
        # never answers request(), not even late
        self._apart: dict[str, "queue.Queue[str]"] = {}
        self._apart_tags: set[str] = set()
        self._tele_boxes: "deque[queue.Queue[str]]" = deque()   # request_telemetry() calls, oldest first
        # The longest frame the robot reads, None = not known. RobotClient sets it: a longer one is
        # ignored without a reply, so it isn't sent at all
        self.frame_max: int | None = None
        self._on_telemetry: Callable[[str], None] | None = None
        self._on_notice: Callable[[str], None] | None = None
        self._on_console: Callable[[str], None] | None = None
        # The line break after a <K...> frame isn't console text: what's left of it to drop
        # (it can arrive in the next read)
        self._eol_left = ""
        transport.set_on_bytes(self._on_bytes)

    def set_telemetry_handler(self, cb: Callable[[str], None] | None) -> None:
        self._on_telemetry = cb

    def set_notice_handler(self, cb: Callable[[str], None] | None) -> None:
        self._on_notice = cb

    def set_console_handler(self, cb: Callable[[str], None] | None) -> None:
        """cb(text) for the robot's console output, in chunks as it arrives (not whole
        lines); runs on the transport's reader thread."""
        self._on_console = cb

    def _on_bytes(self, data: bytes) -> None:
        for kind, payload in self._reader.feed(data):
            if kind != FRAME:
                text = self._drop_frame_eol(payload)
                if text and self._on_console:
                    self._on_console(text)
                continue
            frame = payload
            if not is_protocol_frame(frame):      # a query reply's echo, or <...> in a help text
                self._eol_left = ""
                if self._on_console:
                    self._on_console(f"<{frame}>")
                continue
            self._eol_left = _FRAME_EOL
            if frame.startswith(_TELEMETRY_TAG):
                try:
                    box = self._tele_boxes.popleft()
                except IndexError:
                    box = None
                if box is not None:
                    box.put(frame)
                elif self._on_telemetry:
                    self._on_telemetry(frame)
            elif frame.startswith(_NOTICE_TAG):
                if self._on_notice:
                    self._on_notice(frame)
            else:
                box = self._apart.get(split_frame(frame)[0])
                (box if box is not None else self._resp).put(frame)

    def _drop_frame_eol(self, text: str) -> str:
        """The text after a <K...> frame, without the frame's own line break."""
        while self._eol_left and text and text[0] in self._eol_left:
            self._eol_left = self._eol_left[self._eol_left.index(text[0]) + 1:]
            text = text[1:]
        if text:
            self._eol_left = ""
        return text

    def send(self, body: str) -> None:
        """Fire-and-forget a command (e.g. <KR20> stream-rate)."""
        self._write(body)

    def _write(self, body: str) -> None:
        if self.frame_max is not None and len(body) > self.frame_max:
            raise ProtocolError(f"too long for this robot: {len(body)} characters, it reads {self.frame_max}")
        try:
            self.t.write(f"<{body}>".encode("ascii"))
        except TransportError as e:
            raise ProtocolError(str(e)) from e

    def request_telemetry(self, timeout: float = 1.5) -> str:
        """<KT> and the next telemetry frame, which then doesn't go to the telemetry handler. Several
        threads may ask at once: the first frame is the first one's, and so on."""
        timeout = max(timeout, self.t.reply_timeout)
        if not self.t.is_open:
            raise ProtocolError("link is down")
        box: "queue.Queue[str]" = queue.Queue()
        try:
            with self._lock:             # the write only: other requests go out meanwhile
                self._tele_boxes.append(box)
                self._write(_TELEMETRY_TAG)
            return box.get(timeout=timeout)
        except queue.Empty as e:
            raise ProtocolError(f"no reply to <{_TELEMETRY_TAG}>") from e
        finally:
            try:
                self._tele_boxes.remove(box)
            except ValueError:
                pass                     # it got its frame

    def request(self, body: str, timeout: float = 1.5, wanted: Callable[[], bool] | None = None) -> str:
        """Send <body> and return its reply: the next non-telemetry frame that isn't about
        another key. A reply that comes after its request gave up (a Wi-Fi stall) would
        otherwise answer the next request, and one key's id would get another key's name.

        timeout is raised to the transport's reply_timeout. wanted() is asked just before the
        bytes go out, after any wait for other requests: False = NotSent is raised instead."""
        timeout = max(timeout, self.t.reply_timeout)
        asked = split_frame(body)[0]
        about_key = _KEY_REPLY.fullmatch(asked) is not None
        # Fail fast on a known-dead link: without this every queued request
        # still waits out the full timeout, which is what makes the UI feel
        # hung after the cable is pulled.
        if not self.t.is_open:
            raise ProtocolError("link is down")
        with self._lock:
            if wanted is not None and not wanted():
                raise NotSent("not sent, Stop or IDLE came first")
            while not self._resp.empty():  # drop stale replies
                self._resp.get_nowait()
            self._write(body)
            deadline = time.monotonic() + timeout
            while True:
                try:
                    frame = self._resp.get(timeout=max(0.0, deadline - time.monotonic()))
                except queue.Empty as e:
                    raise ProtocolError(f"no reply to <{body}>") from e
                tag = split_frame(frame)[0]
                if tag != asked and (_KEY_REPLY.fullmatch(tag) or tag in self._apart_tags):
                    continue             # the late answer to an earlier request
                if about_key and tag != asked and not tag.startswith(CATEGORY + "E"):
                    continue             # likewise, of another kind (<KP>, <KC>)
                return frame

    def request_apart(self, body: str, timeout: float) -> str:
        """Send <body> and wait for its reply without holding up other requests meanwhile. For a
        slow command: CanBench answers <KL> only once its joints have let go (up to 14 s), and an
        E-STOP sent during that wait must go out at once, not after it.

        The reply is the next frame tagged like the request (<KL> -> <KL,...>), so only for a
        command every firmware answers with its own tag: an error frame (<KE...>) is not taken
        as its reply, and the request then times out. timeout is raised to the transport's
        reply_timeout."""
        timeout = max(timeout, self.t.reply_timeout)
        tag = split_frame(body)[0]
        if not self.t.is_open:
            raise ProtocolError("link is down")
        box: "queue.Queue[str]" = queue.Queue()
        with self._lock:                 # the write only: no other request's bytes in between
            if tag in self._apart:
                raise ProtocolError(f"<{tag}> is already waiting for its reply")
            self._apart_tags.add(tag)
            self._apart[tag] = box
            try:
                self._write(body)
            except ProtocolError:
                del self._apart[tag]
                raise
        try:
            return box.get(timeout=timeout)
        except queue.Empty as e:
            raise ProtocolError(f"no reply to <{body}>") from e
        finally:
            self._apart.pop(tag, None)
