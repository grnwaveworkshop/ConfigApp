"""Web bridge: lets a browser page drive a connected robot's joints (CanBench, RX-80B 2.10.0+).

A small HTTP server on 127.0.0.1 (never the network) that
  - serves a page at /: the robot-lamp configurator (--page), or the built-in web/bridge.html
    test page with a slider per joint when no page is given,
  - answers a JSON API that the page calls:
        GET  /api/state                      -> JointLink.snapshot() (+ "bridge" info)
        POST /api/targets {"deg": [a,...,f]}  -> goals in joint degrees, null = leave that joint
        POST /api/enable  {"mask": 63}        -> {"ok", "msg"}; no mask = every joint
        POST /api/disable {"mask": 63}        -> no mask = every joint
        POST /api/estop                       -> {"ok", "msg", "holding"}: msg = what the robot says;
                                                holding = torque is still on (CanBench 0.9.2+: the first
                                                press holds, one a second or more later lowers)
        POST /api/zero    {"joint": 2}
        POST /api/action  {"command": "home"}
        GET  /api/config                     -> {"robot", "fw", "settings": [{key, value, min, max, raw, scale}],
                                                "limits": {"tables", "blocked", "status"} or null}   (0.26.0)
        GET  /api/card?name=sequences.ini    -> {"ok", "name", "text"}; 404 if the card has no such file (0.26.0)
        POST /api/card    {"name": "sequences.ini", "text": "..."} -> {"ok", "bytes"}: write it to the card
                                                (the robot keeps the old one as .bak; refused while a joint has
                                                torque on, and by a read-only bridge)  (0.26.0)
/api/state also says which robot (the profile's NAME) and its firmware ("robot", "fw"; 0.26.0).
Serving the page from here keeps page and API on one origin, so no browser rule (mixed content,
CORS, private-network access) is in the way.

Other origins: refused (403) unless listed with --allow-origin. A web page you happen to have
open can otherwise send a "simple" POST to localhost without asking; the Origin check stops that.

Read-only (`read_only=True`, bridge.py --read-only): watch a robot without being able to move it.
/api/state works; /api/disable and /api/estop work (they only stop the joints or let them go); targets, enable,
zero and actions are refused with 403. /api/state's "bridge" block says readOnly, and counts the
targets and keep-alives sent so far (targetsSent, keepalivesSent) at targetHz.

Used by `py app.py --bridge` (inside the GUI, sharing its connection) and `py bridge.py`
(headless, or --sim for a pretend robot).
"""
from __future__ import annotations

import json
import threading
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from urllib.parse import parse_qs, urlsplit

import profiles
from joint_link import JointLink
from protocol import ProtocolError

DEFAULT_PORT = 8765
BUILTIN_PAGE = Path(__file__).resolve().parent / "web" / "bridge.html"
_READ_ONLY_POSTS = ("/api/disable", "/api/estop")   # all a read-only bridge accepts: stop, let go
CARD_READ = ("sequences.ini", "jointlimits.ini")     # files a page may read from the card
CARD_WRITE = ("sequences.ini",)                       # ... and write (jointlimits.ini stays with the Limits tab)
CARD_MAX = 160 * 1024                                 # the board takes 128 KB of sequences.ini; JSON adds escapes


class WebBridge:
    def __init__(self, link: JointLink, port: int = DEFAULT_PORT, page: Path | None = None,
                 allow_origins: list[str] | None = None, version: str = "", read_only: bool = False) -> None:
        self.link = link
        self.port = port
        self.page = page
        self.version = version
        self.read_only = read_only
        self.allow = {o.rstrip("/") for o in (allow_origins or [])}
        self.allow |= {f"http://127.0.0.1:{port}", f"http://localhost:{port}"}
        self.requests = 0
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.port}/"

    def start(self) -> None:
        bridge = self

        class Handler(_Handler):
            pass
        Handler.bridge = bridge
        self._server = ThreadingHTTPServer(("127.0.0.1", self.port), Handler)
        self._server.daemon_threads = True
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True, name="webbridge")
        self._thread.start()

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None


class _Handler(BaseHTTPRequestHandler):
    bridge: WebBridge
    server_version = "CanBenchBridge/1"

    def log_message(self, fmt: str, *args) -> None:   # quiet: the GUI owns the console
        pass

    # -- helpers --------------------------------------------------------------- #
    def _origin_ok(self) -> bool:
        origin = self.headers.get("Origin")
        return origin is None or origin.rstrip("/") in self.bridge.allow

    def _cors(self) -> None:
        origin = self.headers.get("Origin")
        if origin and origin.rstrip("/") in self.bridge.allow:
            self.send_header("Access-Control-Allow-Origin", origin)
            self.send_header("Vary", "Origin")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Access-Control-Allow-Private-Network", "true")

    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self._cors()
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code: int, obj) -> None:
        self._send(code, json.dumps(obj).encode(), "application/json")

    def _body(self, limit: int = 4096) -> dict:
        n = int(self.headers.get("Content-Length") or 0)
        if n <= 0 or n > limit:
            return {}
        try:
            data = json.loads(self.rfile.read(n).decode() or "{}")
        except (ValueError, UnicodeDecodeError):
            return {}
        return data if isinstance(data, dict) else {}

    # -- verbs ----------------------------------------------------------------- #
    def do_OPTIONS(self) -> None:  # noqa: N802
        if not self._origin_ok():
            return self._send(HTTPStatus.FORBIDDEN, b"origin not allowed", "text/plain")
        self.send_response(HTTPStatus.NO_CONTENT)
        self._cors()
        self.end_headers()

    def do_GET(self) -> None:  # noqa: N802
        self.bridge.requests += 1
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            page = self.bridge.page if self.bridge.page else BUILTIN_PAGE
            try:
                return self._send(HTTPStatus.OK, page.read_bytes(), "text/html; charset=utf-8")
            except OSError as e:
                return self._send(HTTPStatus.NOT_FOUND, f"page not found: {e}".encode(), "text/plain")
        if path == "/test":
            return self._send(HTTPStatus.OK, BUILTIN_PAGE.read_bytes(), "text/html; charset=utf-8")
        if path.startswith("/api/") and not self._origin_ok():
            return self._json(HTTPStatus.FORBIDDEN, {"error": "origin not allowed"})
        link = self.bridge.link
        if path == "/api/state":
            snap = link.snapshot()
            snap["robot"] = profiles.active.NAME if link.attached else ""
            snap["fw"] = link.fw_text
            snap["bridge"] = {"version": self.bridge.version, "port": self.bridge.port,
                              "readOnly": self.bridge.read_only, "targetHz": link.target_hz,
                              "targetsSent": link.targets_sent, "keepalivesSent": link.keepalives_sent}
            return self._json(HTTPStatus.OK, snap)
        if path == "/api/config":
            limits = None
            if link.attached and getattr(profiles.active, "JOINT_LIMITS", False):
                try:
                    st = link.limits_status()
                    if st is not None:
                        limits = {"tables": st[0], "blocked": st[1], "status": st[2]}
                except ProtocolError:
                    limits = None
            return self._json(HTTPStatus.OK, {"robot": profiles.active.NAME if link.attached else "",
                                              "fw": link.fw_text, "settings": link.settings(), "limits": limits})
        if path == "/api/card":
            name = parse_qs(urlsplit(self.path).query).get("name", [""])[0]
            if name not in CARD_READ:
                return self._json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": f"only {', '.join(CARD_READ)}"})
            try:
                data = link.read_card(name)
            except ProtocolError as e:
                return self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"ok": False, "error": str(e)})
            if data is None:
                return self._json(HTTPStatus.NOT_FOUND, {"ok": False, "error": f"no {name} on the card"})
            return self._json(HTTPStatus.OK, {"ok": True, "name": name, "text": data.decode("utf-8", "replace")})
        self._send(HTTPStatus.NOT_FOUND, b"not found", "text/plain")

    def do_POST(self) -> None:  # noqa: N802
        self.bridge.requests += 1
        path = self.path.split("?", 1)[0]
        body = self._body(CARD_MAX if path == "/api/card" else 4096)   # read it first, even to refuse: a reply
        #                                                                before the body can reset the connection
        if not self._origin_ok():
            return self._json(HTTPStatus.FORBIDDEN, {"ok": False, "error": "origin not allowed"})
        link = self.bridge.link
        if self.bridge.read_only and path not in _READ_ONLY_POSTS:
            return self._json(HTTPStatus.FORBIDDEN, {"ok": False, "error": "read-only bridge (--read-only): "
                                                     "only Disable and E-stop"})
        try:
            if path == "/api/targets":
                deg = body.get("deg")
                if not isinstance(deg, list) or len(deg) > 12:
                    return self._json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "deg must be a list"})
                vals: list[float | None] = []
                for d in deg:
                    vals.append(float(d) if isinstance(d, (int, float)) and d == d else None)
                link.set_targets(vals)
                return self._json(HTTPStatus.OK, {"ok": True})
            if path == "/api/enable":            # no mask: every joint (JointLink keeps the robot's bits)
                msg = link.enable(int(body["mask"]) if "mask" in body else None)
                return self._json(HTTPStatus.OK, {"ok": True, "msg": msg})
            if path == "/api/disable":
                link.disable(int(body["mask"]) if "mask" in body else None)
                return self._json(HTTPStatus.OK, {"ok": True})
            if path == "/api/estop":
                said = link.estop()
                return self._json(HTTPStatus.OK, {"ok": True, "msg": said, "holding": link.enabled_mask != 0})
            if path == "/api/zero":
                z = link.zero(int(body.get("joint", 0)))
                return self._json(HTTPStatus.OK, {"ok": True, "zero": z})
            if path == "/api/card":
                name, text = body.get("name"), body.get("text")
                if name not in CARD_WRITE or not isinstance(text, str):
                    return self._json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": f"name must be one of "
                                                               f"{', '.join(CARD_WRITE)}, with its text"})
                data = text.encode("utf-8")
                if len(data) > 128 * 1024:
                    return self._json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": f"{name} is {len(data) // 1024} KB; "
                                                               "the board takes 128 KB"})
                link.write_card(name, data)
                return self._json(HTTPStatus.OK, {"ok": True, "bytes": len(data)})
            if path == "/api/action":
                cmd = str(body.get("command", "")).strip()
                if not cmd or any(c in cmd for c in "<>,"):
                    return self._json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "bad command"})
                ok, msg = link.action(cmd)
                return self._json(HTTPStatus.OK, {"ok": ok, "msg": msg})
        except ProtocolError as e:
            return self._json(HTTPStatus.SERVICE_UNAVAILABLE, {"ok": False, "error": str(e)})
        except (TypeError, ValueError) as e:
            return self._json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": str(e)})
        self._json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "not found"})
