"""The Wi-Fi link (transport.TcpTransport) against a stand-in TeensyLink module on localhost, and
late replies (protocol.request): a Wi-Fi stall must never give one key another key's answer.
Run: py -m unittest discover tests"""
from __future__ import annotations

import socket
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from client import RobotClient  # noqa: E402
from protocol import ProtocolError  # noqa: E402
from transport import TCP_DEFAULT_HOST, TCP_DEFAULT_PORT, TcpTransport, TransportError  # noqa: E402

KEYS = [("ctrl.a", 10), ("ctrl.b", 20), ("ctrl.c", 30), ("est.d", 40)]


class FakeModule:
    """One raw TCP port, one client at a time (a new one replaces the old), a robot of 4 keys."""

    def __init__(self) -> None:
        self.srv = socket.create_server(("127.0.0.1", 0))
        self.port = self.srv.getsockname()[1]
        self.values = {i: v for i, (_k, v) in enumerate(KEYS)}
        self.delay: dict[str, float] = {}     # frame body -> seconds before its first answer
        self.client: socket.socket | None = None
        self.greeting = b""
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self) -> None:
        while True:
            try:
                sock, _ = self.srv.accept()
            except OSError:
                return
            self.drop()
            self.client = sock
            if self.greeting:
                sock.sendall(self.greeting)
            threading.Thread(target=self._serve, args=(sock,), daemon=True).start()

    def _serve(self, sock: socket.socket) -> None:
        buf = b""
        while True:
            try:
                data = sock.recv(4096)
            except OSError:
                return
            if not data:
                return
            buf += data
            while b">" in buf:
                frame, buf = buf.split(b">", 1)
                body = frame.split(b"<")[-1].decode()
                wait = self.delay.pop(body, 0.0)
                threading.Timer(wait, self._answer, (sock, body)).start() if wait \
                    else self._answer(sock, body)

    def _answer(self, sock: socket.socket, body: str) -> None:
        head, args = body[:2], body[2:].split(",")
        if head == "KP":
            out = "KP,738"
        elif head == "KC":
            out = f"KC,{len(KEYS)}"
        elif head == "KM":
            out = "KM,0"
        elif head == "KN":
            i = int(args[0])
            out = f"KN{i},0,100,{self.values[i]},{KEYS[i][0]},10"
        elif head == "KG":
            out = f"KG{args[0]},{self.values[int(args[0])]}"
        elif head == "KS":
            self.values[int(args[0])] = int(args[1])
            out = f"KS{args[0]},{args[1]}"
        else:
            out = "KE0,1"
        try:
            sock.sendall(f"<{out}>\r\n".encode())
        except OSError:
            pass

    def drop(self) -> None:
        sock, self.client = self.client, None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()

    def close(self) -> None:
        self.srv.close()
        self.drop()


class AddressTests(unittest.TestCase):
    def test_parse(self) -> None:
        for text, host, port in (("", TCP_DEFAULT_HOST, TCP_DEFAULT_PORT),
                                 (" mybot.local ", "mybot.local", TCP_DEFAULT_PORT),
                                 ("192.168.4.1:99", "192.168.4.1", 99)):
            t = TcpTransport.parse(text)
            self.assertEqual((t.host, t.port), (host, port), text)
        for text in ("bot:x", "bot:0", "bot:70000"):
            self.assertRaises(ValueError, TcpTransport.parse, text)


class WifiLinkTests(unittest.TestCase):
    def setUp(self) -> None:
        self.mod = FakeModule()
        self.addCleanup(self.mod.close)
        self.t = TcpTransport("127.0.0.1", self.mod.port)
        self.bot = RobotClient(self.t)
        self.addCleanup(self.bot.close)

    def test_connect_read_and_set(self) -> None:
        self.bot.open()
        self.assertEqual(self.bot.ping(), 738)
        params = self.bot.refresh_params()
        self.assertEqual({k: p.value for k, p in params.items()}, dict(KEYS))
        self.assertEqual(self.bot.set("ctrl.b", 25), 25)
        self.assertEqual(self.mod.values[1], 25)
        self.assertEqual(self.bot.get("ctrl.b"), 25)

    def test_console_text_reaches_the_terminal(self) -> None:
        self.mod.greeting = b"[Setup] SD ok\r\n"
        got: list[str] = []
        self.bot.set_console_handler(got.append)
        self.bot.open()
        self.bot.ping()
        self.assertEqual("".join(got), "[Setup] SD ok\r\n")

    def test_another_client_takes_the_link(self) -> None:
        lost: list[str] = []
        gone = threading.Event()
        self.t.set_on_lost(lambda why: (lost.append(why), gone.set()))
        self.bot.open()
        self.bot.ping()
        with socket.create_connection(("127.0.0.1", self.mod.port)):
            self.assertTrue(gone.wait(3.0))
        self.assertIn("another program", lost[0])
        self.assertFalse(self.bot.is_open)
        self.assertRaises(ProtocolError, self.bot.ping)

    def test_closing_it_ourselves_is_not_a_lost_link(self) -> None:
        lost: list[str] = []
        self.t.set_on_lost(lost.append)
        self.bot.open()
        self.bot.close()
        self.bot.close()
        time.sleep(0.1)
        self.assertEqual(lost, [])

    def test_no_module_there(self) -> None:
        self.mod.close()
        self.assertRaises(TransportError, self.bot.open)


class LateReplyTests(unittest.TestCase):
    def setUp(self) -> None:
        self.mod = FakeModule()
        self.addCleanup(self.mod.close)
        self.t = TcpTransport("127.0.0.1", self.mod.port)
        self.t.reply_timeout = 0.2
        self.bot = RobotClient(self.t)
        self.addCleanup(self.bot.close)
        self.bot.open()

    def ask(self, body: str) -> str:
        return self.bot.proto.request(body, timeout=0.2)

    def test_a_late_reply_does_not_answer_the_next_key(self) -> None:
        self.mod.delay = {"KG0": 0.3, "KG1": 0.15}     # KG0's answer lands while KG1 waits
        self.assertRaises(ProtocolError, self.ask, "KG0")
        self.assertEqual(self.ask("KG1"), "KG1,20")

    def test_a_late_key_reply_does_not_answer_a_ping(self) -> None:
        self.mod.delay = {"KG0": 0.3, "KP": 0.15}
        self.assertRaises(ProtocolError, self.ask, "KG0")
        self.assertEqual(self.ask("KP"), "KP,738")

    def test_a_slow_reply_apart_lets_other_requests_through(self) -> None:
        # <KL> (request_apart) waits for its own tag; a ping meanwhile gets its own answer
        import threading
        self.mod.delay = {"KM": 0.4}
        got: list = []
        th = threading.Thread(target=lambda: got.append(self.bot.proto.request_apart("KM", timeout=1.0)))
        th.start()
        time.sleep(0.05)
        t0 = time.monotonic()
        self.assertEqual(self.ask("KP"), "KP,738")
        self.assertLess(time.monotonic() - t0, 0.2)
        th.join()
        self.assertEqual(got, ["KM,0"])

    def test_a_late_reply_apart_does_not_answer_a_ping(self) -> None:
        self.mod.delay = {"KM": 0.3, "KP": 0.15}
        self.assertRaises(ProtocolError, self.bot.proto.request_apart, "KM", 0.2)
        self.assertEqual(self.ask("KP"), "KP,738")

    def test_an_error_still_answers(self) -> None:
        self.assertEqual(self.ask("KZ"), "KE0,1")

    def test_a_stall_in_the_sweep_keeps_names_and_ids_together(self) -> None:
        self.mod.delay = {"KN1": 0.3}
        real = self.bot.proto.request
        self.bot.proto.request = lambda body, timeout=0.2: real(body, timeout=0.2)
        params = self.bot.refresh_params()
        self.assertEqual({p.id: k for k, p in params.items()}, {i: k for i, (k, _v) in enumerate(KEYS)})


if __name__ == "__main__":
    unittest.main()
