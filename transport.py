"""Transport abstraction: USB serial, BLE and Wi-Fi (TCP) behind one interface.

All carry the same <K...> command protocol, so the rest of the app is
transport-agnostic. BLE targets HM-10 class modules (e.g. "DSD TECH") wired to
a robot UART as a transparent bridge - currently BallBot/T4-IMU. Wi-Fi targets a
TeensyLink module on the robot's USB port, which serves its USB serial as raw TCP.

A transport delivers received bytes via the callback set with set_on_bytes();
the callback runs on a background thread.
"""
from __future__ import annotations

import socket
import sys
import threading
from abc import ABC, abstractmethod
from collections.abc import Callable


class TransportError(Exception):
    """The link died underneath us (cable unplugged, BLE dropped, port revoked)."""


class Transport(ABC):
    # The shortest wait for a reply (protocol.request). A link that can stall asks for more.
    reply_timeout = 1.5

    def __init__(self) -> None:
        self._on_bytes: Callable[[bytes], None] | None = None
        self._on_lost: Callable[[str], None] | None = None
        self._on_open: Callable[[], None] | None = None
        self._failed = False          # set once the link is known-dead

    def set_on_bytes(self, cb: Callable[[bytes], None]) -> None:
        self._on_bytes = cb

    def set_on_open(self, cb: Callable[[], None] | None) -> None:
        """Called when open() has opened the link, before the first byte is read. The Terminal
        tab's "opened" line goes in here, so it lands ahead of what the robot kept for us,
        and not at all when the open fails."""
        self._on_open = cb

    def _opened(self) -> None:
        if self._on_open:
            try:
                self._on_open()
            except Exception:  # noqa: BLE001 - a log line must never stop the connect
                pass

    def set_on_lost(self, cb: Callable[[str], None] | None) -> None:
        """Called once, from a background thread, when the link dies on its own.

        Without this the app cannot tell "idle" from "unplugged": pyserial's
        is_open stays True after the device vanishes, and a dead reader thread
        is silent.
        """
        self._on_lost = cb

    def _emit(self, data: bytes) -> None:
        if self._on_bytes and data:
            self._on_bytes(data)

    def _fail(self, reason: str) -> None:
        """Mark the link dead and notify once (idempotent)."""
        if self._failed:
            return
        self._failed = True
        if self._on_lost:
            try:
                self._on_lost(reason)
            except Exception:  # noqa: BLE001 - never let a callback mask the failure
                pass

    @abstractmethod
    def open(self) -> None: ...
    @abstractmethod
    def close(self) -> None: ...
    @abstractmethod
    def write(self, data: bytes) -> None: ...

    @property
    @abstractmethod
    def is_open(self) -> bool: ...

    @abstractmethod
    def describe(self) -> str: ...


# --------------------------------------------------------------------------- #
# USB serial (pyserial).
# --------------------------------------------------------------------------- #
def _open_keeping_input(port: str, baud: int):
    """serial.Serial(port, baud) without the receive-buffer clear pyserial does on open.

    A Teensy keeps what it printed while no program had its port open (its first few
    chunks, up to 2 KB each) and hands it over the moment the port opens, just before
    pyserial's PurgeComm. Measured on BallBot after <KA,reboot> (2026-10-12): 0 bytes with
    the clear; the boot banner and the start of setup (660 bytes) without it. Windows only:
    elsewhere pyserial's open flushes too, and the boot text is lost there.
    """
    import serial  # pyserial

    if sys.platform != "win32":
        return serial.Serial(port, baud, timeout=0.05)
    from serial import serialwin32

    purge = serialwin32.win32.PurgeComm
    serialwin32.win32.PurgeComm = lambda *_a: True   # ports open one at a time (the io worker)
    try:
        return serial.Serial(port, baud, timeout=0.05)
    finally:
        serialwin32.win32.PurgeComm = purge


class SerialTransport(Transport):
    def __init__(self, port: str, baud: int = 115200) -> None:
        super().__init__()
        self.port = port
        self.baud = baud
        self._ser = None
        self._thread: threading.Thread | None = None
        self._running = False

    def open(self) -> None:
        self._failed = False
        self._ser = _open_keeping_input(self.port, self.baud)
        self._opened()
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def _read_loop(self) -> None:
        ser = self._ser
        while self._running and ser is not None:
            try:
                n = ser.in_waiting
                data = ser.read(n if n else 1)
            except Exception as e:  # noqa: BLE001 - any serial error here means the port is gone
                # Only a failure if we did not ask it to stop; close() sets
                # _running False first, and the resulting read error is expected.
                if self._running:
                    self._fail(f"serial read failed: {e}")
                break
            if data:
                self._emit(data)

    def write(self, data: bytes) -> None:
        if self._failed:
            raise TransportError("serial link is down")
        if self._ser is None:
            raise TransportError("serial port not open")
        try:
            self._ser.write(data)
        except Exception as e:  # noqa: BLE001 - unplug surfaces here as PermissionError/OSError
            self._fail(f"serial write failed: {e}")
            raise TransportError(f"serial write failed: {e}") from e

    def close(self) -> None:
        """Idempotent and never raises - teardown must work on a dead port too."""
        self._running = False
        if self._thread is not None:
            # Never join ourselves: close() can be reached from the reader thread
            # via a failure path, and joining the current thread raises.
            if self._thread is not threading.current_thread():
                self._thread.join(timeout=1.0)
            self._thread = None
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:  # noqa: BLE001 - closing a vanished port can throw
                pass
            finally:
                self._ser = None

    @property
    def is_open(self) -> bool:
        # pyserial's is_open only means "opened and not closed" - it stays True
        # after the device is unplugged - so the failure flag is what matters.
        return (not self._failed) and self._ser is not None and self._ser.is_open

    def describe(self) -> str:
        return f"USB {self.port} @ {self.baud}"

    @staticmethod
    def list_ports() -> list[tuple[str, str]]:
        from serial.tools import list_ports

        return [(p.device, p.description) for p in list_ports.comports()]


# --------------------------------------------------------------------------- #
# Wi-Fi: a TeensyLink module on the robot's USB port serves the robot's USB serial, raw,
# on TCP port 2323. It takes one client at a time, and a new one replaces the old.
# --------------------------------------------------------------------------- #
TCP_DEFAULT_HOST = "teensylink.local"
TCP_DEFAULT_PORT = 2323


class TcpTransport(Transport):
    reply_timeout = 4.0      # replies take 10-30 ms, but Wi-Fi can stall for a second or more

    def __init__(self, host: str = TCP_DEFAULT_HOST, port: int = TCP_DEFAULT_PORT) -> None:
        super().__init__()
        self.host = host
        self.port = port
        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._running = False

    @classmethod
    def parse(cls, text: str) -> "TcpTransport":
        """"mybot.local", "192.168.1.50" or "host:port"; empty is the default module."""
        host, _, port = text.strip().partition(":")
        if port and not (port.isdigit() and 0 < int(port) < 65536):
            raise ValueError(f"{text}: the port must be a number, e.g. {TCP_DEFAULT_HOST}:{TCP_DEFAULT_PORT}")
        return cls(host or TCP_DEFAULT_HOST, int(port) if port else TCP_DEFAULT_PORT)

    def open(self) -> None:
        self._failed = False
        try:
            # IPv4 only: asked for any address, Windows waits 3-7 s for an IPv6 one of a .local name
            addr = socket.getaddrinfo(self.host, self.port, socket.AF_INET, socket.SOCK_STREAM)[0][4]
        except OSError as e:
            raise TransportError(f"{self.host} not found on this network (module powered? "
                                 "same Wi-Fi? try its IP address)") from e
        try:
            sock = socket.create_connection(addr, timeout=5.0)
        except OSError as e:
            raise TransportError(f"{self.host}:{self.port} does not answer: {e}") from e
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        # A module that lost power never closes the connection: ask after 5 s of silence, and
        # give up after 3 unanswered tries, 2 s apart
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        for name, value in (("TCP_KEEPIDLE", 5), ("TCP_KEEPINTVL", 2), ("TCP_KEEPCNT", 3)):
            if hasattr(socket, name):
                try:
                    sock.setsockopt(socket.IPPROTO_TCP, getattr(socket, name), value)
                except OSError:
                    pass
        self._sock = sock
        self._opened()
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, args=(sock,), daemon=True)
        self._thread.start()

    def _read_loop(self, sock: socket.socket) -> None:
        while self._running:
            try:
                data = sock.recv(4096)
            except TimeoutError:         # nothing to read for 5 s: normal on a quiet robot
                continue
            except OSError as e:
                if self._running:
                    self._fail(f"Wi-Fi link lost: {e}")
                return
            if not data:
                if self._running:
                    self._fail("the module closed the link (another program connected, or it restarted)")
                return
            self._emit(data)

    def write(self, data: bytes) -> None:
        if self._failed:
            raise TransportError("Wi-Fi link is down")
        if self._sock is None:
            raise TransportError("Wi-Fi not connected")
        try:
            self._sock.sendall(data)
        except OSError as e:
            self._fail(f"Wi-Fi write failed: {e}")
            raise TransportError(f"Wi-Fi write failed: {e}") from e

    def close(self) -> None:
        """Idempotent and never raises."""
        self._running = False
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)      # wakes the reader
            except OSError:
                pass
            sock.close()
        if self._thread is not None:
            if self._thread is not threading.current_thread():
                self._thread.join(timeout=1.0)
            self._thread = None

    @property
    def is_open(self) -> bool:
        return (not self._failed) and self._sock is not None

    def describe(self) -> str:
        return f"Wi-Fi {self.host}" + (f":{self.port}" if self.port != TCP_DEFAULT_PORT else "")


# --------------------------------------------------------------------------- #
# BLE (HM-10 / "DSD TECH"). Runs a private asyncio loop on its own thread and
# bridges it to the sync Transport API, so callers never see asyncio.
#
# Restored in v0.2.0 from the retired BallBot-only client (git history of the
# BallBot repo, commit daf6f83: T4-IMU/tools/ballbot_gui/transport.py), where it
# was hardware-verified over BLE incl. while the robot was actively balancing.
# --------------------------------------------------------------------------- #
HM10_CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"
HM10_DEFAULT_NAME = "DSD TECH"


class BleTransport(Transport):
    @staticmethod
    def scan(timeout: float = 8.0) -> list[tuple[str, str]]:
        """Synchronous BLE scan -> [(address, name), ...]. Safe from a worker thread."""
        import asyncio

        from bleak import BleakScanner

        async def _scan() -> list[tuple[str, str]]:
            devices = await BleakScanner.discover(timeout=timeout)
            return [(d.address, d.name or "") for d in devices]

        return asyncio.run(_scan())

    def __init__(self, name: str = HM10_DEFAULT_NAME, address: str = "") -> None:
        super().__init__()
        self.name = name
        self.address = address
        self._loop = None
        self._thread: threading.Thread | None = None
        self._client = None
        self._char = None
        self._ready = threading.Event()
        self._err: Exception | None = None

    def open(self) -> None:
        import asyncio

        self._failed = False
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()
        if not self._ready.wait(timeout=20.0):
            raise TimeoutError("BLE connect timed out")
        if self._err:
            raise self._err

    def _run_loop(self) -> None:
        import asyncio

        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._connect())
            self._loop.run_forever()
        except BaseException as e:  # noqa: BLE001 - asyncio.CancelledError is a BaseException
            # Must always set _ready here, or open()'s wait() blocks the full 20 s
            # timeout instead of surfacing the real error immediately.
            self._err = e
            self._ready.set()

    async def _connect(self) -> None:
        from bleak import BleakClient, BleakScanner

        if self.address:
            dev = await BleakScanner.find_device_by_address(self.address, timeout=15.0)
        else:
            dev = await BleakScanner.find_device_by_filter(
                lambda d, ad: (d.name or "").strip().lower() == self.name.lower(),
                timeout=15.0,
            )
        if dev is None:
            raise RuntimeError("BLE device not found (powered? in range?)")

        def on_disconnect(_c) -> None:
            self._fail("BLE link dropped")

        self._client = BleakClient(dev, disconnected_callback=on_disconnect)
        await self._client.connect()
        self._char = HM10_CHAR

        def on_notify(_h, data: bytearray) -> None:
            self._emit(bytes(data))

        self._opened()
        await self._client.start_notify(self._char, on_notify)
        self._ready.set()

    def write(self, data: bytes) -> None:
        import asyncio

        if self._failed:
            raise TransportError("BLE link is down")
        if self._loop is None or self._client is None:
            raise TransportError("BLE not connected")

        async def _w() -> None:
            for i in range(0, len(data), 20):  # HM-10 MTU
                await self._client.write_gatt_char(self._char, data[i:i + 20], response=False)

        fut = asyncio.run_coroutine_threadsafe(_w(), self._loop)

        def _check(f) -> None:
            exc = f.exception()
            if exc is not None:
                self._fail(f"BLE write failed: {exc}")

        fut.add_done_callback(_check)

    def close(self) -> None:
        import asyncio

        if self._loop is None:
            return

        async def _close() -> None:
            try:
                if self._client is not None:
                    await self._client.disconnect()
            except Exception:
                pass

        try:
            fut = asyncio.run_coroutine_threadsafe(_close(), self._loop)
            fut.result(timeout=5.0)
        except Exception:
            pass
        self._loop.call_soon_threadsafe(self._loop.stop)
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._client = None

    @property
    def is_open(self) -> bool:
        return ((not self._failed) and self._client is not None
                and getattr(self._client, "is_connected", False))

    def describe(self) -> str:
        return f"BLE {self.address or self.name}"
