"""Headless web bridge: a browser page drives a robot's joints (CanBench, RX-80B), no GUI needed.

    py bridge.py --port COM7                       # the robot on COM7; open http://127.0.0.1:8765/
    py bridge.py --port COM7 --page "D:/OneDrive/Projects/RobotArm/tools/render/configurator.html"
    py bridge.py --sim                             # a pretend CanBench (sim_canbench.py), no board
    py bridge.py --sim rx80b                       # a pretend Bob (sim_rx80b.py)
    py bridge.py --list                            # serial ports

With the GUI running instead, use `py app.py --bridge`: the bridge then shares the app's
connection, and the Joints tab and the browser drive the same robot.
See webbridge.py for the API and the origin rule.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import profiles
from client import RobotClient
from joint_link import JointLink
from transport import SerialTransport
from version import __version__
from webbridge import DEFAULT_PORT, WebBridge

DEFAULT_PAGE = Path(r"D:\OneDrive\Projects\RobotArm\tools\render\configurator.html")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Web bridge (browser -> robot joints)")
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--port", help="serial port of the robot, e.g. COM7")
    src.add_argument("--sim", nargs="?", const="canbench", choices=["canbench", "rx80b"],
                     help="a pretend robot: CanBench (six joints, the default) or rx80b (Bob, ten)")
    src.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--http", type=int, default=DEFAULT_PORT, help=f"local web port (default {DEFAULT_PORT})")
    ap.add_argument("--page", type=Path, help="page to serve at / (default: the lamp configurator if it "
                    "exists, else the built-in test page; /test is always the test page)")
    ap.add_argument("--allow-origin", action="append", default=[],
                    help="also accept API calls from this web origin (e.g. https://claude.ai)")
    a = ap.parse_args(argv)

    if a.list:
        for dev, desc in SerialTransport.list_ports():
            print(f"{dev:8} {desc}")
        return 0
    if not a.port and not a.sim:
        ap.error("give --port COMx, or --sim")

    if a.sim == "rx80b":
        from sim_rx80b import SimRx80b
        transport = SimRx80b()
    elif a.sim:
        from sim_canbench import SimCanBench
        transport = SimCanBench()
    else:
        transport = SerialTransport(a.port)
    bot = RobotClient(transport)
    bot.open()
    time.sleep(0.1)
    fw = bot.ping()
    bot.refresh_params()
    link = JointLink()
    bot.set_telemetry_handler(link.on_telemetry)
    if not link.attach(bot):
        print("This robot has no joints (<KJ> unanswered): CanBench, or RX-80B 2.10.0 and later")
        bot.close()
        return 1
    auto = getattr(profiles.active, "AUTO_STREAM", (20, 0xFF))
    bot.stream(*auto)

    page = a.page or (DEFAULT_PAGE if DEFAULT_PAGE.exists() else None)
    bridge = WebBridge(link, port=a.http, page=page, allow_origins=a.allow_origin, version=__version__)
    bridge.start()
    print(f"{profiles.active.NAME} fw {fw // 10000}.{(fw // 100) % 100}.{fw % 100} on {transport.describe()}, "
          f"{link.snapshot()['count']} joints")
    print(f"Open {bridge.url}  (page: {page or 'built-in test page'}; test page: {bridge.url}test)")
    print("Ctrl+C stops the bridge and disables the joints.")
    try:
        while True:
            time.sleep(1.0)
            if not bot.is_open:
                print("link lost")
                return 1
    except KeyboardInterrupt:
        pass
    finally:
        try:
            link.disable()
            bot.stream(0)
        except Exception:  # noqa: BLE001
            pass
        bridge.stop()
        link.close()
        bot.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
