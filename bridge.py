"""Headless web bridge: a browser page drives a robot's joints (CanBench, RX-80B), no GUI needed.

    py bridge.py --port COM7                       # the robot on COM7; open http://127.0.0.1:8765/
    py bridge.py --port COM7 --page "D:/OneDrive/Projects/RobotArm/tools/render/configurator.html"
    py bridge.py --sim                             # a pretend CanBench (sim_canbench.py), no board
    py bridge.py --sim rx80b                       # a pretend Bob (sim_rx80b.py)
    py bridge.py --list                            # serial ports
    py bridge.py --port COM6 --read-only           # watch only: no targets, enable, zero or actions
    py bridge.py --port COM6 --read-only --save-ini bench.ini   # also keep the board's settings
    py bridge.py --sim canbench --sim-ini bench.ini              # a pretend board with those settings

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


def save_ini(bot: RobotClient, link: JointLink, path: Path, where: str) -> int:
    """The robot's settings as `key = value` (raw, as config.ini has them) plus `sim.jN.pos` (where
    each joint is now, tenths of a degree): reads only. Returns the number of lines written."""
    lines = [f"# {profiles.active.NAME} settings read from {where} by ConfigApp {__version__} bridge.py --save-ini",
             "# key = value as on the SD card; sim.jN.pos = joint angle (0.1 deg) for bridge.py --sim-ini"]
    lines += [f"{k} = {p.value}" for k, p in sorted(bot.params.items(), key=lambda kv: kv[1].id)]
    joints = link.snapshot()["joints"]
    lines += [f"joint.j{j['n']}.name = {j['name']}" for j in joints if j.get("name")]
    lines += [f"sim.j{j['n']}.pos = {round(float(j['pos']) * 10)}" for j in joints]
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")
    return len(lines) - 2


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
    ap.add_argument("--read-only", action="store_true",
                    help="watch only: /api/state, Disable and E-stop work; targets, enable, zero and actions "
                         "are refused")
    ap.add_argument("--sim-ini", type=Path, help="with --sim canbench: take this CanBench config.ini's settings "
                    "(e.g. one written by --save-ini from the real board)")
    ap.add_argument("--save-ini", type=Path, help="write the robot's settings and joint angles to this file "
                    "(key = value, for --sim-ini), then carry on")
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
        if a.sim_ini:
            print(f"{a.sim_ini}: {transport.load_ini(a.sim_ini)} settings")
    else:
        transport = SerialTransport(a.port)
    bot = RobotClient(transport)
    bot.open()
    time.sleep(0.1)
    fw = bot.ping()
    bot.refresh_params()
    # A robot that says what it is isn't asked for joints it doesn't have, nor driven by a version
    # of this app that doesn't know its link format
    why = getattr(profiles.active, "SETTINGS_ONLY", "")
    if why or (bot.who is not None and bot.who.new_kind and not hasattr(profiles.active, "JOINTS")):
        print(why or f"{profiles.active.NAME} has no joints for the web bridge")
        bot.close()
        return 1
    link = JointLink()
    link.fw_text = f"{fw // 10000}.{(fw // 100) % 100}.{fw % 100}"   # /api/state's "fw"
    bot.set_telemetry_handler(link.on_telemetry)
    if not link.attach(bot):
        print("This robot has no joints (<KJ> unanswered): CanBench, or RX-80B 2.10.0 and later")
        bot.close()
        return 1
    auto = getattr(profiles.active, "AUTO_STREAM", (20, 0xFF))
    bot.stream(*auto)
    if a.save_ini:
        print(f"{a.save_ini}: {save_ini(bot, link, a.save_ini, transport.describe())} lines")

    page = a.page or (DEFAULT_PAGE if DEFAULT_PAGE.exists() else None)
    bridge = WebBridge(link, port=a.http, page=page, allow_origins=a.allow_origin, version=__version__,
                       read_only=a.read_only)
    bridge.start()
    if a.read_only:
        print("Read-only: targets, enable, zero and actions are refused; Disable and E-stop work.")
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
