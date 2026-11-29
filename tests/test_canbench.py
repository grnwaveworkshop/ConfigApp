"""CanBench support: the <KJ...> client calls, profile detection, telemetry decoding, JointLink and
the web bridge, all against sim_canbench.SimCanBench (a pretend board that answers like the
firmware). Run: py -m unittest discover tests"""
from __future__ import annotations

import json
import sys
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import profiles  # noqa: E402
from client import RobotClient  # noqa: E402
from joint_link import JointLink  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402
from webbridge import WebBridge  # noqa: E402


def wait_for(cond, timeout=2.0, step=0.02) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()


class CanBenchClientTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimCanBench()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()

    def tearDown(self) -> None:
        self.bot.close()
        profiles.active = profiles.base

    def test_detected_as_canbench(self) -> None:
        self.assertIs(profiles.active, profiles.canbench)
        self.assertIn("joint.j3.max", self.bot.params)
        self.assertEqual(self.bot.params["joint.j3.max"].fw_scale, 10)

    def test_detection_order(self) -> None:
        # T4-IMU is still T4-IMU; anything with joint.* is CanBench even if it has ctrl.* too
        self.assertIs(profiles.detect({"ctrl", "est", "cal"}), profiles.t4imu)
        self.assertIs(profiles.detect({"joint", "ctrl"}), profiles.canbench)
        self.assertIs(profiles.detect({"hero"}), profiles.rx80b)

    def test_joint_table(self) -> None:
        self.assertEqual(self.bot.joints(), (6, 0, 0))
        j2 = self.bot.joint(2)
        self.assertEqual((j2.label, j2.state, j2.vmin, j2.vmax), ("J2 sim", 2, -20.0, 200.0))

    def test_enable_targets_clamp_and_move(self) -> None:
        on, why = self.bot.joint_enable(0x3F)
        self.assertEqual(on, 0x3F)
        self.assertEqual(why, "")
        # J5's endpoints are -80..80: 120 is clamped; None leaves a joint alone
        took = self.bot.joint_targets([10.0, None, None, None, 120.0, None])
        self.assertEqual(took, 0b010001)
        self.assertEqual(self.bot.joint(5).goal, 80.0)
        self.assertTrue(wait_for(lambda: abs(self.bot.joint(1).pos - 10.0) < 0.5, timeout=3.0))
        self.assertEqual(self.bot.joints()[2], 2)          # LIVE: a host is streaming
        self.bot.joint_estop()
        self.assertEqual(self.bot.joints()[1], 0)

    def test_targets_ignored_when_disabled(self) -> None:
        self.assertEqual(self.bot.joint_targets([30.0] * 6), 0)

    def test_enable_one_off_joint_says_why(self) -> None:
        self.bot.set("joint.j4.enabled", 0)
        on, why = self.bot.joint_enable(1 << 3)
        self.assertEqual(on, 0)
        self.assertIn("J4 is off", why)

    def test_zero(self) -> None:
        self.bot.joint_enable(1)
        self.bot.joint_targets([20.0, None, None, None, None, None])
        wait_for(lambda: abs(self.bot.joint(1).pos - 20.0) < 0.5, timeout=3.0)
        z = self.bot.joint_zero(1)
        self.assertAlmostEqual(z, 20.0, delta=0.6)
        self.assertAlmostEqual(self.bot.joint(1).pos, 0.0, delta=0.2)

    def test_telemetry_decodes(self) -> None:
        frames = []
        self.bot.set_telemetry_handler(frames.append)
        self.bot.stream(50, 0xFF)
        self.assertTrue(wait_for(lambda: len(frames) >= 2))
        fr = frames[-1]
        for k in ("p1", "s6", "v3", "t2", "c4", "st1", "f6", "rx1", "err2", "tickHz", "unclaimed"):
            self.assertIn(k, fr.raw)
        self.assertEqual(fr.mode_name, "IDLE")
        self.assertEqual(int(fr.get("st1")), 2)

    def test_fault_note_kept_through_clear(self) -> None:
        self.assertEqual(self.bot.joint(2).note, "")
        self.sim.fault(2, "overtravel: past an endpoint")
        j2 = self.bot.joint(2)
        self.assertEqual((j2.state, j2.note), (4, "overtravel: past an endpoint"))
        self.bot.run_action("clear")
        j2 = self.bot.joint(2)
        self.assertEqual((j2.state, j2.note), (2, "last fault: overtravel: past an endpoint"))

    def test_sweep_runs_between_endpoints_until_stopped(self) -> None:
        # J5's endpoints are -80..80 (sim-bench); brisk, but slow enough for the sim's lagging
        # motor to reach each end before it turns
        self.bot.set("joint.j5.maxVel", 240)
        self.bot.set("joint.j5.maxAcc", 1000)
        self.bot.joint_enable(1 << 4)
        ok, msg = self.bot.run_action("sweep")
        self.assertTrue(ok, msg)
        self.assertEqual(self.bot.joints()[2], 4)                        # mode SWEEP
        self.assertTrue(wait_for(lambda: self.bot.joint(5).pos > 78.0, timeout=3.0))
        self.assertTrue(wait_for(lambda: self.bot.joint(5).pos < -78.0, timeout=3.0))
        ok, msg = self.bot.run_action("stop")
        self.assertTrue(ok)
        self.assertEqual(self.bot.joints()[2], 1)                        # back to ENABLED
        self.bot.run_action("sweep")
        self.bot.joint_targets([None, None, None, None, 10.0, None])     # a host target ends it
        self.assertEqual(self.bot.joints()[2], 2)

    def test_sweep_mask_moves_only_the_chosen_joints(self) -> None:
        self.bot.set("joint.j5.maxVel", 240)
        self.bot.set("joint.j5.maxAcc", 1000)
        self.bot.joint_enable((1 << 4) | (1 << 0))                       # J1 and J5 on
        ok, msg = self.bot.run_action(f"sweep:{1 << 4}")                 # sweep J5 only
        self.assertTrue(ok, msg)
        self.assertIn("mask 16", msg)
        here = self.bot.joint(1).pos
        self.assertTrue(wait_for(lambda: self.bot.joint(5).pos > 78.0, timeout=3.0))
        self.assertAlmostEqual(self.bot.joint(1).pos, here, delta=0.5)   # J1 held
        self.bot.joint_targets([5.0, None, None, None, None, None])      # move J1: J5 sweeps on
        self.assertEqual(self.bot.joints()[2], 4)
        self.assertTrue(wait_for(lambda: self.bot.joint(5).pos < -78.0, timeout=3.0))
        ok, msg = self.bot.run_action(f"sweep:{1 << 2}")                 # J3 has torque off
        self.assertFalse(ok)
        self.assertIn("none of those joints has torque on", msg)

    def test_setid_like_the_firmware(self) -> None:
        ok, msg = self.bot.run_action("setid:2,5")
        self.assertFalse(ok)
        self.assertIn("not a RobStride joint", msg)          # sim joints are protocol 9
        self.bot.set("joint.j2.protocol", 1)
        self.bot.set("joint.j3.protocol", 1)
        self.bot.set("joint.j3.bus", self.bot.get("joint.j2.bus"))
        self.bot.set("joint.j3.canId", 5)
        ok, msg = self.bot.run_action("setid:2,5")
        self.assertFalse(ok)
        self.assertIn("J3 already uses id 5", msg)
        ok, msg = self.bot.run_action("setid:2,20")
        self.assertTrue(ok, msg)
        self.assertEqual(self.bot.get("joint.j2.canId"), 20)

    def test_actions(self) -> None:
        cmds = [c for _g, _l, c in self.bot.actions()]
        self.assertIn("estop", cmds)
        ok, msg = self.bot.run_action("home")
        self.assertFalse(ok)
        self.assertIn("no joint enabled", msg)


class JointLinkAndBridgeTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimCanBench()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()
        self.link = JointLink()
        self.bot.set_telemetry_handler(self.link.on_telemetry)
        self.assertTrue(self.link.attach(self.bot))
        self.bot.stream(50, 0xFF)
        self.bridge = WebBridge(self.link, port=0 or 18765, allow_origins=["https://example.org"])
        self.bridge.start()
        self.base = f"http://127.0.0.1:{self.bridge.port}"

    def tearDown(self) -> None:
        self.bridge.stop()
        self.link.close()
        self.bot.close()
        profiles.active = profiles.base

    def _req(self, path: str, body=None, origin: str | None = None):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.base + path, data=data, method="GET" if body is None else "POST")
        req.add_header("Content-Type", "application/json")
        if origin:
            req.add_header("Origin", origin)
        try:
            with urllib.request.urlopen(req, timeout=3) as r:
                return r.status, json.loads(r.read() or b"{}"), dict(r.headers)
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read() or b"{}"), dict(e.headers)

    def test_snapshot(self) -> None:
        self.assertTrue(wait_for(lambda: self.link.snapshot()["telemetryAge"] is not None))
        s = self.link.snapshot()
        self.assertTrue(s["connected"])
        self.assertEqual(s["count"], 6)
        self.assertEqual([j["n"] for j in s["joints"]], [1, 2, 3, 4, 5, 6])
        self.assertEqual(s["joints"][2]["min"], -165.0)

    def test_coalescing(self) -> None:
        self.link.enable(0x3F)
        sent0 = self.link.targets_sent
        for i in range(200):                      # a fast drag: far more than 25 a second
            self.link.set_targets([i * 0.1, None, None, None, None, None])
        self.assertTrue(wait_for(lambda: abs(self.bot.joint(1).goal - 19.9) < 0.05, timeout=2.0))
        self.assertLess(self.link.targets_sent - sent0, 20)

    def test_keepalive_finishes_a_long_move(self) -> None:
        # 40 deg at 30 deg/s takes over a second, longer than the robot's 0.5 s host timeout:
        # without the keep-alive J1 would hold partway once the targets stop
        self.bot.set("joint.j1.maxVel", 30)
        self.link.enable(1)
        self.link.set_targets([40.0, None, None, None, None, None])
        self.assertTrue(wait_for(lambda: abs(self.bot.joint(1).pos - 40.0) < 0.5, timeout=4.0))
        self.assertGreater(self.link.keepalives_sent, 0)

    def test_enable_drops_the_old_pose(self) -> None:
        self.link.enable(1)
        self.link.set_targets([30.0, None, None, None, None, None])
        self.assertTrue(wait_for(lambda: abs(self.bot.joint(1).goal - 30.0) < 0.05))
        self.link.disable(1)
        self.link.enable(1)           # starts where J1 is: the old 30 deg must not come back
        here = self.bot.joint(1).pos
        time.sleep(0.5)
        self.assertAlmostEqual(self.bot.joint(1).goal, here, delta=1.0)

    def test_keepalive_does_not_undo_home_or_zero(self) -> None:
        # A slider target, then Home: the keep-alive must not drag J1 back to the old target
        self.link.enable(1)
        self.link.set_targets([20.0, None, None, None, None, None])
        self.assertTrue(wait_for(lambda: abs(self.bot.joint(1).goal - 20.0) < 0.05))
        ok, _msg = self.link.action("home")
        self.assertTrue(ok)
        home = self.bot.joint(1).home
        time.sleep(0.6)                                          # three keep-alive periods
        self.assertAlmostEqual(self.bot.joint(1).goal, home, delta=0.05)
        # A slider target, then Zero: the old target (old frame) must not be resent either
        self.link.set_targets([10.0, None, None, None, None, None])
        self.assertTrue(wait_for(lambda: abs(self.bot.joint(1).pos - 10.0) < 0.5, timeout=3.0))
        self.link.zero(1)
        time.sleep(0.6)
        self.assertAlmostEqual(self.bot.joint(1).goal, 0.0, delta=0.5)

    def test_bridge_state_and_targets(self) -> None:
        code, s, _ = self._req("/api/state")
        self.assertEqual(code, 200)
        self.assertEqual(s["count"], 6)
        code, r, _ = self._req("/api/enable", {"mask": 63})
        self.assertEqual(code, 200)
        self.assertTrue(r["ok"])
        code, r, _ = self._req("/api/targets", {"deg": [5, None, None, None, None, None]})
        self.assertEqual(code, 200)
        self.assertTrue(wait_for(lambda: abs(self.bot.joint(1).goal - 5.0) < 0.05))
        code, r, _ = self._req("/api/estop", {})
        self.assertEqual(code, 200)
        self.assertEqual(self.bot.joints()[1], 0)

    def test_bridge_refuses_other_origins(self) -> None:
        self.link.enable(0x3F)
        code, r, _ = self._req("/api/targets", {"deg": [30]}, origin="https://evil.example")
        self.assertEqual(code, 403)
        time.sleep(0.15)
        self.assertNotAlmostEqual(self.bot.joint(1).goal, 30.0, delta=0.5)
        code, _r, hdr = self._req("/api/targets", {"deg": [3]}, origin="https://example.org")
        self.assertEqual(code, 200)
        self.assertEqual(hdr.get("Access-Control-Allow-Origin"), "https://example.org")
        code, _r, _ = self._req("/api/state", origin=f"http://127.0.0.1:{self.bridge.port}")
        self.assertEqual(code, 200)

    def test_bridge_serves_the_test_page(self) -> None:
        with urllib.request.urlopen(self.base + "/test", timeout=3) as r:
            html = r.read().decode()
        self.assertIn("CanBench joints", html)


if __name__ == "__main__":
    unittest.main()
