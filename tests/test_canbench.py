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
from protocol import ProtocolError  # noqa: E402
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

    def _estop_again(self) -> str:
        """A separate press: 0.3 s or more after the last one (CanBench 0.9.3)."""
        self.sim._estop_t -= 0.5
        return self.bot.joint_estop()

    def test_estop_holds_then_lowers(self) -> None:
        # CanBench 0.9.2: torque off drops the arm, so the first press holds
        self.bot.joint_enable(0x3F)
        self.bot.joint_targets([None, 90.0, None, None, None, None])
        self.assertTrue(wait_for(lambda: self.bot.joint(2).pos > 20.0, timeout=3.0))     # moving
        self.assertIn("holding", self.bot.joint_estop())
        self.assertEqual(self.bot.joints()[1:], (0x3F, 8))
        self.assertIn("E-STOP: holding", self.bot.joint(2).note)
        time.sleep(0.6)
        here = self.bot.joint(2).pos
        self.assertLess(here, 80.0)                       # it stopped on the way
        # nothing new moves it
        self.assertEqual(self.bot.joint_targets([None, 90.0, None, None, None, None]), 0)
        for cmd in ("home", "park", "sweep", "auto:on"):
            ok, msg = self.bot.run_action(cmd)
            self.assertFalse(ok, cmd)
            self.assertIn("E-STOP is on", msg, cmd)
        time.sleep(0.3)
        self.assertAlmostEqual(self.bot.joint(2).pos, here, delta=0.3)
        # hammering the button is one press: each within 0.3 s of the one before (CanBench 0.9.3)
        self.sim._estop_t = time.monotonic()
        for _ in range(5):
            self.assertIn("already holding", self.bot.joint_estop())
        self.assertEqual(self.bot.joints()[1], 0x3F)
        # a separate press lowers: over 1 s whatever park.releaseMs is, not off at once
        self.bot.set("park.releaseMs", 5000)
        self.assertIn("lowering", self._estop_again())
        t0 = time.monotonic()
        self.assertEqual(self.bot.joints()[1], 0x3F)
        self.assertIn("releasing", self.bot.joint(2).note)
        self.assertTrue(wait_for(lambda: "waiting until still" in self.bot.joint(2).note or self.bot.joints()[1] == 0,
                                 timeout=3.0))
        self.assertLess(time.monotonic() - t0, 2.0)        # the 1 s ramp, not park.releaseMs' 5 s
        self.assertTrue(wait_for(lambda: self.bot.joints()[1] == 0, timeout=5.0))
        # all off: enable is a fresh start
        self.assertEqual(self.bot.joint_enable(0x3F), (0x3F, ""))
        self.assertEqual(self.bot.joints()[2], 1)

    def test_estop_clear_lets_them_move(self) -> None:
        self.bot.joint_enable(0b11)
        self.bot.joint_estop()
        on, why = self.bot.joint_enable(0b100)            # one that is off stays off
        self.assertEqual(on, 0b11)
        self.assertIn("E-STOP is on", why)
        ok, msg = self.bot.run_action("clear")
        self.assertTrue(ok)
        self.assertIn("E-STOP off", msg)
        self.assertEqual(self.bot.joints()[1:], (0b11, 1))     # torque never went off
        self.assertEqual(self.bot.joint_targets([10.0] + [None] * 5), 1)

    def test_estop_with_everything_off(self) -> None:
        self.assertIn("no joint has torque on", self.bot.joint_estop())
        self.assertEqual(self.bot.joint_enable(1), (1, ""))    # nothing latched

    def test_reload_lets_go_softly_first(self) -> None:
        self.bot.set("park.releaseMs", 400)
        self.bot.joint_enable(0x3F)
        t0 = time.monotonic()
        self.bot.reload()                                 # answers once every joint has let go
        self.assertGreater(time.monotonic() - t0, 0.35)
        self.assertEqual(self.bot.joints()[1], 0)
        t0 = time.monotonic()
        self.bot.reload()                                 # nothing on: at once
        self.assertLess(time.monotonic() - t0, 0.3)

    def test_estop_is_not_held_up_by_a_reload(self) -> None:
        # Reload waits up to 14 s for the joints to let go; an E-STOP pressed meanwhile goes out at once
        import threading
        self.bot.set("park.releaseMs", 1500)
        self.bot.joint_enable(0x3F)
        done = threading.Event()
        threading.Thread(target=lambda: (self.bot.reload(), done.set()), daemon=True).start()
        self.assertTrue(wait_for(lambda: self.sim._reload))
        t0 = time.monotonic()
        said = self.bot.joint_estop()
        self.assertLess(time.monotonic() - t0, 0.3)
        self.assertFalse(done.is_set())                   # the reload is still waiting
        self.assertIn("releasing", said)                  # as the board says it: they carry on letting go
        self.assertEqual(self.sim.sent[-2:], ["KL", "KJX"])
        self.assertTrue(done.wait(4.0))                   # and the reload still gets its answer
        self.assertEqual(self.bot.joints()[1], 0)

    def test_reload_cancelled_by_an_enable(self) -> None:
        self.bot.joint_enable(1)
        with self.sim._lock:
            self.sim._handle("KL")
            self.assertTrue(self.sim._reload)
            self.sim._enable(1)                           # taken back while it lets go
        got = []
        real, self.sim._reply = self.sim._reply, got.append
        self.assertTrue(wait_for(lambda: not self.sim._reload))
        self.sim._reply = real
        self.assertTrue(any(g.startswith("KL,0,") for g in got), got)
        self.assertEqual(self.bot.joints()[1], 1)

    def test_motor_settings_locked_while_on(self) -> None:
        self.bot.joint_enable(1 << 1)
        for key in ("enabled", "protocol", "model", "bus", "canId"):
            p = self.bot.params[f"joint.j2.{key}"]
            was = self.bot.get(p.key)
            with self.assertRaisesRegex(ProtocolError, "J2 has torque on"):
                self.bot.set(p.key, p.vmin if was != p.vmin else p.vmax)
            self.assertEqual(self.bot.set(p.key, was), was)        # the same value is no change
        self.assertEqual(self.bot.set("joint.j2.maxVel", 50), 50)  # other settings stay live
        self.assertEqual(self.bot.set("joint.j3.canId", 9), 9)     # and so does a joint that is off
        self.assertEqual(self.bot.joints()[1], 1 << 1)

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

    def test_joint_names_are_text_keys(self) -> None:
        # CanBench 0.5.0: joint.jN.name through BallBot's <KX> text keys, read back in one <KJN>
        self.assertEqual(self.bot.joint_names(), [""] * 6)
        texts = self.bot.texts()
        self.assertEqual([t.key for t in texts], [f"joint.j{j}.name" for j in range(1, 7)])
        self.assertEqual(texts[1].group, "joint")
        self.assertEqual(self.bot.set_text(1, "shoulder"), (True, "shoulder", ""))
        self.assertEqual(self.bot.set_text(2, "elbow")[1], "elbow")
        self.assertEqual(self.bot.joint_names(), ["", "shoulder", "elbow", "", "", ""])
        for bad, why in (("wrist pitch", "no spaces"), ("SHOULDER", "another joint"), ("x" * 16, "15")):
            with self.assertRaises(ProtocolError) as e:
                self.bot.set_text(3, bad)
            self.assertIn(why, str(e.exception))
        self.assertEqual(self.bot.set_text(1, "")[1], "")      # empty = no name
        self.assertEqual(self.bot.joint_names()[1], "")

    def test_set_home_here_works_with_torque_off(self) -> None:
        self.sim.hand_move(2, 42.04)               # the arm put in its resting pose by hand
        self.sim.hand_move(5, 95.0)                # outside J5's endpoints (-80..80): skipped
        ok, msg = self.bot.run_action("sethome")
        self.assertTrue(ok)
        self.assertIn("J2 home 42.0", msg)
        self.assertIn("J5 at 95.0 is outside its endpoints", msg)
        self.assertEqual(self.bot.get("joint.j2.home"), 420)
        self.assertEqual(self.bot.joint(2).home, 42.0)

    def test_park_goes_home_then_releases(self) -> None:
        self.bot.set("park.releaseMs", 200)
        self.bot.set("park.speed", 90)
        self.bot.set("joint.j1.home", 300)          # 30 deg
        self.bot.joint_enable(0b11)
        ok, msg = self.bot.run_action("park:1")
        self.assertTrue(ok, msg)
        self.assertEqual(self.bot.joints()[2], 5)           # mode PARK
        self.assertIn("parking", self.bot.joint(1).note)
        # the host can't grab a parking joint; J2 isn't parking and takes its target
        self.assertEqual(self.bot.joint_targets([0.0, 5.0, None, None, None, None]), 0b10)
        self.assertTrue(wait_for(lambda: self.bot.joint(1).note.startswith("releasing"), timeout=3.0))
        self.assertAlmostEqual(self.bot.joint(1).pos, 30.0, delta=0.5)
        self.assertTrue(wait_for(lambda: self.bot.joints()[1] == 0b10, timeout=3.0))   # J1 off, J2 still on
        self.assertEqual(self.bot.joint(1).state, 2)

    def test_disable_releases_softly_and_enable_takes_it_back(self) -> None:
        self.bot.set("park.releaseMs", 1000)
        self.bot.joint_enable(1)
        self.assertEqual(self.bot.joint_disable(1), 1)        # still on: releasing
        self.assertEqual(self.bot.joint(1).note, "releasing: stiffness fading")
        on, _why = self.bot.joint_enable(1)                   # taken back, holding
        self.assertEqual(on, 1)
        self.assertEqual(self.bot.joint(1).note, "")
        self.bot.joint_disable(1)
        self.assertTrue(wait_for(lambda: self.bot.joints()[1] == 0, timeout=3.0))
        self.bot.set("park.releaseMs", 0)                     # 0: off at once, as before 0.5.0
        self.bot.joint_enable(1)
        self.assertEqual(self.bot.joint_disable(1), 0)

    # -- coupled limits (0.6.0): jointlimits.ini over <KF>, enforced every step ------------ #
    LIMITS = ("[limit.1]\nlead = 2\nfollower = 3\n"
              "-20 -160 40\n20 -160 75\n40 -160 120\n200 -160 120\n")

    def _band_hi(self, s: float) -> float:
        import envelope
        return envelope.parse(self.LIMITS).tables[0].band(s)[1]

    def test_limits_upload_and_read_back(self) -> None:
        self.assertEqual(self.bot.joint_limits(), (0, 0, "none"))
        self.bot.write_file("jointlimits.ini", self.LIMITS.encode())
        self.assertEqual(self.bot.joint_limits(), (1, 0, "ok"))
        self.assertEqual(self.bot.read_file("jointlimits.ini").decode(), self.LIMITS)
        self.assertIn("joint.j2.min", self.bot.read_file("config.ini").decode())
        with self.assertRaises(ProtocolError):
            self.bot.write_file("config.ini", b"x = 1\n")      # config.ini is written by <KW> only

    def test_shoulder_pushes_the_elbow_in(self) -> None:
        self.bot.set("safety.hostTimeoutMs", 0)               # one target per move, no keep-alive here
        self.bot.write_file("jointlimits.ini", self.LIMITS.encode())
        self.bot.joint_enable(0b110)
        self.bot.joint_targets([None, 100.0, None, None, None, None])
        self.assertTrue(wait_for(lambda: abs(self.bot.joint(2).pos - 100) < 0.5, timeout=4.0))
        self.bot.joint_targets([None, None, 110.0, None, None, None])
        self.assertTrue(wait_for(lambda: abs(self.bot.joint(3).pos - 110) < 0.5, timeout=4.0))
        # only the shoulder is moved, to 0: the elbow folds to the edge for it
        worst = 0.0
        self.bot.joint_targets([None, 0.0, None, None, None, None])
        end = time.time() + 4.0
        while time.time() < end and abs(self.sim.j[2].sp) > 0.05:
            worst = max(worst, self.sim.j[3].sp - self._band_hi(self.sim.j[2].sp))
            time.sleep(0.01)
        self.assertAlmostEqual(self.sim.j[2].sp, 0.0, delta=0.1)
        self.assertLess(worst, 1.0)                           # never out of the band (one step's motion)
        self.assertTrue(wait_for(lambda: abs(self.sim.j[3].sp - 57.5) < 0.2, timeout=2.0))
        # the elbow opened again is held at the edge
        self.bot.joint_targets([None, None, 120.0, None, None, None])
        time.sleep(0.4)
        self.assertAlmostEqual(self.sim.j[3].sp, 57.5, delta=0.2)
        self.assertEqual(self.bot.joint(3).note, "held by limit.1")

    def test_bad_limits_block_every_joint(self) -> None:
        self.bot.write_file("jointlimits.ini", b"[limit.1]\nlead = 2\nfollower = 3\n0 -30 40\n10 50 40\n")
        n, blocked, status = self.bot.joint_limits()
        self.assertEqual((n, blocked), (0, 0x3F))
        self.assertEqual(status, "line 5: follower min is above max")
        on, why = self.bot.joint_enable(1)
        self.assertEqual(on, 0)
        self.assertIn("jointlimits.ini has an error", why)
        self.bot.write_file("jointlimits.ini", b"")           # an empty file: no limits, nothing blocked
        self.assertEqual(self.bot.joint_limits(), (0, 0, "none"))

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
        self.assertTrue(r["holding"])                     # CanBench 0.9.2: torque stays on
        self.assertIn("holding", r["msg"])
        self.assertEqual(self.bot.joints()[1], 63)
        # targets sent meanwhile are dropped: Clear must not move the arm to them
        here = self.bot.joint(1).goal
        self._req("/api/targets", {"deg": [60, None, None, None, None, None]})
        time.sleep(0.3)
        self._req("/api/action", {"command": "clear"})
        time.sleep(0.5)
        self.assertAlmostEqual(self.bot.joint(1).goal, here, delta=0.1)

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

    def test_state_has_the_limiter_and_counters(self) -> None:
        # the configurator's pre-flight reads each joint's speed and acceleration limit from here
        self.bot.set("joint.j2.maxVel", 45)
        code, s, _ = self._req("/api/state")
        self.assertEqual(code, 200)
        self.assertEqual(s["joints"][0]["maxVel"], 180.0)     # the sim-bench preset
        self.assertEqual(s["joints"][0]["maxAcc"], 720.0)
        self.assertEqual(s["joints"][1]["maxVel"], 45.0)      # as last set
        b = s["bridge"]
        self.assertFalse(b["readOnly"])
        self.assertEqual(b["targetHz"], 25)
        self.link.enable(1)
        self._req("/api/targets", {"deg": [4, None, None, None, None, None]})
        self.assertTrue(wait_for(lambda: self._req("/api/state")[1]["bridge"]["targetsSent"] > b["targetsSent"]))

    def test_names_reach_the_bridge_state(self) -> None:
        self.bot.set_text(1, "shoulder")
        self.link.refresh_table()
        code, s, _ = self._req("/api/state")
        self.assertEqual(code, 200)
        self.assertEqual([j["name"] for j in s["joints"]][:3], ["", "shoulder", ""])
        self.assertEqual(s["joints"][1]["label"], "J2 sim")       # the label is unchanged

    def test_bridge_state_says_which_robot(self) -> None:
        self.link.fw_text = "0.7.4"
        code, s, _ = self._req("/api/state")
        self.assertEqual(code, 200)
        self.assertEqual(s["robot"], "CanBench")
        self.assertEqual(s["fw"], "0.7.4")

    def test_bridge_config_lists_every_setting(self) -> None:
        code, c, _ = self._req("/api/config")
        self.assertEqual(code, 200)
        self.assertEqual(c["robot"], "CanBench")
        keys = {s["key"]: s for s in c["settings"]}
        self.assertEqual(len(keys), len(self.bot.params))
        v = keys["joint.j1.maxVel"]
        self.assertAlmostEqual(v["value"], v["raw"] / v["scale"])
        self.assertLessEqual(v["min"], v["value"])
        self.assertLessEqual(v["value"], v["max"])
        self.assertIn("status", c["limits"])          # CanBench has coupled limits (none loaded here)
        code, _c, _ = self._req("/api/config", origin="https://evil.example")
        self.assertEqual(code, 403)

    def test_bridge_card_round_trip(self) -> None:
        text = "[sequence.ms_test]\nloop = 0\nstep = j1:100,1000\n" + "# pad\n" * 2000   # > 4 KB: a big body
        code, r, _ = self._req("/api/card", {"name": "sequences.ini", "text": text})
        self.assertEqual(code, 200, r)
        self.assertEqual(r["bytes"], len(text.encode()))
        code, r, _ = self._req("/api/card?name=sequences.ini")
        self.assertEqual(code, 200)
        self.assertEqual(r["text"], text)
        code, r, _ = self._req("/api/card?name=config.ini")             # only the files a page needs
        self.assertEqual(code, 400)
        code, r, _ = self._req("/api/card", {"name": "jointlimits.ini", "text": "x"})
        self.assertEqual(code, 400)
        self.link.enable(1)                                              # the board refuses files with torque on
        code, r, _ = self._req("/api/card", {"name": "sequences.ini", "text": "[sequence.a]\n"})
        self.assertEqual(code, 503)
        self.assertFalse(r["ok"])

    def test_read_only_bridge_moves_nothing(self) -> None:
        self.link.enable(1)
        here = self.bot.joint(1).goal
        self.bridge.read_only = True
        for path, body in (("/api/targets", {"deg": [25]}), ("/api/enable", {"mask": 63}),
                           ("/api/zero", {"joint": 1}), ("/api/action", {"command": "home"}),
                           ("/api/card", {"name": "sequences.ini", "text": "[sequence.a]\n"})):
            code, r, _ = self._req(path, body)
            self.assertEqual(code, 403, path)
            self.assertFalse(r["ok"])
        time.sleep(0.15)
        self.assertAlmostEqual(self.bot.joint(1).goal, here, delta=0.05)
        code, s, _ = self._req("/api/state")
        self.assertEqual(code, 200)
        self.assertTrue(s["bridge"]["readOnly"])
        code, r, _ = self._req("/api/disable", {"mask": 63})     # torque off still works
        self.assertEqual(code, 200)
        # after the soft release (park.releaseMs, 1.5 s by default)
        self.assertTrue(wait_for(lambda: self.bot.joints()[1] == 0, timeout=5.0))
        code, r, _ = self._req("/api/estop", {})
        self.assertEqual(code, 200)
        self.assertFalse(r["holding"])                    # nothing had torque on


class SimIniTest(unittest.TestCase):
    """bridge.py --save-ini on one board, --sim-ini on the sim: the sim then has that board's joints."""

    def test_save_then_load(self) -> None:
        import tempfile

        import bridge
        real = SimCanBench()                     # stands in for the real board
        real._set_key("joint.j3.enabled", 0)
        real._set_key("joint.j1.min", -1200)
        real._set_key("joint.j1.max", 1200)
        real._set_key("joint.j1.maxVel", 701)
        real.j[2].pos = real.j[2].sp = real.j[2].goal = -132.2
        bot = RobotClient(real)
        bot.open()
        try:
            bot.refresh_params()
            link = JointLink()
            self.assertTrue(link.attach(bot))
            with tempfile.TemporaryDirectory() as d:
                path = Path(d) / "bench.ini"
                n = bridge.save_ini(bot, link, path, "test")
                self.assertGreater(n, 50)
                text = path.read_text(encoding="utf-8")
                self.assertIn("joint.j1.maxVel = 701", text)
                self.assertIn("sim.j2.pos = -1322", text)
                sim = SimCanBench()
                self.assertGreater(sim.load_ini(path), 50)
            link.close()
        finally:
            bot.close()
            profiles.active = profiles.base
        self.assertEqual(sim.limits(1), (-120.0, 120.0))
        self.assertEqual(sim._get(1, "maxVel"), 701)
        self.assertFalse(sim.used(3))
        self.assertAlmostEqual(sim.j[2].pos, -132.2)
        self.assertEqual(sim.state(3), 0)


if __name__ == "__main__":
    unittest.main()
