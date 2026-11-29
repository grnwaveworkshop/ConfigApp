"""RX-80B (Bob) joints: the <KJ...> calls, JointLink and the web bridge against sim_rx80b.SimRx80b
(a pretend Bob that answers like RX-80B 2.10.0). Run: py -m unittest discover tests"""
from __future__ import annotations

import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import profiles  # noqa: E402
from client import RobotClient  # noqa: E402
from joint_link import JointLink  # noqa: E402
from sim_rx80b import CONTROL, IDLE, MANUAL, SimRx80b  # noqa: E402


def wait_for(cond, timeout=2.0, step=0.02) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()


class Rx80bClientTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimRx80b()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()

    def tearDown(self) -> None:
        self.bot.close()
        profiles.active = profiles.base

    def test_detected_as_rx80b_with_joints(self) -> None:
        self.assertIs(profiles.active, profiles.rx80b)
        self.assertEqual(profiles.rx80b.JOINTS, 10)
        self.assertIn("jog.yawSpeed", self.bot.params)       # not joint.*: CanBench detection stays unique
        self.assertFalse(any(k.startswith("joint.") for k in self.bot.params))

    def test_joint_table(self) -> None:
        self.assertEqual(self.bot.joints(), (10, 0, IDLE))
        labels = [self.bot.joint(n).label for n in range(1, 11)]
        self.assertEqual(labels[0], "Head pitch")
        self.assertEqual(labels[7], "Lifter (counts)")
        yaw = self.bot.joint(3)
        self.assertEqual((yaw.state, yaw.vmin, yaw.vmax), (2, -119.0, 119.0))   # 1 deg inside m.hYaw.*

    def test_pitch_and_roll_come_on_together_and_idle_after_the_last(self) -> None:
        on, why = self.bot.joint_enable(0b1)
        self.assertEqual((on, why), (0b11, ""))
        self.assertEqual(self.bot.joints()[2], MANUAL)
        self.assertEqual(self.bot.joint_disable(0b10), 0)       # roll off takes pitch with it
        self.assertEqual(self.bot.joints(), (10, 0, IDLE))

    def test_refused_while_the_rc_switch_has_bob(self) -> None:
        self.sim.set_mode(CONTROL)
        on, why = self.bot.joint_enable(1 << 2)
        self.assertEqual(on, 0)
        self.assertIn("RC mode switch has Bob in CONTROL", why)
        self.assertEqual(self.bot.joint(3).state, 0)

    def test_needs_a_calibration_first(self) -> None:
        self.sim.calibrated = False
        on, why = self.bot.joint_enable(1 << 2)
        self.assertEqual(on, 0)
        self.assertIn("not calibrated", why)
        self.assertEqual(self.bot.joint_enable(1 << 8)[0], 1 << 8)  # the elbow servo needs none
        ok, msg = self.bot.run_action("calibrate")
        self.assertFalse(ok)                                     # not while a joint is on
        self.bot.joint_disable()
        ok, msg = self.bot.run_action("calibrate")
        self.assertTrue(ok, msg)
        self.assertEqual(self.bot.joint_enable(1 << 2)[0], 1 << 2)

    def test_targets_clamp_and_move_enabled_joints_only(self) -> None:
        self.bot.joint_enable(1 << 2)                            # yaw
        took = self.bot.joint_targets([None, None, 500.0, 10.0] + [None] * 6)
        self.assertEqual(took, 1 << 2)                           # the top ring is off
        self.assertEqual(self.bot.joint(3).goal, 119.0)

    def test_host_timeout_holds_where_it_got_to(self) -> None:
        self.bot.joint_enable(1 << 2)
        self.bot.joint_targets([None, None, 100.0] + [None] * 7)
        time.sleep(0.8)                                          # 60 deg/s: about 30 deg, then the hold
        j = self.bot.joint(3)
        self.assertLess(j.goal, 60.0)
        self.assertAlmostEqual(j.goal, j.pos, delta=1.0)

    def test_estop_says_the_rc_switch_takes_bob_back(self) -> None:
        self.bot.joint_enable()
        self.sim.rc_switch_idle = False
        self.assertIn("RC mode switch", self.bot.joint_estop())
        self.assertEqual(self.bot.joints(), (10, 0, IDLE))

    def test_no_zero_on_bob(self) -> None:
        from protocol import ProtocolError
        with self.assertRaises(ProtocolError):
            self.bot.joint_zero(3)

    def test_telemetry_decodes_the_joint_groups(self) -> None:
        frames = []
        self.bot.set_telemetry_handler(frames.append)
        self.bot.stream(*profiles.rx80b.AUTO_STREAM)
        self.assertTrue(wait_for(lambda: frames))
        raw = frames[-1].raw
        self.assertAlmostEqual(raw["p7"], 85.0)                  # the visor's default
        self.assertEqual(int(raw["st3"]), 2)
        self.assertIn("elbow", raw)
        self.assertIn("freeRam", raw)

    def test_actions(self) -> None:
        cmds = [c for _g, _l, c in self.bot.actions()]
        self.assertEqual(cmds[:3], ["enable", "disable", "estop"])
        self.assertIn("calibrate", cmds)


class Rx80bJointLinkTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimRx80b()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()
        self.link = JointLink()
        self.bot.set_telemetry_handler(self.link.on_telemetry)
        self.assertTrue(self.link.attach(self.bot))
        self.bot.stream(*profiles.rx80b.AUTO_STREAM)

    def tearDown(self) -> None:
        self.link.close()
        self.bot.close()
        profiles.active = profiles.base

    def test_all_mask_and_mode_names(self) -> None:
        self.assertEqual(self.link.all_mask, 0x3FF)
        self.link.enable()
        self.assertTrue(wait_for(lambda: self.link.snapshot()["modeName"] == "manual"))
        snap = self.link.snapshot()
        self.assertEqual(snap["count"], 10)
        self.assertEqual(sum(j["enabled"] for j in snap["joints"]), 10)
        self.link.disable()
        self.assertTrue(wait_for(lambda: self.link.snapshot()["modeName"] == "idle"))

    def test_slider_moves_and_keepalive_holds_the_pose(self) -> None:
        self.link.enable(1 << 8)                                  # the elbow
        self.link.set_targets([None] * 8 + [120.0, None])
        self.assertTrue(wait_for(lambda: abs(self.sim.j[9].pos - 120.0) < 0.5, timeout=3.0))
        time.sleep(0.7)                                           # longer than the host timeout
        self.assertEqual(self.sim.j[9].goal, 120.0)
        self.assertGreater(self.link.keepalives_sent, 0)

    def test_sweep_mask_moves_only_the_chosen_joints(self) -> None:
        self.link.enable((1 << 6) | (1 << 8))                     # visor + elbow
        ok, msg = self.link.sweep(True, 1 << 6)
        self.assertTrue(ok, msg)
        self.assertTrue(wait_for(lambda: self.sim.j[7].sweep != 0))
        self.assertEqual(self.sim.j[9].sweep, 0)
        self.link.sweep(False)
        self.assertEqual(self.sim.j[7].sweep, 0)

    def test_control_mode_takes_the_joints_away(self) -> None:
        self.link.enable(1 << 2)
        self.sim.set_mode(CONTROL)
        self.link.refresh_table()
        snap = self.link.snapshot()
        self.assertFalse(snap["joints"][2]["enabled"])
        self.assertIn("RC mode switch", snap["joints"][2]["note"])


class JointsPageNotesTest(unittest.TestCase):
    def test_same_note_on_one_line(self) -> None:
        import joints_page
        joints = [{"n": 1, "state": 0, "note": "not calibrated"}, {"n": 2, "state": 0, "note": "not calibrated"},
                  {"n": 3, "state": 2, "note": ""}, {"n": 8, "state": 4, "note": "lifter fault"}]
        self.assertEqual(joints_page.notes_text(joints), "J1, J2: not calibrated   ·   J8 FAULT: lifter fault")


if __name__ == "__main__":
    unittest.main()
