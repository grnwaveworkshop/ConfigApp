"""AUTO on the board (CanBench 0.9.0): auto:on / auto:off, <KJA>, what ends it, and the board
panel's Auto row, against sim_canbench.SimCanBench. Run: py -m unittest discover tests"""
from __future__ import annotations

import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from client import RobotClient  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402


def wait_for(cond, timeout=6.0, step=0.02) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()


class BoardAutoTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimCanBench()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()
        self.bot.set("arm.auto.fadeMs", 300)

    def tearDown(self) -> None:
        self.bot.close()

    def used(self) -> list[int]:
        return [k for k in range(1, 7) if self.sim.used(k)]

    def test_needs_torque_on(self):
        a = self.bot.board_auto()
        self.assertEqual((a.state, a.style, a.mask), (0, 0, 0))
        ok, msg = self.bot.run_action("auto:on")
        self.assertFalse(ok)
        self.assertIn("torque on and a role", msg)

    def test_runs_then_fades_back_to_where_it_started(self):
        self.bot.joint_enable()
        self.assertTrue(wait_for(lambda: self.sim.enabled_mask()))
        start = {k: self.sim.j[k].sp for k in self.used()}
        ok, msg = self.bot.run_action("auto:on,4")
        self.assertTrue(ok, msg)
        self.assertIn("look around on", msg)
        a = self.bot.board_auto()
        self.assertEqual((a.state, a.style), (1, 4))                 # entering: holding still first
        self.assertEqual(a.amount, 50)
        self.assertTrue(wait_for(lambda: self.bot.board_auto().state == 2))
        self.assertEqual(self.bot.joints()[2], 7)                    # mode AUTO
        self.assertTrue(wait_for(lambda: any(abs(self.sim.j[k].sp - start[k]) > 0.3 for k in start)))
        self.assertEqual(self.bot.joint_targets([10.0] * 6), 0)      # the board has the joints
        self.assertTrue(self.bot.run_action("auto:off")[0])
        self.assertEqual(self.bot.board_auto().state, 3)
        self.assertTrue(wait_for(lambda: self.bot.board_auto().state == 0))
        self.assertIn("back at the pose it started from", self.bot.board_auto().msg)
        self.assertTrue(wait_for(lambda: all(abs(self.sim.j[k].sp - start[k]) < 0.2 for k in start)))
        self.assertEqual(self.bot.joints()[2], 1)                    # enabled, holding

    def test_stop_disable_and_play_end_it_at_once(self):
        self.bot.joint_enable()
        self.assertTrue(wait_for(lambda: self.sim.enabled_mask()))
        self.assertTrue(self.bot.run_action("auto:on")[0])
        self.bot.run_action("stop")
        a = self.bot.board_auto()
        self.assertEqual(a.state, 0)
        self.assertIn("stopped", a.msg)
        self.assertTrue(self.bot.run_action("auto:on")[0])
        self.bot.joint_disable(1 << (self.used()[0] - 1))            # a joint stops following
        self.assertTrue(wait_for(lambda: self.bot.board_auto().state == 0))
        self.assertIn("stopped following", self.bot.board_auto().msg)

    def test_switch_style_while_running(self):
        self.bot.joint_enable()
        self.assertTrue(wait_for(lambda: self.sim.enabled_mask()))
        self.assertTrue(self.bot.run_action("auto:on,1")[0])
        self.assertTrue(wait_for(lambda: self.bot.board_auto().state == 2))
        ok, msg = self.bot.run_action("auto:on,3")
        self.assertTrue(ok)
        self.assertIn("switching to noise", msg)
        self.assertTrue(wait_for(lambda: self.bot.board_auto().style == 3 and self.bot.board_auto().state == 2))
        self.assertFalse(self.bot.run_action("auto:on,9")[0])         # no such style
        self.assertFalse(self.bot.run_action("auto:sideways")[0])


if __name__ == "__main__":
    unittest.main()
