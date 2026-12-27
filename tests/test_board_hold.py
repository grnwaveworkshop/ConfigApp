"""The gravity hold (CanBench 0.10.0): hold:on / hold:off, what it refuses and what ends it, against
sim_canbench.SimCanBench. Run: py -m unittest discover tests"""
from __future__ import annotations

import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from client import RobotClient  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402

J4_J5 = 0b011000


class BoardHoldTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimCanBench()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()
        for k in (4, 5):
            self.bot.set(f"joint.j{k}.enabled", 1)
            self.bot.set(f"joint.j{k}.protocol", 9)

    def tearDown(self) -> None:
        self.bot.close()

    def mode(self) -> int:
        return self.bot.joints()[2]

    def test_needs_torque_on(self) -> None:
        ok, msg = self.bot.run_action("hold:on")
        self.assertFalse(ok)
        self.assertIn("slip torque", msg)

    def test_stays_where_it_is_put(self) -> None:
        self.bot.joint_enable()
        ok, msg = self.bot.run_action("hold:on")
        self.assertTrue(ok, msg)
        self.assertEqual((self.sim._guide_mask(), self.mode()), (J4_J5, 9))     # J1-J3 and J6 hold stiff
        self.sim.hand_move(5, 12.0)
        self.assertAlmostEqual(self.sim.j[5].pos, 12.0)
        self.bot.joint_targets([None, None, None, None, -5.0, None])            # a slider doesn't move it
        self.assertAlmostEqual(self.sim.j[5].goal, 12.0)
        self.assertTrue(self.bot.run_action("hold:toggle")[0])
        self.sim.hand_move(5, 20.0)                                             # stiff again
        self.assertAlmostEqual(self.sim.j[5].goal, 12.0)
        self.assertEqual(self.mode(), 1)

    def test_what_ends_it(self) -> None:
        for end in ("stop", "home", "park", "sweep", "enable", "disable", "estop"):
            self.bot.run_action("stop")                                         # a sweep left running: refused
            self.bot.joint_enable()
            self.assertTrue(self.bot.run_action("hold:on")[0], end)
            self.bot.run_action(end)
            self.assertEqual(self.sim._guide_mask(), 0, end)
        self.assertFalse(self.bot.run_action("hold:on")[0])                     # refused under an e-stop


class AutoHoldTest(BoardHoldTest):
    """arm.hold.auto = 1 (CanBench 0.12.0): into the hold at torque on and after each move."""
    test_needs_torque_on = test_stays_where_it_is_put = test_what_ends_it = None

    def setUp(self) -> None:
        super().setUp()
        self.bot.set("arm.hold.auto", 1)
        self.bot.joint_enable()

    def held(self, want: int, within: float = 3.0) -> bool:
        end = time.monotonic() + within
        while time.monotonic() < end:
            self.bot.joints()                           # the pretend board runs when asked something
            if self.sim._guide_mask() == want:
                return True
            time.sleep(0.02)
        return False

    def j5(self, deg: float) -> int:
        return self.bot.joint_targets([None, None, None, None, deg, None])

    def test_at_torque_on_and_after_a_move(self) -> None:
        self.assertTrue(self.held(J4_J5))
        self.assertEqual(self.j5(8.0), 0b010000)        # a slider takes it out for the move
        self.assertEqual(self.sim._guide_mask(), 0b001000)
        self.assertTrue(self.held(J4_J5))
        self.assertAlmostEqual(self.sim.j[5].pos, 8.0, delta=0.2)

    def test_a_repeated_target_does_not_pull_it_back(self) -> None:
        self.j5(8.0)
        end = time.monotonic() + 3                      # the app repeats its last pose all along
        while self.sim._guide_mask() != J4_J5 and time.monotonic() < end:
            self.j5(8.0)
            time.sleep(0.05)
        self.assertEqual(self.sim._guide_mask(), J4_J5)
        self.sim.hand_move(5, 15.0)
        self.assertEqual(self.j5(8.0), 0)
        self.assertAlmostEqual(self.sim.j[5].goal, 15.0)
        time.sleep(0.6)                                 # but asked for again later it is a command
        self.assertEqual(self.j5(8.0), 0b010000)

    def test_stop_keeps_it_stiff_until_the_next_command(self) -> None:
        for end in ("stop", "hold:off", "estop"):
            self.assertTrue(self.held(J4_J5), end)
            self.bot.run_action(end)
            if end == "estop":
                self.bot.run_action("clear")
            self.assertFalse(self.held(J4_J5, 0.8), end)
            self.assertTrue(self.bot.run_action("home")[0])
            self.assertTrue(self.held(J4_J5), end)      # moved, then pushable again

    def test_auto_and_back(self) -> None:
        self.assertTrue(self.held(J4_J5))
        self.assertTrue(self.bot.run_action("auto:on")[0])
        self.assertEqual((self.sim._guide_mask(), self.mode()), (0, 7))
        self.bot.run_action("auto:off")
        self.assertTrue(self.held(J4_J5, 8.0))


if __name__ == "__main__":
    unittest.main()
