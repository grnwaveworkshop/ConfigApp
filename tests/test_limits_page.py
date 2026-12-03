"""The Limits tab against the simulated CanBench, without a window: the widgets build, a recorded
take is learned into jointlimits.ini, sent, enforced, and read back. Run: py -m unittest discover tests"""
from __future__ import annotations

import random
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import dearpygui.dearpygui as dpg  # noqa: E402

import envelope  # noqa: E402
import limits_page  # noqa: E402
import profiles  # noqa: E402
import takes  # noqa: E402
from client import RobotClient  # noqa: E402
from joint_link import JointLink  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402

PAGE = envelope.Table(2, 3, [(0, -30, 40), (20, -30, 75), (40, -30, 120), (50, -30, 145), (150, -30, 145)])


def wait_for(cond, timeout=3.0) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.02)
    return cond()


class LimitsPageTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimCanBench()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()
        self.link = JointLink()
        self.bot.set_telemetry_handler(self.link.on_telemetry)
        self.assertTrue(self.link.attach(self.bot))
        self.bot.stream(50, 0xFF)
        dpg.create_context()
        with dpg.window(tag="w"):
            limits_page.build()
        limits_page.init(self.link, recorder=lambda: None)
        self.tmp = tempfile.TemporaryDirectory()

    def tearDown(self) -> None:
        dpg.destroy_context()
        self.link.close()
        self.bot.close()
        self.tmp.cleanup()
        profiles.active = profiles.base

    def _take(self) -> str:
        """A take of a hand sweep through the page's safe band (J2 lead, J3 follower)."""
        random.seed(3)
        rows, times = [], []
        t = 0
        for k in range(0, 150, 5):
            for _ in range(8):
                s = k + random.uniform(0.3, 4.7)
                e = random.choice([PAGE.band(s)[1] - random.uniform(0.5, 2.5), -29.5,
                                   random.uniform(-25, PAGE.band(s)[1] - 8)])
                rows.append([0.0, s, e, 0.0, 0.0, 0.0])
                times.append(t)
                t += 10
        take = takes.Take([1, 2, 3, 4, 5, 6], times, rows, {"robot": "CanBench"})
        path = takes.write_take(take, Path(self.tmp.name) / "REC_001.csv")
        return path.name

    def test_learn_send_enforce_read(self) -> None:
        limits_page.update()                                   # fills the pair combos
        self.assertEqual(limits_page._picked("lm_lead"), 2)
        self.assertEqual(limits_page._picked("lm_follow"), 3)
        name = self._take()
        msg = limits_page.learn_into(2, 3, [name], "", 5.0, 5.0, {2: "shoulder", 3: "elbow"},
                                     folder=Path(self.tmp.name))
        self.assertIn("Learned J3 by J2", msg)
        limits_page.update()                                   # the text box and the map
        text = dpg.get_value("lm_text")
        self.assertIn("lead = 2        ; shoulder", text)
        self.assertGreater(len(dpg.get_value("lm_dots")[0]), 100)
        self.assertGreater(len(dpg.get_value("lm_hi")[0]), 2)
        # learned edge inside the true one
        t = envelope.parse(text).tables[0]
        for s in range(10, 140, 5):
            self.assertLess(t.band(s)[1], PAGE.band(s)[1] - 2.0)
        # send, and the robot has it
        self.assertIn("jointlimits.ini ok, 1 table(s)", limits_page._send(text))
        self.assertEqual(self.bot.joint_limits(), (1, 0, "ok"))
        self.assertIn("Read jointlimits.ini", limits_page._read())
        self.assertEqual(limits_page.S.pending_text, text)
        # a bad edit isn't sent
        self.assertIn("Not sent: line", limits_page._send(text + "\n1 2\n"))
        self.assertIn("no coupled limits", limits_page._remove())
        self.assertEqual(self.bot.joint_limits(), (0, 0, "none"))

    def test_learning_needs_a_pair_and_a_take(self) -> None:
        self.assertIn("Pick a lead", limits_page.learn_into(2, 2, ["x"], "", 5, 5, {}))
        self.assertIn("Tick at least one take", limits_page.learn_into(2, 3, [], "", 5, 5, {}))


if __name__ == "__main__":
    unittest.main()
