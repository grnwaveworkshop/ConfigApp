"""A play stays inside the endpoints (CanBench 0.9.1, FollowStep.hpp; sim_canbench.follow_step):
a sequence asking for more than the joint's limits is held to them. Run: py -m unittest discover tests"""
from __future__ import annotations

import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import takeproc as tp  # noqa: E402
from client import RobotClient  # noqa: E402
from sim_canbench import SimCanBench, follow_step  # noqa: E402


def run_into(vmax: float, amax: float, hi: float, rate: float) -> float:
    """The test numbers of CanBench test/followstep_test.cpp: the highest setpoint."""
    pos = vel = 0.0
    peak = -1e9
    for i in range(1600):
        c = rate * i * 0.005
        g = min(c, hi)
        vel, pos = follow_step(pos, vel, g, rate if g == c else 0.0, vmax, amax, -1000.0, hi, 0.005)
        peak = max(peak, pos)
    return peak


class FollowBrakingTest(unittest.TestCase):
    def test_same_numbers_as_the_firmware(self):
        self.assertLessEqual(run_into(71, 240, 240, 150), 240.01)     # 8.5 deg past before 0.9.1
        self.assertLessEqual(run_into(591, 1800, 120, 400), 120.01)   # 79 deg past before 0.9.1
        self.assertLessEqual(run_into(81, 1358, 40, 150), 40.01)

    def test_sequence_past_the_endpoint(self):
        sim = SimCanBench()
        bot = RobotClient(sim)
        bot.open()
        try:
            bot.refresh_params()
            # J1: endpoints -30..30, maxVel 60, maxAcc 240; the sequence asks for 60 deg in 0.4 s
            for key, v in (("min", -300), ("max", 300), ("maxVel", 60), ("maxAcc", 240)):   # endpoints in 0.1 deg
                bot.set(f"joint.j1.{key}", v)
            m = tp.Motion([1], {1: [(0, 0.0), (400, 60.0), (1400, 60.0)]}, name="overdrive")
            bot.write_file("sequences.ini", tp.sequence_ini(m).encode())
            bot.joint_enable(1)
            ok, msg = bot.run_action("seq:overdrive")
            self.assertTrue(ok, msg)
            peak, end = 0.0, time.time() + 8
            while time.time() < end:
                peak = max(peak, sim.j[1].sp)
                st = bot.board_takes()
                if st.play_state == 0 and time.time() > end - 7:
                    break
                time.sleep(0.01)
            self.assertLessEqual(peak, 30.01)
            self.assertAlmostEqual(sim.j[1].sp, 30.0, delta=0.05)
        finally:
            bot.close()


if __name__ == "__main__":
    unittest.main()
