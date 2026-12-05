"""The Joints tab's Go to Home / 0 buttons: where they send a joint (joints_page.go_to_target)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import joints_page  # noqa: E402


def _row(n=3, enabled=True, lo=0.0, hi=145.0, home=-0.7):
    return {"n": n, "enabled": enabled, "min": lo, "max": hi, "home": home}


class GoToTarget(unittest.TestCase):
    def test_torque_off_does_not_move(self):
        deg, note = joints_page.go_to_target(_row(enabled=False), "home")
        self.assertIsNone(deg)
        self.assertIn("tick Torque first", note)

    def test_home_inside_endpoints(self):
        deg, note = joints_page.go_to_target(_row(n=1, lo=-50, hi=50, home=4.9), "home")
        self.assertEqual(deg, 4.9)
        self.assertEqual(note, "J1 going to home: 4.9 deg")

    def test_home_outside_endpoints_is_clamped_and_said(self):
        # Max's elbow on 2026-12-05: home -0.7 below its 0 deg minimum
        deg, note = joints_page.go_to_target(_row(), "home")
        self.assertEqual(deg, 0.0)
        self.assertIn("home is -0.7, outside its endpoints 0.0..145.0", note)

    def test_zero(self):
        deg, note = joints_page.go_to_target(_row(n=5, lo=-80, hi=80), "zero")
        self.assertEqual(deg, 0.0)
        self.assertEqual(note, "J5 going to 0: 0.0 deg")

    def test_zero_outside_endpoints_goes_to_the_nearest(self):
        deg, note = joints_page.go_to_target(_row(lo=10, hi=145), "zero")
        self.assertEqual(deg, 10.0)
        self.assertIn("0 is 0.0, outside its endpoints 10.0..145.0", note)

    def test_no_home(self):
        deg, note = joints_page.go_to_target(_row(home=None), "home")
        self.assertIsNone(deg)
        self.assertEqual(note, "J3 has no home angle")


if __name__ == "__main__":
    unittest.main()
