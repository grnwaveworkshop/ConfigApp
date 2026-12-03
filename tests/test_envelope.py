"""envelope.py: jointlimits.ini parse/format, learning a table, and the per-tick push/hold rule
(the reference for CanBench's src/JointLimits.cpp; its host test uses the same numbers).
Run: py -m unittest discover tests"""
from __future__ import annotations

import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import envelope as ev  # noqa: E402

# The coupled-limits page's example: elbow (J3) max by shoulder (J2)
PAGE = ev.Table(2, 3, [(0, -30, 40), (20, -30, 75), (40, -30, 120), (50, -30, 145), (150, -30, 145)])


def page_hi(s: float) -> float:
    return PAGE.band(s)[1]


class FileTest(unittest.TestCase):
    def test_round_trip(self) -> None:
        text = ev.format_ini([PAGE, ev.Table(3, 4, [(-30, -10, 10), (145, -90, 90)], push=False)],
                             names={2: "shoulder", 3: "elbow"})
        self.assertIn("lead = 2        ; shoulder", text)
        ls = ev.parse(text)
        self.assertTrue(ls.ok, ls.error)
        self.assertEqual(len(ls.tables), 2)
        self.assertEqual(ls.tables[0].points, PAGE.points)
        self.assertEqual((ls.tables[1].lead, ls.tables[1].follower, ls.tables[1].push), (3, 4, False))

    def test_points_can_use_commas_and_comments(self) -> None:
        ls = ev.parse("[limit.1]\nlead = 2 ; shoulder\nfollower=3\n0, -30, 40  # first\n20,-30,75\n")
        self.assertTrue(ls.ok, ls.error)
        self.assertEqual(ls.tables[0].points, [(0, -30, 40), (20, -30, 75)])

    def test_empty_file_is_no_limits(self) -> None:
        ls = ev.parse("# nothing yet\n\n")
        self.assertEqual((ls.ok, ls.tables, ls.blocked), (True, [], 0))

    def test_bad_files_block_every_joint(self) -> None:
        cases = {
            "lead = 2\n": "line 1: before the first",
            "[limits.1]\n": "line 1: unknown section",
            "[limit.1]\nlead = 2\nfollower = 3\n0 -30 40\n10 50 40\n": "line 5: follower min is above max",
            "[limit.1]\nlead = 2\nfollower = 3\n10 -30 40\n10 -30 50\n": "line 5: lead angles must rise",
            "[limit.1]\nlead = 2\nfollower = 3\n0 -30 40\n": "line 1: the table needs at least 2 points",
            "[limit.1]\nlead = 2\nfollower = 2\n0 0 1\n1 0 1\n": "line 1: lead and follower are the same",
            "[limit.1]\nlead = 7\n": "line 2: lead = 7: joints are 1-6",
            "[limit.1]\nspeed = 3\n": "line 2: unknown key speed",
            "[limit.1]\nlead = 2\nfollower = 3\n0 -30\n": "line 4: a point is three numbers",
            "[limit.1]\nfollower = 3\n0 0 1\n1 0 1\n[limit.2]\n": "line 1: the table needs lead",
        }
        for text, why in cases.items():
            ls = ev.parse(text)
            self.assertFalse(ls.ok, text)
            self.assertTrue(ls.error.startswith(why), (text, ls.error))
            self.assertEqual(ls.blocked, 0x3F)
        five = "".join(f"[limit.{i}]\nlead = 1\nfollower = 2\n0 0 1\n1 0 1\n" for i in range(1, 6))
        self.assertIn("more than 4 tables", ev.parse(five).error)


class BandTest(unittest.TestCase):
    def test_band_and_violation(self) -> None:
        self.assertEqual(PAGE.band(10), (-30, 57.5))
        self.assertEqual(PAGE.band(-20), (-30, 40))          # held before the first point
        self.assertEqual(PAGE.violation(10, 60), 2.5)
        self.assertEqual(PAGE.violation(10, 0), 0)

    def test_lead_interval_stops_where_the_follower_would_leave(self) -> None:
        # elbow at 94.3: the shoulder may come down from 100 to where the max is 94.3 (28.6)
        a, b = PAGE.lead_interval(100, 94.3, ev.EPS)
        self.assertAlmostEqual(a, 28.6, delta=0.1)
        self.assertEqual(b, 150)
        # elbow at 130: only down to 44 (120 + 4 x 2.5)
        self.assertAlmostEqual(PAGE.lead_interval(100, 130, ev.EPS)[0], 44.0, delta=0.05)
        # elbow folded: the whole table
        self.assertEqual(PAGE.lead_interval(100, 0, ev.EPS), (0, 150))

    def test_lead_outside_the_table_may_only_come_back(self) -> None:
        t = ev.Table(2, 3, [(10, -30, 145), (100, -30, 145)])
        self.assertEqual(t.lead_interval(5, 0, ev.EPS), (5, 100))
        self.assertEqual(t.lead_interval(120, 0, ev.EPS), (10, 120))

    def test_path_band(self) -> None:
        self.assertEqual(PAGE.path_band(100, 5), (-30, 48.75))
        self.assertEqual(PAGE.path_band(60, 100), (-30, 145))


def joints(**kw) -> dict[int, ev.JointIn]:
    js = {2: ev.JointIn(True, 100, 100, 0, 150), 3: ev.JointIn(True, 130, 130, -30, 145)}
    for k, v in kw.items():
        n = int(k[1])
        js[n] = ev.JointIn(*v)
    return js


class ApplyTest(unittest.TestCase):
    def test_push_folds_the_elbow_and_holds_the_shoulder(self) -> None:
        js = joints(j2=(True, 100, 5, 0, 150))            # shoulder asked to go to 5
        out = ev.apply(ev.LimitSet([PAGE]), js)
        g2, t2, p2 = out[2].goal(js[2])
        g3, t3, p3 = out[3].goal(js[3])
        self.assertAlmostEqual(g2, 44.0, delta=0.05)       # held where the open elbow allows
        self.assertEqual((t2, p2), (1, False))
        self.assertAlmostEqual(g3, 48.75)                  # folded for the whole path to 5
        self.assertEqual((t3, p3), (1, True))

    def test_hold_only_leaves_the_elbow_alone(self) -> None:
        t = ev.Table(2, 3, PAGE.points, push=False)
        js = joints(j2=(True, 100, 5, 0, 150))
        out = ev.apply(ev.LimitSet([t]), js)
        self.assertEqual(out[3].goal(js[3]), (130, 0, False))
        self.assertAlmostEqual(out[2].goal(js[2])[0], 44.0, delta=0.05)

    def test_follower_opening_into_the_zone_holds_at_the_edge(self) -> None:
        js = joints(j2=(True, 20, 20, 0, 150), j3=(True, 0, 140, -30, 145))
        out = ev.apply(ev.LimitSet([PAGE]), js)
        self.assertEqual(out[3].goal(js[3]), (75, 1, False))
        self.assertEqual(out[2].goal(js[2])[0], 20)        # the shoulder isn't moved for it

    def test_outside_the_band_only_moves_back_in(self) -> None:
        # enabled at shoulder 10, elbow 100: 42.5 deg outside
        js = joints(j2=(True, 10, 0, 0, 150), j3=(True, 100, 145, -30, 145))
        out = ev.apply(ev.LimitSet([PAGE]), js)
        self.assertAlmostEqual(out[2].lo, 10, delta=0.05)  # can't go further down
        self.assertEqual(out[2].hi, 150)                   # up is fine (the band widens)
        self.assertEqual((out[3].lo, out[3].hi), (-30, 100))   # can fold, can't open
        self.assertFalse(out[3].hi_push)                   # no push until it's back inside

    def test_a_disabled_follower_holds_the_lead(self) -> None:
        js = joints(j2=(True, 100, 5, 0, 150), j3=(False, 130, 130, -30, 145))
        out = ev.apply(ev.LimitSet([PAGE]), js)
        self.assertAlmostEqual(out[2].goal(js[2])[0], 44.0, delta=0.05)
        self.assertFalse(out[3].hi_push)

    def test_an_unknown_angle_holds_the_other_joint(self) -> None:
        js = joints(j2=(True, 100, 5, 0, 150), j3=(False, 0, 0, -30, 145, False))
        out = ev.apply(ev.LimitSet([PAGE]), js)
        self.assertEqual(out[2].goal(js[2]), (100, 1, False))

    def test_blocked_joints_hold(self) -> None:
        js = joints(j2=(True, 100, 5, 0, 150))
        out = ev.apply(ev.LimitSet([], blocked=0x3F, error="line 1: x"), js)
        self.assertEqual(out[2].goal(js[2])[0], 100)
        self.assertEqual(out[3].goal(js[3])[0], 130)

    def test_a_walk_never_leaves_the_band(self) -> None:
        """Step both joints toward their goals at their own speeds for 4 s at 200 Hz: the pair
        stays inside the band (within a tick's motion) the whole way."""
        ls = ev.LimitSet([PAGE])
        sp = {2: 100.0, 3: 130.0}
        goal = {2: 5.0, 3: 140.0}
        vmax = {2: 60.0, 3: 30.0}
        worst = 0.0
        for _ in range(800):
            js = {n: ev.JointIn(True, sp[n], goal[n], *(0, 150) if n == 2 else (-30, 145)) for n in sp}
            out = ev.apply(ls, js)
            for n in sp:
                g = out[n].goal(js[n])[0]
                step = vmax[n] * 0.005
                sp[n] += max(-step, min(step, g - sp[n]))
            worst = max(worst, PAGE.violation(sp[2], sp[3]))
        self.assertLess(worst, 0.5)
        self.assertAlmostEqual(sp[2], 5.0, delta=0.01)     # got there
        self.assertAlmostEqual(sp[3], 48.75, delta=0.05)   # folded only as far as needed


class LearnTest(unittest.TestCase):
    def _sweep(self) -> list[tuple[float, float]]:
        random.seed(3)
        out = []
        for k in range(0, 150, 5):
            for _ in range(6):
                s = k + random.uniform(0.3, 4.7)
                out.append((s, random.uniform(-25, page_hi(s) - 8)))
            s = k + random.uniform(0.5, 4.5)
            out.append((s, page_hi(s) - random.uniform(0.5, 2.5)))
            out.append((k + random.uniform(0.5, 4.5), -30 + random.uniform(0.3, 2.0)))
        return out

    def test_learned_edge_stays_inside_what_was_visited(self) -> None:
        table = ev.learn(self._sweep(), margin=5)
        self.assertLessEqual(len(table), 16)
        t = ev.Table(2, 3, table)
        for s10 in range(int(table[0][0] * 10), int(table[-1][0] * 10)):
            s = s10 / 10
            lo, hi = t.band(s)
            self.assertLessEqual(hi, page_hi(s) - 2.0, s)   # well inside the true edge
            self.assertGreaterEqual(lo, -28.0, s)
        self.assertGreater(t.band(100)[1], 135)              # and uses most of the room
        self.assertGreaterEqual(table[0][0], 5.0)            # lead range less the margin
        self.assertLessEqual(table[-1][0], 145.0)

    def test_learned_table_is_a_valid_file(self) -> None:
        table = ev.learn(self._sweep())
        ls = ev.parse(ev.format_ini([ev.Table(2, 3, table)]))
        self.assertTrue(ls.ok, ls.error)

    def test_too_little_recorded(self) -> None:
        with self.assertRaises(ValueError):
            ev.learn([(10, 0), (12, 5), (14, 3)])

    def test_simplify_never_goes_outside(self) -> None:
        t = [(0, 0, 10), (1, 0, 9.5), (2, 0, 11), (3, 0, 10), (4, 0, 12)]
        s = ev.simplify(t, 16, tol=2.0)
        st = ev.Table(1, 2, s)
        for x, lo, hi in t:
            self.assertLessEqual(st.band(x)[1], hi + 1e-9)


if __name__ == "__main__":
    unittest.main()
