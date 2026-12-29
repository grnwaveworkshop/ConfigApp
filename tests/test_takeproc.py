"""Take processing (takeproc.py): curves, smoothing, trimming, simplifying, joining and layering,
and the sequences.ini / Motion Studio JSON round trips. Run: py -m unittest discover tests"""
from __future__ import annotations

import contextlib
import io
import json
import math
import random
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import takeproc as tp  # noqa: E402
from takes import Take, read_take, write_take  # noqa: E402


def make_take(seconds=5.0, rate=100, noise=0.0, seed=1) -> Take:
    """J1 a slow swing from rest, J2 a move-and-hold, J3 never moves (not connected)."""
    rnd = random.Random(seed)
    times, rows = [], []
    for i in range(int(seconds * rate) + 1):
        t = i * 1000 // rate
        s = t / 1000.0
        j1 = 20 * (1 - math.cos(2 * math.pi * 0.4 * s))
        j2 = 30 * min(1.0, max(0.0, (s - 1.0) / 1.5)) ** 2 * (3 - 2 * min(1.0, max(0.0, (s - 1.0) / 1.5)))
        rows.append([round(j1 + rnd.gauss(0, noise), 1), round(j2 + rnd.gauss(0, noise), 1), 0.0])
        times.append(t)
    return Take([1, 2, 3], times, rows, {"rec.names": "Base,Shoulder,Off"})


class TrackTest(unittest.TestCase):
    T = [0, 300, 700, 900, 1500]
    V = [0, 20, 20, 35, 10]

    def test_through_keys_and_rests(self):
        for curve in tp.CURVES:
            tr = tp.Track(self.T, self.V, curve)
            for t, v in zip(self.T, self.V):
                self.assertAlmostEqual(tr.eval(t), v, places=6, msg=curve)
            self.assertEqual(tr.rate(0), 0.0)
            if curve not in ("linear", "ease"):
                self.assertAlmostEqual(tr.rate(0.01), 0.0, delta=0.05, msg=f"{curve} starts at rest")
            # next to the still stretch (300-700 ms) the joint rests
            if curve != "linear":
                self.assertAlmostEqual(tr.rate(299.999), 0.0, delta=0.01, msg=curve)
                self.assertAlmostEqual(tr.rate(700.001), 0.0, delta=0.01, msg=curve)
            self.assertEqual(tr.eval(500), 20.0, msg=f"{curve} holds still between equal keys")

    def test_pchip_never_overshoots(self):
        tr = tp.Track(self.T, self.V, "pchip")
        for t in range(900, 1501, 5):
            self.assertTrue(10 - 1e-9 <= tr.eval(t) <= 35 + 1e-9)

    def test_natural_continuous_acceleration(self):
        tr = tp.Track([0, 200, 500, 900, 1200], [0, 10, -5, 20, 0], "natural")
        for k in (200, 500, 900):
            h = 0.5
            acc_l = (tr.rate(k - h) - tr.rate(k - 3 * h)) / (2 * h)
            acc_r = (tr.rate(k + 3 * h) - tr.rate(k + h)) / (2 * h)
            self.assertAlmostEqual(acc_l, acc_r, delta=abs(acc_l) * 0.05 + 0.05)

    def test_bad_keys(self):
        with self.assertRaises(ValueError):
            tp.Track([0, 100, 100], [0, 1, 2])
        with self.assertRaises(ValueError):
            tp.Track([0, 100], [0, 1], "cubic")


class ProcessTest(unittest.TestCase):
    def test_smooth_keeps_the_move_and_its_timing(self):
        clean = make_take()
        noisy = make_take(noise=1.0)
        sm = tp.smooth(noisy, 4.0)
        err_noisy = max(abs(a[0] - b[0]) for a, b in zip(noisy.rows, clean.rows))
        err_sm = max(abs(a[0] - b[0]) for a, b in zip(sm.rows, clean.rows))
        self.assertLess(err_sm, err_noisy / 2)
        # zero phase: the swing's peak stays where it was
        peak = max(range(len(sm.times)), key=lambda i: sm.rows[i][0])
        self.assertLessEqual(abs(sm.times[peak] - 1250), 40)
        # a straight ramp stays exactly a ramp, to the ends
        ramp = Take([1], list(range(0, 1001, 10)), [[t * 0.05] for t in range(0, 1001, 10)])
        out = tp.smooth(ramp, 4.0)
        self.assertTrue(all(abs(r[0] - t * 0.05) < 1e-6 for t, r in zip(out.times, out.rows)))
        self.assertEqual(sm.meta["proc.smooth"], "4Hz")

    def test_trim_still_cuts_the_ends(self):
        times = list(range(0, 4001, 10))
        rows = [[0.0 if t < 1000 else min(30.0, (t - 1000) * 0.03) if t < 3000 else 30.0] for t in times]
        out = tp.trim_still(Take([1], times, rows), keep_ms=250)
        self.assertEqual(out.times[0], 0)
        self.assertAlmostEqual(out.times[-1], 1000 + 250 + 250, delta=20)   # 750..2250 ms
        self.assertEqual(out.rows[0][0], 0.0)
        self.assertEqual(out.rows[-1][0], 30.0)

    def test_clean_drops_repeated_times(self):
        t = Take([1], [5, 15, 15, 25], [[1.0], [2.0], [2.5], [3.0]])
        self.assertEqual(tp.clean(t).times, [0, 10, 20])


class SimplifyTest(unittest.TestCase):
    def test_within_tolerance_with_few_keys(self):
        take = make_take()
        m = tp.simplify(take, tol=0.3)
        self.assertEqual(m.joints, [1, 2])                 # J3 never moved: left out
        self.assertIn("left out (never moved): J3", m.source[-1])
        self.assertLess(len(m.times), 40)
        self.assertLessEqual(m.max_err, 0.3 + 0.05)
        trs = m.tracks()
        for t, row in zip(take.times, take.rows):          # checked here, not trusted
            for c, j in enumerate(take.joints[:2]):
                self.assertLessEqual(abs(trs[j].eval(t) - row[c]), 0.36)
        self.assertEqual(m.names, {1: "Base", 2: "Shoulder"})
        # J2 holds still until 1 s and after 2.5 s: its keys don't spend steps there
        self.assertLessEqual(len(m.keys[2]), 10)
        for ks in m.keys.values():                         # keys at least 0.1 s apart
            self.assertTrue(all(b[0] - a[0] >= 100 for a, b in zip(ks, ks[1:])))

    def test_budgets(self):
        take = make_take(seconds=20)
        m = tp.simplify(take, tol=0.01, max_steps=30)
        self.assertLessEqual(m.step_count(), 30)
        self.assertIn("30 steps", m.limited)
        m = tp.simplify(take, tol=0.01, max_keys=12)
        self.assertLessEqual(len(m.times), 12)
        self.assertIn("12 poses", m.limited)

    def test_long_still_stretch_is_split_for_the_step_limit(self):
        times = [0, 1000, 70000, 71000]
        take = Take([1], list(range(0, 71001, 100)),
                    [[0.0 if t < 1000 else 10.0 if t < 70000 else 10.0 + (t - 70000) / 100] for t in range(0, 71001, 100)])
        m = tp.simplify(take, tol=0.2)
        for start, _j, _v, dur in tp.sequence_steps(m):
            self.assertLessEqual(dur, tp.MAX_STEP_MS)
        self.assertTrue(times)

    def test_keys_shared_between_joints(self):
        m = tp.simplify(make_take(), tol=0.3)
        all_keys = sum(len(ks) for ks in m.keys.values())
        self.assertLess(len(m.times), all_keys)            # some poses carry keys of both joints


class SequencesIniTest(unittest.TestCase):
    def test_round_trip(self):
        m = tp.simplify(make_take(), tol=0.3, name="wave hello")
        self.assertEqual(m.name, "wave_hello")
        text = tp.sequence_ini(m)
        self.assertIn("[sequence.wave_hello]", text)
        self.assertIn("curve = pchip", text)
        self.assertRegex(text, r"s1 = +0 j1 0 0 +; start pose")
        back = tp.read_sequences(text)["wave_hello"]
        self.assertEqual(back.joints, m.joints)
        self.assertEqual(back.curve, "pchip")
        self.assertEqual(back.duration_ms, m.duration_ms)   # J2's still end is kept (one hold step)
        for j in m.joints:                                  # the board's curves are the same curves
            a, b = m.track(j), back.track(j)
            for t in range(0, m.duration_ms + 1, 10):
                self.assertEqual(round(a.eval(t), 9), round(b.eval(t), 9), f"J{j} at {t} ms")
        self.assertEqual(tp.read_sequences(tp.sequence_ini(back))["wave_hello"].keys, back.keys)

    def test_board_rules(self):
        text = """[sequence.mixed]
end = home
curve = catmull
s1 = 0 j2 10 0       ; start pose
s2 = 500 j2 30 500   ; waits until 500, there at 1000
s3 = 800 j2 0 200    ; overlaps: starts when the last ends (1000), there at 1200
s4 = 0 audioA 1001
s5 = 0 seq other
r6 = 100 j2 5 100
s7 = 0 j3 45 1000    ; no start pose: starts there
"""
        m = tp.read_sequences(text)["mixed"]
        self.assertEqual(m.end, "home")
        self.assertEqual(m.curve, "catmull")
        self.assertEqual(m.keys[2], [(0, 10.0), (500, 10.0), (1000, 30.0), (1200, 0.0)])
        self.assertEqual(m.keys[3], [(0, 45.0), (1000, 45.0)])
        self.assertIn("3 steps left out", m.source[0])

    def test_too_many_steps(self):
        keys = {1: [(i * 100, float(i % 2)) for i in range(300)]}     # 299 moves: over 256, fine since 0.24.1
        self.assertIn("[sequence.long]", tp.sequence_ini(tp.Motion([1], keys, name="long")))
        keys = {1: [(i * 100, float(i % 2)) for i in range(tp.MAX_STEPS + 2)]}
        with self.assertRaises(ValueError):
            tp.sequence_ini(tp.Motion([1], keys, name="long"))

    def test_put_sequence(self):
        old = "; my file\n[settings]\nx = 1\n\n; the wave\n[sequence.wave]\ns1 = 0 j1 0 0\n\n; next one\n[sequence.nod]\ns1 = 0 j2 0 0\n"
        new = "; new wave\n[sequence.wave]\ncurve = pchip\ns1 = 0 j1 5 0\n"
        out = tp.put_sequence(old, new)
        self.assertIn("; new wave\n[sequence.wave]\ncurve = pchip\ns1 = 0 j1 5 0\n", out)
        self.assertNotIn("; the wave", out)
        self.assertIn("; next one\n[sequence.nod]", out)
        self.assertIn("[settings]\nx = 1", out)
        added = tp.put_sequence(old, "[sequence.shake]\ns1 = 0 j1 0 0\n")
        self.assertTrue(added.endswith("[sequence.shake]\ns1 = 0 j1 0 0\n"))
        self.assertIn("[sequence.wave]\ns1 = 0 j1 0 0", added)
        self.assertEqual(tp.put_sequence("", "[sequence.a]\n"), "[sequence.a]\n")


class EditTest(unittest.TestCase):
    def a(self):
        return tp.Motion([1, 2], {1: [(0, 0.0), (1000, 20.0)], 2: [(0, 5.0), (500, 10.0), (1000, 10.0)]}, name="a")

    def b(self):
        return tp.Motion([2, 3], {2: [(0, 0.0), (2000, 40.0)], 3: [(0, 7.0), (2000, 9.0)]}, name="b")

    def test_concat(self):
        m = tp.concat([self.a(), self.b(), self.a()], gap_ms=500)
        self.assertEqual(m.joints, [1, 2, 3])
        self.assertEqual(m.duration_ms, 1000 + 500 + 2000 + 500 + 1000)
        tr1, tr3 = m.track(1), m.track(3)
        # J1 isn't in b: it holds at 20 through b, then moves to 0 in the gap before the next a
        self.assertAlmostEqual(tr1.eval(1500), 20.0, places=9)
        self.assertAlmostEqual(tr1.eval(3500), 20.0, places=9)
        self.assertAlmostEqual(tr1.eval(4000), 0.0, places=9)
        # J3 is only in b: it waits at b's start before, holds b's end after
        self.assertAlmostEqual(tr3.eval(0), 7.0, places=9)
        self.assertAlmostEqual(tr3.eval(1500), 7.0, places=9)
        self.assertAlmostEqual(tr3.eval(5000), 9.0, places=9)
        self.assertEqual(m.name, "a_b_a")

    def test_layer(self):
        m = tp.layer(self.a(), self.b(), joints=[2], offset_ms=300)
        self.assertEqual(m.joints, [1, 2])
        self.assertEqual(m.keys[1], self.a().keys[1])
        self.assertEqual(m.keys[2], [(0, 0.0), (300, 0.0), (2300, 40.0)])   # waits until 300 ms
        self.assertIn("J2 from b at 300 ms", m.source[-1])

    def test_retime_and_trim(self):
        m = tp.retime(self.a(), 2.0)
        self.assertEqual(m.keys[1], [(0, 0.0), (500, 20.0)])
        t = tp.trim(self.a(), 250, 750)
        self.assertEqual(t.duration_ms, 500)
        self.assertAlmostEqual(t.track(1).eval(0), self.a().track(1).eval(250), delta=0.06)
        self.assertEqual(t.keys[2][-1], (500, 10.0))

    def test_to_take(self):
        take = self.a().to_take(rate_hz=50)
        self.assertEqual(take.times[0], 0)
        self.assertEqual(take.times[-1], 1000)
        self.assertEqual(len(take.times), 51)
        self.assertEqual(take.rows[-1], [20.0, 10.0])


class JsonTest(unittest.TestCase):
    def test_round_trip_with_a_pause(self):
        m = tp.Motion([2, 3], {2: [(0, 0.0), (1000, 30.0), (2500, 30.0), (3000, 10.0)],
                               3: [(0, 5.0), (1000, 5.0), (2500, 5.0), (3000, 8.0)]}, name="nod")
        d = json.loads(tp.motion_json(m))
        self.assertEqual(d["format"], "motion-studio-sequence")
        self.assertEqual(d["poses"][1], {"j": {"j2": 30.0, "j3": 5.0}, "move": 1.0, "hold": 1.5})
        self.assertEqual(len(d["poses"]), 3)
        back = tp.motion_from_json(json.dumps(d))
        self.assertEqual(back.joints, [2, 3])
        for t in range(0, 3001, 50):
            self.assertAlmostEqual(back.track(2).eval(t), m.track(2).eval(t), delta=0.06)

    def test_close_poses_merge(self):
        m = tp.Motion([1, 2], {1: [(0, 0.0), (1000, 10.0)], 2: [(0, 0.0), (1040, 20.0)]})
        d = json.loads(tp.motion_json(m))
        self.assertEqual(len(d["poses"]), 2)
        self.assertTrue(all(p["move"] >= 0.1 for p in d["poses"][1:]))

    def test_editor_formats(self):
        loop = {"format": "motion-studio-sequence", "name": "x y", "loop": True, "curve": "ease",
                "poses": [{"j": {"j1": 0, "head_tip": 3}, "move": 1, "hold": 0}, {"j": {"j1": 10}, "move": 0.5, "hold": 0.2}]}
        m = tp.motion_from_json(json.dumps(loop))
        self.assertEqual(m.name, "x_y")
        self.assertEqual(m.curve, "ease")
        self.assertEqual(m.keys[1], [(0, 0.0), (500, 10.0), (700, 10.0), (1700, 0.0)])
        proj = {"format": "motion-studio-project", "sequence": {"name": "p", "poses": [{"j": [1, 2], "move": 1}, {"j": [3, 4], "move": 2}]}}
        self.assertEqual(tp.motion_from_json(json.dumps(proj)).keys[2], [(0, 2.0), (2000, 4.0)])
        with self.assertRaises(ValueError):
            tp.motion_from_json(json.dumps({"format": "robot-lamp-sequence", "poses": [{"j": [0] * 6}]}))


class ProcessOptionsTest(unittest.TestCase):
    def test_pose_cap_passes_through(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "REC_001.csv"
            write_take(make_take(seconds=20, noise=0.3), p)
            capped = tp.process([p], 0.0, 0.05, max_keys=12)            # the editors' kind of cap
            self.assertLessEqual(len(capped.times), 12)
            self.assertIn("12 poses", capped.limited)
            full = tp.process([p], 0.0, 0.05, max_keys=tp.MAX_STEPS)     # the board's: more keys, closer
            self.assertGreater(len(full.times), 12)
            self.assertLess(full.max_err, capped.max_err)


class CommandLineTest(unittest.TestCase):
    def test_files(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            write_take(make_take(noise=0.3), d / "REC_001.csv")
            write_take(make_take(seconds=3, noise=0.3, seed=2), d / "REC_002.csv")
            ini, js, tk = d / "sequences.ini", d / "w.json", d / "w.csv"
            ini.write_text("[sequence.keep]\ns1 = 0 j1 0 0\n", encoding="utf-8")
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                rc = tp.main([str(d / "REC_001.csv"), str(d / "REC_002.csv"), "--name", "wave", "--speed", "1.5",
                              "--end", "home", "--ini", str(ini), "--json", str(js), "--take", str(tk)])
            self.assertIn("joined 2: REC_001, REC_002", out.getvalue())
            self.assertEqual(rc, 0)
            seqs = tp.read_sequences(ini.read_text(encoding="utf-8"))
            self.assertEqual(sorted(seqs), ["keep", "wave"])
            self.assertEqual(seqs["wave"].end, "home")
            self.assertLessEqual(len(tp.sequence_steps(seqs["wave"])), tp.MAX_STEPS)
            self.assertEqual(tp.motion_from_json(js.read_text(encoding="utf-8")).name, "wave")
            self.assertEqual(read_take(tk).joints, [1, 2])


if __name__ == "__main__":
    unittest.main()
