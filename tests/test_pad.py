"""The Pad (0.30.0): buttons, pad.json, and the runner that plays actions in a row (pad.py), with a
fake robot and against sim_canbench.SimCanBench. Run: py -m unittest discover tests"""
from __future__ import annotations

import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import takeproc as tp  # noqa: E402
from client import RobotClient  # noqa: E402
from pad import (PadButton, PadRunner, add_preset_button, default_pad, load_pad, parse_actions,  # noqa: E402
                 pose_from_snapshot, preset_name, preset_section, save_pad, wait_seconds)
from sim_canbench import SimCanBench  # noqa: E402


def wait_for(cond, timeout=8.0, step=0.02) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()


class FakeBoard:
    """A seq:/play: plays for play_s; anything named 'bad' is refused."""

    def __init__(self, play_s: float = 0.15, has_state: bool = True) -> None:
        self.play_s, self.has_state = play_s, has_state
        self.sent: list[tuple[str, float]] = []
        self.until = 0.0
        self.lock = threading.Lock()

    def do(self, cmd: str) -> tuple[bool, str]:
        with self.lock:
            if "bad" in cmd:
                return False, "no such sequence"
            self.sent.append((cmd, time.monotonic()))
            if cmd.startswith(("seq:", "play:")):
                self.until = time.monotonic() + self.play_s
            return True, "ok"

    def state(self) -> int | None:
        if not self.has_state:
            return None
        return 3 if time.monotonic() < self.until else 0


class PadFileTest(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(parse_actions("seq:nod\n  wait 1.5 ; seq:shake\n# a note\n\nauto:on,4"),
                         ["seq:nod", "wait 1.5", "seq:shake", "auto:on,4"])
        self.assertEqual(wait_seconds("wait 1.5"), 1.5)
        self.assertEqual(wait_seconds("Wait 2s"), 2.0)
        self.assertIsNone(wait_seconds("seq:wait"))

    def test_save_load(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "CanBench" / "pad.json"
            bs = [PadButton("Nod yes", ["seq:nod"]), PadButton("Show", ["seq:wake_up", "seq:nod"], 800)]
            save_pad(p, bs)
            self.assertEqual(load_pad(p), bs)
            p.write_text('{"buttons": [{"label": ""}, {"label": "Odd", "actions": "seq:a; seq:b", "gap_ms": "x"}]}',
                         encoding="utf-8")
            self.assertEqual(load_pad(p), [PadButton("Odd", ["seq:a", "seq:b"], 500)])
            self.assertEqual(load_pad(Path(d) / "none.json"), [])

    def test_default_pad(self):
        bs = default_pad(["board_REC_006", "nod", "Shake", "wake_up", "tilt"])
        self.assertEqual([b.label for b in bs], ["Nod yes", "Shake no", "Curious tilt", "Wake up", "Gesture show"])
        self.assertEqual(bs[1].actions, ["seq:Shake"])
        self.assertEqual(bs[-1].actions, ["seq:wake_up", "seq:nod", "seq:tilt", "seq:Shake"])
        self.assertEqual(default_pad(["board_REC_006"]), [])


class PadRunnerTest(unittest.TestCase):
    def test_in_a_row_waits_for_each_play(self):
        fb = FakeBoard(0.2)
        r = PadRunner(fb.do, fb.state, poll_s=0.01)
        r.start(PadButton("Show", ["seq:a", "wait 0.1", "seq:b", "park"], gap_ms=50))
        self.assertTrue(wait_for(lambda: not r.busy()))
        self.assertEqual([c for c, _ in fb.sent], ["seq:a", "seq:b", "park"])
        t = {c: at for c, at in fb.sent}
        self.assertGreaterEqual(t["seq:b"] - t["seq:a"], 0.2 + 0.1 + 0.05 * 2 - 0.06)   # play, wait, two gaps (Windows timer slack)
        self.assertGreaterEqual(t["park"] - t["seq:b"], 0.2)
        self.assertTrue(r.status.startswith("✓ Show"))
        self.assertEqual(r.running, "")

    def test_refused_ends_the_button(self):
        fb = FakeBoard(0.05)
        r = PadRunner(fb.do, fb.state, poll_s=0.01)
        r.start(PadButton("X", ["seq:a", "seq:bad", "seq:c"], gap_ms=0))
        self.assertTrue(wait_for(lambda: not r.busy()))
        self.assertEqual([c for c, _ in fb.sent], ["seq:a"])
        self.assertIn("no such sequence", r.status)

    def test_stop_and_restart(self):
        fb = FakeBoard(0.5)
        r = PadRunner(fb.do, fb.state, poll_s=0.01)
        r.start(PadButton("Long", ["seq:a", "seq:b"]))
        self.assertTrue(wait_for(lambda: len(fb.sent) == 1))
        r.start(PadButton("Other", ["seq:c"]))            # a new button ends the one running
        self.assertTrue(wait_for(lambda: not r.busy()))
        self.assertEqual([c for c, _ in fb.sent], ["seq:a", "seq:c"])
        r.start(PadButton("Long", ["seq:a", "seq:b"]))
        self.assertTrue(wait_for(lambda: len(fb.sent) == 3))
        r.stop()
        self.assertFalse(r.busy())
        time.sleep(0.6)
        self.assertEqual(len(fb.sent), 3)                  # seq:b never sent
        self.assertIn("stopped", r.status)

    def test_without_player_state_uses_the_length(self):
        fb = FakeBoard(0.0, has_state=False)
        r = PadRunner(fb.do, fb.state, durations_s=lambda n: {"a": 0.1}.get(n), poll_s=0.01)
        import pad
        old, pad.LEAD_IN_S = pad.LEAD_IN_S, 0.05
        try:
            r.start(PadButton("Show", ["seq:a", "seq:unknown", "seq:b"], gap_ms=0))
            self.assertTrue(wait_for(lambda: not r.busy()))
        finally:
            pad.LEAD_IN_S = old
        t = [at for _, at in fb.sent]
        self.assertGreaterEqual(t[1] - t[0], 0.14)          # a's 0.1 s + lead-in
        self.assertLess(t[2] - t[1], 0.1)                   # unknown length: no wait


class PadSimTest(unittest.TestCase):
    """Two sequences in a row on the simulated board: the second is sent once the first is over."""

    def setUp(self) -> None:
        self.sim = SimCanBench()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()

    def tearDown(self) -> None:
        self.bot.close()

    def test_two_sequences(self):
        a = tp.Motion([1], {1: [(0, 0.0), (300, 6.0)]}, name="one")
        b = tp.Motion([1], {1: [(0, 6.0), (300, 0.0)]}, name="two")
        self.bot.write_file("sequences.ini", tp.put_sequence(tp.sequence_ini(a), tp.sequence_ini(b)).encode())
        self.bot.joint_enable()
        states = []

        def do(cmd: str) -> tuple[bool, str]:
            states.append(self.bot.board_takes().play_state)      # the player when this one goes
            return self.bot.run_action(cmd)

        r = PadRunner(do, lambda: self.bot.board_takes().play_state, poll_s=0.02)
        r.start(PadButton("Both", ["seq:one", "seq:two"], gap_ms=0))
        self.assertTrue(wait_for(lambda: not r.busy(), timeout=15))
        self.assertTrue(r.status.startswith("✓"), r.status)
        self.assertEqual(states, [0, 0])
        self.assertIn("Play one: done", self.sim.console)
        self.assertIn("Play two: done", self.sim.console)



class PresetTest(unittest.TestCase):
    def test_names(self):
        self.assertEqual(preset_name("Look at desk"), "pose_look_at_desk")
        self.assertEqual(preset_name("pose_awake"), "pose_awake")           # not pose_pose_
        self.assertEqual(preset_name("  Wake up! "), "pose_wake_up")        # never a gesture's name
        with self.assertRaises(ValueError):
            preset_name("  ")

    def test_section_reads_back_as_one_pose(self):
        pose = {1: 1.4, 2: -45.1, 3: 65.4, 4: 0.3, 5: 0.9, 6: 0.0}
        name, sec = preset_section("Awake", pose, {1: "base"})
        self.assertEqual(name, "pose_awake")
        m = tp.read_sequences(sec)[name]
        self.assertEqual(m.joints, [1, 2, 3, 4, 5, 6])
        self.assertEqual(m.duration_ms, 500)
        self.assertEqual({j: m.keys[j][0][1] for j in m.joints}, pose)
        self.assertEqual({j: m.keys[j][-1][1] for j in m.joints}, pose)    # held: no move

    def test_pose_from_snapshot(self):
        snap = {"connected": True, "telemetryAge": 0.1,
                "joints": [{"n": 1, "pos": 1.44, "name": "base"}, {"n": 2, "pos": -45.06, "name": ""}]}
        self.assertEqual(pose_from_snapshot(snap), ({1: 1.4, 2: -45.1}, {1: "base"}))
        for bad in ({}, {"connected": False}, dict(snap, telemetryAge=None), dict(snap, telemetryAge=3.0),
                    dict(snap, joints=[{"n": 1, "pos": None}]), dict(snap, joints=[])):
            with self.assertRaises(ValueError):
                pose_from_snapshot(bad)

    def test_one_button_per_preset(self):
        bs = [PadButton("Nod", ["seq:nod"])]
        self.assertTrue(add_preset_button(bs, "Awake", "pose_awake"))
        self.assertFalse(add_preset_button(bs, "Awake again", "pose_awake"))
        self.assertEqual([b.actions for b in bs], [["seq:nod"], ["seq:pose_awake"]])


if __name__ == "__main__":
    unittest.main()
