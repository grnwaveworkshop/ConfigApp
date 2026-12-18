"""Takes (takes.py): the take file, recording a hand-moved arm from telemetry, and playing a take
back as joint targets, against sim_canbench.SimCanBench. Run: py -m unittest discover tests"""
from __future__ import annotations

import math
import re
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import profiles  # noqa: E402
import takes  # noqa: E402
from client import RobotClient  # noqa: E402
from joint_link import TARGET_HZ, JointLink  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402


def wait_for(cond, timeout=2.0, step=0.02) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()


def ramp_take(joint: int = 2, a: float = 10.0, b: float = 40.0, seconds: float = 1.0, hz: int = 100,
              others: dict[int, float] | None = None) -> takes.Take:
    others = others or {}
    cols = sorted({joint, *others})
    n = int(seconds * hz) + 1
    times = [int(i * 1000 / hz) for i in range(n)]
    rows = [[a + (b - a) * i / (n - 1) if j == joint else others[j] for j in cols] for i in range(n)]
    return takes.Take(cols, times, rows, {"rec.end": "stopped"})


class TakeFileTest(unittest.TestCase):
    def test_round_trip_in_tenths(self) -> None:
        t = ramp_take(others={5: -12.34})
        t.meta.update({"robot": "CanBench", "fw.version": "0.4.0", "rec.names": "J2_shoulder,Head_pitch"})
        with tempfile.TemporaryDirectory() as d:
            p = takes.write_take(t, Path(d) / "REC_000.csv")
            back = takes.read_take(p)
        self.assertEqual(back.joints, [2, 5])
        self.assertEqual(back.times, t.times)
        self.assertAlmostEqual(back.rows[-1][0], 40.0)
        self.assertAlmostEqual(back.rows[0][1], -12.3)          # tenths of a degree
        self.assertEqual(back.meta["rec.source"], "joints")
        self.assertEqual(back.meta["rec.names"], "J2_shoulder,Head_pitch")

    def test_header_reads_like_orchestron(self) -> None:
        # rec2seq.py reads each '# key=value' with ([\w.]+)=(\S*): no value may hold a space
        t = ramp_take()
        t.meta.update({"robot": "Can Bench", "rec.end": "time limit"})
        text = takes.format_take(t)
        meta = {}
        for line in text.splitlines():
            if line.startswith("#"):
                meta.update(re.findall(r"([\w.]+)=(\S*)", line))
        self.assertEqual(meta["robot"], "Can_Bench")
        self.assertEqual(meta["rec.end"], "time_limit")
        self.assertEqual(meta["rec.frames"], "101")
        self.assertIn("ms,j2", text)

    def test_sbus_take_is_refused_with_a_pointer(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "REC_001.csv"
            p.write_text("# rec.rateHz=50\nms,ch1,ch3\n0,992,992\n20,993,990\n", encoding="utf-8")
            with self.assertRaisesRegex(takes.TakeError, "rec2seq"):
                takes.read_take(p)

    def test_names_and_listing(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(takes.next_take_path(Path(d)).name, "REC_000.csv")
            takes.write_take(ramp_take(), Path(d) / "REC_000.csv")
            time.sleep(0.02)
            takes.write_take(ramp_take(), takes.next_take_path(Path(d)))
            self.assertEqual([p.name for p in takes.list_takes(Path(d))], ["REC_001.csv", "REC_000.csv"])

    def test_pose_at_and_peak_speed(self) -> None:
        t = ramp_take()                                       # 30 deg in 1 s
        self.assertAlmostEqual(t.pose_at(500)[0], 25.0, places=3)
        self.assertEqual(t.pose_at(-5)[0], 10.0)
        self.assertEqual(t.pose_at(5000)[0], 40.0)
        self.assertAlmostEqual(t.peak_speeds()[2], 30.0, delta=0.5)
        self.assertAlmostEqual(t.rate_hz, 100.0)

    def test_build_take_drops_silent_joints_and_fills_gaps(self) -> None:
        nan = math.nan
        rows = [[1.0, nan, nan], [nan, 2.0, nan], [3.0, 2.5, nan]]
        snap = {"joints": [{"n": 1, "label": "Base yaw", "min": -180, "max": 180},
                           {"n": 2, "label": "Shoulder", "min": -20, "max": 200}]}
        t = takes.build_take([1000, 1010, 1020], rows, snap)
        self.assertEqual(t.joints, [1, 2])                    # J3 never answered
        self.assertEqual(t.times, [0, 10, 20])
        self.assertEqual([r[0] for r in t.rows], [1.0, 1.0, 3.0])
        self.assertEqual([r[1] for r in t.rows], [2.0, 2.0, 2.5])
        self.assertEqual(t.meta["rec.names"], "Base_yaw,Shoulder")
        self.assertEqual(t.meta["rec.min"], "-1800,-200")
        self.assertIsNone(takes.build_take([0], [[1.0]], snap))


class RecordAndPlayTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimCanBench()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()
        self.link = JointLink()
        self.bot.set_telemetry_handler(self.link.on_telemetry)
        self.assertTrue(self.link.attach(self.bot))
        self.link.stream(20, 0xFF)
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self) -> None:
        self.link.close()
        self.bot.close()
        self.tmp.cleanup()
        profiles.active = profiles.base

    def test_records_a_hand_move_and_puts_the_rates_back(self) -> None:
        rec = takes.TakeRecorder(self.link)
        self.assertEqual(self.bot.get("loop.pollHz"), 20)
        rec.start()
        self.assertEqual(self.bot.get("loop.pollHz"), takes.POLL_HZ)     # torque-off joints read often
        self.assertEqual(self.sim._tele_hz, takes.TAKE_HZ)

        def hand() -> None:                                   # J2 from 0 to 45 deg over 0.6 s
            for i in range(61):
                self.sim.hand_move(2, i * 0.75)
                time.sleep(0.01)
        th = threading.Thread(target=hand)
        th.start()
        th.join()
        time.sleep(0.1)
        self.assertTrue(rec.status()["recording"])
        take = rec.stop(self.dir)
        self.assertIsNotNone(take)
        self.assertEqual(take.path.name, "REC_000.csv")
        self.assertEqual(self.bot.get("loop.pollHz"), 20)              # put back
        self.assertEqual(self.sim._tele_hz, 20)
        c = take.joints.index(2)
        self.assertLess(take.rows[0][c], 5.0)
        self.assertAlmostEqual(take.rows[-1][c], 45.0, delta=0.2)
        self.assertGreater(take.rate_hz, 60)
        self.assertEqual(takes.read_take(take.path).joints, take.joints)

    def test_play_moves_enabled_joints_through_the_take(self) -> None:
        self.link.enable(0x3F)
        player = takes.TakePlayer(self.link)
        take = ramp_take(2, 10.0, 40.0, 1.0, others={3: 5.0})
        msg = player.play(take)
        self.assertIn("J2, J3", msg)
        self.assertEqual(self.link.target_hz, takes.PLAY_HZ)
        self.assertTrue(wait_for(lambda: player.status()["state"] == "playing", timeout=3.0))
        self.assertTrue(wait_for(lambda: not player.running, timeout=4.0))
        self.assertEqual(player.status()["state"], "done")
        self.assertEqual(self.link.target_hz, TARGET_HZ)                # put back
        self.assertTrue(wait_for(lambda: abs(self.sim.j[2].pos - 40.0) < 0.5, timeout=2.0))
        self.assertAlmostEqual(self.sim.j[3].pos, 5.0, delta=0.5)

    def test_play_needs_torque_on(self) -> None:
        with self.assertRaisesRegex(takes.TakeError, "torque on"):
            takes.TakePlayer(self.link).play(ramp_take())

    def test_play_leaves_joints_with_torque_off_alone(self) -> None:
        self.link.enable(0b10)                                # J2 only
        player = takes.TakePlayer(self.link)
        play, notes = player.check(ramp_take(2, others={4: 30.0}))
        self.assertEqual(play, [2])
        self.assertIn("J4", " ".join(notes))

    def test_check_warns_when_the_take_is_faster_than_the_limit(self) -> None:
        self.link.enable(0x3F)
        self.link.set_param("joint.j2.maxVel", 60)
        fast = ramp_take(2, 0.0, 90.0, 0.5)                   # 180 deg/s
        _play, notes = takes.TakePlayer(self.link).check(fast)
        self.assertTrue(any("J2" in n and "60" in n for n in notes), notes)
        _play, notes = takes.TakePlayer(self.link).check(fast, speed=0.25)   # 45 deg/s: fine
        self.assertFalse(any("J2 moves" in n for n in notes), notes)

    def test_stop_and_estop_end_playing(self) -> None:
        self.link.enable(0x3F)
        player = takes.TakePlayer(self.link)
        player.play(ramp_take(2, 10.0, 60.0, 3.0))
        self.assertTrue(wait_for(lambda: player.status()["state"] == "playing", timeout=3.0))
        player.stop()
        self.assertTrue(wait_for(lambda: not player.running, timeout=1.0))
        self.assertEqual(player.status()["state"], "stopped")
        player.play(ramp_take(2, 60.0, 10.0, 3.0))
        self.assertTrue(wait_for(lambda: player.running, timeout=1.0))
        self.link.estop()
        self.assertTrue(wait_for(lambda: not player.running, timeout=2.0))
        self.assertEqual(player.status()["state"], "error")
        self.assertIn("E-STOP", player.status()["message"])     # torque stays on (CanBench 0.9.2)


if __name__ == "__main__":
    unittest.main()
