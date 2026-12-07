"""Takes on the board (CanBench 0.7.0): record, play, sequences, the log, <KFL> and <KJR>, against
sim_canbench.SimCanBench. Run: py -m unittest discover tests"""
from __future__ import annotations

import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import takeproc as tp  # noqa: E402
import takes  # noqa: E402
from client import RobotClient  # noqa: E402
from protocol import ProtocolError  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402


def wait_for(cond, timeout=4.0, step=0.02) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return cond()


class BoardTakesTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimCanBench()
        self.bot = RobotClient(self.sim)
        self.bot.open()

    def tearDown(self) -> None:
        self.bot.close()

    def torque_off(self) -> None:
        self.bot.joint_disable()
        self.assertTrue(wait_for(lambda: not self.sim.enabled_mask()))

    def record(self, joint=3, to=30.0) -> str:
        ok, msg = self.bot.run_action("rec:start")
        self.assertTrue(ok, msg)
        self.assertEqual(self.bot.board_takes().rec_state, 1)
        for i in range(30):
            self.sim.hand_move(joint, to * i / 29)
            time.sleep(0.01)
        time.sleep(0.1)
        ok, msg = self.bot.run_action("rec:toggle")
        self.assertTrue(ok, msg)
        self.assertTrue(wait_for(lambda: self.bot.board_takes().rec_file))
        return self.bot.board_takes().rec_file

    def test_play_leaves_out_joints_with_torque_off(self):
        # Max 2026-12-05: J5 couldn't be enabled, so the take was refused after loading and only
        # "loading" ever showed. 0.7.3 plays on the joints that are on and says which it left out.
        self.record(3, 20.0)
        ok, msg = self.bot.run_action("play:last")                  # every joint off: refused at once
        self.assertFalse(ok)
        self.assertEqual(msg, "no joint has torque on: tick Torque first")
        self.assertEqual(self.bot.board_takes().play_msg, msg)      # <KJR> carries it too
        self.bot.joint_enable(0b000111)                              # J1-J3 on, J4-J6 off
        ok, msg = self.bot.run_action("play:last")
        self.assertTrue(ok, msg)
        self.assertIn("; left out, torque off: J4 J5 J6", msg)
        st = self.bot.board_takes()
        self.assertEqual(st.play_mask, 0b000111)
        self.assertIn("lead-in", st.play_msg)
        self.assertIn(", then", st.play_msg)                         # a comma inside the last field
        self.assertTrue(wait_for(lambda: self.bot.board_takes().play_state == 0, timeout=6.0))
        self.assertEqual(self.bot.board_takes().play_msg, "REC_001.csv: done (left out, torque off: J4 J5 J6)")

    def test_actions_listed(self):
        cmds = [c for _g, _l, c in self.bot.actions()]
        for c in ("rec:toggle", "play:last", "log:toggle", "files"):
            self.assertIn(c, cmds)

    def test_record_writes_a_take_once_torque_is_off(self):
        self.bot.joint_enable(1)                         # J1 holding: the take waits
        self.bot.run_action("rec:start")
        for i in range(20):
            self.sim.hand_move(3, i)
            time.sleep(0.01)
        self.bot.run_action("rec:stop")
        time.sleep(0.1)
        st = self.bot.board_takes()
        self.assertEqual((st.rec_state, st.rec_file), (2, ""))
        self.assertIn("waiting", st.summary())
        self.torque_off()
        self.assertTrue(wait_for(lambda: self.bot.board_takes().rec_file == "REC/REC_001.csv"))
        take = takes.parse_take(self.bot.read_file("REC/REC_001.csv").decode())
        self.assertEqual(take.joints, [1, 2, 3, 4, 5, 6])
        self.assertEqual(take.times[0], 0)
        self.assertAlmostEqual(take.rows[-1][2], 19.0, delta=0.1)

    def test_listing_and_uploads_refused_with_torque_on(self):
        self.record()
        names = [n for n, _size in self.bot.card_files()]
        self.assertEqual(names, ["config.ini", "REC/REC_001.csv"])
        self.bot.joint_enable()
        with self.assertRaises(ProtocolError):
            self.bot.card_files()
        with self.assertRaises(ProtocolError):
            self.bot.write_file("sequences.ini", b"[sequence.a]\n")
        ok, msg = self.bot.run_action("files")
        self.assertFalse(ok)
        self.torque_off()
        self.bot.write_file("REC/REC_007.csv", b"ms,j1\n0,0\n100,10\n")
        big = b"[sequence.big]\n" + b"; padding\n" * 10000            # ~98 KB: over the old 32 KB, fine now
        self.bot.write_file("sequences.ini", big)
        self.assertIn(("sequences.ini", len(big)), self.bot.card_files())
        with self.assertRaises(ProtocolError):                     # over 128 KB
            self.bot.write_file("sequences.ini", b"x" * (tp.MAX_INI_BYTES + 1))
        self.assertIn(("REC/REC_007.csv", 17), self.bot.card_files())
        with self.assertRaises(ProtocolError):           # logs are read only, other names refused
            self.bot.write_file("LOG/LOG_001.csv", b"x")
        with self.assertRaises(ProtocolError):
            self.bot.write_file("../config.ini", b"x")

    def test_play_last_arrives_at_the_last_pose(self):
        self.record(3, 30.0)
        self.assertFalse(self.bot.run_action("play:last")[0])     # torque off: refused
        self.bot.joint_enable()
        ok, msg = self.bot.run_action("play:last")
        self.assertTrue(ok, msg)
        self.assertIn("REC_001.csv: lead-in", msg)
        self.assertFalse(self.bot.run_action("play:last")[0])     # already playing
        self.assertTrue(wait_for(lambda: self.bot.board_takes().play_state == 3))
        self.assertEqual(self.bot.joints()[2], 6)                  # mode PLAY
        self.assertEqual(self.bot.joint_targets([None, None, 50.0, None, None, None]), 0)  # the player has it
        self.assertTrue(wait_for(lambda: self.bot.board_takes().play_state == 0))
        self.assertTrue(wait_for(lambda: abs(self.sim.j[3].pos - 30.0) < 0.2))

    def test_stop_and_enable_end_a_play(self):
        self.record(2, 40.0)
        self.bot.joint_enable()
        self.bot.run_action("play:1")
        self.assertTrue(wait_for(lambda: self.bot.board_takes().play_state >= 2))
        self.bot.run_action("stop")
        self.assertEqual(self.bot.board_takes().play_state, 0)
        self.assertIn("Play REC_001.csv: stopped", self.sim.console)
        self.bot.run_action("play:REC_001")
        self.assertTrue(wait_for(lambda: self.bot.board_takes().play_state >= 2))
        self.bot.joint_enable(2)                                   # taken back
        self.assertTrue(wait_for(lambda: self.bot.board_takes().play_state == 0))

    def test_sequence_plays_with_named_joints_and_goes_home(self):
        self.sim.set_name(1, "Shoulder")
        m = tp.Motion([1, 2], {1: [(0, 0.0), (400, 15.0)], 2: [(0, 5.0), (600, 20.0)]}, name="nod", end="home")
        text = tp.sequence_ini(m).replace(" j2 ", " Shoulder ")
        self.bot.write_file("sequences.ini", text.encode())
        self.bot.joint_enable()
        self.assertFalse(self.bot.run_action("seq:nope")[0])
        ok, msg = self.bot.run_action("seq:Nod")
        self.assertTrue(ok, msg)
        self.assertTrue(wait_for(lambda: self.bot.board_takes().play_name == "Nod"))
        peak = 0.0
        while self.bot.board_takes().play_state:
            peak = max(peak, self.sim.j[2].pos)
            time.sleep(0.02)
        self.assertGreater(peak, 15.0)
        self.assertTrue(wait_for(lambda: abs(self.sim.j[2].pos) < 0.2))   # end = home (home 0)
        self.assertIn("Play Nod: done", self.sim.console)

    def test_log(self):
        self.bot.joint_enable()
        ok, msg = self.bot.run_action("log:start")
        self.assertTrue(ok, msg)
        time.sleep(0.2)
        self.assertTrue(self.bot.run_action("log:toggle")[0])
        self.torque_off()
        self.assertTrue(wait_for(lambda: self.bot.board_takes().log_file == "LOG/LOG_001.csv"))
        text = self.bot.read_file("LOG/LOG_001.csv").decode()
        self.assertIn("ms,tickUs,mode,follow,hostAgeMs,j1.goal,j1.eff", text)
        self.assertIn("j1.state,j1.glitch", text)          # CanBench 0.7.4's column


if __name__ == "__main__":
    unittest.main()
