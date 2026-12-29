"""The Motion tab without a window, against the simulated Orchestron 2.50.0: takes and logs listed, played
and saved, what plays, rec.source, AUTO from the robot's own list, and sequences.ini up and down.
Run: py -m unittest discover tests"""
from __future__ import annotations

import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import app  # noqa: E402
import events_page  # noqa: E402
import motion_page as mp  # noqa: E402
import profiles  # noqa: E402
import takes  # noqa: E402
from protocol import ProtocolError  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402
from sim_orchestron import AUTO, CONTROL, IDLE, SimOrchestron  # noqa: E402


class MotionTest(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name)
        for patch in (mock.patch.object(Path, "home", lambda: self.home),
                      mock.patch.object(takes, "TAKES_DIR", self.home / "takes")):
            patch.start()
            self.addCleanup(patch.stop)
        app.state = app.AppState()
        mp.S.__init__()
        self.sequences: list[str] = []
        mp.init(lambda: app.bot if app.link_is_up() else None, app.job_action, lambda: app.action_now("stop"),
                app.job_set, app.joint_names, lambda names: setattr(self, "sequences", names))

    def tearDown(self) -> None:
        app._force_disconnect("")
        self.jobs()
        profiles.active = profiles.base

    def jobs(self) -> None:
        while not app.io_q.empty():
            app.io_q.get()()
            app.io_q.task_done()

    def wait(self, cond, what: str = "") -> None:
        end = time.time() + 5
        while not cond():
            self.assertLess(time.time(), end, f"timed out {what} {mp.S.note}")
            time.sleep(0.005)

    def done(self) -> str:
        """The note once the job on its thread has ended."""
        self.wait(lambda: not mp.S.busy)
        return mp.S.note

    def connect(self, version: str = "2.50.0", **kw) -> SimOrchestron:
        sim = SimOrchestron(version, **kw)
        app._connect(sim)
        return sim

    def poll(self) -> None:
        mp._poll(app.bot, True)


class TakesTest(MotionTest):
    def test_list_play_and_save(self) -> None:
        sim = self.connect()
        mp.list_card()
        self.assertEqual(self.done(), "On the card: 2 takes, 1 logs")
        self.assertEqual([n for n, _s in mp.S.card], ["REC/REC_004.csv", "REC/REC_003.csv", "LOG/LOG_001.csv"])
        mp.play_take("REC/REC_004.csv")
        self.jobs()
        self.assertEqual(sim.actions_run[-1], "play:REC_004")
        self.poll()
        self.assertEqual(mp.play_text(), "to the first pose of REC_004 0:00 / 0:12")
        sim.take = (sim.take[0], sim.take[1] - 5.4, *sim.take[2:])            # five seconds on
        self.poll()
        self.assertEqual(mp.play_text(), "playing REC_004 0:05 / 0:12")
        self.assertIn("(s1)", mp.takes_text())
        mp.list_card()
        self.assertIn("busy", self.done())                                   # refused while it plays
        app.job_action("stopseq")
        self.jobs()
        self.poll()
        self.assertEqual((mp.play_text(), mp.takes_text()),
                         ("", "nothing records or plays     last: REC_004: stopped"))

        for name, where in (("REC/REC_003.csv", "board_REC_003.csv"), ("LOG/LOG_001.csv", "logs/LOG_001.csv")):
            mp.save_file(name)
            self.assertIn("Saved " + name, self.done())
            self.assertEqual((takes.takes_dir() / where).read_bytes(), sim.files[name])
        sim.files["REC/REC_003.csv"] = b"another"                            # a file already there is kept
        mp.save_file("REC/REC_003.csv")
        self.done()
        self.assertEqual((takes.takes_dir() / "board_REC_003_2.csv").read_bytes(), b"another")
        del sim.files["REC/REC_003.csv"]
        mp.save_file("REC/REC_003.csv")
        self.assertIn("isn't on the card any more", self.done())

    def test_cancel_and_a_lost_link(self) -> None:
        sim = self.connect()
        sim.files["REC/REC_004.csv"] = b"x" * 200000
        for stop in (lambda: setattr(mp.S, "cancel", True), lambda: app._force_disconnect("")):
            mp.save_file("REC/REC_004.csv")
            self.wait(lambda: "%" in mp.S.busy)
            stop()
            self.assertIn("Saving REC/REC_004.csv: ", self.done())
            self.assertFalse((takes.takes_dir() / "board_REC_004.csv").exists())

    def test_the_list_is_asked_again_when_forgotten(self) -> None:
        sim = self.connect()
        real, asked = sim._file, []

        def forget_once(rest: str) -> None:
            if rest == "T1" and not asked:
                asked.append(rest)
                sim._listed = (0.0, [])
            real(rest)
        sim._file = forget_once
        self.assertEqual(len(app.bot.takes_and_logs()), 3)
        sim._file = lambda rest: sim._error(0, 1) if rest == "T1" else real(rest)
        with self.assertRaises(ProtocolError):
            app.bot.takes_and_logs()

    def test_record_source_and_play_last(self) -> None:
        sim = self.connect()
        self.assertEqual(mp.value_of("rec.source"), 0)
        mp.pick_value("rec.source", 2)
        self.assertEqual(mp.value_of("rec.source"), 2)                       # at once, before the robot has it
        self.jobs()
        self.assertEqual(sim._setting("rec.source")[1], 2)
        for command in ("play:last", "rec:start", "rec:stop", "play:last"):
            app.job_action(command)
            self.jobs()
        self.poll()
        self.assertEqual((mp.S.takes.rec_file, mp.S.takes.play_name), ("REC/REC_000.csv", "REC_000"))

    def test_older_firmware_and_canbench_are_not_asked(self) -> None:
        for sim in (SimOrchestron("2.46.0"), SimOrchestron("2.47.0"), SimCanBench()):
            app._connect(sim)
            self.assertFalse(mp.S.has_takes or mp.S.has_auto)
            self.assertEqual(mp.S.algorithms, [])
            mp._ask(True)
            self.assertFalse(mp.S.polling)
            self.assertEqual(mp.play_text(), "")
            app._force_disconnect("")


class AutoTest(MotionTest):
    def test_the_robots_own_list(self) -> None:
        sim = self.connect()
        labels = [mp.algorithm_label(n) for n, _name in mp.S.algorithms]
        self.assertEqual(labels[-1], "9  tail wag")                          # one this app never heard of
        self.assertEqual(len(labels), 5)
        mp.pick_algorithm(labels[-1])
        self.jobs()
        self.assertEqual(sim._setting("auto.algorithm")[1], 9)
        self.assertEqual(sim.actions_run, [])                                # picking doesn't start it
        mp.toggle_auto()
        self.jobs()
        self.assertEqual((sim.mode, sim.actions_run), (AUTO, ["auto:on"]))
        self.poll()
        self.assertIn("9  tail wag", mp.auto_text())
        self.assertIn("s1, s2, visor", mp.auto_text())
        mp.pick_algorithm(labels[1])                                         # while it runs: at once
        self.jobs()
        self.assertEqual(sim._algorithm(), (2, "spring"))
        self.assertEqual(sim.actions_run, ["auto:on", "auto:on"])
        mp.toggle_auto()
        self.jobs()
        self.assertEqual(sim.mode, CONTROL)
        self.poll()
        self.assertEqual(mp.auto_text(), "AUTO is off. It would do 2, spring")

    def test_an_algorithm_it_hasnt_got(self) -> None:
        self.connect()
        self.assertEqual(mp.algorithm_label(77), "77  (not on this droid)")

    def test_canbench_has_no_list(self) -> None:
        app._connect(SimCanBench())
        self.assertEqual(app.bot.auto_algorithms(), [])


class SequencesTest(MotionTest):
    BIG = b"".join(b"; %060d\r\n" % n for n in range(2000)) + b"[sequence.big]\r\ns0 = 0 s1 90\r\n"

    def test_down_and_up_again(self) -> None:
        sim = self.connect()
        before = sim.files["sequences.ini"]
        mp.load_from_robot()
        self.assertIn("2 sequences", self.done())
        self.assertEqual(self.sequences, ["wave", "nod"])
        mp.save_to_robot()
        self.assertIn("Saved sequences.ini on the robot", self.done())
        self.assertEqual(sim.files["sequences.ini"], before)
        mp.change(mp.seqfile.add_line(mp.S.file.text, "nod", mp.step_line("move to", 500, "headYaw", 20, 800)))
        self.assertTrue(mp.edited())
        mp.save_to_robot()
        self.done()
        self.assertFalse(mp.edited())
        self.assertEqual(sim.files["sequences.ini"], before + b"s2 = 500 headYaw 20 800\r\n")

    def test_size_by_version(self) -> None:
        self.assertTrue(32768 < len(self.BIG) < 131072)
        for version, goes in (("2.50.0", True), ("2.47.0", False), ("2.46.0", False)):
            with self.subTest(version):
                sim = self.connect(version)
                before = sim.files["sequences.ini"]
                mp._put_file(self.BIG, "x")
                mp.save_to_robot()
                self.assertIn("Saved" if goes else "this robot takes 32 KB", self.done())
                self.assertEqual(sim.files["sequences.ini"], self.BIG if goes else before)
                app._force_disconnect("")
        sim = self.connect()
        mp._put_file(self.BIG + b";" * 131072, "x")
        mp.save_to_robot()
        self.assertIn("takes 128 KB", self.done())

    def test_unsaved_edits_are_asked_for_once(self) -> None:
        self.connect()
        mp.set_text("[sequence.mine]\ns0 = 0 s1 90\n")
        mp.load_from_robot()
        self.assertIn("press it again", mp.S.note)
        self.assertIn("mine", mp.S.file.text)
        mp.load_from_robot()
        self.assertIn("Read sequences.ini", self.done())
        self.assertNotIn("mine", mp.S.file.text)

    def test_checked_with_the_robots_names_and_takes(self) -> None:
        sim = SimOrchestron("2.50.0")
        sim.names[2] = "wrist"
        app._connect(sim)
        mp.set_text("[sequence.a]\ns0 = 0 wrist 90\ns1 = 0 elbow 90\ns2 = 0 take REC_099\n")
        mp.list_card()
        self.done()
        mp.check_now()
        self.assertEqual([n for n, _t in mp.S.problems], [3, 4])
        app._force_disconnect("")
        mp.check_now()                                                       # without a robot: can't know
        self.assertEqual([t for _n, t in mp.S.problems][0],
                         "wrist works only if a servo on the robot has that name")

    def test_joints_that_are_off(self) -> None:
        self.connect()
        for key, value in (("joint.s1.enabled", 1), ("joint.s2.enabled", 0), ("joint.headPitch.enabled", 1),
                           ("joint.headRoll.enabled", 0), ("joint.topRing.enabled", 1), ("serial.head.enabled", 1)):
            self.assertIn(key, app.bot.params)
            app.bot.set(key, value)
        absent = mp.absent_joints()
        self.assertLessEqual({"s2", "headPitch", "headRoll"}, absent)         # the head needs both
        self.assertFalse(absent & {"s1", "topRing", "visor"})
        mp.set_text("[sequence.a]\ns0 = 0 s2 90\n[sequence.b]\ns0 = 0 s2 90\ns1 = 0 s1 90\n")
        mp.check_now()
        self.assertEqual([n for n, _t in mp.S.problems], [1])
        app._force_disconnect("")
        self.assertEqual(mp.absent_joints(), set())

    def test_files_on_the_pc(self) -> None:
        path = self.home / "s.ini"
        path.write_bytes(b"[sequence.a]\ns0 = 0 s1 9\n")
        mp.open_file(str(path))
        self.assertFalse(mp.edited())
        mp.store_file(str(self.home / "t.ini"))
        self.assertEqual((self.home / "t.ini").read_bytes(), path.read_bytes())
        mp.open_file(str(self.home / "none.ini"))
        self.assertIn("Can't open", mp.S.note)

    def test_steps(self) -> None:
        for args, want in ((("move to", 0, "s1  jaw", 90, 500), "s3 = 0 s1 90 500"), (("move by", 9, "visor", -2.5, 0), "r3 = 9 visor -2.5"),
                           (("sound (B)", 5, "1001", 0, 9), "s3 = 5 audioB 1001"), (("sequence", 5, "nod", 0, 9), "s3 = 5 seq nod"),
                           (("take", 5, "REC_003", 0, 9), "s3 = 5 take REC_003")):
            self.assertEqual(mp.step_line(*args)(3), want)
        with self.assertRaises(ValueError):
            mp.step_line("take", 0, " ", 0, 0)


class EventsFromTheRobotTest(MotionTest):
    def test_the_events_tab_offers_the_robots_algorithms(self) -> None:
        events_page.init(app.io_q.put, lambda: app.bot if app.link_is_up() else None, app.set_status,
                         lambda: [], lambda: None)
        self.connect()
        events_page.job_load()
        self.jobs()
        self.assertEqual(events_page._arg_choices("auto")[-1], "on,9  tail wag")
        app._force_disconnect("")
        self.assertEqual(events_page._arg_choices("auto"), ["on", "off"])


class SimTest(MotionTest):
    def test_refusals(self) -> None:
        sim = self.connect()
        for command, why in (("play:REC_099", "no such take"), ("play:last", "nothing recorded"),
                             ("auto:on,0", "1-255"), ("log:play", "log must be"), ("homemotors", "no motor")):
            ok, msg = app.bot.run_action(command)
            self.assertFalse(ok)
            self.assertIn(why, msg)
        sim.mode = IDLE
        self.assertEqual(app.bot.run_action("play:REC_003"), (False, "IDLE mode"))


if __name__ == "__main__":
    unittest.main()
