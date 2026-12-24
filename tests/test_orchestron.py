"""Orchestron 2.47.0 (link format 1) beside 2.46.0 and the other robots: who it is, modes, status,
frame sizes, names, events.ini, cli.py and bridge.py. The numbers in the test names are the points
of the firmware's docs/UNIFIED_LINK.md section 12. The window: test_orchestron_app.py.
Run: py -m unittest discover tests"""
from __future__ import annotations

import contextlib
import io
import sys
import threading
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import bridge  # noqa: E402
import cli  # noqa: E402
import compat  # noqa: E402
import eventsini as ev  # noqa: E402
import profiles  # noqa: E402
from client import RobotClient  # noqa: E402
from framing import FrameReader  # noqa: E402
from profiles.identity import FEAT_EVENTS, FEAT_STATUS, FEAT_TEXTS, Identity  # noqa: E402
from protocol import ProtocolError  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402
from sim_orchestron import AUTO, CONTROL, IDLE, TEST, SimOrchestron  # noqa: E402
from sim_rx80b import SimRx80b  # noqa: E402
from transport import TransportError  # noqa: E402

# What the firmware's own WritePing() (src/serial/LinkFormat.cpp, 2.47.0) printed for its three boards
KP_247 = ["24700,1,Orchestron,T4VOC-301 R3.1.D,127,8", "24700,1,Orchestron,T4VOC-300 R3.0,127,8",
          "24700,1,Orchestron,T4VOC-20B (V2),127,8"]
TELE_247 = 262365            # its kTeleImplemented


def connect(sim) -> RobotClient:
    bot = RobotClient(sim)
    bot.open()
    bot.refresh_params()
    return bot


class SimTest(unittest.TestCase):
    def link(self, sim) -> RobotClient:
        bot = connect(sim)
        self.addCleanup(bot.close)
        return bot

    def tearDown(self) -> None:
        profiles.active = profiles.base


class IdentityTest(SimTest):
    """1: the robot by its <KP>. 2: features. Everything older: as before."""

    def test_1_the_firmwares_own_answer(self) -> None:
        for text in KP_247:
            who = Identity.parse(text.split(","))
            self.assertEqual((who.version, who.format, who.name, who.features, who.joints),
                             (24700, 1, "Orchestron", 127, 8))
            self.assertEqual(who.board, text.split(",")[3])
            self.assertTrue(who.new_kind)
        self.assertEqual(SimOrchestron("2.47.0").who, KP_247[0].partition(",")[2])

    def test_1_every_robot_comes_up_as_itself(self) -> None:
        for make, name, version, joints in (
                (lambda: SimOrchestron("2.46.0"), "Orchestron", 24600, False),
                (lambda: SimOrchestron("2.47.0"), "Orchestron", 24700, False),
                (SimCanBench, "CanBench", None, True), (SimRx80b, "RX-80B", None, True)):
            with self.subTest(name=name, version=version):
                bot = self.link(make())
                self.assertEqual(profiles.active.NAME, name)
                self.assertEqual(hasattr(profiles.active, "JOINTS"), joints)
                if version:
                    self.assertEqual(bot.who.version, version)
                self.assertTrue(profiles.shows(FEAT_EVENTS))

    def test_1_t4_imu_by_its_settings_as_before(self) -> None:
        sim = SimOrchestron("2.46.0")
        sim.version, sim.settings = 10300, [["ctrl.kp", 1, 0, 9, 1, ""], ["imu.rate", 1, 0, 9, 1, ""]]
        self.link(sim)
        self.assertIs(profiles.active, profiles.t4imu)

    def test_1_setting_names_dont_decide_when_kp_says_who(self) -> None:
        # joint.* alone is CanBench's sign: an old one is found by it, a 2.47 Orchestron must not be
        self.assertIs(profiles.detect({"joint", "fx"}), profiles.canbench)
        self.assertIs(profiles.detect({"joint", "fx"}, Identity(24600)), profiles.canbench)
        who = Identity.parse(KP_247[0].split(","))
        for names in ({"joint", "fx"}, {"ctrl"}, set()):
            self.assertEqual(profiles.detect(names, who).NAME, "Orchestron")

    def test_1_a_sweep_without_a_ping_asks_first(self) -> None:
        bot = self.link(SimOrchestron("2.47.0"))        # refresh_params() only, no ping()
        self.assertEqual(profiles.active.NAME, "Orchestron")
        self.assertEqual(bot.who.board, "T4VOC-301 R3.1.D")

    def test_1_newer_format_or_unknown_name_is_settings_only(self) -> None:
        for who, says in (("2,Orchestron,T4VOC-301 R3.1.D,127,8", "needs an update"),
                          ("1,Walker,T4X,127,8", "Walker"), ("1,CanBench,T4CON,127,6", "CanBench")):
            with self.subTest(who=who):
                bot = self.link(SimOrchestron("2.47.0", who=who))
                self.assertIn(says, profiles.active.SETTINGS_ONLY)
                self.assertEqual(profiles.active.FEATURES, 0)
                self.assertFalse(hasattr(profiles.active, "JOINTS"))
                self.assertGreater(len(bot.params), 20)
                bot.set("audio.mode", 0)
                self.assertEqual(bot.get("audio.mode"), 0)

    def test_1_a_later_field_is_ignored_and_bad_numbers_are_an_error(self) -> None:
        self.assertEqual(Identity.parse([*KP_247[0].split(","), "new"]).joints, 8)
        for bad in ("x", "24700,one,Orchestron,B,127,8", "24700,0,Orchestron,B,127,8"):
            with self.assertRaises(ValueError):
                Identity.parse(bad.split(","))

    def test_2_features(self) -> None:
        self.link(SimOrchestron("2.47.0", who="1,Orchestron,T4CON-101 R01C,1,8"))
        self.assertFalse(profiles.shows(FEAT_EVENTS) or profiles.shows(FEAT_TEXTS))
        self.assertEqual(profiles.active.TELEMETRY_MASK_IMPLEMENTED, TELE_247 & ~0x40000 & ~0x40)
        self.link(SimOrchestron("2.47.0"))
        self.assertTrue(profiles.shows(FEAT_EVENTS) and profiles.shows(FEAT_STATUS))
        self.assertEqual(profiles.active.TELEMETRY_MASK_IMPLEMENTED, TELE_247)


class ModesAndStatusTest(SimTest):
    """3: the modes' names and words. 5: the status."""

    def test_3_names(self) -> None:
        for version, names in (("2.46.0", ["IDLE", "MANUAL", "CONTROL", "AUTO"]),
                               ("2.47.0", ["IDLE", "TEST", "CONTROL", "AUTO", "AUTONOMOUS"])):
            sim = SimOrchestron(version)
            bot = self.link(sim)
            for number, name in enumerate(names):
                sim.mode = number
                self.assertEqual(bot.snapshot().mode_name, name)

    def test_3_either_word_works_on_both(self) -> None:
        for version, word in (("2.46.0", "manual"), ("2.47.0", "test")):
            for pinned in ("mode:manual", "mode:test", "MODE:Manual"):
                with self.subTest(version=version, pinned=pinned):
                    sim = SimOrchestron(version)
                    bot = self.link(sim)
                    self.assertEqual(bot.run_action(pinned), (True, "ok"))
                    self.assertEqual(sim.mode, TEST)
                    self.assertEqual(sim.sent[-1].lower(), f"ka,mode:{word}")

    def test_3_the_sound_mode_manual_stays(self) -> None:
        bot = self.link(SimOrchestron("2.47.0"))
        self.assertEqual(bot.command_for("audio:manual"), "audio:manual")

    def test_3_other_robots_get_what_was_typed(self) -> None:
        bot = self.link(SimCanBench())
        self.assertEqual(bot.command_for("mode:manual"), "mode:manual")
        self.assertEqual(bot.command_for("mode:test"), "mode:test")

    def test_5_status_beside_the_mode(self) -> None:
        sim = SimOrchestron("2.47.0")
        bot = self.link(sim)
        self.assertEqual(bot.snapshot().status, 1)
        sim.playing = "wave"
        self.assertEqual(bot.snapshot().status, 6)
        self.assertEqual(profiles.active.STATUS_NAMES[6], "PLAYING")
        sim.status = 42                                   # a number this version doesn't know
        self.assertEqual(bot.snapshot().status, 42)
        self.assertEqual(bot.snapshot().raw["s1"], 120)   # and the fields before it are in place
        self.assertEqual(bot.snapshot().raw["freeRam"], 300000)

    def test_5_two_snapshots_at_once(self) -> None:
        sim = SimOrchestron("2.47.0")
        bot = self.link(sim)
        held, real = [], sim.write

        def write(data: bytes) -> None:                      # answers only once both have asked
            held.append(data)
            if len(held) == 2:
                for d in held:
                    real(d)
        got: list = []
        with mock.patch.object(sim, "write", write):
            asks = [threading.Thread(target=lambda: got.append(bot.snapshot().raw["mode"])) for _ in range(2)]
            for t in asks:
                t.start()
            for t in asks:
                t.join(5)
        self.assertEqual(got, [CONTROL, CONTROL])
        self.assertFalse(bot.proto._tele_boxes)

    def test_5_a_failed_snapshot_leaves_nothing_waiting(self) -> None:
        bot = self.link(SimOrchestron("2.47.0"))
        with mock.patch.object(bot.t, "write", side_effect=TransportError("gone")), self.assertRaises(ProtocolError):
            bot.snapshot()
        self.assertFalse(bot.proto._tele_boxes)
        self.assertEqual(bot.snapshot().raw["mode"], CONTROL)

    def test_5_older_firmware_has_none(self) -> None:
        bot = self.link(SimOrchestron("2.46.0"))
        self.assertIsNone(bot.snapshot().status)
        self.assertLess(profiles.active.TELEMETRY_MASK_IMPLEMENTED, 0x100)   # it keeps 8 bits of a mask

    def test_5_a_snapshot_doesnt_go_to_the_stream_handler(self) -> None:
        bot = self.link(SimOrchestron("2.47.0"))
        got = []
        bot.set_telemetry_handler(got.append)
        self.assertEqual(bot.snapshot().raw["mode"], CONTROL)
        self.assertEqual(got, [])


class NamesTest(SimTest):
    """6: servo. and joint. are the same setting. 7: the joints' names."""

    def test_6_either_name_works_on_both(self) -> None:
        for version, own in (("2.46.0", "servo"), ("2.47.0", "joint")):
            with self.subTest(version=version):
                bot = self.link(SimOrchestron(version))
                self.assertIn(f"{own}.s1.home", bot.params)
                bot.set("servo.s1.home", 80)
                self.assertEqual(bot.get("joint.s1.home"), 80)
                self.assertEqual(bot.command_for("set:servo.s1.home=70"), f"set:{own}.s1.home=70")
                self.assertEqual(bot.command_for("set:joint.s1.home+=5"), f"set:{own}.s1.home+=5")
                self.assertEqual(bot.run_action("set:joint.s1.home=60")[0], True)

    def test_6_only_the_page_counts(self) -> None:
        keys = {"pin.servo.s1.enabled", "react.jaw.servo", "joint.s1.home"}
        for same in ("set:pin.servo.s1.enabled=1", "set:react.jaw.servo=2", "seq:servo.s1", "set:servo.s99.x=1"):
            self.assertEqual(compat.set_keys(same, keys), same)

    def test_6_pins_are_the_same_command(self) -> None:
        self.assertTrue(compat.same_command("mode:manual", "mode:test"))
        self.assertTrue(compat.same_command("set:servo.s1.home=80", "set:joint.s1.home=80"))
        self.assertFalse(compat.same_command("mode:manual", "mode:control"))
        self.assertFalse(compat.same_command("set:servo.s1.home=80", "set:joint.s1.home=81"))
        self.assertTrue(compat.command_in("mode:test", ["stop", "mode:manual"]))

    def test_7_names(self) -> None:
        sim = SimOrchestron("2.47.0")
        bot = self.link(sim)
        self.assertEqual([t.key for t in bot.texts()], [f"joint.s{n}.name" for n in range(1, 9)])
        bot.set_text(0, "jaw")
        self.assertEqual((sim.names[0], bot.text(0).value), ("jaw", "jaw"))
        with self.assertRaises(ProtocolError) as e:
            bot.set_text(1, "jaw")
        self.assertIn("another joint has that name", str(e.exception))
        self.assertEqual(self.link(SimOrchestron("2.46.0")).texts(), [])


class FramesTest(SimTest):
    """9: how much a frame may hold."""

    def test_9_upload_pieces(self) -> None:
        text = bytes(range(32, 127)) * 5
        for version, piece, longest in (("2.46.0", 28, 63), ("2.47.0", 61, 127)):
            with self.subTest(version=version):
                sim = SimOrchestron(version)
                bot = self.link(sim)
                bot.write_file("events.ini", text)
                self.assertEqual(sim.files["events.ini"], text)
                pieces = [len(b) // 2 for s in sim.sent if s.startswith("KFW,") for b in [s[4:]]]
                self.assertEqual(max(pieces), piece)
                self.assertLessEqual(max(map(len, sim.sent)), longest)
                self.assertEqual(sim.dropped, [])

    def test_9_a_too_long_frame_is_refused_here(self) -> None:
        long = "set:joint.s1.home=" + "0" * 50 + "80"        # 70 characters, 73 with KA,
        old, new = SimOrchestron("2.46.0"), SimOrchestron("2.47.0")
        with self.assertRaises(ProtocolError) as e:
            self.link(old).run_action(long)
        self.assertIn("it reads 63", str(e.exception))
        self.assertEqual(old.dropped, [])                    # not sent, rather than lost
        self.assertTrue(self.link(new).run_action(long)[0])

    def test_9_other_robots_have_no_limit_set(self) -> None:
        for sim in (SimCanBench(), SimRx80b()):
            self.assertIsNone(self.link(sim).proto.frame_max)

    def test_long_lines_come_in(self) -> None:
        body = "KT," + ",".join(["1500"] * 300)             # 1500 characters: 512 was the limit
        self.assertEqual(list(FrameReader().feed(f"<{body}>".encode())), [("frame", body)])


NEW = b"""[events]
mode.test = stopseq   ; test stays in a comment
ch1 low = set:joint.s1.home=80, when=mode.idle|test+audio.manual
[activity.look]
play = set:joint.s1.home=70
every = 30s
when = mode.test
[preset.calm]
joint.s1.easingSpeed = 20
""".decode()


class EventsFileTest(SimTest):
    """8: events.ini, on the robot and opened from the PC."""

    def test_8_both_words_are_read_and_kept(self) -> None:
        for word in ("manual", "test"):
            text = f"[events]\nmode.{word} = home\npad.1 = home, when=mode.{word}|control\n"
            doc = ev.EventsDoc(text)
            self.assertEqual([l.error for l in doc.lines if l.error], [])
            self.assertEqual(doc.text().replace("\r", ""), text)
            rules = [l.rule for _n, l in doc.rules()]
            self.assertEqual(rules[0].trigger.describe(ev.MODES_TEST), "mode changes to test")
            self.assertEqual(rules[1].describe_when(ev.MODES), "in manual / control")

    def test_8_test_isnt_offered_as_an_action(self) -> None:
        self.assertEqual(ev.mode_actions(ev.MODES_TEST), ["idle", "control", "auto"])
        self.assertEqual(ev.mode_actions(ev.MODES), ["idle", "manual", "control", "auto"])
        for bad in ("mode:test", "mode:manual"):
            with self.assertRaises(ev.EventsError):
                ev.check_action(bad, None, ev.MODES_TEST)
        with self.assertRaises(ev.EventsError):
            ev.check_action("mode:autonomous", None, ev.MODES)
        ev.check_action("mode:manual", None, ev.MODES)
        ev.check_action("mode:manual")                       # no robot known: up to 2.46.0 takes it
        ev.check_action("audio:manual", None, ev.MODES_TEST)  # the sound mode, not this one

    def test_8_the_robot_refuses_what_the_app_does(self) -> None:
        for version, words in (("2.46.0", ev.MODES), ("2.47.0", ev.MODES_TEST)):
            for line in ("pad.1 = mode:manual", "pad.1 = mode:test", "pad.1 = mode:autonomous", "pad.1 = mode:auto",
                         "mode.autonomous = home", "mode.manual = home", "pad.1 = home, when=mode.manual"):
                with self.subTest(version=version, line=line):
                    sim = SimOrchestron(version)
                    bot = self.link(sim)
                    bot.write_file("events.ini", f"[events]\n{line}\n".encode())
                    _rules, problems = bot.events_report(reload=True)
                    doc = ev.EventsDoc(f"[events]\n{line}\n")
                    here = [l.error for l in doc.lines if l.error] or doc.rule_problems(None, words)
                    self.assertEqual(bool(problems), bool(here), (problems, here))

    def test_8_a_new_file_fits_an_older_robot(self) -> None:
        for version, words in (("2.46.0", ev.MODES), ("2.47.0", ev.MODES_TEST)):
            with self.subTest(version=version):
                bot = self.link(SimOrchestron(version))
                doc = ev.EventsDoc(NEW)
                changed = doc.fit(words, bot.params)
                if version == "2.47.0":
                    self.assertEqual((changed, doc.text().replace("\r", "")), (0, NEW))
                else:
                    self.assertEqual(changed, 5)
                    self.assertIn("mode.manual = stopseq   ; test stays in a comment", doc.text())
                    self.assertIn("set:servo.s1.home=80, when=mode.idle|manual+audio.manual", doc.text())
                    self.assertNotIn("joint.", doc.text())
                bot.write_file("events.ini", doc.text().encode())
                self.assertEqual(bot.events_report(reload=True)[1], [])

    def test_8_the_files_words_when_offline(self) -> None:
        self.assertTrue(ev.EventsDoc(NEW).uses_new_modes())
        self.assertFalse(ev.EventsDoc("[events]\nmode.manual = home\nseq.x = 1\n").uses_new_modes())


class ConsoleToolsTest(SimTest):
    """cli.py and bridge.py on the same robots."""

    def cli(self, sim, *typed: str) -> str:
        out = io.StringIO()
        with mock.patch.object(cli, "SerialTransport", lambda *_a: sim), mock.patch("sys.argv", ["cli.py", "--port", "X"]), \
                mock.patch("builtins.input", side_effect=[*typed, EOFError]), contextlib.redirect_stdout(out):
            self.assertEqual(cli.main(), 0)
        return out.getvalue()

    def test_1_cli_names_the_robot(self) -> None:
        self.assertIn("profile: Orchestron on T4VOC-301 R3.1.D", self.cli(SimOrchestron("2.47.0"), "q"))
        self.assertIn("profile: Orchestron\n", self.cli(SimOrchestron("2.46.0"), "q"))

    def test_1_cli_too_new_is_settings_only(self) -> None:
        sim = SimOrchestron("2.47.0", who="2,Orchestron,B,127,8")
        out = self.cli(sim, "get audio.mode", "stream 10", "action stop", "q")
        self.assertIn("needs an update", out)
        self.assertEqual(sim.actions_run, [])
        self.assertFalse([s for s in sim.sent if s.startswith("KR10")])

    def test_4_cli_quitting_in_test(self) -> None:
        for answer, mode in (("", IDLE), ("n", TEST), (EOFError, TEST)):
            sim = SimOrchestron("2.47.0")
            sim.mode = TEST
            out = self.cli(sim, "q", *([] if answer is EOFError else [answer]))
            self.assertIn("The droid is in TEST", out)
            self.assertEqual(sim.mode, mode)
        for version, mode in (("2.46.0", TEST), ("2.47.0", AUTO)):
            sim = SimOrchestron(version)
            sim.mode = mode
            self.assertNotIn("in TEST", self.cli(sim, "q"))
            self.assertEqual(sim.mode, mode)

    def test_1_bridge_refuses_a_robot_without_joints(self) -> None:
        for who, says in ((None, "no joints"), ("2,Orchestron,B,511,8", "needs an update")):
            sim, out = SimOrchestron("2.47.0", who=who), io.StringIO()
            with mock.patch.object(bridge, "SerialTransport", lambda *_a: sim), contextlib.redirect_stdout(out):
                self.assertEqual(bridge.main(["--port", "X"]), 1)
            self.assertIn(says, out.getvalue())
            self.assertFalse(sim.is_open)
            self.assertFalse([s for s in sim.sent if s.startswith("KJ")])


if __name__ == "__main__":
    unittest.main()
