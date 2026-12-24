"""The main window's side of Orchestron 2.47.0 without a window: which tabs show, the mode and
status, TEST with its way out, pins, joint names, and the Events tab's editors on both firmwares.
Run: py -m unittest discover tests"""
from __future__ import annotations

import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import dearpygui.dearpygui as dpg  # noqa: E402

import app  # noqa: E402
import events_page as ep  # noqa: E402
import eventsini as ev  # noqa: E402
import profiles  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402
from sim_orchestron import CONTROL, IDLE, TEST, SimOrchestron  # noqa: E402

TOO_NEW = "2,Orchestron,T4VOC-301 R3.1.D,127,8"


def jobs() -> None:
    """What the io worker would do, here."""
    while not app.io_q.empty():
        app.io_q.get()()
        app.io_q.task_done()


class AppTest(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name)
        patch = mock.patch.object(Path, "home", lambda: self.home)     # not the real pins
        patch.start()
        self.addCleanup(patch.stop)
        app.state = app.AppState()
        ep.init(app.io_q.put, lambda: app.bot if app.link_is_up() else None, app.set_status,
                lambda: [p.key for p in app.state.params], lambda: None, app.joint_names,
                lambda: app.action_now("stop"))

    def tearDown(self) -> None:
        app._force_disconnect("")
        jobs()
        profiles.active = profiles.base

    def connect(self, sim):
        app._connect(sim)
        return sim

    def tabs(self) -> list[str]:
        shown = app.tabs_shown(app.state.connected, app.state.notice)
        return [t for t, on in shown.items() if on] + (["joints"] if app.LINK.attached else [])


class TabsTest(AppTest):
    ALL = ["tab_dash", "tab_actions", "tab_pad", "tab_events"]

    def test_2_tabs(self) -> None:
        self.assertEqual(self.tabs(), self.ALL)                     # nothing connected
        for sim, want in ((SimOrchestron("2.46.0"), self.ALL), (SimOrchestron("2.47.0"), self.ALL),
                          (SimCanBench(), [*self.ALL, "joints"]),
                          (SimOrchestron("2.47.0", who="1,Orchestron,T4CON,125,8"), self.ALL[:2]),
                          (SimOrchestron("2.47.0", who=TOO_NEW), []),
                          (SimOrchestron("2.47.0", who="1,Walker,B,511,8"), [])):
            with self.subTest(robot=sim.describe(), who=getattr(sim, "who", "")):
                self.connect(sim)
                self.assertEqual(self.tabs(), want)
                app._force_disconnect("")

    def test_1_too_new_asks_only_for_settings(self) -> None:
        sim = self.connect(SimOrchestron("2.47.0", who=TOO_NEW))
        self.assertIn("needs an update", app.state.notice)
        self.assertEqual({s[:2] for s in sim.sent}, {"KP", "KC", "KN"})
        self.assertGreater(len(app.state.params), 20)

    def test_1_status_line_names_the_board(self) -> None:
        self.connect(SimOrchestron("2.47.0"))
        self.assertIn("Orchestron on T4VOC-301 R3.1.D, fw 2.47.0", app.state.status)
        app._force_disconnect("")
        self.connect(SimOrchestron("2.46.0"))
        self.assertIn("Connected - Orchestron, fw 2.46.0", app.state.status)


class TestModeTest(AppTest):
    """4: TEST on screen, Stop and IDLE, leaving. 5: the status beside the mode."""

    def leave(self, what: str = "disconnect") -> str:
        app._job_leave(what)
        jobs()
        return app.state.leave_ask

    def test_5_mode_line(self) -> None:
        sim = self.connect(SimOrchestron("2.47.0"))
        self.assertEqual(app.mode_text(app.state.mode, app.state.droid_status), "Mode: CONTROL   Status: ON")
        self.assertEqual(app.mode_text(TEST, 6), "Mode: TEST   Status: PLAYING")
        self.assertEqual(app.mode_text(4, 42), "Mode: AUTONOMOUS   Status: 42")
        sim.playing = "wave"
        app.job_mode_poll()
        jobs()
        self.assertEqual(app.state.droid_status, 6)
        app._force_disconnect("")
        self.connect(SimOrchestron("2.46.0"))
        self.assertEqual(app.mode_text(TEST, None), "Mode: MANUAL")

    def test_4_in_test_is_seen_however_it_came(self) -> None:
        sim = SimOrchestron("2.47.0")
        sim.mode = TEST                                       # left there by an earlier session
        self.connect(sim)
        self.assertTrue(app.in_test())
        app.job_action("mode:control")
        jobs()
        self.assertFalse(app.in_test())
        sim.mode = TEST                                       # another PC's doing
        app.job_mode_poll()
        jobs()
        self.assertTrue(app.in_test())

    def test_4_manual_on_older_firmware_is_not_test(self) -> None:
        sim = self.connect(SimOrchestron("2.46.0"))
        sim.mode = TEST
        app.state.mode = TEST
        self.assertFalse(app.in_test())
        self.assertEqual(self.leave(), "")
        self.assertFalse(app.state.connected)

    def test_4_stop_and_idle_dont_wait_for_an_upload(self) -> None:
        sim = self.connect(SimOrchestron("2.47.0"))
        sim.mode, sim.playing = TEST, "wave"
        real, slow = sim._file, threading.Event()

        def file(rest: str) -> None:                          # a card that takes its time
            time.sleep(0.01)
            slow.set()
            real(rest)
        sim._file = file
        done = []
        up = threading.Thread(target=lambda: done.append(app.bot.write_file("events.ini", b"x" * 12000)))
        up.start()
        self.assertTrue(slow.wait(2))
        t0 = time.time()
        app.action_now("stop")
        while sim.playing and time.time() - t0 < 5:
            time.sleep(0.005)
        took = time.time() - t0
        self.assertFalse(sim.playing)
        self.assertEqual(done, [], "the upload was over already")
        self.assertLess(took, 0.5)
        up.join(20)

    def test_4_disconnecting_in_test_asks(self) -> None:
        sim = self.connect(SimOrchestron("2.47.0"))
        sim.mode = TEST                                       # not noticed yet: it is asked afresh
        self.assertEqual(self.leave(), "disconnect")
        self.assertTrue(app.state.connected)
        app.job_leave_test("disconnect")
        jobs()
        self.assertEqual((sim.mode, app.state.connected), (IDLE, False))
        self.assertEqual(app.state.status, "Disconnected")

    def test_4_a_refused_idle_keeps_the_link(self) -> None:
        sim = self.connect(SimOrchestron("2.47.0"))
        sim.mode = TEST
        with mock.patch.object(sim, "run", lambda text: "no"):
            app.job_leave_test("close")
            jobs()
        self.assertTrue(app.state.connected and not app.state.close_now)
        self.assertIn("couldn't leave TEST - no", app.state.status)

    def test_4_staying_and_a_lost_link_say_so(self) -> None:
        sim = self.connect(SimOrchestron("2.47.0"))
        sim.mode = TEST
        self.leave()
        app._leave("disconnect")
        self.assertIn("stays in it", app.state.status)
        self.assertEqual(sim.mode, TEST)
        sim = self.connect(SimOrchestron("2.47.0"))
        sim.mode = TEST
        app._read_mode()
        sim.answers = False                                   # hangs: nothing to ask, so go
        with mock.patch.object(app.bot.proto, "request_telemetry", side_effect=app.ProtocolError("no reply")):
            self.assertEqual(self.leave("close"), "")
        self.assertTrue(app.state.close_now)
        self.assertIn("stays in it", app.state.status)

    def test_4_not_in_test_leaves_at_once(self) -> None:
        sim = self.connect(SimOrchestron("2.47.0"))
        self.assertEqual(sim.mode, CONTROL)
        self.assertEqual(self.leave(), "")
        self.assertEqual((app.state.connected, app.state.status), (False, "Disconnected"))


class PinsAndNamesTest(AppTest):
    def test_6_old_pins_work_and_stay_as_written(self) -> None:
        folder = self.home / ".droid_config"
        folder.mkdir()
        pins = '{"controls": ["mode:manual", "set:servo.s1.home=80"]}'
        (folder / "controls_Orchestron.json").write_text(pins, encoding="utf-8")
        for version, word in (("2.47.0", "test"), ("2.46.0", "manual")):
            with self.subTest(version=version):
                sim = self.connect(SimOrchestron(version))
                self.assertEqual(app.state.controls, ["mode:manual", "set:servo.s1.home=80"])
                self.assertEqual(app._control_label("mode:manual"), f"Mode {word.upper()}")
                for command in app.state.controls:
                    app.job_action(command)
                    jobs()
                    self.assertIn("ok", app.state.confirm)
                self.assertEqual(sim.mode, TEST)
                app.pin_control("mode:test")                  # it is there already
                self.assertEqual(len(app.state.controls), 2)
                self.assertEqual((folder / "controls_Orchestron.json").read_text(encoding="utf-8"), pins)
                app._force_disconnect("")
        self.connect(SimOrchestron("2.47.0"))
        app.unpin_control("mode:test")
        self.assertEqual(app.state.controls, ["set:servo.s1.home=80"])

    def test_7_names_beside_the_joints(self) -> None:
        sim = SimOrchestron("2.47.0")
        sim.names[0] = "jaw"
        self.connect(sim)
        self.assertEqual(app.joint_names(), {"s1": "jaw"})
        app.job_set_text(1, "neck")
        jobs()
        self.assertEqual(app.joint_names(), {"s1": "jaw", "s2": "neck"})
        app._force_disconnect("")
        self.connect(SimCanBench())                           # as before: its own Joints tab names them
        named = next(t for t in app.state.texts if t.key.endswith(".name"))
        app.job_set_text(named.id, "elbow")
        jobs()
        self.assertIn("elbow", [t.value for t in app.state.texts])
        self.assertEqual(app.joint_names(), {})


class EventsTabTest(AppTest):
    INI = b"[events]\r\nmode.manual = stopseq\r\npad.1 = mode:manual, when=mode.manual|control\r\n"

    def setUp(self) -> None:
        super().setUp()
        dpg.create_context()
        self.addCleanup(dpg.destroy_context)
        with dpg.window(tag="w"):
            ep.build()

    def load(self, version: str):
        sim = SimOrchestron(version)
        sim.files["events.ini"] = self.INI
        self.connect(sim)
        ep.job_load()
        jobs()
        return sim, [n for n, _l in ep.S.doc.rules()]

    def test_8_editor_speaks_the_robots_words(self) -> None:
        for version, word, extra in (("2.46.0", "manual", []), ("2.47.0", "test", ["autonomous"])):
            with self.subTest(version=version):
                _sim, rules = self.load(version)
                ep._open_rule_editor(rules[0])
                self.assertEqual(ep._rule_from_editor().trigger.mode, word)
                self.assertEqual(dpg.get_item_configuration("re_mode")["items"],
                                 ["idle", word, "control", "auto", *extra])
                self.assertEqual(ep._arg_choices("mode"), ev.mode_actions(ep.S.words))
                self.assertEqual("test" in ep._arg_choices("mode"), False)
                ep._open_rule_editor(rules[1])
                rule = ep._rule_from_editor()
                self.assertEqual(rule.when_modes, [word, "control"])
                self.assertEqual(rule.actions, ["mode:manual"])        # kept, not turned into another
                app._force_disconnect("")

    def test_8_an_old_file_opened_offline(self) -> None:
        self.connect(SimOrchestron("2.47.0"))
        app._force_disconnect("")
        path = self.home / "e.ini"
        for text, last, words in ((self.INI, ev.MODES, ev.MODES), (self.INI, ev.MODES_TEST, ev.MODES_TEST),
                                  (b"[events]\nmode.test = home\n", ev.MODES, ev.MODES_TEST)):
            path.write_bytes(text)
            ep.S.last_words = last
            ep._open_file(str(path))
            self.assertIs(ep.S.words, words)

    def test_8_saving_puts_the_file_in_the_robots_words(self) -> None:
        new = b"[events]\nmode.test = stopseq\npad.2 = set:joint.s1.home=80\n"
        for version, has in (("2.46.0", b"mode.manual"), ("2.47.0", b"mode.test")):
            with self.subTest(version=version):
                sim, _rules = self.load(version)
                path = self.home / "n.ini"
                path.write_bytes(new)
                ep._open_file(str(path))
                ep.job_save()
                jobs()
                self.assertIn(has, sim.files["events.ini"])
                self.assertEqual(sim._problems, [])
                app._force_disconnect("")


if __name__ == "__main__":
    unittest.main()
