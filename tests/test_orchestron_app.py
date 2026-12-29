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
import pad_page  # noqa: E402
import profiles  # noqa: E402
from pad import PadButton  # noqa: E402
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
                lambda: app.action_now("stop"), app._until_stop)
        pad_page.init(app._pad_action, app._pad_play_state, stop_robot=app._pad_stop)

    def tearDown(self) -> None:
        app._force_disconnect("")
        jobs()
        profiles.active = profiles.base

    def wait(self, cond, what: str = "") -> None:
        end = time.time() + 5
        while not cond():
            self.assertLess(time.time(), end, f"timed out {what}")
            time.sleep(0.005)

    def connect(self, sim):
        app._connect(sim)
        return sim

    def tabs(self) -> list[str]:
        shown = app.tabs_shown(app.state.connected, app.state.notice)
        return [t for t, on in shown.items() if on] + (["joints"] if app.LINK.attached else [])


class TabsTest(AppTest):
    ALL = ["tab_dash", "tab_actions", "tab_pad", "tab_events", "tab_motion"]

    def test_2_tabs(self) -> None:
        self.assertEqual(self.tabs(), self.ALL)                     # nothing connected
        for sim, want in ((SimOrchestron("2.46.0"), self.ALL), (SimOrchestron("2.47.0"), self.ALL),
                          (SimOrchestron("2.50.0"), self.ALL),          # no Joints tab: no <KJ> joints
                          (SimCanBench(), [*self.ALL[:4], "joints"]),   # takes and AUTO on its Joints tab
                          (SimOrchestron("2.50.0", who="1,Orchestron,T4CON,641,8"), [*self.ALL[:2], "tab_motion"]),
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
        self.assertEqual(app.state.leave_ask, "close")         # the dialog comes back, with the reason
        self.assertIn("no", app.state.leave_why)

    def test_4_staying_and_a_lost_link_say_so(self) -> None:
        sim = self.connect(SimOrchestron("2.47.0"))
        sim.mode = TEST
        self.leave()
        app._leave("disconnect")
        self.assertIn("stays in it", app.state.status)
        self.assertEqual(sim.mode, TEST)

    def test_4_no_answer_in_test_still_asks(self) -> None:
        sim = self.connect(SimOrchestron("2.47.0"))
        sim.mode = TEST
        app._read_mode()
        real, gone = app.bot.proto.request_telemetry, app.ProtocolError("no reply")
        with mock.patch.object(app.bot.proto, "request_telemetry", side_effect=[gone, real()]):
            self.assertEqual((self.leave("close"), app.state.leave_why), ("close", ""))     # one lost reply
        with mock.patch.object(app.bot.proto, "request_telemetry", side_effect=gone):
            self.assertEqual(self.leave("close"), "close")
        self.assertIn("isn't answering", app.state.leave_why)
        self.assertTrue(app.state.connected and not app.state.close_now)
        app._leave("close")                                   # "Stay in TEST and close" needs no answer
        self.assertTrue(app.state.close_now)

    def test_4_no_answer_outside_test_leaves_at_once(self) -> None:
        self.connect(SimOrchestron("2.47.0"))
        with mock.patch.object(app.bot.proto, "request_telemetry", side_effect=app.ProtocolError("no reply")) as ask:
            self.assertEqual(self.leave("close"), "")
        self.assertEqual(ask.call_count, 1)
        self.assertTrue(app.state.close_now)

    def in_test_mode(self):
        sim = self.connect(SimOrchestron("2.47.0"))
        sim.mode = TEST
        app._read_mode()
        sim.actions_run.clear()
        return sim

    def test_4_stop_and_idle_drop_what_still_waits(self) -> None:
        for press, go in (("stop", app.action_now), ("mode:idle", app.action_now), ("stop", lambda _c: pad_page._stop())):
            with self.subTest(press=press):
                sim = self.in_test_mode()
                app.job_action("seq:wave")                    # clicked while the queue is held up
                ep.job_test(["seq:nod", "seq:wave"])
                go(press)
                self.wait(lambda: sim.actions_run, press)
                jobs()
                self.assertEqual(sim.actions_run, [press])
                self.assertIn("not sent", app.state.status)
                app.job_action("seq:wave")                    # asked for after it: as always
                jobs()
                self.assertEqual(sim.actions_run, [press, "seq:wave"])
                app._force_disconnect("")

    def test_4_stop_beats_an_action_waiting_for_the_link(self) -> None:
        sim = self.in_test_mode()
        lock = app.bot.proto._lock
        with lock:                                            # another request is under way
            app.job_action("seq:wave")
            worker = threading.Thread(target=jobs)
            worker.start()                                    # past the queue, waiting for its turn
            time.sleep(0.05)
            app.action_now("stop")
        self.wait(lambda: sim.actions_run, "stop")
        worker.join(5)
        self.assertEqual(sim.actions_run, ["stop"])

    def test_4_stop_and_idle_end_a_pad_button(self) -> None:
        ends = {"stop": lambda: app.action_now("stop"), "idle": lambda: app.action_now("mode:idle"),
                "leave dialog's IDLE": lambda: (app.job_leave_test("disconnect"), jobs()), "pad's Stop": pad_page._stop}
        for name, press in ends.items():
            with self.subTest(press=name):
                sim, run = self.in_test_mode(), pad_page.S.runner
                run.start(PadButton("Show", ["seq:wave", "wait 0.3", "seq:nod"], 0))
                self.wait(lambda: "seq:wave" in sim.actions_run, "seq:wave")
                press()
                self.wait(lambda: not run.busy(), "the end of the button")
                time.sleep(0.35)
                self.assertNotIn("seq:nod", sim.actions_run)
                self.assertEqual(run.status, "Show: stopped")
                self.assertEqual(sim.actions_run[1:], ["stop" if "top" in name else "mode:idle"])
                app._force_disconnect("")

    def test_4_not_in_test_leaves_at_once(self) -> None:
        sim = self.connect(SimOrchestron("2.47.0"))
        self.assertEqual(sim.mode, CONTROL)
        self.assertEqual(self.leave(), "")
        self.assertEqual((app.state.connected, app.state.status), (False, "Disconnected"))


class LeaveDialogTest(AppTest):
    """The leave-TEST question over an open editor: only one dialog can be open, so the editor is
    hidden meanwhile and must come back."""

    def setUp(self) -> None:
        super().setUp()
        dpg.create_context()
        self.addCleanup(dpg.destroy_context)
        app.build_layout()
        self.addCleanup(lambda: (app._opening.clear(), app._covered.clear()))
        self.frame = 0
        patch = mock.patch.object(dpg, "get_frame_count", lambda: self.frame)
        patch.start()
        self.addCleanup(patch.stop)
        dpg.configure_item("rule_editor", show=True)

    def frames(self, n: int = 5) -> None:
        for _ in range(n):
            self.frame += 1
            app._open_due()

    def open(self) -> list[str]:
        return [w for w in ("rule_editor", "leave_modal") if dpg.is_item_shown(w)]

    def test_x_pressed_again(self) -> None:
        for again in (0, 5):                                  # before the dialog opens, and after
            with self.subTest(frames_between=again):
                app._ask_leave("disconnect")
                self.frames(again)
                app._ask_leave("close")
                self.frames()
                self.assertEqual(self.open(), ["leave_modal"])
                self.assertEqual(dpg.get_item_label("leave_idle"), "Go to IDLE and close")
                app._leave_answer(app._leave_cancel)
                self.frames()
                self.assertEqual(self.open(), ["rule_editor"])

    def test_x_pressed_while_the_editor_comes_back(self) -> None:
        app._ask_leave("close")
        self.frames()
        app._leave_answer(app._leave_cancel)
        app._ask_leave("close")
        self.frames()
        self.assertEqual(self.open(), ["leave_modal"])
        app._leave_answer(app._leave_cancel)
        self.frames()
        self.assertEqual(self.open(), ["rule_editor"])

    def test_a_refused_idle_asks_again_and_says_why(self) -> None:
        app._ask_leave("close")
        self.frames()
        app._leave_answer(lambda _what: None)                 # Go to IDLE, which then fails
        self.frames()
        app._ask_leave("close", "Couldn't leave TEST: no reply")
        self.frames()
        self.assertEqual(self.open(), ["leave_modal"])
        self.assertEqual((dpg.get_value("leave_why"), dpg.is_item_shown("leave_why")),
                         ("Couldn't leave TEST: no reply", True))
        app._leave_answer(app._leave_cancel)
        self.frames()
        self.assertEqual(self.open(), ["rule_editor"])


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

    def test_each_editor_button_has_its_own_help(self) -> None:
        def items(parent: int) -> list[int]:
            return [i for kids in dpg.get_item_children(parent).values() for i in kids]

        def is_tip(item: int) -> bool:
            return dpg.get_item_type(item).endswith("mvTooltip")

        def helps(editor: str) -> dict[str, list[str]]:
            """Button -> its help. A tooltip belongs to the item before it; what is in it (another
            tooltip's text too) shows with it."""
            out: dict[str, list[str]] = {}

            def texts(item: int) -> list[str]:
                return [t for i in items(item) for t in ([dpg.get_value(i)] if not items(i) else texts(i))]

            def walk(parent: int) -> None:
                before = ""
                for i in items(parent):
                    if is_tip(i):
                        out.setdefault(before, []).extend(texts(i))
                    else:
                        before = dpg.get_item_label(i) or ""
                        walk(i)
            walk(dpg.get_alias_id(editor))
            return out

        for editor, test_now in (("rule_editor", "Runs the actions on the robot now"), ("act_editor", "Runs the action (or"),
                                 ("mod_editor", ""), ("btn_editor", ""), ("raw_editor", "")):
            with self.subTest(editor=editor):              # each covers the banner's Stop: it has its own
                got = helps(editor)
                self.assertEqual([t.startswith(test_now) for t in got.get("Test now", [])], [True] if test_now else [], got)
                self.assertEqual(got.get("Stop"), ["Stops everything on the robot now (action: stop)"])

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
