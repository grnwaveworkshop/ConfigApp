"""The Pad tab (pad_page.py) without a window, against the simulated CanBench: a first pad from
the gestures in sequences.ini, a button plays on the board, the editor adds and deletes buttons.
Run: py -m unittest discover tests"""
from __future__ import annotations

import json
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import dearpygui.dearpygui as dpg  # noqa: E402

import pad_page as pp  # noqa: E402
import takeproc as tp  # noqa: E402
import takes  # noqa: E402
from client import RobotClient  # noqa: E402
from joint_link import JointLink  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402


def wait_for(cond, timeout=8.0) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        pp.update(True)
        if cond():
            return True
        time.sleep(0.02)
    return cond()


class PadPageTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.old_dir = takes.TAKES_DIR
        takes.TAKES_DIR = Path(self.tmp.name) / "takes"
        self.sim = SimCanBench()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()
        self.link = JointLink()
        self.bot.set_telemetry_handler(self.link.on_telemetry)
        self.assertTrue(self.link.attach(self.bot))
        folder = takes.takes_dir()
        folder.mkdir(parents=True)
        nod = tp.Motion([1], {1: [(0, 0.0), (300, 6.0), (600, 0.0)]}, name="nod")
        shake = tp.Motion([2], {2: [(0, 0.0), (300, -6.0), (600, 0.0)]}, name="shake")
        self.ini = tp.put_sequence(tp.sequence_ini(nod), tp.sequence_ini(shake))
        (folder / "sequences.ini").write_text(self.ini, encoding="utf-8")
        dpg.create_context()
        with dpg.window(tag="w"):
            pp.build()
        pp.S.folder, pp.S.buttons, pp.S.editing, pp.S.shown_status = None, [], -1, ""
        st = lambda: (lambda s: None if s is None else s.play_state)(self.link.board_takes())  # noqa: E731
        pp.init(self.link.action, st)

    def tearDown(self) -> None:
        pp.S.runner.stop()
        dpg.destroy_context()
        self.link.close()
        self.bot.close()
        takes.TAKES_DIR = self.old_dir
        self.tmp.cleanup()

    def test_first_pad_plays_and_edits(self):
        pp.update(True)
        labels = [b.label for b in pp.S.buttons]
        self.assertEqual(labels, ["Nod yes", "Shake no", "Gesture show"])   # two gestures make a show
        saved = json.loads((takes.takes_dir() / "pad.json").read_text(encoding="utf-8"))
        self.assertEqual(saved["format"], "droid-config-pad")
        self.assertTrue(dpg.does_item_exist("pad_btn_2"))

        # a new button with both, in a row
        pp._edit(len(pp.S.buttons))
        self.assertEqual(dpg.get_item_configuration("pad_ed_seq")["items"], ["nod", "shake"])
        dpg.set_value("pad_ed_seq", "nod")
        pp._insert_seq()
        dpg.set_value("pad_ed_seq", "shake")
        pp._insert_seq()
        self.assertEqual(dpg.get_value("pad_ed_label"), "Nod")
        dpg.set_value("pad_ed_label", "Both")
        dpg.set_value("pad_ed_gap", 0)
        pp._ed_save()
        pp.update(True)
        self.assertEqual(pp.S.buttons[-1].actions, ["seq:nod", "seq:shake"])
        self.assertTrue(dpg.does_item_exist("pad_btn_3"))

        # play it on the board (upload first, torque off; then torque on)
        self.bot.write_file("sequences.ini", self.ini.encode())
        self.bot.joint_enable()
        self.assertTrue(wait_for(lambda: self.link.enabled_mask))
        pp._press(3)
        self.assertTrue(wait_for(lambda: pp.S.runner.busy()))
        self.assertTrue(wait_for(lambda: not pp.S.runner.busy(), timeout=15))
        self.assertTrue(pp.S.runner.status.startswith("✓ Both"), pp.S.runner.status)
        self.assertIn("Play nod: done", self.sim.console)
        self.assertIn("Play shake: done", self.sim.console)
        self.assertEqual(dpg.get_value("pad_status"), pp.S.runner.status)

        # move and delete
        pp._move(3, -1)
        self.assertEqual([b.label for b in pp.S.buttons], ["Nod yes", "Shake no", "Both", "Gesture show"])
        pp._delete(3)
        pp._delete(0)
        pp.update(True)
        self.assertEqual([b.label for b in pp.S.buttons], ["Shake no", "Both"])
        self.assertFalse(dpg.does_item_exist("pad_btn_2"))
        again = json.loads((takes.takes_dir() / "pad.json").read_text(encoding="utf-8"))
        self.assertEqual([b["label"] for b in again["buttons"]], ["Shake no", "Both"])

    def test_preset_saved_with_torque_on_uploads_at_park(self):
        app_torque = lambda: bool(self.link.enabled_mask) or any(  # noqa: E731 - as app._pad_torque_on
            j.get("enabled") for j in self.link.snapshot().get("joints", []))
        pp.init(self.link.action, lambda: None, self.link.snapshot, self.link.write_card, app_torque)
        pp.update(True)
        self.link.stream(20)
        self.bot.joint_enable()
        self.assertTrue(wait_for(lambda: self.link.enabled_mask))
        self.assertTrue(wait_for(lambda: (self.link.snapshot().get("telemetryAge") or 9) < 0.5))
        self.link.set_targets([5.0, -20.0, 30.0, 0.0, 0.0, 0.0])
        self.assertTrue(wait_for(lambda: abs(self.link.snapshot()["joints"][2]["pos"] - 30.0) < 0.5, timeout=15))

        pp._preset_open()
        dpg.set_value("pad_pre_name", "Neutral awake")
        pp._preset_save()
        text = (takes.takes_dir() / "sequences.ini").read_text(encoding="utf-8")
        self.assertIn("[sequence.pose_neutral_awake]", text)
        self.assertIn("[sequence.nod]", text)                     # the others stay
        self.assertEqual(pp.S.buttons[-1].label, "Neutral awake")
        self.assertEqual(pp.S.buttons[-1].actions, ["seq:pose_neutral_awake"])
        self.assertTrue(pp.S.upload_pending)
        self.assertIn("next park", pp.S.note)
        for _ in range(10):                                         # torque on: nothing goes up
            pp.update(True)
            time.sleep(0.02)
        self.assertNotIn(b"pose_neutral_awake", self.sim.files.get("sequences.ini", b""))

        # saving the same name again replaces it, and adds no second button
        n = len(pp.S.buttons)
        dpg.set_value("pad_pre_name", "neutral_awake")
        pp._preset_save()
        self.assertEqual(len(pp.S.buttons), n)
        self.assertIn("Replaced", pp.S.note)
        text = (takes.takes_dir() / "sequences.ini").read_text(encoding="utf-8")
        self.assertEqual(text.count("[sequence.pose_neutral_awake]"), 1)

        # park: torque off, then the card gets it
        self.bot.joint_disable()
        self.assertTrue(wait_for(lambda: not pp.S.upload_pending and not pp.S.uploading, timeout=10))
        self.assertIn(b"[sequence.pose_neutral_awake]", self.sim.files["sequences.ini"])
        self.assertIn("presets ready", pp.S.note)

        # it plays: torque on, the arm goes back to the pose from somewhere else
        self.bot.joint_enable()
        self.assertTrue(wait_for(lambda: self.link.enabled_mask))
        self.link.set_targets([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.assertTrue(wait_for(lambda: abs(self.link.snapshot()["joints"][2]["pos"]) < 0.5, timeout=15))
        pp._press(len(pp.S.buttons) - 1)
        self.assertTrue(wait_for(lambda: "Play pose_neutral_awake: done" in self.sim.console, timeout=20),
                        self.sim.console[-8:])
        self.assertTrue(wait_for(lambda: abs(self.link.snapshot()["joints"][2]["pos"] - 30.0) < 0.6, timeout=5))

    def test_preset_needs_live_angles(self):
        pp.init(self.link.action, lambda: None, lambda: {"connected": True, "telemetryAge": None, "joints": []},
                self.link.write_card, lambda: False)
        pp.update(True)
        dpg.set_value("pad_pre_name", "x")
        pp._preset_save()
        self.assertTrue(pp.S.note.startswith("✗ preset: No live joint angles"), pp.S.note)
        self.assertFalse(pp.S.upload_pending)

    def test_refused_shows_why(self):
        pp.update(True)
        pp._press(0)                      # no sequences.ini on the card, torque off: refused
        self.assertTrue(wait_for(lambda: not pp.S.runner.busy() and pp.S.runner.status))
        pp.update(True)
        self.assertTrue(dpg.get_value("pad_status").startswith("✗ Nod yes"), dpg.get_value("pad_status"))


if __name__ == "__main__":
    unittest.main()
