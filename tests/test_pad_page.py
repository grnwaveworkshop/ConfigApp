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

    def test_refused_shows_why(self):
        pp.update(True)
        pp._press(0)                      # no sequences.ini on the card, torque off: refused
        self.assertTrue(wait_for(lambda: not pp.S.runner.busy() and pp.S.runner.status))
        pp.update(True)
        self.assertTrue(dpg.get_value("pad_status").startswith("✗ Nod yes"), dpg.get_value("pad_status"))


if __name__ == "__main__":
    unittest.main()
