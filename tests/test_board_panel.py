"""The Joints tab's "On the board" panel against the simulated CanBench, without a window: a take
recorded on the board is listed, downloaded, processed into a sequence, uploaded and played.
Run: py -m unittest discover tests"""
from __future__ import annotations

import math
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import dearpygui.dearpygui as dpg  # noqa: E402

import board_panel as bp  # noqa: E402
import profiles  # noqa: E402
import takeproc as tp  # noqa: E402
import takes  # noqa: E402
from client import RobotClient  # noqa: E402
from joint_link import JointLink  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402


def wait_for(cond, timeout=4.0) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        bp.update(True)
        if cond():
            return True
        time.sleep(0.02)
    return cond()


class BoardPanelTest(unittest.TestCase):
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
        dpg.create_context()
        with dpg.window(tag="w"):
            dpg.add_combo([], tag="jt_take")              # the Takes row's pick (joints_page)
            bp.build()
        self.refreshed = 0
        bp.S.ok, bp.S.st, bp.S.busy, bp.S.mix, bp.S.seqs, bp.S.card = None, None, "", [], [], {}
        bp.S.files_seen = None
        bp.S.auto_ok, bp.S.auto, bp.S.auto_seeded = None, None, False
        bp.init(self.link, self._refreshed)

    def tearDown(self) -> None:
        wait_for(lambda: not bp.S.busy)
        dpg.destroy_context()
        self.link.close()
        self.bot.close()
        takes.TAKES_DIR = self.old_dir
        self.tmp.cleanup()
        profiles.active = profiles.base

    def _refreshed(self) -> None:
        self.refreshed += 1

    def done(self) -> str:
        self.assertTrue(wait_for(lambda: not bp.S.busy), "a job didn't finish")
        bp.update(True)
        return dpg.get_value("bp_msg")

    def test_shown_only_for_a_board_with_takes(self) -> None:
        self.assertTrue(wait_for(lambda: bp.S.ok))
        self.assertTrue(dpg.is_item_shown("bp_group"))
        self.assertIn("rec idle", dpg.get_value("bp_status"))
        bp.update(False)
        self.assertFalse(dpg.is_item_shown("bp_group"))

    def test_record_download_process_upload_play(self) -> None:
        self.assertTrue(wait_for(lambda: bp.S.ok))
        bp._action("rec:toggle")
        self.done()
        self.assertTrue(wait_for(lambda: dpg.get_item_label("bp_rec") == "Stop recording"))
        for i in range(60):                                # a nod and back on J3, a rise on J2
            self.sim.hand_move(3, 25 * math.sin(math.pi * i / 59))
            self.sim.hand_move(2, 0.3 * i)
            time.sleep(0.012)
        bp._action("rec:toggle")
        self.done()
        self.assertTrue(wait_for(lambda: bp.S.st.rec_file == "REC/REC_001.csv"))
        self.assertTrue(wait_for(lambda: bp.S.files_seen == ("REC/REC_001.csv", "")))   # listed by itself
        self.done()

        self.link.enable()                                 # listing refused with torque on
        self.assertTrue(wait_for(lambda: self.link.enabled_mask))
        bp._on_list()
        self.assertIn("Torque off first", self.done())
        self.link.disable()
        self.assertTrue(wait_for(lambda: not self.link.enabled_mask))
        bp._on_list()
        self.assertIn("Card: 1 takes, 0 logs", self.done())
        self.assertTrue(dpg.get_value("bp_card").startswith("REC/REC_001.csv"))

        bp._on_download()
        self.assertIn("board_REC_001.csv", self.done())
        local = takes.takes_dir() / "board_REC_001.csv"
        self.assertTrue(local.is_file())
        self.assertEqual(self.refreshed, 1)
        bp._on_download()                                  # the same file again: no _2 copy
        self.done()
        self.assertFalse((takes.takes_dir() / "board_REC_001_2.csv").exists())

        self.assertIn("Picked for Process", bp.S.msg)
        self.assertEqual(dpg.get_value("bp_take"), local.name)    # picked by itself in both rows
        self.assertEqual(dpg.get_value("jt_take"), local.name)
        self.assertEqual(dpg.get_value("bp_mix"), bp._MIX_NONE)
        bp._on_add()
        bp._on_add()                                       # joined twice
        self.assertEqual(dpg.get_value("bp_mix"), "board_REC_001.csv + board_REC_001.csv")
        dpg.set_value("bp_name", "nod")
        bp._on_process()
        msg = self.done()
        self.assertIn("nod:", msg)
        self.assertIn("Saved [sequence.nod]", msg)
        ini = (takes.takes_dir() / "sequences.ini").read_text()
        self.assertIn("[sequence.nod]", ini)
        self.assertTrue((takes.takes_dir() / "nod.json").is_file())

        bp._import_json(str(takes.takes_dir() / "nod.json"))   # Motion Studio's file back
        self.assertIn("Imported nod.json: [sequence.nod]", self.done())
        self.assertEqual(ini.count("[sequence."), 1)

        bp._on_upload()
        self.assertIn("Uploaded sequences.ini (1 sequences", self.done())
        self.assertIn("[sequence.nod]", self.bot.read_file("sequences.ini").decode())

        local = takes.takes_dir() / "sequences.ini"                # over the board's 128 KB: not sent
        kept = local.read_text()
        local.write_text(kept + "; padding\n" * (tp.MAX_INI_BYTES // 10 + 1))
        bp._on_upload()
        self.assertIn("the board takes 128 KB", bp.S.msg)
        local.write_text(kept)

        self.link.enable()
        self.assertTrue(wait_for(lambda: self.link.enabled_mask))
        bp._on_upload()                                    # torque on: not sent
        self.assertIn("Torque off first", self.done())
        self.assertEqual(dpg.get_value("bp_seq"), "nod")
        bp._on_play_seq()
        self.done()
        self.assertTrue(wait_for(lambda: bp.S.st and bp.S.st.play_name == "nod" and bp.S.st.play_state))
        self.assertTrue(wait_for(lambda: bp.S.st.play_state == 0, timeout=8.0))
        self.assertIn("Play nod: done", self.sim.console)

    def test_card_listed_without_pressing_list(self) -> None:
        # The Card list was empty until List (Trevor, 2026-12-05): it lists on connecting and when a
        # take is written, with torque off
        self.assertTrue(wait_for(lambda: bp.S.files_seen is not None))
        self.assertIn("Card: no takes or logs yet", self.done())
        bp._action("rec:toggle")
        self.done()
        for i in range(20):
            self.sim.hand_move(3, i * 1.0)
            time.sleep(0.01)
        bp._action("rec:toggle")
        self.done()
        self.assertTrue(wait_for(lambda: dpg.get_value("bp_card").startswith("REC/REC_001.csv")))

    def test_status_shows_the_players_last_word(self) -> None:
        self.assertTrue(wait_for(lambda: bp.S.ok))
        self.done()
        bp._action("play:last")
        self.assertIn("no take written since power-up", self.done())
        self.assertTrue(wait_for(lambda: "play idle" in dpg.get_value("bp_status")))
        self.link.enable()
        self.assertTrue(wait_for(lambda: self.link.enabled_mask))
        bp._action("seq:nothing")
        self.done()
        self.assertTrue(wait_for(lambda: "·   no sequences.ini on the card" in dpg.get_value("bp_status")))

    def test_auto_row(self) -> None:
        self.assertTrue(wait_for(lambda: bp.S.auto_ok))
        self.assertTrue(dpg.is_item_shown("bp_auto_row"))
        self.assertIn("AUTO off", dpg.get_value("bp_auto_status"))
        self.assertEqual(dpg.get_item_label("bp_auto_btn"), "Start AUTO")
        self.assertEqual(dpg.get_value("bp_auto_amount"), 50)             # read from the robot
        bp._auto_set("arm.auto.amount", 80)                                # the Size slider
        self.assertTrue(wait_for(lambda: self.link.param("arm.auto.amount")[0] == 80))
        self.link.enable()
        self.assertTrue(wait_for(lambda: self.link.enabled_mask))
        dpg.set_value("bp_auto_style", bp.AUTO_STYLES[1])
        bp._on_auto()
        self.done()
        self.assertTrue(wait_for(lambda: dpg.get_item_label("bp_auto_btn") == "AUTO off"))
        self.assertTrue(wait_for(lambda: "Spring" in dpg.get_value("bp_auto_status")))
        bp._on_auto()                                                      # AUTO off: fades out
        self.done()
        self.assertTrue(wait_for(lambda: bp.S.auto.state == 0, timeout=6.0))
        self.assertEqual(dpg.get_item_label("bp_auto_btn"), "Start AUTO")

    def test_play_on_board_needs_a_take(self) -> None:
        self.assertTrue(wait_for(lambda: bp.S.files_seen is not None))   # the first listing has run
        self.done()
        bp._on_play_card()
        self.assertIn("Pick a take", self.done())
        bp._on_process()
        self.assertIn("No take to process", self.done())


if __name__ == "__main__":
    unittest.main()
