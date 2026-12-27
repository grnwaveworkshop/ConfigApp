"""The gravity hold (CanBench 0.10.0) in the app: the mode's name, which joints it has, the Hold row, and
that a joint pushed by hand never goes back to a target from before; with arm.hold.auto (0.12.0) too, where
a new target does move it. Against sim_canbench.SimCanBench;
the actions themselves are in test_board_hold.py. Run: py -m unittest discover tests"""
from __future__ import annotations

import sys
import tempfile
import time
import unittest
from pathlib import Path

import dearpygui.dearpygui as dpg

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import board_panel as bp  # noqa: E402
import joints_page as jp  # noqa: E402
import profiles  # noqa: E402
import takes  # noqa: E402
from client import RobotClient  # noqa: E402
from joint_link import HOLD_KEY, JointLink  # noqa: E402
from protocol import ProtocolError  # noqa: E402
from sim_canbench import SimCanBench  # noqa: E402

J4_J5 = 0b011000


def wait_for(cond, timeout=6.0, step=0.02) -> bool:
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(step)
    return bool(cond())


class HoldTest(unittest.TestCase):
    def setUp(self) -> None:
        self.sim = SimCanBench()
        self.bot = RobotClient(self.sim)
        self.bot.open()
        self.bot.refresh_params()
        for k in (4, 5):
            self.bot.set(f"joint.j{k}.enabled", 1)
            self.bot.set(f"joint.j{k}.protocol", 9)
        self.link = JointLink()
        self.bot.set_telemetry_handler(self.link.on_telemetry)
        self.assertTrue(self.link.attach(self.bot))
        self.bot.stream(50, 0xFF)

    def tearDown(self) -> None:
        self.link.close()
        self.bot.close()
        profiles.active = profiles.base

    def held(self) -> list[int]:
        """Held, and their telemetry shows the torque on (it can lag by a frame right after an enable)."""
        return [j["n"] for j in self.link.snapshot()["joints"] if j["held"] and j["enabled"]]

    def hold(self) -> None:
        self.link.enable()
        ok, msg = self.link.action("hold:on")
        self.assertTrue(ok, msg)
        self.assertTrue(wait_for(lambda: self.held() == [4, 5]))

    def target(self, n: int, deg: float) -> None:
        self.link.set_targets([deg if k == n else None for k in range(1, 7)])


class HoldLinkTest(HoldTest):
    def test_mode_and_joints(self) -> None:
        self.assertTrue(self.link.can_hold)
        self.hold()
        self.assertTrue(wait_for(lambda: self.link.snapshot()["modeName"] == "hold"))
        self.assertEqual((self.link.held_mask, profiles.active.MODE_NAMES[9]), (J4_J5, "HOLD"))
        self.assertIn(9, profiles.active.DASHBOARD["state_labels"])
        self.link.action("hold:off")
        self.assertTrue(wait_for(lambda: self.held() == [] and self.link.snapshot()["modeName"] == "enabled"))

    def test_older_firmware_is_not_asked(self) -> None:
        for k in [k for k in self.bot.params if k.startswith("arm.hold.")]:
            del self.bot.params[k]
        asked = []
        self.bot.gravity_hold = lambda: asked.append(1) or 0
        self.assertFalse(self.link.can_hold)
        self.link.refresh_table()
        self.assertEqual(asked, [])

    def test_a_held_joint_takes_no_target_the_others_do(self) -> None:
        self.hold()
        self.sim.hand_move(5, 12.0)
        self.link.set_targets([8.0, None, None, None, -5.0, None])
        self.assertTrue(wait_for(lambda: abs(self.sim.j[1].goal - 8.0) < 0.05))
        self.link.action("hold:off")
        time.sleep(0.6)                                          # three keep-alive periods
        self.assertAlmostEqual(self.sim.j[5].goal, 12.0, delta=0.05)

    def test_does_not_go_back_when_the_hold_ends(self) -> None:
        # The hold started and ended past the link (a button on the board, the Actions box) while the
        # keep-alive was resending a slider target: the pushed joint stays where it was put
        self.link.enable()
        self.target(5, 10.0)
        self.assertTrue(wait_for(lambda: abs(self.sim.j[5].pos - 10.0) < 0.2))
        self.assertTrue(self.bot.run_action("hold:on")[0])
        self.assertTrue(wait_for(lambda: self.held() == [4, 5]))
        self.sim.hand_move(5, 25.0)
        self.assertTrue(self.bot.run_action("hold:off")[0])
        time.sleep(0.6)
        self.assertAlmostEqual(self.sim.j[5].goal, 25.0, delta=0.05)

    def test_target_before_the_joints_are_known(self) -> None:
        # Telemetry says "hold", the table hasn't been read again yet: no target may be kept, from
        # before the hold (J4) or from now (J5)
        self.link.enable()
        self.target(4, 10.0)
        self.assertTrue(wait_for(lambda: abs(self.sim.j[4].pos - 10.0) < 0.2))
        read, self.link.refresh_table = self.link.refresh_table, lambda: None
        self.assertTrue(self.bot.run_action("hold:on")[0])
        self.assertTrue(wait_for(lambda: self.link.snapshot()["modeName"] == "hold"))
        self.target(5, -20.0)
        self.sim.hand_move(5, 15.0)
        self.sim.hand_move(4, -5.0)
        self.assertTrue(self.bot.run_action("hold:off")[0])
        self.link.refresh_table = read
        time.sleep(0.6)
        self.assertAlmostEqual(self.sim.j[4].goal, -5.0, delta=0.05)
        self.assertAlmostEqual(self.sim.j[5].goal, 15.0, delta=0.05)

    def test_a_joint_added_to_the_hold(self) -> None:
        # The mode was "hold" already, so nothing in it says that J5 joined
        self.link.enable()
        self.assertTrue(self.bot.run_action("hold:on,8")[0])
        self.assertTrue(wait_for(lambda: self.held() == [4]))
        self.target(5, 10.0)
        self.assertTrue(wait_for(lambda: abs(self.sim.j[5].pos - 10.0) < 0.2))
        self.assertTrue(self.bot.run_action("hold:on,16")[0])
        self.assertTrue(wait_for(lambda: self.held() == [4, 5]))
        self.sim.hand_move(5, 25.0)
        self.assertTrue(self.bot.run_action("hold:off")[0])
        time.sleep(0.6)
        self.assertAlmostEqual(self.sim.j[5].goal, 25.0, delta=0.05)

    def test_still_held_while_another_joint_parks(self) -> None:
        self.hold()
        self.link.action("park:1")
        self.assertTrue(wait_for(lambda: self.link.snapshot()["modeName"] == "park"))
        self.link.refresh_table()
        self.assertEqual(self.held(), [4, 5])

    def test_asking_does_not_stop_a_move(self) -> None:
        # "hold" only reads: the keep-alive must go on
        self.link.enable()
        self.target(1, 5.0)
        self.assertTrue(wait_for(lambda: abs(self.sim.j[1].goal - 5.0) < 0.05))
        n = self.link.keepalives_sent
        self.assertEqual(self.link.action("hold"), (True, "gravity hold off"))
        self.assertTrue(wait_for(lambda: self.link.keepalives_sent > n, timeout=2.0))

    def test_pc_take_waits_for_the_hold_to_end(self) -> None:
        take = takes.Take([4, 5], [0, 2000], [[0.0, 0.0], [1.0, 1.0]], {})
        player = takes.TakePlayer(self.link)
        self.hold()
        with self.assertRaisesRegex(takes.TakeError, "J4, J5 in the gravity hold"):
            player.play(take)
        self.link.action("hold:off")
        self.assertTrue(wait_for(lambda: self.held() == []))
        player.play(take)
        self.assertTrue(self.bot.run_action("hold:on,16")[0])     # started while it plays
        self.assertTrue(wait_for(lambda: not player.running, timeout=1.5))
        self.assertIn("gravity hold on J5", player.status()["message"])


class AutoHoldLinkTest(HoldTest):
    """arm.hold.auto = 1 (CanBench 0.12.0): into the hold after each move, out of it for a new target."""
    def setUp(self) -> None:
        super().setUp()
        self.bot.set("arm.hold.auto", 1)
        self.link.enable()
        self.assertTrue(wait_for(lambda: self.held() == [4, 5]))

    def at(self, n: int, deg: float) -> bool:
        return wait_for(lambda: abs(self.sim.j[n].pos - deg) < 0.2)

    def test_a_target_moves_a_held_joint(self) -> None:
        self.assertEqual((self.link.held_mask, self.link.push_only_mask), (J4_J5, 0))
        self.target(5, 20.0)
        self.assertNotIn(5, self.held())                         # at once: its slider mustn't jump back
        self.assertTrue(self.at(5, 20.0))                        # all the way: the keep-alive goes on
        self.assertTrue(wait_for(lambda: self.held() == [4, 5]))
        self.target(5, -10.0)
        self.assertTrue(self.at(5, -10.0))

    def test_a_pushed_joint_is_not_pulled_back(self) -> None:
        self.target(5, 8.0)
        self.assertTrue(self.at(5, 8.0))
        self.assertTrue(wait_for(lambda: self.held() == [4, 5]))
        self.sim.hand_move(5, 15.0)
        time.sleep(1.0)
        self.assertAlmostEqual(self.sim.j[5].goal, 15.0, delta=0.05)
        self.assertTrue(self.link._last_pose is None)            # nothing left to send again

    def test_known_soon_after_the_move(self) -> None:
        # J4 is held all along, so the mode says nothing: the answer to the repeated target does
        read, self.link.refresh_table = self.link.refresh_table, lambda: None
        self.target(5, 8.0)
        self.assertTrue(self.at(5, 8.0))
        self.assertTrue(wait_for(lambda: self.held() == [4, 5], timeout=2.0))
        self.link.refresh_table = read

    def test_not_after_another_joint_was_dragged(self) -> None:
        # While J1's slider is dragged only J1 goes out, so J5's old target is no repeat to the robot any more
        self.target(5, 8.0)
        self.assertTrue(self.at(5, 8.0))
        with self.link._send_lock:                               # its keep-alive waits, as for a drag
            self.link._sent[4] = (80, time.time() - 1.0)
            self.sim.j[5].target_t -= 1.0
            self.assertTrue(wait_for(lambda: self.sim._guide_mask() >> 4 & 1))
            self.sim.hand_move(5, 15.0)
            self.link._last_pose = [None, None, None, None, 8.0, None]
        time.sleep(0.8)
        self.assertAlmostEqual(self.sim.j[5].goal, 15.0, delta=0.05)

    def test_a_joint_going_into_the_hold_does_not_stop_another(self) -> None:
        # J1 has no slip torque; the mode turns "hold" while it is still on its way
        self.link.action("hold:off")
        self.assertTrue(wait_for(lambda: self.link.snapshot()["modeName"] != "hold"))
        self.bot.set("joint.j1.maxVel", 10)
        self.link.set_targets([15.0, None, None, None, 2.0, None])
        self.assertTrue(wait_for(lambda: self.link.snapshot()["modeName"] == "hold"))       # J5 is there
        self.assertLess(self.sim.j[1].pos, 12.0)
        self.assertTrue(self.at(1, 15.0))

    def test_a_lost_answer_sends_nothing_again(self) -> None:
        self.target(5, 8.0)
        self.assertTrue(self.at(5, 8.0))
        ask, self.bot.gravity_hold = self.bot.gravity_hold, self.fail_to_answer
        with self.link._send_lock:
            self.link._sent[4] = (80, time.time() - 1.0)
            self.link._last_pose = [None, None, None, None, 8.0, None]
        sent = []
        send, self.bot.joint_targets = self.bot.joint_targets, lambda p: sent.append(p) or send(p)
        time.sleep(0.5)
        self.assertEqual(sent, [])
        self.bot.gravity_hold = ask

    @staticmethod
    def fail_to_answer() -> int:
        raise ProtocolError("no answer")

    def test_take_plays_on_held_joints(self) -> None:
        take = takes.Take([4, 5], [0, 400, 1500], [[0.0, 6.0], [0.0, 12.0], [0.0, 12.0]], {})
        player = takes.TakePlayer(self.link)
        asked = []
        ask, self.bot.gravity_hold = self.bot.gravity_hold, lambda: asked.append(1) or ask()
        player.play(take)
        self.assertTrue(wait_for(lambda: not player.running, timeout=12.0))
        self.assertEqual(player.status()["state"], "done", player.status())
        self.assertTrue(self.at(5, 12.0))
        self.assertLess(len(asked), 15)                          # J4 stands still in it: not asked every frame

    def test_off_again(self) -> None:
        self.bot.set("arm.hold.auto", 0)                         # as before: pushed by hand only
        self.assertEqual(self.link.push_only_mask, J4_J5)
        self.target(5, 20.0)
        time.sleep(0.5)
        self.assertAlmostEqual(self.sim.j[5].goal, 0.0, delta=0.05)

    def test_joint_rows(self) -> None:
        self.link.refresh_table()
        row = self.link.snapshot()["joints"][4]
        self.assertEqual((row["held"], row["pushOnly"]), (True, False))
        self.assertEqual(jp.go_to_target(row, "zero")[0], 0.0)
        self.target(5, 20.0)
        rows = self.link.snapshot()["joints"]                    # out of the hold, its note not read again yet
        self.assertEqual(jp.notes_text(rows), "")


class HoldRowTest(HoldTest):
    def setUp(self) -> None:
        super().setUp()
        self.tmp = tempfile.TemporaryDirectory()
        self.old_dir, takes.TAKES_DIR = takes.TAKES_DIR, Path(self.tmp.name) / "takes"
        dpg.create_context()
        with dpg.window(tag="w"):
            dpg.add_combo([], tag="jt_take")
            bp.build()
        bp.S.ok, bp.S.st, bp.S.busy, bp.S.files_seen, bp.S.auto_ok = None, None, "", None, None
        bp.init(self.link, lambda: None)

    def tearDown(self) -> None:
        wait_for(lambda: not bp.S.busy and not bp.S.polling)
        dpg.destroy_context()
        super().tearDown()
        takes.TAKES_DIR = self.old_dir
        self.tmp.cleanup()

    def shows(self, cond) -> bool:
        def look() -> bool:
            bp.update(True)
            return cond()
        return wait_for(look)

    def press(self) -> str:
        self.assertTrue(wait_for(lambda: not bp.S.busy))
        bp._on_hold()
        self.assertTrue(wait_for(lambda: not bp.S.busy))
        bp.update(True)
        return dpg.get_value("bp_msg")

    def test_starts_and_ends_it(self) -> None:
        self.assertTrue(self.shows(lambda: dpg.is_item_shown("bp_hold_row")))
        self.assertEqual(dpg.get_value("bp_hold_status"), "off (torque on first)")
        self.assertIn("✗ no joint has torque on", self.press())           # refused: it says why
        self.link.enable()
        self.assertTrue(self.shows(lambda: dpg.get_value("bp_hold_status") == "off"))
        self.press()
        self.assertTrue(self.shows(lambda: dpg.get_item_label("bp_hold_btn") == bp.HOLD_END))
        self.assertTrue(dpg.get_value("bp_hold_status").startswith("ON: push J4, J5 to a pose; J1"))
        self.press()
        self.assertTrue(self.shows(lambda: dpg.get_item_label("bp_hold_btn") == bp.HOLD_START))
        self.assertEqual(self.sim._guide_mask(), 0)

    def test_status_with_auto(self) -> None:
        self.bot.set("arm.hold.auto", 1)
        self.link.enable()
        self.assertTrue(self.shows(lambda: dpg.get_value("bp_hold_status").startswith("ON: push J4, J5")))
        self.press()
        self.assertTrue(self.shows(lambda: dpg.get_value("bp_hold_status") == "off: back by itself after the next move"))

    def test_not_shown_without_it(self) -> None:
        del self.bot.params[HOLD_KEY]
        self.assertTrue(self.shows(lambda: dpg.is_item_shown("bp_auto_row")))
        self.assertFalse(dpg.is_item_shown("bp_hold_row"))

    def test_joint_rows(self) -> None:
        self.hold()
        self.link.refresh_table()
        rows = self.link.snapshot()["joints"]
        self.assertEqual(rows[4]["note"], "gravity hold: push it to a pose")
        self.assertEqual(jp.notes_text(rows), "")                         # not in red: nothing is wrong
        target, note = jp.go_to_target(rows[4], "home")
        self.assertIsNone(target)
        self.assertIn("gravity hold", note)


if __name__ == "__main__":
    unittest.main()
