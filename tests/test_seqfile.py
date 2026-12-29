"""sequences.ini kept byte for byte, checked as the firmware reads it (seqfile.py), and small edits.
Run: py -m unittest discover tests"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import seqfile as sf  # noqa: E402

FIRMWARE = Path(__file__).resolve().parent.parent.parent / "Orchestron-unified"
FILES = [FIRMWARE / "SDCardExamples" / "sequences.ini", FIRMWARE / "tools" / "host_tests" / "motors" / "bob_sequences.ini"]
ALL = """; a droid's file
[sequence.look]
curve = pchip   ; smooth
end = home
s0 = 0 headYaw 20 800
s1 = 0 jaw 40            # its own name
r2 = 900 top_ring -40 500
s3 = 1000 audioA 1001
s4 = 1500 seq nod 2x -50%

[sequence.nod]
r0 = 0 s2 -20 250

; the next one
[sequence.again]
s0 = 100 take REC_003
"""


def problems(steps: str, **kw) -> list[str]:
    return [t for _n, t in sf.check("[sequence.a]\n" + steps, **kw)[1]]


class KeepTest(unittest.TestCase):
    def test_the_firmwares_two_files(self) -> None:
        for path in FILES:
            if not path.exists():
                self.skipTest("Orchestron-unified isn't next to ConfigApp")
            data = path.read_bytes()
            with self.subTest(path.name):
                f = sf.SeqFile(data)
                self.assertEqual(f.data(), data)
                f.text = "".join(f.text)                          # what an editor hands back
                self.assertEqual(f.data(), data)
                self.assertGreater(len(sf.check(f.text)[0]), 10)
        # Bob's names a joint nobody has; the example is right as it is
        self.assertEqual(sf.check(sf.SeqFile(FILES[0].read_bytes()).text, {}, ["REC_003"])[1], [])
        bad = sf.check(sf.SeqFile(FILES[1].read_bytes()).text, {})[1]
        self.assertEqual([t for _n, t in bad], ["no joint called wrist, so the robot refuses this sequence"])
        self.assertEqual(sf.check(sf.SeqFile(FILES[1].read_bytes()).text, {"s3": "Wrist"})[1], [])

    def test_any_bytes_come_back(self) -> None:
        for data in (b"", b"no newline", b"a\r\nb\n\r\nc\rd", b"\xef\xbb\xbf[x]\r\n", b"s0 = 0 s1 90\xb0\r\n",
                     "s0 = 0 s1 90°\n".encode()):
            self.assertEqual(sf.SeqFile(data).data(), data)

    def test_an_edit_keeps_the_line_ends_and_encoding(self) -> None:
        for data, want in ((b"a\r\nb\r\n", b"a\r\nb\r\nc"), (b"a\nb\n", b"a\nb\nc"), (b"\xb0\r\n\r\n", b"\xb0\r\n\r\nc")):
            f = sf.SeqFile(data)
            f.text += "c"
            self.assertEqual(f.data(), want)


class CheckTest(unittest.TestCase):
    def test_everything_reads(self) -> None:
        seqs, bad = sf.check(ALL, {"s1": "jaw"}, ["REC_003"])
        self.assertEqual(bad, [])
        look, nod, again = seqs
        self.assertEqual((look.joints, look.curve, look.end, look.steps, look.sounds, look.end_ms),
                         (["headYaw", "s1", "topRing"], "pchip", "home", 4, 1, 1400))
        self.assertEqual((look.clips[0].name, look.clips[0].speed), ("nod", 2.0))
        self.assertEqual(look.describe(), "5 steps   1.4 s   headYaw, s1, topRing   1 sound   plays nod   "
                                          "pchip curve   then home")
        self.assertEqual((nod.line, again.takes), (11, ["REC_003"]))

    def test_joint_names(self) -> None:
        for word, want in (("s8", "s8"), ("S1", "s1"), ("servo0", "s1"), ("7", "s8"), ("HEAD_YAW", "headYaw"),
                           ("toprIng", "topRing"), ("visor", "visor"), ("Jaw", "s3"), ("j4", ""), ("s9", None),
                           ("j7", None), ("wrist", None)):
            self.assertEqual(sf.joint_of(word, {"s3": "jaw"}), want, word)
        self.assertEqual(sf.joint_of("servo0", version=24700), "s1")
        self.assertIsNone(sf.joint_of("headYaw", version=24700))

    def test_what_the_robot_refuses(self) -> None:
        for steps, why in (("s0 = 0 s1", "start joint target"), ("s0 = x s1 90", "start joint target"),
                           ("s0 = 0 s1 ninety", "isn't an angle"), ("s0 = 0 s1 90 fast", "duration 'fast'"),
                           ("curve = round\ns0 = 0 s1 90", "curve is linear"), ("end = stay\ns0 = 0 s1 90", "end is hold"),
                           ("r0 = 0 take REC_003", "nothing after it"), ("s0 = 0 take REC_003 2x", "nothing after it"),
                           ("s0 = 0 take REC_004", "no take called"), ("s0 = 0 seq b", "no [sequence.b]"),
                           ("s0 = 0 seq a", "endless loop"), ("s0 = 0 s1 90\ns1 = 0 seq a 20x", "up to 10x"),
                           ("end = home", "has no steps")):
            with self.subTest(steps):
                self.assertTrue(any(why in p for p in problems(steps, own={}, takes=["REC_003"])))
        self.assertEqual(problems("s0 = 0 take 3", takes=["REC_003"]), [])       # 3 is REC_003
        self.assertEqual(problems("s0 = 0 take NEW"), [])                         # the card wasn't listed

    def test_a_take_in_a_faster_clip(self) -> None:
        text = "[sequence.a]\ns0 = 0 seq b {}\n[sequence.b]\ns0 = 0 seq c\n[sequence.c]\ns0 = 0 take REC_003\n"
        self.assertEqual(sf.check(text.format(""))[1], [])
        self.assertIn("only go at 1x", sf.check(text.format("2x"))[1][0][1])

    def test_joints_that_arent_on_the_droid(self) -> None:
        """The firmware's own cases (droid-libs Sequencer new_test.cpp, TestAbsentJoints)."""
        text = ("[sequence.bob]\ns0 = 0 lifter 90 500\ns1 = 100 s1 20 300\n"
                "[sequence.lift]\ns0 = 0 lifter 90 500\ns1 = 0 visor 90 500\n"
                "[sequence.greet]\ns0 = 0 seq lift\ns2 = 50 audioA 1\n"
                "[sequence.lift2]\ns0 = 0 seq lift\n"
                "[sequence.greet2]\ns0 = 0 seq lift2\ns1 = 0 s1 90 500\n"
                "[sequence.other]\nr0 = 0 j1 9\n")
        def refused(**kw):
            return [t.split("]")[0][10:] for _n, t in sf.check(text, **kw)[1] if "aren't on this droid" in t]
        self.assertEqual(refused(absent={"visor"}), ["lift", "lift2", "other"])
        self.assertEqual(refused(), ["other"])                                # the visor may be there
        self.assertEqual(refused(absent={"visor", "s1"}), ["bob", "lift", "lift2", "greet2", "other"])
        self.assertEqual(refused(absent={"visor"}, version=24700), [])        # it refuses the names themselves

    def test_loops_and_depth_end(self) -> None:
        loop = "".join(f"[sequence.{a}]\ns0 = 0 seq {b}\n" for a, b in ("ab", "bc", "ca"))
        self.assertLess(len(sf.check(loop)[1]), 10)
        deep = "".join(f"[sequence.d{n}]\ns0 = 0 s1 9\ns1 = 0 seq d{n + 1}\n" for n in range(9)) + "[sequence.d9]\ns0 = 0 s1 9\n"
        self.assertIsInstance(sf.check(deep)[1], list)

    def test_older_firmware(self) -> None:
        bad = problems("curve = pchip\ns0 = 0 headYaw 20\ns1 = 0 take REC_003", version=24700)
        self.assertEqual(len(bad), 3)
        self.assertTrue(all("2.50.0" in p for p in bad))


class EditTest(unittest.TestCase):
    def test_a_step_at_the_end(self) -> None:
        text = sf.add_line(ALL, "nod", lambda n: f"r{n} = 300 s2 20 250")
        self.assertEqual(text, ALL.replace("r0 = 0 s2 -20 250\n", "r0 = 0 s2 -20 250\nr1 = 300 s2 20 250\n"))
        text = sf.add_line(ALL, "new", lambda n: f"s{n} = 0 s1 90")
        self.assertEqual(text, ALL + "\n[sequence.new]\ns0 = 0 s1 90\n")
        self.assertEqual(sf.add_line("", "new", lambda n: f"s{n} = 0 s1 90"), "[sequence.new]\ns0 = 0 s1 90\n")

    def test_curve_and_end(self) -> None:
        self.assertEqual(sf.set_key(ALL, "look", "curve", "natural"), ALL.replace("= pchip ", "= natural "))
        self.assertEqual(sf.set_key(ALL, "look", "curve", ""), ALL.replace("curve = pchip   ; smooth\n", ""))
        self.assertEqual(sf.set_key(ALL, "nod", "end", "home"), ALL.replace("[sequence.nod]\n", "[sequence.nod]\nend = home\n"))
        self.assertEqual(sf.set_key(ALL, "none", "end", "home"), ALL)


if __name__ == "__main__":
    unittest.main()
