#!/usr/bin/env python3
"""Host side of the STEP pin counters of axes 1-5 (rev 11 build 13): tools/r14_pads.py as r14_pose_run.py and
r14_track_run.py use it, and the same fields in r14_probe.py. No port is opened: the boards are stand-ins that
answer the lines of main/R14Commission.cpp."""
import contextlib
import io
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import r14_pads  # noqa: E402
from test_r14_probe_host import MotionBoard, move, probe  # noqa: E402

PADS1 = ("PADS:set=1 axes=15 sample_us=123456 tol=64 pos=0,-40,7,0,0,0 pin=0,-40,7,0,0,0 diff=0,0,0,0,0,0 "
         "perr=0,0,0,0,0,0 peak=3,5,2,0,0,0")
PADS2_OFF = ("PADS:set=2 axes=49 sample_us=99 tol=64 pos=10,0,0,0,200,-200 pin=10,0,0,0,201,2147483647 diff=0,0,0,0,1,0 "
             "perr=0,0,0,0,1,0 peak=0,0,0,0,66,0")
PADS1_TIMES = PADS1 + " peak_us=1200,3400,560000,0,0,0"
PADS1_OFF = PADS1.replace("pin=0,-40,7,0,0,0 diff=0,0,0,0,0,0", "pin=0,-40,8,0,0,0 diff=0,0,1,0,0,0")
NO_REC = ("PADREC:axis=-1 pos=0 pin=0 diff=0 perr=0 at_us=0 state=0 arm_id=0 reason=NONE set=0 eng=0 g=0 b=0 late_max=0 "
          "late_min=0 skip_max=0 late_ticks=0 resync=0 band_skip=0 write_unsure=0 isr_max=0")
REC = ("PADREC:axis=4 pos=200 pin=266 diff=66 perr=66 at_us=5550000 state=7 arm_id=3 reason=TRACK_PAD_MISMATCH_AXIS4 set=2 "
       "eng=0 g=0 b=0 late_max=12 late_min=1 skip_max=0 late_ticks=2 resync=0 band_skip=0 write_unsure=0 isr_max=900")


class Wire:
    """ask(command, prefix) of a link: the reply of the board, RuntimeError when it has none."""

    def __init__(self, **reply):
        self.reply, self.sent = reply, []

    def ask(self, command, prefix):
        self.sent.append(command)
        line = self.reply.get(command.split()[0])
        if line is None or not line.startswith(prefix):
            raise RuntimeError("no reply to " + command)
        return line


def board(build, pads=PADS1, rec=NO_REC, sel="PADSEL:set=1 axes=15"):
    return Wire(**{"COM:BUILD?": f"BUILD:rev=11 build={build}", "COM:PADS?": pads, "COM:PADREC?": rec, "COM:PADSEL": sel})


class Module(unittest.TestCase):
    def test_older_boards_are_asked_nothing_new(self):
        for wire in (board(12), board(3), Wire()):
            result = {}
            self.assertIsNone(r14_pads.read(wire.ask))
            r14_pads.record_end(wire.ask, result)
            self.assertEqual(result, {})
            self.assertEqual(wire.sent, ["COM:BUILD?", "COM:BUILD?"])
            with self.assertRaises(RuntimeError):
                r14_pads.select(wire.ask, 1)
            self.assertEqual(wire.sent, ["COM:BUILD?"] * 3)

    def test_counts_and_differences_per_axis(self):
        wire = board(13)
        pads = r14_pads.read(wire.ask)
        self.assertEqual(wire.sent, ["COM:BUILD?", "COM:PADS?", "COM:PADREC?"])
        self.assertEqual((pads["build"], pads["set"], pads["axes"], pads["tol"], pads["sample_us"]), ([11, 13], 1, [0, 1, 2, 3], 64, 123456))
        self.assertEqual(pads["pos"], [0, -40, 7, 0, None, None])
        self.assertEqual(pads["pin"], [0, -40, 7, 0, None, None])
        self.assertEqual(pads["diff"], [0, 0, 0, 0, None, None])
        self.assertEqual(pads["peak"], [3, 5, 2, 0, None, None])
        self.assertEqual((pads["unread"], pads["mismatch_axes"], pads["record"]), ([], [], None))

    def test_mismatch_stop_is_reported_with_the_record(self):
        wire = board(13, PADS2_OFF, REC)
        result, said = {}, io.StringIO()
        with contextlib.redirect_stdout(said):
            r14_pads.record_end(wire.ask, result)
        pads = result["pads"]
        self.assertEqual((pads["axes"], pads["unread"], pads["mismatch_axes"]), ([0, 4, 5], [5], [4]))
        self.assertEqual((pads["pin"][4], pads["diff"][4], pads["pos"][1]), (201, 1, None))
        rec = result["pad_mismatch_stop"]
        self.assertEqual((rec["axis"], rec["pos"], rec["pin"], rec["diff"], rec["at_us"], rec["state"], rec["reason"], rec["late_max"]),
                         (4, 200, 266, 66, 5550000, 7, "TRACK_PAD_MISMATCH_AXIS4", 12))
        self.assertIn("PIN COUNT MISMATCH STOP: axis 4 booked 200 pin 266 diff 66 reason TRACK_PAD_MISMATCH_AXIS4", said.getvalue())
        # No record: nothing said, no stop reported.
        result, said = {}, io.StringIO()
        with contextlib.redirect_stdout(said):
            r14_pads.record_end(board(13).ask, result)
        self.assertEqual((said.getvalue(), "pad_mismatch_stop" in result, result["pads"]["record"]), ("", False, None))

    def test_peak_times_are_optional(self):
        self.assertNotIn("peak_us", r14_pads.parse_pads(PADS1))
        self.assertEqual(r14_pads.parse_pads(PADS1_TIMES)["peak_us"], [1200, 3400, 560000, 0, None, None])
        with self.assertRaises(ValueError):
            r14_pads.parse_pads(PADS1 + " peak_us=1,2")

    def test_a_count_off_without_a_stop_is_said(self):
        result, said = {}, io.StringIO()
        with contextlib.redirect_stdout(said):
            r14_pads.record_end(board(13, PADS1_OFF).ask, result)
        self.assertEqual((result["pad_mismatch_unstopped"], "pad_mismatch_stop" in result), ([2], False))
        self.assertIn("PIN COUNT OFF WITHOUT A STOP: axes [2]", said.getvalue())

    def test_the_counts_are_read_once_per_run(self):
        wire, result = board(13), {}
        r14_pads.record_end(wire.ask, result)
        first, sent = dict(result), list(wire.sent)
        wire.reply["COM:PADS?"] = PADS2_OFF
        r14_pads.record_end(wire.ask, result)
        self.assertEqual((result, wire.sent), (first, sent))

    def test_track_run_reads_the_counts_before_its_reference_at_the_recovered_home(self):
        # Source order only (the recovery needs a camera and a board): the read, the refusal, then COM:REF.
        text = (Path(__file__).resolve().parents[1] / "tools" / "r14_track_run.py").read_text(encoding="utf-8")
        ref = text.index('link.post(f"COM:REF {token} {a.axis_mask}")')
        read = text.index("r14_pads.record_end(link.ask, result)")
        stop = text.index("no reference at the recovered home")
        self.assertLess(read, stop)
        self.assertLess(stop, ref)
        self.assertEqual(text.count("r14_pads.record_end(link.ask, result)"), 2)

    def test_a_reply_that_does_not_parse_is_an_error_field_only(self):
        result = {}
        r14_pads.record_end(board(13, "PADS:set=1 axes=15 sample_us=1 tol=64 pos=0,0 pin=0 diff=0 perr=0 peak=0").ask, result)
        self.assertEqual(list(result), ["pads_error"])

    def test_selection(self):
        wire = board(13)
        self.assertEqual(r14_pads.select(wire.ask, 1), {"set": 1, "axes": [0, 1, 2, 3]})
        self.assertEqual(wire.sent, ["COM:BUILD?", "COM:PADSEL 1"])
        with self.assertRaises(RuntimeError) as refused:      # the board kept another set
            r14_pads.select(board(13, sel="PADSEL:set=0 axes=1").ask, 2)
        self.assertIn("COM:PADSEL 2 refused", str(refused.exception))


class PadsBoard(MotionBoard):
    """MotionBoard with the three build-13 lines."""

    def __init__(self, build=13, pads=PADS1, rec=NO_REC, grant=True):
        super().__init__(build=build)
        self.pads, self.rec, self.grant, self.pad_set = pads, rec, grant, 0

    def command(self, c):
        if c.split()[0] not in ("COM:PADSEL", "COM:PADS?", "COM:PADREC?"):
            return super().command(c)
        self.seen.append(c)
        assert self.build >= 13, "sent to a board that does not know it: " + c
        if c == "COM:PADS?":
            return self.say(self.pads)
        if c == "COM:PADREC?":
            return self.say(self.rec)
        asked = int(c.split()[1])
        if self.grant and self.state == 0 and not any(self.pos):
            self.pad_set = asked
        self.say(f"PADSEL:set={self.pad_set} axes={(1, 15, 49)[self.pad_set]}")
        return self.say("COM:" + ("ACCEPT" if self.pad_set == asked else "REJECT") + " kind=19 token=0 arm_id=0")


class Probe(unittest.TestCase):
    NEW = ("COM:PADSEL", "COM:PADS?", "COM:PADREC?")

    def test_build_12_is_sent_nothing_new(self):
        b = PadsBoard(build=12)
        result = move(b, ["width"])
        self.assertTrue(result["pass"], result["error"])
        self.assertNotIn("pads", result["end"])
        self.assertFalse([c for c in b.seen if c.split()[0] in self.NEW])

    def test_build_13_records_the_counts_at_the_end(self):
        b = PadsBoard()
        result = move(b, ["width"])
        self.assertTrue(result["pass"], (result["error"], result["release"]))
        pads = result["end"]["pads"]
        self.assertEqual((pads["set"], pads["axes"], pads["pin"], pads["diff"], pads["record"]),
                         (1, [0, 1, 2, 3], [0, -40, 7, 0, None, None], [0, 0, 0, 0, None, None], None))
        self.assertEqual(b.seen[-2:], ["COM:PADS?", "COM:PADREC?"])
        self.assertNotIn("COM:PADSEL 1", b.seen)
        self.assertLessEqual({c.split()[0] for c in b.seen}, {c.split()[0] for c in probe.motion_commands()})

    def test_a_latched_record_fails_the_run(self):
        b = PadsBoard(pads=PADS2_OFF, rec=REC)
        result = move(b, ["width"])
        self.assertFalse(result["pass"])
        self.assertEqual(result["end"]["pads"]["record"]["reason"], "TRACK_PAD_MISMATCH_AXIS4")
        self.assertEqual((result["end"]["pads"]["mismatch_axes"], result["end"]["pads"]["unread"]), ([4], [5]))
        self.assertTrue(any("axis 4 booked 200 pin 266 diff 66" in line for line in result["release"]), result["release"])

    def test_a_count_off_without_a_record_fails_the_run(self):
        b = PadsBoard(pads=PADS1_OFF)
        result = move(b, ["width"])
        self.assertFalse(result["pass"])
        self.assertTrue(any("no stop on record: axes [2]" in line for line in result["release"]), result["release"])
        b = PadsBoard(pads=PADS1_TIMES)
        result = move(b, ["width"])
        self.assertTrue(result["pass"], (result["error"], result["release"]))
        self.assertEqual(result["end"]["pads"]["peak_us"], [1200, 3400, 560000, 0, None, None])

    def test_selection_comes_before_the_reference(self):
        b = PadsBoard()
        result = move(b, ["width"], pads_set=1)
        self.assertTrue(result["pass"], (result["error"], result["release"]))
        self.assertEqual(result["board"]["pads_selected"], {"set": "1", "axes": "15"})
        self.assertLess(b.seen.index("COM:PADSEL 1"), next(i for i, c in enumerate(b.seen) if c.startswith("COM:REF")))

    def test_selection_refused_or_too_old_moves_nothing(self):
        b = PadsBoard(grant=False)
        result = move(b, ["width"], pads_set=2)
        self.assertIn("COM:PADSEL 2 refused", result["error"])
        self.assertEqual(b.seen, ["COM:BUILD?", "COM:STATUS", "COM:PRB?", "COM:PADSEL 2"])
        b = PadsBoard(build=12)
        result = move(b, ["width"], pads_set=1)
        self.assertIn("need rev 11 build 13", result["error"])
        self.assertEqual(b.seen, ["COM:BUILD?", "COM:STATUS", "COM:PRB?"])


if __name__ == "__main__":
    unittest.main()
