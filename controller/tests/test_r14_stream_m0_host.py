#!/usr/bin/env python3
"""Host side of the stream of motor 0 (rev 11 build 23): tools/r14_stream_m0.py. No port is opened. The bounds
of the script are held against include/R14StreamM0Model.h, its refusal against the rules of the model, and its
verdict against the lines main/R14Commission.cpp prints: a disagreement between booked count and pin pulse
counter, a pulse on another axis, or an end away from the start is never a pass."""
import re
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import r14_stream_m0 as m0  # noqa: E402

HEADER = (ROOT / "include" / "R14StreamM0Model.h").read_text(encoding="utf-8")


def constant(name):
    return int(re.search(r"\b%s=(\d+)" % name, HEADER).group(1))


def args(**k):
    a = m0.parser().parse_args(["--port", "X", "--out", "X", "--rate", "500000", "--n", "2000", "--cycles", "10"])
    for key, v in k.items(): setattr(a, key, v)
    return a


def result(**k):
    r = dict(have=1, open_step=0, detail=0, booked=0, pin=0, diff=0, fault=0, dead=0, quiet=1, done=1, halted=0, cycles=10, pulses=40000,
             blocks=200, underruns=0, refused=0, dropped=0, stops=0, halts=1, bracket_bad=0, addr_bad=0, doubt=0)
    r.update(k)
    return {key: str(v) for key, v in r.items()}


TIMING = {"pin_other": "0,0,0,0,0", "render_max_us": "40", "r_over": "0"}
HOME = {"state": "0", "ref": "1", "pos": "0", "pad": "0", "reason": "STREAM_DONE_DISARMED_REFERENCE_KEPT"}
DRIVE = "R14:iox=1 adc=1 fresh=1 hall_nc=0x00 alarms=0x00 field_good_local=1 field_fault=0 pulse_enable=0 torque_q_all=1 vcc5_mv=5009 motion_qualified=0"


class Bounds(unittest.TestCase):
    def test_constants_are_those_of_the_firmware(self):
        self.assertEqual(m0.LIMIT_DEFAULT, constant("kLimitDefault"))
        self.assertEqual(m0.LIMIT_CEILING, constant("kLimitCeiling"))
        self.assertEqual(m0.COUNTER_MAX, constant("kLimitCeiling"))   # build 29: kCounterSafe=kLimitCeiling
        self.assertEqual(m0.RATE_MAX, constant("kRateMax"))
        self.assertEqual(m0.RATE_MIN, constant("kRateMin"))
        self.assertEqual(m0.N_MIN, constant("kNMin"))
        self.assertEqual(m0.RAMP_MAX, constant("kRampMax"))
        self.assertEqual(m0.CYCLES_MAX, constant("kCyclesMax"))
        self.assertEqual(m0.LIMIT_DEFAULT, 13888)
        self.assertEqual(m0.LIMIT_CEILING, 41000)
        self.assertEqual(m0.COUNTER_MAX, 41000)
        # 60 degrees of the arm (the owner's bound) is 41666 pulses: the ceiling is inside it.
        self.assertLess(m0.LIMIT_CEILING, 41666)

    def test_refusals(self):
        self.assertIsNone(m0.refusal(500000, 2000, 10))
        self.assertIsNone(m0.refusal(500000, 13888, 1))
        self.assertIsNone(m0.refusal(500000, -13888, 1))
        self.assertEqual(m0.refusal(500000, 13889, 1), "N_OVER_LIMIT")
        self.assertEqual(m0.refusal(502000, 2000, 1), "RATE")
        self.assertEqual(m0.refusal(499000, 2000, 1), "RATE")
        self.assertEqual(m0.refusal(500000, 199, 1), "N_TOO_SMALL")
        self.assertEqual(m0.refusal(500000, 2001, 1, centred=True), "N_ODD_CENTRED")
        self.assertIsNone(m0.refusal(500000, 27776, 1, centred=True))
        self.assertEqual(m0.refusal(500000, 27778, 1, centred=True), "N_OVER_LIMIT")
        self.assertEqual(m0.refusal(500000, 2000, 1, limit=41001), "LIMIT_OVER_CEILING")
        self.assertIsNone(m0.refusal(500000, 2000, 1, limit=29001))
        self.assertIsNone(m0.refusal(500000, 41000, 1, limit=41000))
        self.assertIsNone(m0.refusal(500000, 29000, 1, limit=29000))
        self.assertEqual(m0.refusal(500000, 2000, 0), "CYCLES")
        self.assertEqual(m0.refusal(500000, 2000, 1, ramp=251), "RAMP")

    def test_pattern_figures(self):
        self.assertEqual(m0.total_pulses(-2000, 25000), 100000000)
        self.assertGreater(m0.expected_seconds(500000, 2000, 25000), 200.0)


class Verdict(unittest.TestCase):
    def judge(self, a=None, res=None, tim=None, after=None, refused=None, drive=DRIVE):
        return m0.verdict(a or args(), result() if res is None else res, TIMING if tim is None else tim, {}, HOME if after is None else after, None, refused, drive)

    def test_clean_run_passes(self):
        ok, why = self.judge()
        self.assertTrue(ok, why)

    def test_build_23_is_required(self):
        self.assertEqual(m0.MIN_BUILD, (11, 23))

    def test_motor_run_is_judged_by_its_drives(self):
        # Build 23 (gate note of build 22): an alarm, a lost field or a lost torque latch fails a motor run
        # whatever the counts say, and a run without the R14:STATUS line is not a pass either.
        for bad in ("alarms=0x01", "field_good_local=0", "field_fault=1", "torque_q_all=0"):
            key = bad.split("=")[0]
            line = re.sub(r"%s=\S+" % key, bad, DRIVE)
            ok, why = self.judge(drive=line)
            self.assertFalse(ok, bad)
        self.assertIn("drive alarm", " ".join(self.judge(drive=DRIVE.replace("alarms=0x00", "alarms=0x20"))[1]))
        self.assertFalse(self.judge(drive=None)[0])
        self.assertFalse(self.judge(drive="")[0])
        # A dry run has no field and no torque: it is judged by its counts alone, as before.
        away = {"state": "0", "ref": "0", "pos": "0", "pad": "0", "reason": "STREAM_DRY_DONE"}
        ok, why = self.judge(a=args(dry=True), after=away, drive=DRIVE.replace("field_good_local=1", "field_good_local=0").replace("torque_q_all=1", "torque_q_all=0"))
        self.assertTrue(ok, why)

    def test_count_disagreement_fails(self):
        ok, why = self.judge(res=result(pin=-1, diff=1))
        self.assertFalse(ok)
        self.assertIn("DISAGREEMENT between booked count and pin pulse counter", " ".join(why))

    def test_other_axis_fails(self):
        ok, why = self.judge(tim=dict(TIMING, pin_other="0,0,1,0,0"))
        self.assertFalse(ok)

    def test_not_home_fails(self):
        self.assertFalse(self.judge(after=dict(HOME, pos="3", pad="3"))[0])
        self.assertFalse(self.judge(after=dict(HOME, ref="0"))[0])
        self.assertFalse(self.judge(after=dict(HOME, state="6"))[0])
        self.assertFalse(self.judge(res=result(booked=4, pin=4))[0])

    def test_short_pattern_underrun_fault_refused_fail(self):
        self.assertFalse(self.judge(res=result(pulses=39999))[0])
        self.assertFalse(self.judge(res=result(underruns=1))[0])
        self.assertFalse(self.judge(res=result(fault=1))[0])
        self.assertFalse(self.judge(res=result(refused=1))[0])
        self.assertFalse(self.judge(res=result(quiet=0))[0])
        self.assertFalse(self.judge(res=result(open_step=11))[0])
        self.assertFalse(self.judge(res={})[0])

    def test_ordered_stop(self):
        a = args(stop="stream")
        ok, why = self.judge(a=a, res=result(done=0, pulses=1234, booked=234, pin=234))
        self.assertTrue(ok, why)
        self.assertFalse(self.judge(a=a, res=result(done=0, pulses=1234, booked=234, pin=233, diff=1))[0])

    def test_hard_stop_of_a_motor_stream_drops_the_reference(self):
        # Build 22: never held with the reference kept (state 9 ref 1) - that end is a failure of the run.
        a = args(stop="estop")
        gone = {"state": "6", "ref": "0", "pos": "777", "pad": "777", "reason": "STOP_OR_EXTERNAL_FAULT"}
        ok, why = self.judge(a=a, res=result(done=0, fault=6, dead=1, booked=777, pin=777, pulses=777), after=gone)
        self.assertTrue(ok, why)
        self.assertFalse(self.judge(a=a, res=result(done=0, booked=777, pin=777), after=dict(gone, pad="776"))[0])
        self.assertFalse(self.judge(a=a, res=result(done=0, booked=777, pin=777), after=dict(gone, state="9", ref="1"))[0])
        self.assertFalse(self.judge(a=a, res=result(done=0, booked=777, pin=777), after=dict(gone, state="9"))[0])
        self.assertFalse(self.judge(a=a, res=result(done=0, booked=777, pin=777), after=dict(gone, ref="1"))[0])

    def test_hard_stop_on_the_motor_needs_the_owner(self):
        base = ["--port", "X", "--out", "X", "--rate", "100000", "--n", "400", "--cycles", "1", "--stop", "estop"]
        with self.assertRaises(SystemExit) as e: m0.main(base)
        self.assertIn("reference dropped", str(e.exception))
        self.assertFalse(hasattr(m0.parser().parse_args(base), "home"))

    def test_centred_bare_and_with_value(self):
        base = ["--port", "X", "--out", "X", "--rate", "100000", "--n", "400", "--cycles", "1"]
        self.assertEqual(m0.parser().parse_args(base).centred, 0)
        self.assertEqual(m0.parser().parse_args(base + ["--centred"]).centred, 1)
        self.assertEqual(m0.parser().parse_args(base + ["--centred", "1"]).centred, 1)
        self.assertEqual(m0.parser().parse_args(base + ["--centred", "0"]).centred, 0)
        self.assertEqual(m0.parser().parse_args(base + ["--centred", "--ramp", "2"]).centred, 1)

    def test_dry_stop_ends_where_it_stands(self):
        a = args(stop="stream", dry=True)
        away = {"state": "0", "ref": "0", "pos": "234", "pad": "234", "reason": "STREAM_DRY_ENDED_AWAY"}
        res = result(done=0, pulses=1234, booked=234, pin=234)
        ok, why = self.judge(a=a, res=res, after=away)
        self.assertTrue(ok, why)
        self.assertFalse(self.judge(a=a, res=res, after=dict(away, pad="233"))[0])
        self.assertFalse(self.judge(a=a, res=res, after=dict(away, pos="214", pad="214"))[0])
        self.assertFalse(self.judge(a=a, res=res, after=dict(away, state="6", reason="COUNT_OR_TARGET_MISMATCH"))[0])

    def test_refusal_only_passes_when_expected(self):
        self.assertFalse(self.judge(refused="N_OVER_LIMIT")[0])
        self.assertTrue(self.judge(a=args(expect="refused"), refused="N_OVER_LIMIT")[0])
        self.assertFalse(self.judge(a=args(expect="refused"))[0])


if __name__ == "__main__":
    unittest.main()
