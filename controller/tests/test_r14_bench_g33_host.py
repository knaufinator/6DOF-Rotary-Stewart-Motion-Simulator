#!/usr/bin/env python3
"""Host side of build 33 (owner msg 107) in r14_stream_m0_bench.py: app steps carry --w20 / --acc / --livecfg (COM:LIVECFG
through the g33 runner); unset they are bounded as before (3800). --sustain33 (RIG33, owner present, gear 1): sustained legs
above 250k up to n 41666 and 30 s; refused without the flag, at gear 2, past n 41666, and early reversals past cycles x n
76000. The runner of a gear-1 session on --fw-build 33 is BENCH_APP_G33. No port, no app."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import r14_stream_m0_bench as bench  # noqa: E402

SUSTAIN = ("c01 --rate 100000 --n 13888 --limit 41666 --cycles 1 --hold-ms 1000 --pads-set 1 --camera --drive-status --poll-s 0.5\n"
           "r01 --rate 500000 --n 41666 --limit 41666 --cycles 2 --hold-ms 1000 --pads-set 2 --camera --drive-status --poll-s 0.5\n"
           "e01 --rate 500000 --n 7600 --limit 41666 --cycles 10 --pads-set 1 --camera --drive-status --poll-s 0.5\n")


class AppStepsG33(unittest.TestCase):
    def test_unset_bounds_as_before(self):
        a = bench.app_step_args("X", ["--relay", "R.bin", "--w100", "3800"])
        self.assertEqual((a.w20, a.acc, a.w100, a.livecfg), (3800, 3800, 3800, ""))
        for bad in (["--w100", "3801"], ["--w20", "3801"], ["--acc", "3801"], ["--w20", "0"]):
            with self.assertRaises(bench.Refused): bench.app_step_args("X", ["--relay", "R.bin"] + bad)

    def test_livecfg_raises_the_caps(self):
        a = bench.app_step_args("X", ["--relay", "R.bin", "--w20", "10000", "--acc", "5000", "--w100", "50000", "--livecfg", "10000,5000,50000"])
        self.assertEqual((a.w20, a.acc, a.w100), (10000, 5000, 50000))
        for bad in (["--acc", "5001", "--livecfg", "10000,5000,50000"], ["--livecfg", "10001,5000,50000"], ["--livecfg", "10000,5000"],
                    ["--livecfg", "10000,0,50000"], ["--livecfg", "x,y,z"], ["--w100", "50001", "--livecfg", "10000,10000,50000"]):
            with self.assertRaises(bench.Refused): bench.app_step_args("X", ["--relay", "R.bin"] + bad)

    def test_runner_choice(self):
        saved = dict(bench.APP_RUNNER)
        try:
            bench.APP_RUNNER.clear(); bench.APP_RUNNER.update({"gear": 1, "fw_build": 33}); self.assertEqual(bench.app_runner(), bench.BENCH_APP_G33)
            bench.APP_RUNNER["fw_build"] = 32; self.assertEqual(bench.app_runner(), bench.BENCH_APP_G1)
            bench.APP_RUNNER.clear(); bench.APP_RUNNER.update({"gear": 2, "fw_build": 33}); self.assertEqual(bench.app_runner(), bench.BENCH_APP)
        finally:
            bench.APP_RUNNER.clear(); bench.APP_RUNNER.update(saved)


class Sustain33(unittest.TestCase):
    def test_accepted_only_with_the_flag_at_gear_1(self):
        self.assertEqual(len(bench.parse_steps(SUSTAIN, False, 4, 1, True)), 3)
        with self.assertRaises(bench.Refused): bench.parse_steps(SUSTAIN, False, 4, 1, False)
        with self.assertRaises(bench.Refused): bench.parse_steps(SUSTAIN, False, 4, 2, True)

    def test_bounds(self):
        for bad in ("r --rate 500000 --n 41667 --limit 41667 --cycles 1 --hold-ms 1000 --poll-s 0.5",
                    "r --rate 500000 --n 7600 --limit 41666 --cycles 11 --poll-s 0.5",
                    "r --rate 500000 --n 41666 --limit 41666 --cycles 1 --hold-ms 1000 --ramp 10 --poll-s 0.5",
                    "r --rate 100000 --n 41666 --limit 41666 --cycles 12 --hold-ms 1000 --poll-s 0.5"):
            with self.assertRaises(bench.Refused, msg=bad): bench.parse_steps(bad, False, 4, 1, True)
        # unchanged without the flag: the unattended bounds
        self.assertEqual(len(bench.parse_steps("s --rate 500000 --n 2000 --cycles 10 --poll-s 0.5", False, 4, 1, False)), 1)
        with self.assertRaises(bench.Refused): bench.parse_steps("s --rate 500000 --n 2001 --cycles 10 --poll-s 0.5", False, 4, 1, False)

    def test_frozen_rig33_file(self):
        p = Path(r"C:\6dof-soak\six-motor\g33\rig\sustain33.steps")
        if not p.exists(): self.skipTest("RIG33 steps file not on this PC")
        self.assertEqual(len(bench.parse_steps(p.read_text(encoding="utf-8"), False, 4, 1, True)), 22)


if __name__ == "__main__":
    unittest.main()
