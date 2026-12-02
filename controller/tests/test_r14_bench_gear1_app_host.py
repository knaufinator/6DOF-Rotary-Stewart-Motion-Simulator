#!/usr/bin/env python3
"""Host side of FIX5 (2): app steps of a gear-1 session run the gear-1 runner (BENCH_APP_G1, bench-g31\\game-g31\\
bench_app_g31.py) with --expect-gear 1; gear 2 keeps BENCH_APP (live26); a steps file can never name the gear; a gear-1
session with app steps needs --fw-build 31 or later. No port, no app: a fake runner script stands in."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import r14_stream_m0_bench as bench  # noqa: E402

FAKE = r'''import json, os, sys
a = sys.argv[1:]; label = a[0]; out = a[a.index("--out") + 1]
os.makedirs(os.path.join(out, label), exist_ok=True)
json.dump({"argv": a, "rc": 0, "r14_final": {"state": "ENDED", "booked": 5, "pin": 5, "diff": 0}, "app_tx": {"frames": 9},
           "scale": {"gear": 1, "ppd_milli": 1388889}, "camera_guard": {"max_abs_deg": 1.0}},
          open(os.path.join(out, label, "run.json"), "w"))
'''


class GearOneRunner(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.dir = Path(self.tmp.name)
        self.runner = self.dir / "runner.py"; self.runner.write_text(FAKE, encoding="utf-8")
        self.saved = dict(bench.APP_RUNNER)

    def tearDown(self):
        bench.APP_RUNNER.clear(); bench.APP_RUNNER.update(self.saved); self.tmp.cleanup()

    def argv_of(self, rc_srec):
        rc, srec, _ = rc_srec
        self.assertEqual(rc, 0)
        return json.loads((self.dir / "o" / "app" / "G0" / "run.json").read_text(encoding="utf-8"))["argv"], srec

    STEP = ["app", "--relay", "x.bin", "--secs", "12", "--gain", "112", "--limit", "8000", "--w100", "3800", "--max-s", "30", "--padsel", "1"]

    def test_gear1_runs_the_gear1_runner_with_expect_gear(self):
        bench.APP_RUNNER["gear"] = 1
        self.assertEqual(bench.app_runner(), bench.BENCH_APP_G1)
        with mock.patch.object(bench, "BENCH_APP_G1", self.runner), mock.patch.object(bench, "BENCH_APP", self.dir / "not-this.py"):
            argv, srec = self.argv_of(bench.run_app_step(str(self.dir / "o"), "G0", self.STEP + ["--expect-gear", "1"], 7))
        self.assertEqual(argv[argv.index("--expect-gear") + 1], "1"); self.assertNotIn("--padsel", argv)
        self.assertEqual(srec["scale"]["gear"], 1); self.assertEqual(srec["camera_guard"]["max_abs_deg"], 1.0)
        # without --expect-gear 1 a gear-1 app step is refused before any runner starts
        with mock.patch.object(bench, "BENCH_APP_G1", self.runner):
            with self.assertRaises(bench.Refused): bench.run_app_step(str(self.dir / "o2"), "G0", self.STEP, 7)
        self.assertFalse((self.dir / "o2").exists())

    def test_gear2_keeps_the_live26_runner(self):
        bench.APP_RUNNER["gear"] = 2
        self.assertEqual(bench.app_runner(), bench.BENCH_APP)
        self.assertEqual(bench.BENCH_APP.parts[-3:], ("game-ai-500k", "live26", "bench_app_live.py"))
        self.assertEqual(bench.BENCH_APP_G1.parts[-3:], ("bench-g31", "game-g31", "bench_app_g31.py"))

    def test_a_steps_file_never_names_the_gear(self):
        for extra in (["--expect-gear", "1"], ["--expect-build", "31"], ["--expect-commit", "3c5b407"]):
            with self.assertRaises(bench.Refused): bench.app_step_file_args("G0", self.STEP[1:] + extra)
        bench.app_step_file_args("G0", self.STEP[1:])           # as written in game-g31.steps
        with self.assertRaises(bench.Refused): bench.app_step_file_args("G0", ["--relay", "x", "--limit", "13889"])

    def test_the_game_steps_file_parses_inside_the_bounds(self):
        f = bench.BENCH_DIR / "bench-g31" / "game-g31" / "game-g31.steps"
        if not f.exists(): self.skipTest("game-g31.steps is not on this PC")
        steps = bench.parse_steps(f.read_text(encoding="utf-8"), gear=1)
        self.assertEqual([l for l, _ in steps], ["G0", "G1", "G2", "G3"])
        for label, argv in steps:
            a = bench.app_step_args(label, argv[1:])
            self.assertLessEqual(a.limit / 1388.889, 7.51)      # every clamp within 7.5 arm degrees at gear 1 (<< 60)


if __name__ == "__main__":
    unittest.main()
