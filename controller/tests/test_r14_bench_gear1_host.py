#!/usr/bin/env python3
"""Host side of bench-gear1 (2026-11-22, all six drives Pn98 = 1: electronic gear 1:1, 1388.889 command pulses per
arm degree; the firmware assumes 694.444 and is not told). What tools/r14_stream_m0.py and
tools/r14_stream_m0_bench.py added, with no port and no camera (the fake board and camera of
test_r14_stream_m0_drive_host.Bench):
  --pulses-per-deg: only the two gears; every camera figure of the run uses it; the default run is unchanged;
  --scale-check: the far end judged against both gears; the verdict; a FINDING (exit 3) when the drive is not at
    the gear of the run, never when it is; the guard takes the wider (gear 2/1) envelope, so a drive at either
    gear plays the scale pattern to its end without a guard stop;
  --poll-s: the poll interval of a running stream, bounded; the session's --max-poll-hz;
  the session hands --pulses-per-deg to every step and refuses app steps at gear 1;
  --allow-python with a relative script and its working directory;
  the engine-0 view copy (scale x 694.4445 / P) and --amp-deg bounds."""
import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import r14_stream_m0 as m0  # noqa: E402
import r14_stream_m0_bench as bench  # noqa: E402
import test_r14_stream_m0_drive_host as dh  # noqa: E402
import test_r14_stream_m0_bench_host as bh  # noqa: E402

G1, G2 = m0.GEAR_PPD[1], m0.GEAR_PPD[2]
# The fake camera reads cam_scale * (pulses) / 694.44: a drive at gear 1/1 is cam_scale 694.44 / 1388.889 = 0.5.
GEAR1_CAM = dh.PPD / G1


class Units(unittest.TestCase):
    def test_gear_of_takes_the_two_gears_only(self):
        self.assertEqual(m0.gear_of(694.44), 2); self.assertEqual(m0.gear_of(694.4445), 2); self.assertEqual(m0.gear_of(1388.889), 1)
        for bad in (500.0, 1000.0, 2777.8, 0.0, 694.444 * 1.01): self.assertIsNone(m0.gear_of(bad), bad)
        self.assertEqual(m0.PPD_DEFAULT, m0.r14_gear.PULSES_PER_DEG_GEAR2)   # FIX_GUARD: r14_gear is the one source

    def test_the_bands_of_the_scale_check_do_not_touch_from_about_400_pulses(self):
        for n in (1389, -1389, 2778, -2778, 1000, 700): self.assertIsNone(m0.scale_check_refusal(n), n)
        self.assertIsNotNone(m0.scale_check_refusal(200)); self.assertIsNotNone(m0.scale_check_refusal(-300))
        b = m0.scale_bands(1389)
        self.assertAlmostEqual(b[1][0], 1.0, places=3); self.assertAlmostEqual(b[2][0], 2.0, places=3)
        self.assertAlmostEqual(b[1][1], 0.15 + 0.08 * 1.0, places=3); self.assertAlmostEqual(b[2][1], 0.15 + 0.08 * 2.0, places=3)

    def test_the_verdict(self):
        r = m0.scale_check_report
        self.assertEqual(r(1.0, 1389, G1)["verdict_gear"], 1); self.assertEqual(r(0.80, 1389, G1)["verdict_gear"], 1)
        self.assertEqual(r(2.0, 1389, G1)["verdict_gear"], 2); self.assertEqual(r(-4.1, -2778, G1)["verdict_gear"], 2)
        self.assertIsNone(r(1.5, 1389, G1)["verdict_gear"]); self.assertIsNone(r(0.5, 1389, G1)["verdict_gear"])
        x = r(1.0, 1389, G1)
        self.assertEqual(x["expected_gear"], 1); self.assertAlmostEqual(x["measured_pulses_per_deg"], 1389.0); self.assertAlmostEqual(x["far_over_gear1"], 1.0, places=3)

    def test_the_envelope_follows_the_pulses_per_degree(self):
        lo2, hi2 = m0.camera_envelope(2778, G2); lo1, hi1 = m0.camera_envelope(2778, G1)
        self.assertAlmostEqual(hi2, 4.0 + 0.15 + 0.32, places=2); self.assertAlmostEqual(hi1, 2.0 + 0.15 + 0.16, places=2)
        self.assertAlmostEqual(lo1, -0.31, places=2)
        self.assertEqual(m0.camera_envelope(2000), m0.camera_envelope(2000, m0.PULSES_PER_DEG))

    def test_the_envelope_of_a_centred_pattern_is_both_sides(self):
        lo, hi = m0.camera_envelope(4000, G1, centred=True)
        g = 0.15 + 0.08 * 4000 / G1
        self.assertAlmostEqual(hi, 2000 / G1 + g); self.assertAlmostEqual(lo, -2000 / G1 - g)
        self.assertIsNone(m0.camera_outside([(0, -1.4)] * 3, 0.0, 4000, G1, centred=True))
        self.assertIsNotNone(m0.camera_outside([(0, -1.4)] * 3, 0.0, 4000, G1))      # the uncentred envelope would stop it
        self.assertIsNotNone(m0.camera_outside([(0, -2.2)] * 3, 0.0, 4000, G1, centred=True))


class Runs(unittest.TestCase):
    """Runs of r14_stream_m0.run against the fake board and camera of the drive tests."""
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.real = (m0.Board, m0.CameraSampler)

    def tearDown(self):
        m0.PULSES_PER_DEG = m0.PPD_DEFAULT      # run() sets the module figure; the other test files expect the default
        m0.Board, m0.CameraSampler = self.real; self.tmp.cleanup()

    run_it = dh.Run.run_it

    def test_the_default_run_is_that_of_before(self):
        w = dh.Bench(cam_scale=0.95)
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "2", "--hold-ms", "700", "--camera", "--camera-view", "v")
        self.assertEqual(code, 0, self.text)
        self.assertEqual(rec["pulses_per_deg"], m0.PPD_DEFAULT); self.assertFalse(rec["scale_check"]); self.assertEqual(rec["poll_s"], 0.2)
        self.assertNotIn("scale_check", rec["camera"]["plateau"]); self.assertIn("n/694.44", rec["camera"]["plateau"]["judged"])

    def test_gear1_run_judges_against_n_over_1388(self):
        w = dh.Bench(cam_scale=GEAR1_CAM)
        code, rec = self.run_it(w, "--rate", "100000", "--n", "2000", "--cycles", "2", "--hold-ms", "1000", "--camera", "--camera-view", "v", "--pulses-per-deg", "1388.889")
        self.assertEqual(code, 0, self.text + str(rec.get("camera_finding")))
        p = rec["camera"]["plateau"]
        self.assertAlmostEqual(p["expected_deg"], 2000 / G1, places=4); self.assertAlmostEqual(p["far_deg"], 2000 / G1, places=3)
        self.assertIn("n/1388.889", p["judged"]); self.assertAlmostEqual(rec["camera"]["pulses_per_deg"], G1, places=3)

    def test_gear1_run_on_a_drive_at_gear2_is_a_finding(self):
        # The run assumes 1:1, the drive is at 2:1: the arm goes twice as far. The guard envelope of gear 1 is passed
        # on the leg out and the stream is ended in order (exit 3, counts right).
        w = dh.Bench(cam_scale=1.0)
        code, rec = self.run_it(w, "--rate", "100000", "--n", "2000", "--cycles", "2", "--hold-ms", "1000", "--camera", "--camera-view", "v", "--pulses-per-deg", "1388.889")
        self.assertEqual(code, 3, self.text); self.assertIn("camera_guard", rec)
        self.assertTrue(any("outside" in f for f in rec["camera_finding"]))

    def test_gear2_run_on_a_drive_at_gear1_is_a_finding(self):
        w = dh.Bench(cam_scale=GEAR1_CAM)
        code, rec = self.run_it(w, "--rate", "100000", "--n", "2000", "--cycles", "2", "--hold-ms", "1000", "--camera", "--camera-view", "v")
        self.assertEqual(code, 3, self.text)
        self.assertTrue(any("beyond the band" in f for f in rec["camera_finding"]), rec["camera_finding"])

    def scale(self, cam, n, ppd="1388.889"):
        w = dh.Bench(cam_scale=cam)
        code, rec = self.run_it(w, "--rate", "20000", "--n", str(n), "--cycles", "2", "--hold-ms", "1000", "--camera", "--camera-view", "v",
                                "--pulses-per-deg", ppd, "--scale-check", "--poll-s", "0.25")
        return w, code, rec

    def test_scale_check_at_gear1_passes_and_names_gear1(self):
        for n in (1389, -1389, 2778, -2778):
            w, code, rec = self.scale(GEAR1_CAM, n)
            self.assertEqual(code, 0, "%s %s %s" % (n, self.text, rec.get("camera_finding")))
            sc = rec["camera"]["plateau"]["scale_check"]
            self.assertEqual((sc["verdict_gear"], sc["expected_gear"]), (1, 1), n)
            self.assertAlmostEqual(sc["measured_pulses_per_deg"], G1, delta=5); self.assertNotIn("camera_guard", rec)
            self.assertEqual(rec["poll_s"], 0.25); self.assertTrue(rec["scale_check"])

    def test_scale_check_on_a_drive_at_gear2_plays_to_the_end_and_is_a_finding(self):
        for n in (1389, -2778):
            w, code, rec = self.scale(1.0, n)
            self.assertEqual(code, 3, self.text)
            self.assertNotIn("camera_guard", rec)                       # the wider envelope: no guard stop
            sc = rec["camera"]["plateau"]["scale_check"]
            self.assertEqual(sc["verdict_gear"], 2); self.assertTrue(any("says drive gear 2" in f for f in rec["camera_finding"]))

    def test_scale_check_neither_gear_is_a_finding(self):
        w, code, rec = self.scale(0.75, 1389)                            # 1.5 deg for 1389 pulses: neither
        self.assertEqual(code, 3, self.text)
        self.assertIsNone(rec["camera"]["plateau"]["scale_check"]["verdict_gear"])
        self.assertTrue(any("neither gear" in f for f in rec["camera_finding"]))

    def test_scale_check_at_gear2_run_names_gear2(self):
        w, code, rec = self.scale(1.0, 2778, ppd="694.444")
        self.assertEqual(code, 0, self.text + str(rec.get("camera_finding")))
        self.assertEqual(rec["camera"]["plateau"]["scale_check"]["verdict_gear"], 2)

    def test_poll_interval(self):
        w = dh.Bench()
        code, rec = self.run_it(w, "--rate", "20000", "--n", "2000", "--cycles", "2", "--hold-ms", "1000", "--poll-s", "0.5", "--drive-status")
        self.assertEqual(code, 0, self.text)
        t = [p["t"] for p in rec["polls"]]
        gaps = [b - a for a, b in zip(t, t[1:])]
        self.assertGreaterEqual(min(gaps), 0.45, gaps)

    def test_bad_options_refused_before_anything_is_sent(self):
        for extra in (["--pulses-per-deg", "1000"], ["--poll-s", "0.1"], ["--poll-s", "2"], ["--scale-check"],
                      ["--scale-check", "--camera", "--camera-view", "v"],
                      ["--scale-check", "--camera", "--camera-view", "v", "--hold-ms", "1000", "--plateau-ref-deg", "1.0"]):
            w = dh.Bench()
            argv = ["--rate", "20000", "--n", "1389", "--cycles", "1"] + extra
            with self.assertRaises(SystemExit, msg=extra):
                self.run_it(w, *argv)
            self.assertEqual(w.sent, [], extra)


class Steps(unittest.TestCase):
    def test_step_options(self):
        s = bench.parse_steps("a --rate 20000 --n 1389 --cycles 2 --hold-ms 1000 --camera --scale-check --poll-s 0.25")
        self.assertEqual(s[0][0], "a")
        with self.assertRaises(bench.Refused): bench.parse_steps("a --rate 20000 --n 1389 --cycles 2 --pulses-per-deg 1388.889")
        with self.assertRaises(bench.Refused): bench.parse_steps("a --rate 20000 --n 1389 --cycles 2 --scale-check")
        with self.assertRaises(bench.Refused): bench.parse_steps("a --rate 20000 --n 200 --cycles 2 --hold-ms 1000 --camera --scale-check")

    def test_max_poll_hz(self):
        ok = "a --rate 100000 --n 2000 --cycles 5 --poll-s 0.25\nb --rate 100000 --n 2000 --cycles 5 --poll-s 0.5 --drive-status"
        self.assertEqual(len(bench.parse_steps(ok, max_poll_hz=4)), 2)
        for bad in ("a --rate 100000 --n 2000 --cycles 5", "a --rate 100000 --n 2000 --cycles 5 --poll-s 0.25 --drive-status"):
            with self.assertRaises(bench.Refused): bench.parse_steps(bad, max_poll_hz=4)
            self.assertEqual(len(bench.parse_steps(bad)), 1)           # no rule unless asked for

    def test_the_gear1_steps_files_are_inside_the_bounds(self):
        here = Path(r"C:\6dof-soak\bench-gear1")
        for name in ("scale-check.steps", "ladder-gear1.steps"):
            f = here / name
            if not f.exists(): self.skipTest("%s not on this PC" % f)
            steps = bench.parse_steps(f.read_text(encoding="utf-8"), max_poll_hz=4)
            for label, argv in steps:
                a = bench.step_needs(argv)
                self.assertLessEqual(m0.expected_seconds(a.rate, a.n, a.cycles, a.ramp, a.rate_back, a.hold_ms), 20.0, label)
                self.assertTrue(a.camera, label)


class AllowPython(unittest.TestCase):
    CAMHUB = r"C:\6dof-soak\full-swing\stream\camhub.py"

    def test_relative_script_with_its_working_directory(self):
        line = '"C:\\venv\\Scripts\\python.exe" camhub.py --index 1 --mode 60'
        self.assertFalse(bench.allowed_python(line, [self.CAMHUB]))
        self.assertTrue(bench.allowed_python(line, [self.CAMHUB], cwd=r"C:\6dof-soak\full-swing\stream"))
        self.assertFalse(bench.allowed_python(line, [self.CAMHUB], cwd=r"C:\elsewhere"))
        self.assertTrue(bench.allowed_python('python.exe C:/6dof-soak/full-swing/stream/camhub.py', [self.CAMHUB]))
        self.assertFalse(bench.allowed_python('python.exe -c "import camhub"', [self.CAMHUB], cwd=r"C:\6dof-soak\full-swing\stream"))

    def test_other_python_uses_the_working_directory(self):
        table = [(10, 1, "python.exe", "python.exe me.py"), (20, 1, "python.exe", "python.exe camhub.py --mode 60"),
                 (21, 20, "python.exe", "python.exe camhub.py --mode 60"), (30, 1, "python.exe", "python.exe build.py")]
        cwd = {20: r"C:\6dof-soak\full-swing\stream", 21: r"C:\6dof-soak\full-swing\stream", 30: r"C:\6dof-soak\full-swing\stream"}
        seen = {}
        why = bench.other_python(table, 10, [self.CAMHUB], seen, cwd_of=cwd.get)
        self.assertIn("30", why); self.assertEqual(set(seen), {20, 21})
        self.assertIsNone(bench.other_python(table[:3], 10, [self.CAMHUB], {}, cwd_of=cwd.get))
        self.assertIn("20", bench.other_python(table[:3], 10, [self.CAMHUB], {}, cwd_of=lambda pid: None))


class Engine0(unittest.TestCase):
    def test_amp_and_gear_bounds(self):
        p = bench.parser()
        a = p.parse_args(["engine0", "--view", "v", "--out", "o"])
        self.assertEqual(a.amp_deg, 5.0); self.assertIsNone(a.pulses_per_deg); self.assertIsNone(a.cpu_max)
        self.assertEqual(bench.ENGINE0_ARGS[bench.ENGINE0_ARGS.index("--amp-deg") + 1], "5")

    def test_cpu_busy(self):
        self.assertIsNone(bench.cpu_busy(None))
        self.assertIsNotNone(bench.cpu_busy(-1.0))          # any load is above -1 %


class GearSession(bh.Session):
    """The session hands --pulses-per-deg to every step; app steps are refused at gear 1/1; --max-poll-hz."""
    def setUp(self):
        super().setUp(); self.argv = {}
        real = self.w.step
        def step(port, out, label, argv):
            self.argv[label] = list(argv); return real(port, out, label, argv)
        self.w.step = step

    def tearDown(self):
        m0.PULSES_PER_DEG = m0.PPD_DEFAULT; super().tearDown()

    def test_gear1_session_hands_the_figure_to_every_step(self):
        self.assertEqual(self.go(pulses_per_deg=1388.889), 0)
        for label in ("s100k", "s500k"):
            a = self.argv[label]; self.assertEqual(a[a.index("--pulses-per-deg") + 1], "1388.889", a)
        self.assertEqual((self.rec["pulses_per_deg"], self.rec["gear"]), (1388.889, 1))

    def test_default_session_hands_nothing(self):
        self.assertEqual(self.go(), 0)
        for a in self.argv.values(): self.assertNotIn("--pulses-per-deg", a)
        self.assertEqual(self.rec["gear"], 2)

    def test_other_figures_and_poll_rates_are_not_started(self):
        self.assertEqual(self.go(pulses_per_deg=1000.0), 2); self.sent_nothing_that_moves()
        self.assertIn("neither gear", self.rec["refused"])

    def test_max_poll_hz_refuses_the_default_poll(self):
        self.assertEqual(self.go(max_poll_hz=4.0), 2); self.sent_nothing_that_moves()
        self.assertIn("status polls a second", self.rec["refused"])

    def test_app_steps_refused_at_gear1(self):
        (self.dir / "steps.txt").write_text("L0 app --relay R2.bin --secs 12 --gain 45 --limit 3000 --w100 3800 --max-s 30 --padsel 1\n", encoding="utf-8")
        self.assertEqual(self.go(pulses_per_deg=1388.889, fw_build=26, fw_commit="31c7a3d"), 2); self.sent_nothing_that_moves()
        self.assertIn("app steps", self.rec["refused"])


class Engine0Capture(unittest.TestCase):
    """bench engine0 in capture mode: no port, no camera, no pose tool; the command line and the view copy it makes."""
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); d = Path(self.tmp.name)
        self.view = d / "view.json"
        self.view.write_text(json.dumps({"band": [1, 2, 3, 4], "sign": 1.0, "scale": 1.244, "home_raw_deg": 6.818,
                                         "arms": [{"name": "hub5", "template": "hub5-rest.png"}]}), encoding="utf-8")
        self.saved = (bench.pc_busy, bench.find_port, bench.camera_home, m0.Board, bench.subprocess.run)
        self.cmds = []

        class Board:
            def __init__(s, port, log): pass
            def pump(s, t, want=None): return []
            def ask(s, cmd, prefix, t=1.0):
                return {"COM:BUILD?": "BUILD:rev=11 build=26 commit=31c7a3d", "COM:ENGMODE 1 20": "ENGMODE:ok=1 mode=1 entry=20",
                        "R14:STATUS": "R14:iox=1 adc=1 fresh=1 alarms=0x00 field_good_local=0 field_fault=1 pulse_enable=0 torque_q_all=1",
                        "COM:STATUS": "COM:state=0 ready=1 ref=0 pos=0 target=0 pad=0 goal=0 span=0 raw_estop=0 exact=1 away=0 reason=REFERENCE_LOST_POWER"}[cmd]
            def close(s): pass

        def run(cmd, **k):
            self.cmds.append(cmd)
            out = Path(cmd[cmd.index("--out") + 1]); out.mkdir(parents=True, exist_ok=True)
            (out / "result.json").write_text(json.dumps({"status": "ABORTED"}), encoding="utf-8")
            return type("R", (), {"returncode": 1})()
        bench.pc_busy = lambda *a, **k: None; bench.find_port = lambda p: "COM10"
        bench.camera_home = lambda v, i=1: {"deg": 0.01, "noise_deg": 0.01, "seen": 1.0}
        m0.Board = Board; bench.subprocess.run = run

    def tearDown(self):
        bench.pc_busy, bench.find_port, bench.camera_home, m0.Board, bench.subprocess.run = self.saved; self.tmp.cleanup()

    def go(self, *extra):
        a = bench.parser().parse_args(["engine0", "--view", str(self.view), "--out", str(Path(self.tmp.name) / "out"), "--owner-accepts-six-torque-latch"] + list(extra))
        with redirect_stdout(io.StringIO()): return bench.engine0(a)

    def test_gear1_view_copy_and_amplitude(self):
        # Build 31: the pose tool converts at the gear itself (--gear 1, checked against the board): the view as it is.
        self.assertEqual(self.go("--amp-deg", "2", "--pulses-per-deg", "1388.889"), 1)      # the fake pose tool "fails": STOPPED.txt
        cmd = self.cmds[0]
        self.assertEqual(cmd[cmd.index("--amp-deg") + 1], "2")
        self.assertEqual(cmd[cmd.index("--gear") + 1], "1")
        self.assertEqual(Path(cmd[cmd.index("--view") + 1]), self.view)

    def test_default_is_the_view_itself_and_5_degrees(self):
        self.go()
        cmd = self.cmds[0]
        self.assertEqual(cmd[cmd.index("--amp-deg") + 1], "5"); self.assertEqual(cmd[cmd.index("--view") + 1], str(self.view))
        self.assertNotIn("--gear", cmd)   # gear 2: the command line of before

    def test_bounds(self):
        for extra in (["--amp-deg", "6"], ["--amp-deg", "0"], ["--pulses-per-deg", "1000"]):
            with self.assertRaises(SystemExit): self.go(*extra)
        self.assertEqual(self.cmds, [])


if __name__ == "__main__":
    unittest.main()
