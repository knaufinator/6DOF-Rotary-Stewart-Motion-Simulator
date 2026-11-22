#!/usr/bin/env python3
"""Host tests of the build 27 swing tools (ported to the build 25 tools of pps-game-live: the firmware ceiling here is
34722 and the pin counter bound 29000, so swing steps past 28472 are refused at parse or by the build check): the --swing steps of r14_stream_m0_bench.py, the --allow-python
list of the quiet-PC check, and the camera hub ring of r14_camsrc.py (a fake hub writes synthetic frames; no
camera is opened). The ring tests need numpy; they are skipped without it."""
import os
import sys
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import r14_stream_m0_bench as bench  # noqa: E402

try:
    import numpy  # noqa: F401
    HAVE_NP = True
except ImportError:
    HAVE_NP = False

SWING_A = """a1-p05  --rate 10000 --n 3472   --cycles 1 --hold-ms 2000 --pads-set 1 --camera --drive-status --limit 3472
a2-m05  --rate 10000 --n -3472  --cycles 1 --hold-ms 2000 --pads-set 2 --camera --drive-status --limit 3472
a5-p30  --rate 10000 --n 20833  --cycles 1 --hold-ms 2000 --pads-set 1 --drive-status --limit 20833
a8-m40  --rate 10000 --n -27778 --cycles 1 --hold-ms 2000 --pads-set 2 --drive-status --limit 27778
"""
SWING_B = SWING_A + """b7-p41  --rate 10000 --n 28472  --cycles 1 --hold-ms 2000 --pads-set 1 --drive-status --limit 28472
"""
SWING_59 = """b7-p59  --rate 10000 --n 40972  --cycles 1 --hold-ms 2000 --pads-set 1 --drive-status --limit 40972
"""


class Swing(unittest.TestCase):
    def test_swing_steps_pass_only_with_swing(self):
        steps = bench.parse_steps(SWING_B, swing=True)
        self.assertEqual([l for l, _ in steps], ["a1-p05", "a2-m05", "a5-p30", "a8-m40", "b7-p41"])
        # build 31 tools: the swing bound is the owner's 60 degrees at the gear (41666 at gear 2); 59 degrees passes
        # the plan, the board's own ceiling (its travel limit) decides at the run.
        self.assertEqual([l for l, _ in bench.parse_steps(SWING_59, swing=True)], ["b7-p59"])
        with self.assertRaises(bench.Refused):
            bench.parse_steps(SWING_59.replace("40972", "41667"), swing=True)
        with self.assertRaises(bench.Refused):           # --limit is not a step option without --swing
            bench.parse_steps(SWING_A)

    def test_old_steps_unchanged_without_swing(self):
        steps = bench.parse_steps("s1 --rate 100000 --n 400 --centred 1 --cycles 10\n")
        self.assertEqual(len(steps), 1)

    def bad(self, line, word):
        with self.assertRaises(bench.Refused) as c:
            bench.parse_steps(line + "\n", swing=True)
        self.assertIn(word, str(c.exception))

    def test_swing_bounds(self):
        self.bad("x --rate 10000 --n 41667 --cycles 1 --hold-ms 2000 --limit 41667", "refuse")      # build 31: past 60 degrees at gear 2
        self.bad("x --rate 10000 --n 83334 --cycles 1 --hold-ms 2000 --limit 83334", "refuse")
        self.bad("x --rate 22000 --n 3472 --cycles 1 --hold-ms 2000 --limit 3472", "20000")
        self.bad("x --rate 10000 --n 3472 --cycles 1 --hold-ms 900 --limit 3472", "1000")
        self.bad("x --rate 10000 --n 3472 --cycles 2 --hold-ms 2000 --limit 3472", "one cycle")
        self.bad("x --rate 10000 --n 3472 --cycles 1 --hold-ms 2000 --limit 5000", "equal")
        self.bad("x --rate 10000 --n 3472 --cycles 1 --hold-ms 2000", "equal")                       # default limit 13888
        self.bad("x --rate 10000 --n 20833 --cycles 1 --hold-ms 2000 --limit 20833 --camera", "15 degrees")
        self.bad("x --rate 10000 --n 3472 --cycles 1 --hold-ms 2000 --limit 3472 --stop stream", "stop")
        self.bad("x --rate 10000 --n 3472 --cycles 1 --hold-ms 2000 --limit 3472 --rate-back 20000", "own rate")
        self.bad("x --rate 4000 --n 27778 --cycles 1 --hold-ms 5000 --limit 27778", "20 s")            # 13.9 s + 10 s of holds

    def test_build_decides_past_28472(self):
        # build 31 tools: past 28472 the plan passes (the pin counters count past 30000 from build 27); the build
        # check refuses such a step on a board before build 27; up to 28472 every build plays it.
        far = bench.parse_steps("x --rate 10000 --n 30000 --cycles 1 --hold-ms 2000 --limit 30000", swing=True)
        self.assertIsNotNone(bench.swing_build_fault({l: bench.step_needs(v) for l, v in far}, {"rev": "11", "build": "26"}))
        self.assertIsNone(bench.swing_build_fault({l: bench.step_needs(v) for l, v in far}, {"rev": "11", "build": "31"}))
        needs = {l: bench.step_needs(v) for l, v in bench.parse_steps(SWING_B, swing=True)}
        self.assertIsNone(bench.swing_build_fault(needs, {"rev": "11", "build": "24"}))
        self.assertIsNone(bench.swing_build_fault(needs, {"rev": "11", "build": "25"}))


class AllowPython(unittest.TestCase):
    HUB = r"C:\6dof-soak\full-swing\stream\camhub.py"
    OVL = r"C:\6dof-soak\full-swing\stream\overlay.py"

    def table(self):
        return [(1, 0, "explorer.exe", ""),
                (10, 1, "python.exe", r'python.exe C:\GitHub\r14-wt\tS\controller\tools\r14_stream_m0_bench.py run'),     # me
                (20, 1, "python.exe", r'"C:\venv\Scripts\python.exe" "C:\6dof-soak\full-swing\stream\camhub.py" --index 1'),
                (21, 20, "python.exe", r'C:\Python312\python.exe "C:\6dof-soak\full-swing\stream\camhub.py" --index 1'),  # venv child
                (30, 1, "python.exe", r'python.exe C:/6dof-soak/full-swing/stream/overlay.py --fps 12')]

    def test_without_allow_every_other_python_is_busy(self):
        self.assertIn("python process 20", bench.other_python(self.table(), 10))

    def test_allowed_scripts_do_not_count_and_are_recorded(self):
        seen = {}
        self.assertIsNone(bench.other_python(self.table(), 10, (self.HUB, self.OVL), seen))
        self.assertEqual(sorted(seen), [20, 21, 30])

    def test_only_the_named_script(self):
        t = self.table() + [(40, 1, "python.exe", r'python.exe C:\6dof-soak\full-swing\stream\camhub_old.py')]
        self.assertIn("python process 40", bench.other_python(t, 10, (self.HUB, self.OVL), {}))
        t = self.table() + [(41, 1, "python.exe", r'python.exe C:\x\evil.py C:\6dof-soak\full-swing\stream\camhub.py')]
        self.assertIn("python process 41", bench.other_python(t, 10, (self.HUB, self.OVL), {}))

    def test_session_busy_without_flag_is_the_old_call(self):
        calls = []
        old = bench.pc_busy
        try:
            bench.pc_busy = lambda python=False: calls.append(python) or None
            d = bench.Deps(SimpleNamespace(quiet_python=True, allow_python=[]))
            self.assertIsNone(d.busy())
            self.assertEqual(calls, [True])
        finally:
            bench.pc_busy = old


@unittest.skipUnless(HAVE_NP, "numpy needed for the ring")
class Ring(unittest.TestCase):
    def setUp(self):
        import numpy as np
        import r14_camsrc as cs
        self.np, self.cs = np, cs
        self.name = "r14cam_test_%d_%d" % (os.getpid(), int(time.time() * 1000) % 100000)
        self.hub = cs.Ring(self.name, writer=True, w=64, h=48, ch=3)
        self.hub.publish_settings("MJPG", 1280, 720, 100.0)
        self.hub.set_status(cs.RUNNING, "test"); self.hub.beat(time.time())
        self.n = 0

    def tearDown(self):
        self.hub.close(unlink=True)

    def put(self, k=1):
        for _ in range(k):
            self.n += 1
            f = self.np.full((48, 64, 3), self.n % 256, dtype=self.np.uint8)
            self.hub.write(f, time.time())

    def test_in_order_reads_and_drops(self):
        c = self.cs.HubCapture(self.name)
        self.put(2)
        ok, f = c.read(); self.assertTrue(ok); self.assertEqual(int(f[0, 0, 0]), 1)
        ok, f = c.read(); self.assertEqual(int(f[0, 0, 0]), 2)
        self.put(10)                                      # far behind: jumps to the newest, counts the drops
        ok, f = c.read(); self.assertEqual(int(f[0, 0, 0]), 12); self.assertEqual(c.drops, 9)
        self.assertEqual(c.ring.leases()[0]["kind"], "bench")
        c.release()

    def test_stale_and_failed_raise(self):
        c = self.cs.HubCapture(self.name)
        t0 = time.perf_counter()
        with self.assertRaises(RuntimeError):            # no new frame within 0.5 s
            c.read()
        self.assertLess(time.perf_counter() - t0, 1.5)
        self.put(1); self.hub.set_status(self.cs.FAILED, "camera read failed")
        with self.assertRaises(RuntimeError):
            c.read() if False else c.check_alive()
        c.release()

    def test_heartbeat_stale_refuses_open(self):
        self.hub.beat(time.time() - 2.0)
        with self.assertRaises(RuntimeError):
            self.cs.HubCapture(self.name)

    def test_settings_checked(self):
        import cv2  # noqa: F401 - the tools set these properties with cv2 constants
        c = self.cs.HubCapture(self.name)
        import cv2 as cv
        self.assertTrue(c.set(cv.CAP_PROP_FRAME_WIDTH, 1280))
        with self.assertRaises(RuntimeError): c.set(cv.CAP_PROP_FRAME_WIDTH, 640)
        c.release()

    def test_open_camera_uses_the_hub_with_the_variable(self):
        os.environ["R14_CAMHUB"] = self.name
        try:
            c = self.cs.open_camera(1)
            self.assertIsInstance(c, self.cs.HubCapture); c.release()
        finally:
            del os.environ["R14_CAMHUB"]

    def test_missing_hub_raises_never_opens_the_camera(self):
        os.environ["R14_CAMHUB"] = self.name + "_none"
        try:
            with self.assertRaises(RuntimeError): self.cs.open_camera(1)
        finally:
            del os.environ["R14_CAMHUB"]

    def test_writer_never_waits_for_a_slow_reader(self):
        c = self.cs.HubCapture(self.name)
        stop = threading.Event(); got = []
        def writer():
            while not stop.is_set(): self.put(1); time.sleep(0.002)
        t = threading.Thread(target=writer); t.start()
        try:
            for _ in range(50):
                ok, f = c.read(); got.append(int(f[0, 0, 0])); time.sleep(0.01)    # slower than the writer
        finally:
            stop.set(); t.join()
        self.assertEqual(len(got), 50); self.assertGreater(c.drops, 0)
        c.release()


if __name__ == "__main__":
    unittest.main()
