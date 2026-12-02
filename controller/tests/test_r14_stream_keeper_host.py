#!/usr/bin/env python3
"""Host side of FIX5 (bench-g31 B2 step b11: STREAM:END end=HOST_SILENT after a 437 ms stall of the one host loop that
sent COM:KEEP, polled, guarded and logged). What is held, with no port and no camera:
  the heartbeat of tools/r14_stream_m0.py comes from a thread of its own (Keeper), so a stall of the supervising
  loop in a status poll, a camera read, a log write or the camera work of other threads lets no lease of the board lapse;
  the gap monitor: a keeper that is itself late (its send blocked) ends the stream in order (COM:STREAM STOP) before
  the 250 ms lease, and the run fails with keep_abort; a supervising loop silent for MAIN_STALE_S is ended in order
  by the keeper (the heartbeat never outlives the guards);
  --stop silent still lets the lease lapse (the test of the lease is unchanged);
  every run records the monitor (keep: sends, max send gap, max loop gap, max log write) and prints keep_gap;
  AsyncLog never makes a writer wait on the file, and writes every line in order.
The board here is the one of test_r14_stream_m0_drive_host (R14Commission.cpp where it matters) with the lease of
the board added: it records every COM:KEEP and the stream must never see 250 ms without one."""
import io
import json
import sys
import tempfile
import threading
import time
import unittest
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import r14_stream_m0 as m0  # noqa: E402
import test_r14_stream_m0_drive_host as dh  # noqa: E402

LEASE = 0.25


class LeaseBench(dh.Bench):
    """dh.Bench, safe for two threads, with the lease: the times of every KEEP and of the STREAM STOP."""
    def __init__(self, *a, keep_block=None, **k):
        super().__init__(*a, **k)
        self.lock = threading.Lock(); self.keeps = []; self.stop_at = None; self.keep_block = keep_block   # (t after open, seconds)
        self.keep_threads = set()

    def answer(self, cmd):
        now = time.monotonic()
        if cmd.startswith("COM:KEEP"):
            self.keep_threads.add(threading.current_thread().name)
            kb = self.keep_block
            if kb and self.t_open is not None and now - self.t_open >= kb[0]:
                self.keep_block = None; time.sleep(kb[1])            # the send of the keeper blocks once (USB, scheduler)
                now = time.monotonic()
        with self.lock:
            if cmd.startswith("COM:KEEP"): self.keeps.append(now)
            if cmd.startswith("COM:STREAM STOP") and self.stop_at is None: self.stop_at = now
            return super().answer(cmd)

    def stream_keep_gaps(self):
        """The largest gap without a KEEP the board saw while the stream played (to the stop, when one came)."""
        end = self.stop_at if self.stop_at is not None else self.t_end
        ts = [self.t_open] + [t for t in self.keeps if self.t_open <= t <= end] + [end]
        return max(b - a for a, b in zip(ts, ts[1:]))


def fakes(world, stall=None, cam_stall=None):
    """dh.fakes with induced stalls of the supervising loop: stall=(t after open, seconds) once in a pump (a status
    poll that does not come back, a log write, a USB read), cam_stall=(t, seconds) once in a camera read."""
    Board, Camera = dh.fakes(world)

    class StallBoard(Board):
        def pump(self, t, want=None):
            global_stall = fakes.state
            if stall and not global_stall.get("done") and world.t_open is not None and time.monotonic() - world.t_open >= stall[0]:
                global_stall["done"] = True; time.sleep(stall[1])
            return super().pump(t, want)

    class StallCamera(Camera):
        @property
        def samples(self):
            st = fakes.state
            if cam_stall and not st.get("cam_done") and world.t_open is not None and time.monotonic() - world.t_open >= cam_stall[0]:
                st["cam_done"] = True; time.sleep(cam_stall[1])
            return Camera.samples.fget(self)

    fakes.state = {}
    return StallBoard, StallCamera


class Runs(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.real = (m0.Board, m0.CameraSampler)

    def tearDown(self):
        m0.Board, m0.CameraSampler = self.real; self.tmp.cleanup()

    def run_it(self, world, *argv, stall=None, cam_stall=None):
        m0.Board, m0.CameraSampler = fakes(world, stall, cam_stall)
        a = m0.parser().parse_args(["--port", "X", "--out", self.tmp.name, "--label", "t"] + list(argv))
        with redirect_stdout(io.StringIO()) as text: code = m0.run(a)
        self.text = text.getvalue()
        return code, json.loads((Path(self.tmp.name) / "t.json").read_text(encoding="utf-8"))

    HOLD = ("--rate", "250000", "--n", "5556", "--cycles", "3", "--hold-ms", "500", "--drive-status", "--poll-s", "0.5")

    def assert_clean(self, w, rec, code):
        self.assertEqual(code, 0, self.text)
        self.assertLess(w.stream_keep_gaps(), 0.12, "the board went %.3f s without a KEEP" % w.stream_keep_gaps())
        self.assertNotIn("keep_abort", rec); self.assertIsNone(rec["keep"]["abort"])
        self.assertEqual([c for c in w.sent if c.startswith("COM:STREAM STOP")], [])
        self.assertEqual(w.keep_threads, {"r14-keep"}, "every KEEP comes from the keeper thread")

    def test_the_b11_stall_of_the_loop_lets_no_lease_lapse(self):
        # 437 ms in the supervising loop (b11: from the R14:STATUS line at 6.313 to the next post at 6.750)
        w = LeaseBench()
        code, rec = self.run_it(w, *self.HOLD, stall=(1.0, 0.437))
        self.assert_clean(w, rec, code)
        k = rec["keep"]
        self.assertGreaterEqual(k["main_gap_max_ms"], 430.0)          # the monitor saw the stall of the loop ...
        self.assertLess(k["stream_send_gap_max_ms"], 120.0)           # ... and the heartbeat did not
        self.assertEqual(rec["summary"]["keep_gap_max_ms"], k["stream_send_gap_max_ms"])
        self.assertIn("keep_gap=", self.text); self.assertIn("main_gap=", self.text)

    def test_a_camera_read_that_stalls_the_loop_lets_no_lease_lapse(self):
        w = LeaseBench()
        code, rec = self.run_it(w, *self.HOLD, "--camera", "--camera-view", "v", cam_stall=(0.8, 0.45))
        self.assert_clean(w, rec, code)
        self.assertGreaterEqual(rec["keep"]["main_gap_max_ms"], 440.0)

    def test_a_status_poll_that_is_never_answered_lets_no_lease_lapse(self):
        w = LeaseBench(deaf_status=True)            # every R14:STATUS in the stream unanswered: the loop waits in peek
        code, rec = self.run_it(w, *self.HOLD)
        self.assert_clean(w, rec, code)

    def test_the_camera_work_in_two_threads_does_not_starve_the_keeper(self):
        # the real other thread of a run: r14_armcam.arm_angle on 1280x720 frames, here unthrottled in two threads
        # (about 3x the 60 frames/s of camhub)
        try:
            import numpy as np, r14_armcam
        except Exception as e:  # noqa: BLE001
            self.skipTest("numpy / cv2 not here: %r" % (e,))
        quit = threading.Event()
        frame = np.random.default_rng(1).integers(0, 255, (720, 1280, 3)).astype(np.uint8); frame[300:330, 200:1100] = (200, 120, 40)
        def cam():
            while not quit.is_set(): r14_armcam.arm_angle(frame.copy())
        cams = [threading.Thread(target=cam, daemon=True) for _ in range(2)]
        for h in cams: h.start()
        try:
            w = LeaseBench()
            code, rec = self.run_it(w, *self.HOLD)
        finally:
            quit.set()
            for h in cams: h.join(2.0)
        self.assert_clean(w, rec, code)

    def test_a_late_keeper_ends_the_stream_in_order_before_the_lease(self):
        # the keeper's own send blocks 300 ms (a USB write, the scheduler): it cannot keep the lease, so the stream
        # is ended in order (COM:STREAM STOP) before the board's 250 ms, by the loop (KEEPER_STALE) or by the keeper
        # (KEEP_LATE), and the run fails with the reason; the counts are judged as for an ordered stop.
        w = LeaseBench(keep_block=(1.0, 0.30))
        code, rec = self.run_it(w, *self.HOLD)
        self.assertEqual(code, 1, self.text)
        ab = rec["keep_abort"]; self.assertIn(ab["why"], ("KEEPER_STALE", "KEEP_LATE"))
        self.assertIsNotNone(w.stop_at)
        last_keep = max(t for t in w.keeps if t <= w.stop_at)
        self.assertLess(w.stop_at - last_keep, LEASE, "the STOP came %.3f s after the last KEEP" % (w.stop_at - last_keep))
        self.assertGreater(w.stop_at - last_keep, m0.KEEP_ABORT_S - 0.02)
        self.assertEqual(len([c for c in w.sent if c.startswith("COM:STREAM STOP 77 5")]), 1, "one ordered stop")
        self.assertNotIn("COM:STOP", w.sent, "the ordered end, not the hard stop")
        self.assertIn("keep-alive was late", " ".join(rec["why"]))
        self.assertEqual(rec["summary"]["diff"], 0)

    def test_a_loop_silent_past_main_stale_is_ended_by_the_keeper(self):
        w = LeaseBench()
        code, rec = self.run_it(w, *self.HOLD, stall=(0.8, m0.MAIN_STALE_S + 0.4))
        self.assertEqual(code, 1, self.text)
        self.assertEqual(rec["keep_abort"]["why"], "MAIN_STALE")
        self.assertGreaterEqual(rec["keep_abort"]["main_age_ms"], m0.MAIN_STALE_S * 1000.0)
        self.assertLess(w.stop_at - (w.t_open + 0.8), m0.MAIN_STALE_S + 0.15)
        self.assertLess(w.stream_keep_gaps(), 0.12)                   # the lease was kept up to the ordered stop
        self.assertEqual(len([c for c in w.sent if c.startswith("COM:STREAM STOP 77 5")]), 1)

    def test_stop_silent_still_lets_the_lease_lapse(self):
        w = LeaseBench()
        code, rec = self.run_it(w, "--rate", "100000", "--n", "2000", "--cycles", "40", "--stop", "silent", "--stop-after", "0.5")
        after = [t for t in w.keeps if t > w.t_open + 0.5 + 0.06]
        self.assertEqual(after, [], "no KEEP after the heartbeat was stopped")
        self.assertNotIn("keep_abort", rec); self.assertIsNone(rec["keep"]["abort"])

    def test_the_monitor_is_in_every_record(self):
        w = LeaseBench()
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "20")
        self.assertEqual(code, 0, self.text)
        k = rec["keep"]
        for key in ("period_ms", "abort_ms", "lease_ms", "main_stale_ms", "sends", "send_gap_max_ms", "stream_send_gap_max_ms",
                    "main_gap_max_ms", "log_write_max_ms", "late", "abort", "thread_priority", "timer_1ms"):
            self.assertIn(key, k)
        self.assertEqual((k["period_ms"], k["abort_ms"], k["lease_ms"]), (50.0, 180.0, 250.0))
        self.assertLess(m0.KEEP_ABORT_S, m0.KEEP_LEASE_S); self.assertGreater(m0.KEEP_ABORT_S, 2 * m0.KEEP_PERIOD_S)
        self.assertGreaterEqual(k["sends"], 3); self.assertEqual(k["late"], 0)
        log = (Path(self.tmp.name) / "t.log").read_text(encoding="utf-8")
        self.assertIn("# keep: ", log)
        if sys.platform == "win32": self.assertEqual(k["thread_priority"], m0.KEEP_THREAD_PRIORITY)


class AsyncLogTest(unittest.TestCase):
    def test_a_slow_disk_never_makes_the_writer_wait(self):
        class Slow(io.StringIO):
            def flush(self):
                time.sleep(0.5)
        f = Slow(); log = m0.AsyncLog(f)
        t = time.monotonic()
        for i in range(200): log.write("line %d\n" % i); log.flush()
        self.assertLess(time.monotonic() - t, 0.05)
        text = []
        f.close = lambda: text.append(f.getvalue())
        log.close()
        self.assertEqual(text[0], "".join("line %d\n" % i for i in range(200)))
        self.assertGreaterEqual(log.write_max_s, 0.45)

    def test_a_failing_disk_is_recorded_not_raised(self):
        class Bad:
            def write(self, s): raise OSError("disk")
            def flush(self): pass
            def close(self): pass
        log = m0.AsyncLog(Bad()); log.write("x\n"); log.close()
        self.assertIn("disk", log.error)


class KeeperUnit(unittest.TestCase):
    def test_period_and_gap_when_nothing_is_late(self):
        sent = []
        class B:
            def post(self, cmd, quiet=False): sent.append((time.monotonic(), cmd))
        k = m0.Keeper(B(), 77, 5).start(); k.open_stream(5)
        t = time.monotonic()
        while time.monotonic() - t < 1.0:
            k.tick(); time.sleep(0.01)
        k.halt()
        keeps = [s for s in sent if s[1] == "COM:KEEP 77 5"]
        self.assertGreaterEqual(len(keeps), 17); self.assertLessEqual(len(keeps), 22)
        self.assertLess(k.report()["stream_send_gap_max_ms"], 100.0); self.assertIsNone(k.abort)
        self.assertNotIn("COM:STREAM STOP 77 5", [c for _, c in sent])

    def test_a_write_that_raises_is_counted_and_the_loop_ends_the_stream(self):
        calls = []
        class B:
            def post(self, cmd, quiet=False):
                calls.append(cmd)
                if cmd.startswith("COM:KEEP") and len(calls) > 3: raise RuntimeError("serial write lock not free in 200 ms")
        k = m0.Keeper(B(), 77, 5).start(); k.open_stream(5)
        t = time.monotonic(); ab = None
        while time.monotonic() - t < 1.0 and not ab:
            k.tick(); ab = k.check(); time.sleep(0.01)
        k.halt()
        self.assertIsNotNone(ab); self.assertEqual(ab["why"], "KEEPER_STALE"); self.assertGreater(k.errors, 0)
        self.assertIn("COM:STREAM STOP 77 5", calls)

    def test_first_send_in_a_fresh_process_with_the_camera_working(self):
        # FIX5 host finding: ctypes imported INSIDE the keeper thread waited behind busy Python threads (0 sends in
        # 1.5 s); the API is loaded in start(), in the thread that starts the keeper. NOT held (a limit of CPython's
        # GIL, written in FIX5.md): a PURE-Python CPU-bound thread can starve any other Python thread, the keeper
        # too; the tool has none, and the gap monitor ends the stream in order if one ever appears.
        import subprocess, textwrap
        try:
            import numpy, cv2  # noqa: F401
        except Exception as e:  # noqa: BLE001
            self.skipTest("numpy / cv2 not here: %r" % (e,))
        code = textwrap.dedent("""
            import sys, time, threading
            sys.path.insert(0, TOOLS)
            import numpy as np, r14_armcam
            import r14_stream_m0 as m0
            q = threading.Event()
            frame = np.random.default_rng(1).integers(0, 255, (720, 1280, 3)).astype(np.uint8)
            def cam():
                while not q.is_set(): r14_armcam.arm_angle(frame.copy())
            for _ in range(2): threading.Thread(target=cam, daemon=True).start()
            time.sleep(0.3)
            sent = []
            class B:
                def post(self, c, quiet=False): sent.append(time.perf_counter())
            t = time.perf_counter(); k = m0.Keeper(B(), 1, 1).start(); k.open_stream(1)
            while time.perf_counter() - t < 1.0:
                k.tick(); time.sleep(0.002)
            k.halt(); q.set()
            g = [b - a for a, b in zip(sent, sent[1:])]
            print(round(sent[0] - t, 4) if sent else 9, len(sent), round(max(g), 4) if g else 9)
            """).replace("TOOLS", repr(str(ROOT / "tools")))
        for _ in range(2):
            out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=60)
            first, n, gap = out.stdout.split()
            self.assertLess(float(first), 0.15, "first, sends, max gap: " + out.stdout + out.stderr); self.assertGreaterEqual(int(n), 15, out.stdout)
            self.assertLess(float(gap), m0.KEEP_ABORT_S, "first, sends, max gap: " + out.stdout)   # never an abort


if __name__ == "__main__":
    unittest.main()
