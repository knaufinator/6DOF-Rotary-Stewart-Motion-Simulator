#!/usr/bin/env python3
"""Host side of the drive proof of the stream of motor 0 (rev 11 build 24): what build 24 added to
tools/r14_stream_m0.py and tools/r14_stream_m0_bench.py. No port, no camera: a run plays against a board that
answers as main/R14Commission.cpp does where it matters here, and against a camera that shows an arm which
follows the pattern, or loses pulses, or walks away. What is held:
  the bounds of the two new values against include/R14StreamM0Model.h and the refusals by name;
  that a run without the new options sends the command of build 23, letter for letter;
  the camera record of a step (min, max, home before and after, the plateaus per cycle against n/694.44 and
  against the calibration step), with its bands as stated, never loosened;
  that a camera reading beyond the band is a FINDING (exit 3) and stops the session without a new reference;
  that R14:STATUS is read while armed before the open and while the stream runs, and what fails a motor run;
  the check for other python processes; the steps of r14_stream_m0_driveproof.steps inside the bounds, their
  order, their seconds; and the ladder of build 23 unchanged, byte for byte."""
import hashlib
import io
import json
import re
import sys
import tempfile
import time
import unittest
from contextlib import redirect_stdout
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import r14_stream_m0 as m0  # noqa: E402
import r14_stream_m0_bench as bench  # noqa: E402
import test_r14_stream_m0_bench_host as bh  # noqa: E402

HEADER = (ROOT / "include" / "R14StreamM0Model.h").read_text(encoding="utf-8")
PPD = m0.PULSES_PER_DEG


def constant(name):
    return int(re.search(r"\b%s=(\d+)" % name, HEADER).group(1))


class Bounds(unittest.TestCase):
    def test_constants_are_those_of_the_firmware(self):
        self.assertEqual(m0.HOLD_MAX_MS, constant("kHoldMaxMs")); self.assertEqual(m0.HOLD_MAX_MS, 5000)
        self.assertEqual(m0.LONG_MAX_US, constant("kLongMaxUs")); self.assertEqual(m0.LONG_MAX_US, 60000000)
        self.assertEqual(m0.EXT_BUILD, (11, 24)); self.assertEqual(m0.MIN_BUILD, (11, 23))
        self.assertIn("kR14CommissionBuild=37", (ROOT / "include" / "R14Commission.h").read_text(encoding="utf-8").replace(" ", ""))
        # build 29 (as 27): the ceiling is 41000 (59.04 degrees) and the pin counters count past 30000
        self.assertEqual((m0.LIMIT_DEFAULT, m0.LIMIT_CEILING, m0.COUNTER_MAX), (13888, 41000, 41000))
        self.assertEqual((constant("kLimitDefault"), constant("kLimitCeiling")), (13888, 41000))   # build 29 (as 27)

    def test_refusals_by_name(self):
        r = m0.refusal
        self.assertIsNone(r(500000, 2000, 5, rate_back=100000)); self.assertIsNone(r(500000, 2000, 5, hold_ms=1000))
        self.assertIsNone(r(100000, -2000, 5, rate_back=500000, hold_ms=5000)); self.assertIsNone(r(500000, 13888, 1, rate_back=2000, hold_ms=1))
        for bad in (1000, 502000, 100500, -2000): self.assertEqual(r(500000, 2000, 1, rate_back=bad), "RATE_BACK", bad)
        for bad in (5001, 1000000, -1): self.assertEqual(r(500000, 2000, 1, hold_ms=bad), "HOLD", bad)
        self.assertEqual(r(500000, 2000, 1, centred=True, rate_back=100000), "CENTRED_WITH_BACK_OR_HOLD")
        self.assertEqual(r(500000, 2000, 1, centred=True, hold_ms=10), "CENTRED_WITH_BACK_OR_HOLD")
        self.assertEqual(r(500000, 2000, 1, ramp=8, hold_ms=10), "RAMP_WITH_BACK_OR_HOLD")
        self.assertEqual(r(500000, 2000, 1, ramp=8, rate_back=100000), "RAMP_WITH_BACK_OR_HOLD")
        # the length: 60 s at most
        self.assertIsNone(r(500000, 2000, 29, hold_ms=1000)); self.assertEqual(r(500000, 2000, 30, hold_ms=1000), "TOO_LONG")
        self.assertIsNone(r(500000, 2000, 2307, rate_back=100000)); self.assertEqual(r(500000, 2000, 2308, rate_back=100000), "TOO_LONG")
        self.assertIsNone(r(500000, 2000, 5, hold_ms=5000)); self.assertEqual(r(500000, 2000, 6, hold_ms=5000), "TOO_LONG")
        # the refusals of build 23 come first, and the travel is the same
        self.assertEqual(r(500000, 13889, 1, rate_back=100000, hold_ms=10), "N_OVER_LIMIT")
        self.assertEqual(r(502000, 2000, 1, rate_back=100000), "RATE")
        self.assertEqual(r(500000, 2000, 1, limit=41001, hold_ms=10), "LIMIT_OVER_CEILING")
        self.assertIsNone(r(500000, 2000, 1, limit=29001, hold_ms=10))   # build 29: past the old pin counter bound
        # the same rate back and no hold is the pattern of build 23: nothing of the new rules
        self.assertFalse(m0.extended(500000, 500000, 0)); self.assertFalse(m0.extended(500000, 0, 0))
        self.assertIsNone(r(500000, 2000, 20000000, rate_back=500000)); self.assertIsNone(r(500000, 400, 1, centred=True, rate_back=500000))

    def test_length_and_seconds(self):
        self.assertEqual(m0.long_us(500000, 2000, 5, 100000, 0), 5 * 26000)
        self.assertEqual(m0.long_us(500000, 2000, 2, 0, 1000), 2 * 2010000)
        self.assertAlmostEqual(m0.cycle_seconds(500000, 2000, 100000), 0.025)
        self.assertAlmostEqual(m0.cycle_seconds(500000, 2000, 0, 1000), 2.009)
        self.assertAlmostEqual(m0.expected_seconds(500000, 2000, 700, 0, 100000), 17.8)
        # a pattern of build 23 has the seconds it had
        self.assertAlmostEqual(m0.expected_seconds(500000, 2000, 125), 2 * 2000 * 125 / 500000 + 2 * 125 * 0.0005 + 0.3, places=6)
        self.assertEqual(m0.cycles_for(10, 500000, 2000), 1250); self.assertEqual(m0.cycles_for(10, 500000, 2000, 0, 1000), 4)
        # what the board plays is never longer than the bound the firmware judges
        for rate, n, back, hold in ((500000, 2000, 100000, 0), (100000, 400, 500000, 1), (2000, 200, 0, 5000), (500000, 13888, 2000, 0)):
            self.assertLessEqual(m0.cycle_seconds(rate, n, back, hold) * 1e6, m0.long_us(rate, n, 1, back, hold))


# ---- a run against a board and a camera that are not there -----------------------------------------------------------------
class Bench:
    """The board (as R14Commission.cpp answers), the motor and the camera of one run. lose: the share of the
    pulses of the legs out the drive does not count; lose_back: of the legs back."""
    def __init__(self, build=24, lose=0.0, lose_back=0.0, pulse_enable=1, alarm_at=None, cam_scale=1.0, cam_home=0.0, deaf_status=False):
        self.build = build; self.lose = lose; self.lose_back = lose_back; self.pulse_enable = pulse_enable; self.alarm_at = alarm_at
        self.cam_scale = cam_scale; self.cam_home = cam_home; self.deaf_status = deaf_status
        self.sent = []; self.queue = []; self.state = 0; self.t_open = None; self.t_end = None; self.p = None; self.stop_t = None
        self.t0 = time.monotonic()

    # the pattern in time: (booked count, lost pulses) at t seconds after the open
    def at(self, t):
        rate, n, cycles, back, hold = self.p
        out_s, back_s, h = abs(n) / rate, abs(n) / back, hold / 1000.0
        cyc = out_s + h + back_s + h + 0.001
        t = max(0.0, min(t, cycles * cyc))
        k = int(min(t // cyc, cycles)); u = t - k * cyc
        if k >= cycles: k, u = cycles, 0.0
        lost = k * (self.lose - self.lose_back) * n
        if u < out_s: pos = n * u / out_s; lost += self.lose * pos
        elif u < out_s + h: pos = n; lost += self.lose * n
        elif u < out_s + h + back_s:
            pos = n * (1 - (u - out_s - h) / back_s); lost += self.lose * n - self.lose_back * (n - pos)
        else: pos = 0; lost += (self.lose - self.lose_back) * n
        return pos, lost

    def running(self, now):
        return self.t_open is not None and now < self.t_end

    def arm(self, now):
        """Degrees the camera reads at `now`."""
        if self.t_open is None: return self.cam_home
        t = now - self.t_open
        if self.stop_t is not None and t > self.stop_t:
            # ordered stop: engine 0 walks the BOOKED count home at 20000 pulses/s; the lost pulses stay lost
            pos, lost = self.at(self.stop_t); left = max(0.0, abs(pos) - 20000 * (t - self.stop_t))
            return self.cam_home + self.cam_scale * ((left if pos >= 0 else -left) - lost) / PPD
        pos, lost = self.at(t)
        return self.cam_home + self.cam_scale * (pos - lost) / PPD

    def drive(self, now):
        armed = self.state == 4 or self.running(now)
        alarm = self.alarm_at is not None and self.t_open is not None and now - self.t_open >= self.alarm_at
        return ("R14:iox=1 adc=1 fresh=1 hall_nc=0x00 alarms=%s field_good_local=1 field_fault=0 pulse_enable=%d torque_q_all=1 vcc5_mv=5009 motion_qualified=0"
                % ("0x01" if alarm else "0x00", self.pulse_enable if armed else 0))

    def answer(self, cmd):
        now = time.monotonic(); self.sent.append(cmd)
        if self.t_open is not None and now >= self.t_end and self.state == 11: self.state = 0
        if cmd == "COM:BUILD?": return ["BUILD:rev=11 build=%d commit=abc1234" % self.build]
        if cmd == "COM:ENGMODE?": return ["ENGMODE:mode=1 entry=20"]
        if cmd == "R14:STATUS": return [] if (self.deaf_status and self.running(now)) else [self.drive(now)]
        if cmd == "COM:STATUS":
            return ["COM:state=%d ready=1 ref=1 token=77 arm_id=5 pos=0 target=0 pad=0 mask=1 goal=0 span=0 perr=0 raw_estop=0 reason=%s"
                    % (self.state, "STREAM_DONE_DISARMED_REFERENCE_KEPT" if self.t_open else "REFERENCED")]
        if cmd.startswith("COM:PADSEL"): return ["PADSEL:ok=1"]
        if cmd == "COM:PADS?": return ["PADS:x=0"]
        if cmd == "COM:AXES?": return ["AXES:x=0"]
        if cmd == "COM:LINK?": return ["LINK:x=0"]
        if cmd == "COM:ARM 77": self.state = 4; return ["COM:ACCEPT cmd=ARM arm_id=5"]
        if cmd.startswith("COM:KEEP"): return []
        if cmd.startswith("COM:STREAM STOP"):
            self.stop_t = now - self.t_open; self.t_end = now + abs(self.at(self.stop_t)[0]) / 20000.0 + 0.05; return ["COM:ACCEPT cmd=STREAMSTOP"]
        if cmd == "COM:STREAM?":
            if self.t_open is None: return ["STREAM:state=0 phase=0 stage=0 pos=0 pad=0"]
            run = self.running(now); rate, n, cycles, back, hold = self.p
            pos = int(self.at(now - self.t_open)[0]) if run and self.stop_t is None else 0
            done = self.stop_t is None
            return ["STREAM:state=%d phase=%d stage=1 pos=%d pad=%d" % (1 if run else 0, 11 if run else 0, pos, pos),
                    "STREAM:RESULT seq=1 have=1 open_step=0 detail=0 booked=0 pin=0 diff=0 fault=0 dead=0 quiet=1 done=%d halted=%d cycles=%d pulses=%d blocks=9 underruns=0 "
                    "refused=0 dropped=0 stops=0 halts=1 bracket_bad=0 addr_bad=0 doubt=0" % (1 if done else 0, 0 if done else 1, cycles, 2 * abs(n) * cycles),
                    "STREAM:TIMING seq=1 renders=9 render_max_us=40 r_over=0 svc_max_us=50 svc_gap_us=900 lead_min=3 pin_other=0,0,0,0,0"]
        if cmd.startswith("COM:STREAM 77 5 "):
            v = [int(x) for x in cmd.split()[3:]]
            rate, n, cycles = v[0], v[1], v[2]; back = (v[6] if len(v) > 6 and v[6] else rate); hold = v[7] if len(v) > 7 else 0
            self.p = (rate, n, cycles, back, hold); self.t_open = now; self.state = 11
            self.t_end = now + cycles * (abs(n) / rate + abs(n) / back + 2 * hold / 1000.0 + 0.001)
            return ["COM:ACCEPT cmd=STREAM arm_id=5"]
        if cmd == "COM:STOP": self.state = 6; return []
        raise AssertionError("the run sent a command it has no business with: " + cmd)


def fakes(world):
    class Board(m0.Board):
        def __init__(self, port, log):
            self.buf = bytearray(); self.t0 = time.monotonic(); self.log = log; self.lines = []
            self.s = type("S", (), {"close": lambda self: None})()
        def pump(self, t, want=None):
            end = time.monotonic() + t; got = []
            while True:
                new = world.queue[:]; del world.queue[:]
                got.extend(new); self.lines.extend(new)
                if want and any(l.startswith(want) for l in got): break
                if time.monotonic() >= end: break
                time.sleep(0.002)
            return got
        def post(self, cmd, quiet=False): world.queue.extend(world.answer(cmd))
        def close(self): pass

    class Camera:
        """A frame every 10 ms, read when asked for."""
        def __init__(self, view, index):
            import threading
            self.ready = threading.Event(); self.ready.set(); self.quit = threading.Event(); self.error = None
            self.t = time.monotonic(); self.got = []; self.frames = 0
        @property
        def samples(self):
            now = time.monotonic()
            while self.t <= now:
                self.got.append((self.t, world.arm(self.t))); self.t += 0.01; self.frames += 1
            return self.got
        def stop(self): return list(self.samples)
    return Board, Camera


class Run(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.real = (m0.Board, m0.CameraSampler)
    def tearDown(self):
        m0.Board, m0.CameraSampler = self.real; self.tmp.cleanup()

    def run_it(self, world, *argv):
        m0.Board, m0.CameraSampler = fakes(world)
        a = m0.parser().parse_args(["--port", "X", "--out", self.tmp.name, "--label", "t"] + list(argv))
        with redirect_stdout(io.StringIO()) as text: code = m0.run(a)
        self.text = text.getvalue()
        return code, json.loads((Path(self.tmp.name) / "t.json").read_text(encoding="utf-8"))

    def stream_command(self, world):
        return [c for c in world.sent if c.startswith("COM:STREAM ") and not c.startswith("COM:STREAM STOP")]

    def test_a_run_of_build_23_sends_the_command_of_build_23(self):
        w = Bench(build=23)
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "20")
        self.assertEqual(code, 0, self.text)
        self.assertEqual(self.stream_command(w), ["COM:STREAM 77 5 500000 2000 20 0 0 13888"])
        self.assertNotIn("polls", rec); self.assertNotIn("camera", rec); self.assertNotIn("drive_armed", rec); self.assertNotIn("rate_back", rec)
        # nothing but what build 23 sent: no R14:STATUS while armed or streaming
        arm = w.sent.index("COM:ARM 77"); end = max(i for i, c in enumerate(w.sent) if c.startswith("COM:KEEP"))
        self.assertNotIn("R14:STATUS", w.sent[arm:end])

    def test_the_new_values_go_on_the_wire_only_when_asked_for_and_need_build_24(self):
        w = Bench()
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "4", "--rate-back", "100000")
        self.assertEqual(code, 0, self.text)
        self.assertEqual(self.stream_command(w), ["COM:STREAM 77 5 500000 2000 4 0 0 13888 100000 0"])
        w = Bench(build=23)
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "4", "--hold-ms", "100")
        self.assertEqual(code, 1); self.assertIn("need build 24", rec["error"]); self.assertEqual(self.stream_command(w), [])
        self.assertNotIn("COM:ARM 77", w.sent)

    def test_plateau_read_by_the_camera(self):
        w = Bench(cam_scale=0.95, cam_home=0.03)          # a view that reads 5 % low, and a home 0.03 degrees off
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "2", "--hold-ms", "700", "--camera", "--camera-view", "v", "--drive-status")
        self.assertEqual(code, 0, self.text + str(rec.get("camera_finding")))
        self.assertEqual(self.stream_command(w), ["COM:STREAM 77 5 500000 2000 2 0 0 13888 0 700"])
        c = rec["camera"]; p = c["plateau"]
        self.assertEqual(c["bands"], m0.CAMERA)
        self.assertAlmostEqual(c["home_before_deg"], 0.03, places=3); self.assertAlmostEqual(c["drift_deg"], 0.0, places=3)
        self.assertAlmostEqual(c["min_deg"], 0.03, places=2); self.assertAlmostEqual(c["max_deg"], 0.03 + 0.95 * 2000 / PPD, places=2)
        self.assertEqual((p["far_read"], p["home_read"], len(p["cycles"])), (2, 2, 2))
        self.assertAlmostEqual(p["expected_deg"], 2000 / PPD); self.assertAlmostEqual(p["far_deg"], 0.95 * 2000 / PPD, places=3)
        self.assertAlmostEqual(p["far_diff_pulses"], -100, delta=2); self.assertAlmostEqual(p["home_deg"], 0.0, places=3)
        for row in p["cycles"]:
            self.assertAlmostEqual(row["far_deg"], 0.95 * 2000 / PPD, places=3); self.assertAlmostEqual(row["home_pulses"], 0, delta=1)
        self.assertIn("n/694.44", p["judged"]); self.assertGreater(len(c["series"]), 100)
        # the pin counter in the holds, and the drive readings while the engine ran
        self.assertTrue(rec["hold_polls"]["pin_flat"]); self.assertGreaterEqual(rec["hold_polls"]["far_end"], 4)
        self.assertEqual(rec["hold_polls"]["pin_at_far_end"], [2000])
        self.assertIn("pulse_enable=1", rec["drive_armed"]); self.assertEqual(rec["status_armed"]["state"], "4")
        self.assertGreaterEqual(rec["drive_stream"]["readings_while_running"], 8); self.assertEqual(rec["drive_stream"]["faults"], [])
        self.assertEqual(rec["drive_stream"]["last_in_phase_11"]["drive"]["pulse_enable"], "1")
        # R14:STATUS was asked while armed before the open, and BEFORE each COM:STREAM? of a poll
        arm, start = w.sent.index("COM:ARM 77"), w.sent.index(self.stream_command(w)[0])
        self.assertIn("R14:STATUS", w.sent[arm:start])
        polls = [i for i, cmd in enumerate(w.sent) if cmd == "COM:STREAM?" and i > start]
        self.assertTrue(all(w.sent[i - 1] == "R14:STATUS" for i in polls[:8]), w.sent[start:start + 40])

    def test_drive_that_loses_pulses_at_the_far_end_is_a_finding_against_the_calibration(self):
        # 6 % of the pulses out and back lost: the counts are right, home is home, the far end is 120 pulses short.
        ref = 0.95 * 2000 / PPD
        w = Bench(cam_scale=0.95, lose=0.06, lose_back=0.06)
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "2", "--hold-ms", "700", "--camera", "--camera-view", "v", "--plateau-ref-deg", "%.5f" % ref)
        self.assertEqual(code, 3, self.text); self.assertTrue(rec["ok"])
        self.assertAlmostEqual(rec["camera"]["plateau"]["far_vs_ref_pulses"], -0.95 * 120, delta=3)
        self.assertIn("calibration", " ".join(rec["camera_finding"]))
        # 2 % lost (40 pulses, 0.058 degrees): inside the band of 0.15 degrees - written down, no finding, not "inside noise"
        w = Bench(cam_scale=0.95, lose=0.02, lose_back=0.02)
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "2", "--hold-ms", "700", "--camera", "--camera-view", "v", "--plateau-ref-deg", "%.5f" % ref)
        self.assertEqual(code, 0, self.text)
        self.assertAlmostEqual(rec["camera"]["plateau"]["far_vs_ref_pulses"], -38, delta=3); self.assertFalse(rec["camera"]["plateau"]["far_vs_ref_inside_noise"])
        # the same step with the drive counting all: inside noise
        w = Bench(cam_scale=0.95)
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "2", "--hold-ms", "700", "--camera", "--camera-view", "v", "--plateau-ref-deg", "%.5f" % ref)
        self.assertEqual(code, 0); self.assertTrue(rec["camera"]["plateau"]["far_vs_ref_inside_noise"]); self.assertTrue(rec["camera"]["plateau"]["home_inside_noise"])

    def test_two_rates_and_a_drive_that_loses_at_one_of_them_walks_home_away(self):
        # out at 500k with 1 % lost, back at 100k all counted: 20 pulses a cycle, 200 after 10 cycles = 0.29 degrees
        w = Bench(lose=0.01)
        code, rec = self.run_it(w, "--rate", "500000", "--rate-back", "100000", "--n", "2000", "--cycles", "10", "--camera", "--camera-view", "v")
        self.assertEqual(code, 3, self.text); self.assertTrue(rec["ok"])
        c = rec["camera"]
        self.assertAlmostEqual(c["drift_pulses"], -200, delta=3); self.assertAlmostEqual(c["drift_pulses_per_cycle"], -20, delta=0.5)
        self.assertNotIn("plateau", c); self.assertIn("home after the run", " ".join(rec["camera_finding"]))
        # all counted: home is home
        w = Bench()
        code, rec = self.run_it(w, "--rate", "500000", "--rate-back", "100000", "--n", "2000", "--cycles", "10", "--camera", "--camera-view", "v")
        self.assertEqual(code, 0, self.text); self.assertTrue(rec["camera"]["drift_inside_noise"]); self.assertEqual(rec["camera_finding"], [])
        self.assertGreater(rec["camera"]["max_deg"], 1.5); self.assertLessEqual(rec["camera"]["max_deg"], 2000 / PPD + 0.001)   # frames 10 ms apart on legs of 4 ms

    def test_camera_guard_ends_a_stream_that_walks_away_in_order(self):
        # the legs back not counted at all: the arm climbs 2000 pulses a cycle. The envelope of n 2000 ends at 3.26 degrees.
        w = Bench(lose_back=1.0)
        code, rec = self.run_it(w, "--rate", "500000", "--rate-back", "100000", "--n", "2000", "--cycles", "400", "--camera", "--camera-view", "v")
        self.assertEqual(code, 3, self.text)
        g = rec["camera_guard"]
        self.assertLess(g["t"], 0.25, "the guard waited %s s" % g["t"]); self.assertGreater(g["deg"], g["envelope_deg"][1])
        self.assertEqual(len([c for c in w.sent if c.startswith("COM:STREAM STOP 77 5")]), 1)
        self.assertNotIn("COM:STOP", w.sent, "the guard is the ordered end, not the hard stop")
        self.assertIn("outside", rec["camera_finding"][0])
        lo, hi = m0.camera_envelope(2000)
        self.assertAlmostEqual(hi, 2000 / PPD * 1.08 + 0.15); self.assertAlmostEqual(lo, -(2000 / PPD * 0.08 + 0.15))
        lo, hi = m0.camera_envelope(-2000); self.assertAlmostEqual(lo, -(2000 / PPD * 1.08 + 0.15))
        # one odd frame stops nothing; three in a row do; no home, no guard
        t = [(0, 0.0), (1, 9.0), (2, 0.0)]
        self.assertIsNone(m0.camera_outside(t, 0.0, 2000)); self.assertIsNone(m0.camera_outside([(0, 9.0)] * 3, None, 2000))
        self.assertEqual(m0.camera_outside([(0, 9.0)] * 3, 0.0, 2000), 9.0); self.assertEqual(m0.camera_outside([(0, -1.0)] * 3, 0.0, 2000), -1.0)
        self.assertIsNone(m0.camera_outside([(0, 3.2)] * 3, 0.0, 2000))

    def test_no_pulse_permission_or_an_alarm_while_streaming_fails_a_motor_run(self):
        w = Bench(pulse_enable=0)
        code, rec = self.run_it(w, "--rate", "100000", "--n", "2000", "--cycles", "20", "--drive-status")
        self.assertEqual(code, 1); self.assertIn("no pulse permission", " ".join(rec["why"]))
        w = Bench(alarm_at=0.3)
        code, rec = self.run_it(w, "--rate", "100000", "--n", "2000", "--cycles", "20", "--drive-status")
        self.assertEqual(code, 1); self.assertIn("drive alarm while the stream ran", " ".join(rec["why"]))
        # without --drive-status the run is judged as build 23 judged it (the alarm after the run still fails it)
        w = Bench(pulse_enable=0)
        code, rec = self.run_it(w, "--rate", "100000", "--n", "2000", "--cycles", "20")
        self.assertEqual(code, 0)

    def test_a_status_that_is_not_answered_in_the_stream_disturbs_nothing(self):
        w = Bench(deaf_status=True)
        code, rec = self.run_it(w, "--rate", "100000", "--n", "2000", "--cycles", "20", "--drive-status")
        self.assertEqual(code, 0, self.text)
        self.assertEqual(rec["drive_stream"]["readings_while_running"], 0); self.assertGreaterEqual(rec["drive_stream"]["unanswered"], 2)
        self.assertNotIn("COM:STOP", w.sent)

    def test_camera_that_does_not_come_up_sends_nothing(self):
        w = Bench()
        m0.Board, _ = fakes(w)
        class Dead:
            def __init__(self, view, index):
                import threading
                self.ready = threading.Event(); self.ready.set(); self.quit = threading.Event(); self.error = "no camera"
        m0.CameraSampler = Dead
        a = m0.parser().parse_args(["--port", "X", "--out", self.tmp.name, "--label", "t", "--rate", "100000", "--n", "2000", "--cycles", "2", "--camera", "--camera-view", "v"])
        with redirect_stdout(io.StringIO()): self.assertEqual(m0.run(a), 1)
        self.assertEqual(w.sent, [])

    def test_camera_is_for_the_motor_and_needs_its_view(self):
        for argv in (["--camera"], ["--camera", "--camera-view", "v", "--dry"]):
            with self.assertRaises(SystemExit): m0.main(["--port", "X", "--out", self.tmp.name, "--rate", "100000", "--n", "2000", "--cycles", "2"] + argv)


class SlowArm(Bench):
    """Build 31 spare step: a board that takes 0.7 s to arm (COM:ARM taken, state 3 until then), the time of every
    command kept."""
    def __init__(self, arm_s=0.7, **kw):
        super().__init__(**kw); self.arm_s = arm_s; self.arm_t = None; self.times = []
    def answer(self, cmd):
        now = time.monotonic(); self.times.append((now, cmd))
        if cmd == "COM:ARM 77":
            self.sent.append(cmd); self.state = 3; self.arm_t = now; return ["COM:ACCEPT cmd=ARM arm_id=5"]
        if self.arm_t is not None and self.state == 3 and now - self.arm_t >= self.arm_s: self.state = 4
        return super().answer(cmd)


class ArmingWait(unittest.TestCase):
    setUp, tearDown, run_it = Run.setUp, Run.tearDown, Run.run_it

    def test_status_polls_in_the_arming_wait_stay_at_4_hz_and_the_lease_holds(self):
        w = SlowArm()
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "4")
        self.assertEqual(code, 0, self.text)
        i_arm = next(i for i, (t, c) in enumerate(w.times) if c == "COM:ARM 77")
        i_open = next(i for i, (t, c) in enumerate(w.times) if c.startswith("COM:STREAM 77 5 "))
        t_arm, t_open = w.times[i_arm][0], w.times[i_open][0]
        polls = [t for t, c in w.times[i_arm + 1:i_open] if c == "COM:STATUS"]
        keeps = [t for t, c in w.times[i_arm + 1:i_open] if c.startswith("COM:KEEP")]
        self.assertGreaterEqual(len(polls), 3)
        self.assertGreaterEqual(min(b - a for a, b in zip(polls, polls[1:])), 0.25 - 0.017)   # Windows clock steps of 15.6 ms
        # every window of 1 s holds at most 4 status polls (5 points span at least 1 s)
        self.assertTrue(all(polls[i + 4] - polls[i] >= 1.0 - 0.02 for i in range(len(polls) - 4)))
        gaps = [b - a for a, b in zip([t_arm] + keeps, keeps + [t_open])]
        self.assertLess(max(gaps), 0.2)            # the heartbeat lease is 250 ms

    def test_a_board_that_does_not_arm_in_3_s_is_refused(self):
        w = SlowArm(arm_s=10.0)
        code, rec = self.run_it(w, "--rate", "500000", "--n", "2000", "--cycles", "4")
        self.assertNotEqual(code, 0)
        self.assertIn("did not arm", rec.get("error", ""))
        self.assertFalse([c for c in w.sent if c.startswith("COM:STREAM 77 5 ")])


class Report(unittest.TestCase):
    """camera_report on samples made by hand."""
    def samples(self, fn, t0=-2.0, t1=12.0):
        return [(t0 + i * 0.02, fn(t0 + i * 0.02)) for i in range(int((t1 - t0) / 0.02))]

    def plateau(self, far, home=0.0, n=2000, hold=1000, cycles=3, rate=500000):
        cyc = m0.cycle_seconds(rate, n, 0, hold)
        def fn(t):
            if t < 0 or t >= cycles * cyc: return 0.0
            u = t % cyc
            return far if 0.004 <= u < 1.004 else home
        return self.samples(fn), cycles * cyc

    def test_bands_as_stated(self):
        self.assertEqual(m0.CAMERA, {"noise_deg": 0.02, "stop_deg": 0.15, "scale_allow": 0.08, "skip_s": 0.4, "guard_s": 0.1, "min_hold_ms": 700, "min_frames": 5})
        self.assertAlmostEqual(m0.CAMERA["noise_deg"] * PPD, 14, delta=0.2); self.assertAlmostEqual(m0.CAMERA["stop_deg"], bench.BAND_DEG)

    def test_far_end_without_calibration_has_the_scale_allowance_and_no_more(self):
        exp = 2000 / PPD; band = 0.15 + 0.08 * exp
        for far, finding in ((exp, False), (exp - band + 0.01, False), (exp - band - 0.01, True), (exp + band + 0.01, True)):
            s, end = self.plateau(far)
            r = m0.camera_report(s, -1.0, -0.2, 0.0, end, 500000, 2000, 3, 0, 1000)
            self.assertEqual(bool(r["findings"]), finding, (far, r["findings"])); self.assertAlmostEqual(r["plateau"]["far_band_deg"], band)

    def test_far_end_against_calibration_has_the_stop_band_alone(self):
        for d, finding in ((0.0, False), (0.14, False), (-0.14, False), (0.16, True), (-0.16, True)):
            s, end = self.plateau(2.7 + d)
            r = m0.camera_report(s, -1.0, -0.2, 0.0, end, 500000, 2000, 3, 0, 1000, ref_deg=2.7)
            self.assertEqual(bool(r["findings"]), finding, (d, r["findings"]))
            self.assertAlmostEqual(r["plateau"]["far_vs_ref_pulses"], d * PPD, delta=0.5)

    def test_home_hold_away_from_home_and_far_ends_that_differ_are_findings(self):
        s, end = self.plateau(2.88, home=0.2)
        r = m0.camera_report(s, -1.0, -0.2, 0.0, end, 500000, 2000, 3, 0, 1000)
        self.assertIn("home hold", " ".join(r["findings"]))
        cyc = m0.cycle_seconds(500000, 2000, 0, 1000)
        s = self.samples(lambda t: (2.88 - 0.2 * int(t // cyc) if 0.004 <= t % cyc < 1.004 else 0.0) if 0 <= t < 3 * cyc else 0.0)
        r = m0.camera_report(s, -1.0, -0.2, 0.0, 3 * cyc, 500000, 2000, 3, 0, 1000)
        self.assertIn("far ends of the cycles differ", " ".join(r["findings"]))

    def test_camera_that_saw_nothing_is_a_finding_and_short_holds_are_not_read(self):
        r = m0.camera_report([], -1.0, -0.2, 0.0, 5.0, 500000, 2000, 2, 0, 1000)
        self.assertTrue(r["findings"]); self.assertIsNone(r["min_deg"])
        s, end = self.plateau(2.88, hold=1000)
        r = m0.camera_report(s, -1.0, -0.2, 0.0, 1.0, 500000, 2000, 2, 0, 200)
        self.assertIn("not_read", r["plateau"])
        r = m0.camera_report(self.samples(lambda t: 0.0)[:150], -1.0, -0.2, 0.0, 9.0, 500000, 2000, 3, 0, 1000)
        self.assertTrue(r["findings"], "frames that end before the run does")

    def test_home_before_must_be_home(self):
        r = m0.camera_report(self.samples(lambda t: 0.2), -1.0, -0.2, 0.0, 1.0, 500000, 2000, 5, 100000, 0)
        self.assertIn("armed before the stream", " ".join(r["findings"]))

    def test_drive_readings(self):
        good = {"pulse_enable": "1", "alarms": "0x00", "torque_q_all": "1"}
        polls = [{"t": 0.2, "state": 1, "phase": 11, "drive": good}, {"t": 0.4, "state": 1, "phase": 11, "drive": None},
                 {"t": 0.6, "state": 0, "phase": 0, "drive": {"pulse_enable": "0", "alarms": "0x00", "torque_q_all": "1"}}]
        self.assertEqual(m0.drive_faults(polls), ([], 1))
        for key, v in (("pulse_enable", "0"), ("alarms", "0x04"), ("torque_q_all", "0")):
            why, n = m0.drive_faults([{"t": 0.2, "state": 1, "phase": 11, "drive": dict(good, **{key: v})}])
            self.assertEqual((len(why), n), (1, 1), key)
        self.assertIsNone(m0.armed_fault("R14:iox=1 alarms=0x00 pulse_enable=1 torque_q_all=1"))
        self.assertIn("no pulse permission", m0.armed_fault("R14:iox=1 alarms=0x00 pulse_enable=0 torque_q_all=1"))
        self.assertIn("no R14:STATUS", m0.armed_fault(None))


# ---- the session ---------------------------------------------------------------------------------------------------
class OtherPython(unittest.TestCase):
    T = [(1, 0, "System", ""), (10, 1, "explorer.exe", ""), (20, 10, "bash.exe", "bash"), (30, 20, "python.exe", "venv python bench.py"),
         (31, 30, "python.exe", "base python bench.py"), (40, 31, "python.exe", "r14_stream_m0.py"), (41, 40, "conhost.exe", ""),
         (50, 31, "powershell.exe", "Get-CimInstance")]

    def test_family_is_not_other(self):
        self.assertIsNone(bench.other_python(self.T, 31)); self.assertIsNone(bench.other_python(self.T, 30)); self.assertIsNone(bench.other_python(self.T, 40))

    def test_another_python_is_seen(self):
        for name in ("python.exe", "Python.exe", "pythonw.exe", "python3.12.exe", "py.exe"):
            hit = bench.other_python(self.T + [(60, 10, name, "C:\\Python39\\python.exe run_fix.py stall")], 31)
            self.assertIn("60", hit); self.assertIn("run_fix.py", hit)
        # a child of a child of another shell, and a brother of this process
        self.assertIn("71", bench.other_python(self.T + [(70, 10, "cmd.exe", ""), (71, 70, "python.exe", "x.py")], 31))
        self.assertIn("32", bench.other_python(self.T + [(32, 20, "python.exe", "brother.py")], 31))
        self.assertIsNone(bench.other_python(self.T + [(60, 10, "mypython.exe", ""), (61, 10, "pythonista.exe", "")], 31))

    def test_not_knowing_is_busy(self):
        self.assertIn("not in the process list", bench.other_python(self.T, 999))
        real = (bench.process_table, bench.subprocess.run)
        try:
            bench.subprocess.run = lambda *a, **k: type("R", (), {"stdout": "Image Name\nSystem\n"})()
            def boom(): raise OSError("no powershell")
            bench.process_table = boom
            self.assertIn("process list failed", bench.pc_busy(True))
            self.assertIsNone(bench.pc_busy(), "the check of build 23 asks for no process list")
            bench.process_table = lambda: self.T + [(60, 10, "python.exe", "other.py")]
            import os
            self.assertIn("not in the process list", bench.pc_busy(True))
            bench.process_table = lambda: self.T[:3] + [(os.getpid(), 20, "python.exe", "me"), (60, 10, "python.exe", "other.py")]
            self.assertIn("other.py", bench.pc_busy(True))
            bench.subprocess.run = lambda *a, **k: type("R", (), {"stdout": "ninja.exe"})()
            self.assertEqual(bench.pc_busy(True), "ninja")
        finally:
            bench.process_table, bench.subprocess.run = real

    def test_it_is_off_unless_asked_for(self):
        a = bench.parser().parse_args(["run", "--view", "v", "--out", "o", "--steps", "s", "--engine0-result", "e"])
        self.assertFalse(a.quiet_python)
        a = bench.parser().parse_args(["run", "--view", "v", "--out", "o", "--steps", "s", "--engine0-result", "e", "--quiet-python"])
        self.assertTrue(a.quiet_python)


class Steps(unittest.TestCase):
    def ok(self, text): return bench.parse_steps(text)
    def bad(self, text):
        with self.assertRaises(bench.Refused): bench.parse_steps(text)

    def test_the_ladder_of_build_23_is_untouched(self):
        raw = (ROOT / "tools" / "r14_stream_m0_ladder.steps").read_bytes().replace(b"\r\n", b"\n")
        self.assertEqual(hashlib.sha256(raw).hexdigest(), "05ca922148dee12a025712b501f8de3985ea3348eecf5e17506c7fab454a716a")
        for _, v in bench.parse_steps(raw.decode()):
            for new in ("--rate-back", "--hold-ms", "--camera", "--drive-status", "--plateau-ref"): self.assertNotIn(new, v)
        self.assertEqual(bench.UNATTENDED, {"n_max": 13888, "fast_rate": 250000, "fast_n": 2000, "fast_n_centred": 4000, "seconds_max": 20.0})

    def test_bounds_of_the_new_steps(self):
        self.ok("a --rate 500000 --rate-back 100000 --n 2000 --cycles 700")
        self.bad("a --rate 500000 --rate-back 100000 --n 2000 --cycles 1000")          # 25.3 s
        self.bad("a --rate 500000 --rate-back 100000 --n 2002 --cycles 1")
        self.bad("a --rate 100000 --rate-back 500000 --n 2002 --cycles 1")             # the fast rate is the rate back
        self.ok("a --rate 100000 --rate-back 250000 --n 13888 --cycles 1")
        self.assertEqual(bench.PLATEAU, {"hold_ms": 500, "fast_n": 3900})
        self.ok("a --rate 500000 --n 3900 --cycles 2 --hold-ms 500"); self.bad("a --rate 500000 --n 3902 --cycles 2 --hold-ms 500")
        self.bad("a --rate 500000 --n 2002 --cycles 2 --hold-ms 499")
        self.ok("a --rate 500000 --n 2000 --cycles 9 --hold-ms 1000"); self.bad("a --rate 500000 --n 2000 --cycles 10 --hold-ms 1000")
        self.bad("a --rate 500000 --n 2000 --cycles 1 --hold-ms 5001"); self.bad("a --rate 500000 --n 2000 --cycles 1 --rate-back 1000")
        self.bad("a --rate 500000 --n 400 --centred 1 --cycles 1 --hold-ms 100"); self.bad("a --rate 500000 --n 2000 --ramp 8 --cycles 1 --rate-back 100000")
        self.ok("a --rate 500000 --n 2000 --seconds 10 --hold-ms 1000")
        for extra in ("--camera-view v", "--camera-index 0", "--plateau-ref-deg 2.8"): self.bad("a --rate 100000 --n 2000 --cycles 1 " + extra)

    def test_plateau_ref_names_an_earlier_calibration_step(self):
        cal = "c --rate 100000 --n 2000 --cycles 2 --hold-ms 1000 --camera\n"
        step = "a --rate 500000 --n 2000 --cycles 2 --hold-ms 1000 --camera --plateau-ref c"
        self.ok(cal + step)
        self.bad(step); self.bad(step + "\n" + cal)
        self.bad(cal.replace("--n 2000", "--n 3000") + step); self.bad(cal.replace("1000", "900") + step); self.bad(cal.replace(" --camera", "") + step)
        self.bad(cal.replace("100000", "400000") + step); self.bad(cal + step.replace(" --camera", ""))
        self.bad("c --rate 100000 --n 2000 --cycles 2 --hold-ms 600 --camera\na --rate 500000 --n 2000 --cycles 2 --hold-ms 600 --camera --plateau-ref c")

    def test_the_drive_proof_steps(self):
        text = (ROOT / "tools" / "r14_stream_m0_driveproof.steps").read_text(encoding="utf-8")
        steps = bench.parse_steps(text); need = [(l, bench.step_needs(v)) for l, v in steps]
        self.assertEqual(len(steps), 16)
        total = 0.0
        for label, a in need:
            self.assertTrue(a.camera and a.drive_status, label)
            self.assertIsNone(a.stop); self.assertLessEqual(abs(a.n), 3800); self.assertGreater(a.n, 0)
            s = m0.expected_seconds(a.rate, a.n, a.cycles, a.ramp, a.rate_back, a.hold_ms); total += s
            self.assertLessEqual(s, 20.0, label)
            if a.hold_ms: self.assertEqual(a.hold_ms, 1000); self.assertGreaterEqual(a.cycles, 5); self.assertLessEqual(a.cycles, 10)
            if a.hold_ms and a.rate > 100000: self.assertIsNotNone(a.plateau_ref, label)
        self.assertLess(total, 160)
        labels = [l for l, _ in need]; by = dict(need)
        # step s11 of the ladder again; the plateaus at 100k (calibration), 250k, 400k, 500k with the same n; a larger n; a step with pin counter set 2
        first = need[0][1]; self.assertEqual((first.rate, first.n, first.cycles, first.pads_set, first.hold_ms, first.rate_back), (500000, 2000, 125, 1, 0, 0))
        self.assertEqual(sorted(a.rate for _, a in need if a.hold_ms and a.n == 2000), [100000, 250000, 400000, 500000])
        self.assertEqual(sorted(a.n for _, a in need if a.hold_ms and a.rate == 500000), [2000, 3000, 3800])
        self.assertEqual([l for l, a in need if a.pads_set == 2], [labels[-1]]); self.assertEqual(need[-1][1].rate, 500000)
        # the order that keeps home home: every plateau before every pattern with two rates; two rates grow 10, 100, 700
        two = [i for i, (_, a) in enumerate(need) if a.rate_back]; holds = [i for i, (_, a) in enumerate(need) if a.hold_ms]
        self.assertLess(max(holds), min(two))
        self.assertEqual([(a.rate, a.rate_back, a.cycles) for _, a in need if a.rate_back],
                         [(500000, 100000, 10), (500000, 100000, 100), (500000, 100000, 700), (100000, 500000, 10), (100000, 500000, 100), (100000, 500000, 700)])
        self.assertTrue(all(a.n == 2000 for _, a in need if a.rate_back))


class Session(bh.Session):
    """The session of build 23 (its tests run here again, on the steps below they do not use) with the new steps."""
    STEPS = ("cal --rate 100000 --n 2000 --cycles 2 --hold-ms 1000 --camera --drive-status\n"
             "fast --rate 500000 --n 2000 --cycles 2 --hold-ms 1000 --camera --drive-status --plateau-ref cal\n"
             "two --rate 500000 --rate-back 100000 --n 2000 --cycles 10 --camera\n")

    def new(self, build=24):
        (self.dir / "steps.txt").write_text(self.STEPS, encoding="utf-8"); self.w.build = build
        e = bh.engine0(self.w); e["pads"]["build"] = [11, build]; self.e0(e)
        self.argv = {}
        real = self.w.step
        def step(port, out, label, argv):
            self.argv[label] = list(argv)
            return real(port, out, label, argv)
        self.w.step = step

    def passed(self, far):
        def fn(w):
            w.torque = 1; w.reason = "STREAM_DONE_DISARMED_REFERENCE_KEPT"
            return 0, {"ok": True, "why": [], "summary": {"diff": 0}, "camera": {"min_deg": 0.0, "max_deg": far, "drift_deg": 0.01, "findings": [],
                       "plateau": {"far_deg": far, "expected_deg": 2.88}}, "drive_stream": {"readings_while_running": 9, "faults": []}, "drive_armed": "R14:pulse_enable=1"}, "PASS\n  camera"
        return fn

    def test_the_session_gives_a_step_the_camera_and_the_far_end_of_its_calibration(self):
        self.new(); self.w.steps["cal"] = self.passed(2.741)
        self.assertEqual(self.go(), 0)
        self.assertEqual(self.argv["cal"][-4:], ["--camera-view", "v", "--camera-index", "1"]); self.assertNotIn("--plateau-ref-deg", self.argv["cal"])
        self.assertEqual(self.argv["fast"][-2:], ["--plateau-ref-deg", "2.74100"]); self.assertIn("--camera-view", self.argv["fast"])
        self.assertNotIn("--plateau-ref-deg", self.argv["two"])
        row = self.rec["steps"][0]
        self.assertEqual(row["plateau"]["far_deg"], 2.741); self.assertEqual(row["camera_step"]["drift_deg"], 0.01)
        self.assertEqual(row["drive_stream"]["readings_while_running"], 9)
        self.assertEqual(self.count("COM:REF"), 1); self.assert_field_off_last_after_rest_and_read()

    def test_a_finding_stops_the_session_without_a_new_reference(self):
        self.new(); self.w.steps["cal"] = self.passed(2.741)
        def finding(w):
            w.torque = 1; w.reason = "STREAM_DONE_DISARMED_REFERENCE_KEPT"
            return 3, {"ok": True, "why": [], "camera_finding": ["the far end is -0.300 deg from the far end of the calibration step"], "camera": {"plateau": {"far_deg": 2.44}}}, "PASS\n  camera FINDING"
        self.w.steps["fast"] = finding
        self.assertEqual(self.go(), 1)
        self.assertIn("FINDING in step fast", self.rec["stopped"]); self.assertIn("calibration", self.rec["stopped"])
        self.assertEqual(self.count("STEP"), 2, "a step ran after the finding"); self.assertEqual(self.count("COM:REF"), 1)
        self.assertTrue((self.dir / "out" / "STOPPED.txt").exists()); self.assert_field_off_last_after_rest_and_read()
        # and no second session on it
        self.w.events.clear(); self.assertEqual(self.go(), 2); self.assertEqual(self.w.events, [])

    def test_a_calibration_without_a_far_end_stops_before_the_step_that_needs_it(self):
        self.new()                                  # the default step leaves no camera record
        self.assertEqual(self.go(), 1)
        self.assertIn("left no far end", self.rec["stopped"]); self.assertEqual(self.count("STEP"), 1)

    def test_the_new_steps_need_build_24_before_anything_is_switched(self):
        self.new(build=23)
        self.assertEqual(self.go(), 2); self.assertIn("need build 24", self.rec["refused"]); self.sent_nothing_that_moves()

    def test_another_python_is_a_busy_pc(self):
        # Deps of the tool: the flag of the session reaches the check
        seen = []
        real = bench.pc_busy
        try:
            bench.pc_busy = lambda python=False: seen.append(python)
            bench.Deps(type("A", (), {"quiet_python": True})()).busy(); bench.Deps(type("A", (), {})()).busy()
        finally:
            bench.pc_busy = real
        self.assertEqual(seen, [True, False])
        self.new(); self.w.steps["cal"] = self.passed(2.741)
        self.w.busy = [None, None, "python process 60: run_fix.py"]
        self.assertEqual(self.go(quiet_python=True, quiet_wait=10.0), 3)
        self.assertEqual(self.rec["not_run"], ["fast", "two"]); self.assertTrue(self.rec["quiet_python"]); self.assertEqual(self.count("COM:STOP"), 0)


if __name__ == "__main__":
    unittest.main()
