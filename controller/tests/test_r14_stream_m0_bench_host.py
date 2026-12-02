#!/usr/bin/env python3
"""Host side of one unattended bench session of the stream of motor 0 (rev 11 build 23):
tools/r14_stream_m0_bench.py. No port, no camera, no process is touched: the session runs against a board
that answers as the firmware does where it matters here (main/R14Commission.cpp, include/R14CommissionModel.h):
COM:REF is refused without a good field, R14:FIELD=0 drops the reference (REFERENCE_LOST_POWER), and a run
needs the reference. What is held: the ORDER of the commands (the blocker of the build 22 safety gate), that
there is exactly one reference and only after the camera has confirmed home with the field good, that the
field goes off last and only after the rest and a status read, and that anything unexpected stops the
session without a retry."""
import json
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import r14_stream_m0_bench as bench  # noqa: E402

LADDER = """# the first rungs
s100k --rate 100000 --n 400 --centred 1 --cycles 10
s500k --rate 500000 --n 2000 --cycles 25 --pads-set 1
"""


class World:
    """The bench as the session sees it: the board, the camera, the PC, the clock."""
    def __init__(self):
        self.events = []            # everything in the order it happened
        self.field = False; self.field_comes_up = True
        self.ref = 0; self.token = 0; self.mask = 0; self.state = 0; self.reason = "BOOT"
        self.pos = 0; self.pad = 0; self.alarms = "0x00"; self.torque = 0; self.estop = 0
        self.build = 23; self.commit = "abc1234"; self.mode = ("1", "20"); self.exact = 1
        self.cam = [0.02]           # the readings of the camera, the last one repeats
        self.busy = [None]          # the answers of the PC check, the last one repeats
        self.steps = {}             # label -> function(world) run in place of the real step; default: a pass
        self.clock = 1000000.0; self.uptime = 3000.0; self.open_count = 0; self.is_open = False

    # the board
    def drive(self):
        good = 1 if (self.field and self.field_comes_up) else 0
        return ("R14:iox=1 adc=1 fresh=1 hall_nc=0x00 alarms=%s field_good_local=%d field_fault=0 pulse_enable=0 torque_q_all=%d vcc5_mv=5009 motion_qualified=0"
                % (self.alarms, good, self.torque))

    def status(self):
        return ("COM:state=%d ready=1 ref=%d token=%d arm_id=0 pos=%d target=%d pad=%d mask=%d goal=0 span=0 perr=0 raw_estop=%d reason=%s sample_us=1 time_us=%d "
                "eng=0 g=0 b=0 parked=1 gaps=0 jumps=0 rejoins=0 away=0 exact=%d"
                % (self.state, self.ref, self.token, self.pos, self.pos, self.pad, self.mask, self.estop, self.reason, int(self.uptime * 1e6), self.exact))

    def command(self, cmd):
        self.events.append(cmd)
        if cmd == "COM:BUILD?": return "BUILD:rev=11 build=%d commit=%s" % (self.build, self.commit)
        if cmd == "COM:ENGMODE?": return "ENGMODE:mode=%s entry=%s" % self.mode
        if cmd == "R14:STATUS": return self.drive()
        if cmd == "COM:STATUS": return self.status()
        if cmd == "R14:FIELD=1": self.field = True; return None
        if cmd == "R14:FIELD=0":
            self.field = False
            if self.ref: self.ref = 0; self.reason = "REFERENCE_LOST_POWER"   # the model at OFF without power
            return None
        if cmd == "COM:STOP": self.state = 0 if self.state == 0 else 6; return None
        if cmd.startswith("COM:REF "):
            _, token, mask = cmd.split()
            if not (self.field and self.field_comes_up) or self.state not in (0, 6) or self.alarms != "0x00":
                return "COM:REJECT cmd=REF"
            self.ref = 1; self.token = int(token); self.mask = int(mask); self.pos = 0; self.pad = 0; self.state = 0; self.reason = "REFERENCED"
            return "COM:ACCEPT cmd=REF token=%s" % token
        raise AssertionError("the session sent a command it has no business with: " + cmd)

    def step(self, port, out, label, argv):
        assert not self.is_open, "a step ran while the session still held the port"
        self.events.append("STEP " + label)
        fn = self.steps.get(label)
        if fn: return fn(self)
        if not (self.field and self.ref and self.state == 0): return 1, {"ok": False, "why": ["not disarmed at the untouched reference"]}, "FAIL " + label
        self.torque = 1; self.reason = "STREAM_DONE_DISARMED_REFERENCE_KEPT"
        return 0, {"ok": True, "why": [], "summary": {"diff": 0}}, "PASS " + label


class FakeBoard:
    def __init__(self, w):
        self.w = w; w.open_count += 1; w.is_open = True
        w.events.append("OPEN")
    def pump(self, t, want=None): return []
    def post(self, cmd, quiet=False): self.w.command(cmd)
    def ask(self, cmd, prefix, t=1.0):
        line = self.w.command(cmd)
        if line is None or not line.startswith(prefix): raise RuntimeError("no answer to " + cmd)
        return line
    def close(self):
        self.w.is_open = False; self.w.events.append("CLOSE")


class Deps:
    def __init__(self, w): self.w = w
    def open(self, port, log): return FakeBoard(self.w)
    def camera(self):
        v = self.w.cam.pop(0) if len(self.w.cam) > 1 else self.w.cam[0]
        self.w.events.append("CAMERA")
        if isinstance(v, Exception): raise v
        return {"deg": v, "noise_deg": 0.01, "seen": 1.0 if v is not None else 0.0}
    def busy(self):
        self.w.events.append("PCCHECK")
        return self.w.busy.pop(0) if len(self.w.busy) > 1 else self.w.busy[0]
    def step(self, port, out, label, argv): return self.w.step(port, out, label, argv)
    def sleep(self, s):
        self.w.events.append("SLEEP %.2f" % s); self.w.clock += s; self.w.uptime += s
    def utc(self): return self.w.clock


def engine0(w, **k):
    r = {"status": "PASS_MOTION_COMPLETE", "axis_mask": 1, "motion_started": True, "pad_residual_counts": 0, "abort_reason": None,
         "pads": {"pin": [0, 0, 0, 0, None, None], "diff": [0, 0, 0, 0, None, None], "build": [11, 23], "record": None, "mismatch_axes": [], "unread": []},
         "pad_error_peak": {"bad": "0"}, "camera_after": {"relative_deg": 0.03}, "utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(w.clock - 120))}
    r.update(k)
    return r


class Session(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.dir = Path(self.tmp.name)
        self.w = World()
        (self.dir / "steps.txt").write_text(LADDER, encoding="utf-8")
        self.e0(engine0(self.w))

    def tearDown(self): self.tmp.cleanup()

    def e0(self, result): (self.dir / "e0.json").write_text(json.dumps(result), encoding="utf-8")

    def go(self, **k):
        a = SimpleNamespace(out=str(self.dir / "out"), port="COM10", steps=str(self.dir / "steps.txt"), engine0_result=str(self.dir / "e0.json"),
                            settle=2.0, quiet_wait=10.0, band=0.15, owner_accepts_six_torque_latch=True, view="v", camera_index=1)
        for key, v in k.items(): setattr(a, key, v)
        code = bench.session(a, Deps(self.w))
        self.rec = json.loads((self.dir / "out" / "session.json").read_text(encoding="utf-8"))
        return code

    def at(self, name, nth=0):
        hits = [i for i, e in enumerate(self.w.events) if e == name or e.startswith(name + " ")]
        self.assertGreater(len(hits), nth, "%s is not in %s" % (name, self.w.events))
        return hits[nth]

    def count(self, name): return len([e for e in self.w.events if e == name or e.startswith(name + " ")])

    def sent_nothing_that_moves(self):
        for e in self.w.events:
            self.assertFalse(e.startswith(("COM:REF", "R14:FIELD", "STEP", "COM:STOP")), "%s was sent: %s" % (e, self.w.events))

    def assert_field_off_last_after_rest_and_read(self):
        ev = self.w.events
        off = self.at("R14:FIELD=0")
        self.assertEqual(self.count("R14:FIELD=0"), 1)
        before = ev[:off]
        moves = [i for i, e in enumerate(ev) if e.startswith(("STEP", "COM:REF", "COM:STOP", "R14:FIELD=1"))]
        self.assertLess(max(moves), off, "something was sent after the field went off: %s" % ev)
        rest = max(i for i, e in enumerate(before) if e.startswith("SLEEP") and float(e.split()[1]) >= 1.0)
        self.assertGreater(rest, max(moves), "the rest of at least 1 s is not after the last run: %s" % ev)
        self.assertIn("R14:STATUS", before[rest:], "no R14:STATUS between the rest and the field off: %s" % ev)
        self.assertIn("COM:STATUS", before[rest:])
        self.assertFalse(self.w.field)
        self.assertIn("before_field_off", self.rec); self.assertIn("after_field_off", self.rec)

    # the order of a good session
    def test_good_session_keeps_the_order(self):
        self.assertEqual(self.go(), 0)
        ev = self.w.events
        cam, on, ref, s1, s2, off = self.at("CAMERA"), self.at("R14:FIELD=1"), self.at("COM:REF"), self.at("STEP s100k"), self.at("STEP s500k"), self.at("R14:FIELD=0")
        self.assertTrue(cam < on < ref < s1 < s2 < off, ev)
        self.assertIn("R14:STATUS", ev[on:ref], "the field was not seen good before the reference")
        self.assertEqual(self.count("COM:REF"), 1)
        self.assertEqual(self.count("R14:FIELD=1"), 1)
        self.assertEqual(self.count("COM:STOP"), 0)
        self.assertNotIn("R14:FIELD=0", ev[:s2 + 1], "the field went off before the last run")
        self.assert_field_off_last_after_rest_and_read()
        self.assertFalse((self.dir / "out" / "STOPPED.txt").exists())
        # What the old plan lost is seen and written: the reference is gone only AFTER the field went off.
        self.assertEqual(self.rec["before_field_off"]["status"]["ref"], "1")
        self.assertEqual(self.rec["after_field_off"]["status"]["reason"], "REFERENCE_LOST_POWER")
        self.assertEqual([s["label"] for s in self.rec["steps"]], ["s100k", "s500k"])
        # the camera before the reference, after every run and at the end; board and drives after every run
        self.assertEqual(self.count("CAMERA"), 4)
        self.assertIn("CAMERA", ev[s1:s2]); self.assertIn("R14:STATUS", ev[s1:s2]); self.assertIn("COM:STATUS", ev[s1:s2])
        # the port is free while a step runs (World.step asserts it) and the PC is checked before every step
        self.assertIn("PCCHECK", ev[ref:s1]); self.assertIn("PCCHECK", ev[s1:s2])

    def test_old_plan_defect_is_what_the_board_does(self):
        # The plan of build 22: reference, field off, then the run. On this board, as on the firmware, the
        # reference is gone at the field off, so the run has nothing to stand on.
        w = self.w
        w.command("R14:FIELD=1"); self.assertIn("ACCEPT", w.command("COM:REF 5 1")); w.command("R14:FIELD=0")
        self.assertIn("ref=0", w.status()); self.assertIn("REFERENCE_LOST_POWER", w.status())
        self.assertEqual(w.step("COM10", ".", "x", [])[0], 1)

    # what stops before anything is switched
    def test_refusals_send_nothing(self):
        def world(**k):
            def case():
                for key, v in k.items(): setattr(self.w, key, v)
                return self.go()
            return case
        def e0(**k):
            def case():
                self.e0(engine0(self.w, **k)); return self.go()
            return case
        def no_e0():
            (self.dir / "e0.json").unlink(); return self.go()
        def steps_limit():
            (self.dir / "steps.txt").write_text("a --rate 100000 --n 400 --cycles 1 --limit 20000\n", encoding="utf-8"); return self.go()
        def old():
            self.e0(engine0(self.w, utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(self.w.clock - 1900)))); return self.go()
        cases = {
            "owner": lambda: self.go(owner_accepts_six_torque_latch=False),
            "settle": lambda: self.go(settle=0.5),
            "band": lambda: self.go(band=0.3),
            "busy": world(busy=["ninja"]),
            "build": world(build=22),
            "dirty": world(commit="ab7c07d-dirty"),
            "engmode": world(mode=("0", "0")),
            "fault": world(state=6),
            "held": world(state=9),
            "away": world(pos=12),
            "pad": world(pad=1),
            "doubt": world(exact=0),
            "unverified": world(reason="RETURNED_UNVERIFIED_HOME"),
            "alarm": world(alarms="0x01"),
            "estop": world(estop=1),
            "camera_off": world(cam=[0.16]),
            "camera_blind": world(cam=[None]),
            "no_engine0": no_e0,
            "engine0_failed": e0(status="ABORTED"),
            "engine0_residual": e0(pad_residual_counts=1),
            "engine0_count": e0(pads={"pin": [5, 0, 0, 0, None, None], "diff": [1, 0, 0, 0, None, None], "build": [11, 23]}),
            "engine0_other_axis": e0(pads={"pin": [0, 0, 3, 0, None, None], "diff": [0, 0, 0, 0, None, None], "build": [11, 23]}),
            "engine0_mismatch_record": e0(pads={"pin": [0, 0, 0, 0, None, None], "diff": [0, 0, 0, 0, None, None], "build": [11, 23], "mismatch_axes": [0]}),
            "engine0_build_13": e0(pads={"pin": [0, 0, 0, 0, None, None], "diff": [0, 0, 0, 0, None, None], "build": [11, 13]}),
            "engine0_no_pin_counters": e0(pads=None),
            "engine0_stop_record": e0(pad_error_peak={"bad": "1"}),
            "engine0_no_motion": e0(motion_started=False),
            "engine0_six": e0(axis_mask=63),
            "engine0_home": e0(camera_after={"relative_deg": 0.21}),
            "engine0_old": old,
            "engine0_before_reset": world(uptime=60.0),
            "steps_limit": steps_limit,
        }
        for name, case in cases.items():
            with self.subTest(name):
                self.tearDown(); self.setUp()
                self.assertEqual(case(), 2, name)
                self.sent_nothing_that_moves()
                self.assertIn("refused", self.rec)
                self.assertFalse((self.dir / "out" / "STOPPED.txt").exists())

    def test_a_reference_is_never_declared_at_a_fault(self):
        # The firmware takes COM:REF in a fault (reference() asks only for not active): the session must not.
        self.w.state = 6; self.w.reason = "STOP_OR_EXTERNAL_FAULT"
        self.assertEqual(self.go(), 2)
        self.assertEqual(self.count("COM:REF"), 0); self.assertEqual(self.count("R14:FIELD=1"), 0)

    # what stops after the field is on
    def test_field_does_not_come_up(self):
        self.w.field_comes_up = False
        self.assertEqual(self.go(), 2)
        self.assertEqual(self.count("COM:REF"), 0); self.assertEqual(self.count("STEP"), 0)
        self.assert_field_off_last_after_rest_and_read()
        self.assertTrue((self.dir / "out" / "STOPPED.txt").exists())

    def stopped(self, code=1):
        self.assertEqual(code, 1)
        self.assertEqual(self.count("COM:REF"), 1, "a stop was answered with a new reference")
        self.assertEqual(self.count("R14:FIELD=1"), 1)
        self.assertGreaterEqual(self.count("COM:STOP"), 1)
        self.assertLess(self.at("COM:STOP"), self.at("R14:FIELD=0"))
        self.assert_field_off_last_after_rest_and_read()
        self.assertTrue((self.dir / "out" / "STOPPED.txt").exists())
        self.assertIn("stopped", self.rec)

    def test_failed_step_stops_and_nothing_follows(self):
        self.w.steps["s100k"] = lambda w: (1, {"ok": False, "why": ["DISAGREEMENT between booked count and pin pulse counter: booked 0 pin -1"]}, "FAIL s100k")
        self.stopped(self.go())
        self.assertEqual(self.count("STEP"), 1)
        self.assertIn("DISAGREEMENT", self.rec["stopped"])

    def test_refused_step_stops(self):
        self.w.steps["s100k"] = lambda w: (2, {"ok": False, "why": ["refused: RATE"]}, "FAIL s100k")
        self.stopped(self.go()); self.assertEqual(self.count("STEP"), 1)

    def test_step_that_leaves_a_fault_stops(self):
        def hard(w): w.state = 6; w.ref = 0; w.reason = "STOP_OR_EXTERNAL_FAULT"; return 0, {"ok": True}, "PASS"
        self.w.steps["s100k"] = hard
        self.stopped(self.go()); self.assertEqual(self.count("STEP"), 1)

    def odd_step(self, change):
        def odd(w):
            w.torque = 1
            for k, v in change.items(): setattr(w, k, v)
            return 0, {"ok": True}, "PASS"
        return odd

    def test_step_that_loses_the_reference_or_home_stops(self):
        for change in ({"ref": 0}, {"pos": 2}, {"pad": -1}, {"exact": 0}, {"token": 7}):
            with self.subTest(change):
                self.tearDown(); self.setUp()
                self.w.steps["s100k"] = self.odd_step(change)
                self.stopped(self.go()); self.assertEqual(self.count("STEP"), 1)

    def test_drive_alarm_or_lost_torque_after_a_step_stops(self):
        for change in ({"alarms": "0x01"}, {"torque": 0}, {"field_comes_up": False}):
            with self.subTest(change):
                self.tearDown(); self.setUp()
                self.w.steps["s100k"] = self.odd_step(change)
                self.stopped(self.go()); self.assertEqual(self.count("STEP"), 1)

    def test_camera_out_of_band_after_a_step_stops(self):
        self.w.cam = [0.02, 0.19, 0.19]
        self.stopped(self.go()); self.assertEqual(self.count("STEP"), 1)
        self.assertIn("from home", self.rec["stopped"])

    def test_camera_that_fails_after_a_step_stops(self):
        self.w.cam = [0.02, RuntimeError("camera gone"), 0.0]
        self.stopped(self.go()); self.assertEqual(self.count("STEP"), 1)

    def test_stopped_session_is_not_run_again(self):
        self.w.steps["s100k"] = lambda w: (1, {"ok": False, "why": ["x"]}, "FAIL")
        self.assertEqual(self.go(), 1)
        self.w.steps.clear(); self.w.events.clear(); self.w.state = 0
        self.assertEqual(self.go(), 2)
        self.assertEqual(self.w.events, [], "a stopped session touched the board again")

    def test_busy_pc_ends_in_order_without_a_fault(self):
        self.w.busy = [None, None, "ninja"]
        self.assertEqual(self.go(quiet_wait=10.0), 3)
        self.assertEqual(self.count("STEP"), 1)
        self.assertEqual(self.rec["not_run"], ["s500k"])
        self.assertEqual(self.count("COM:STOP"), 0)
        self.assert_field_off_last_after_rest_and_read()
        self.assertFalse((self.dir / "out" / "STOPPED.txt").exists())

    def test_busy_pc_that_clears_goes_on(self):
        self.w.busy = [None, None, "ctest", None]
        self.assertEqual(self.go(), 0); self.assertEqual(self.count("STEP"), 2)


# FIX2 (2026-11-21): the session loop `run` with APP steps. The live bench session of 23:19 stopped right after its
# one COM:REF with AttributeError: step_needs() gave app steps no `n` and the status note read need.n. No test ran
# the loop with an app step (the capture proofs ran the runner directly), so these do: the steps of
# live\game_m0-live.steps, the board of World plus what an app step asks of it (COM:PADSEL, COM:STREAM?), the
# runner replaced by AppWorld.app_step (or, in one test, by a script at BENCH_APP through the real run_app_step).
LIVE_STEPS = """# as live\\game_m0-live.steps (06f11e85)
L0 app --relay C:/bench/game-ai-500k/replay/R2-60s.bin --secs 12 --gain 45 --limit 3000 --w100 3800 --max-s 30 --padsel 1
L1 app --live --secs 120 --gain 225 --limit 8000 --w100 3800 --max-s 200 --padsel 2 --rec
L2 app --live --secs 120 --gain 450 --limit 8000 --w100 3800 --max-s 200 --padsel 1 --rec
"""

FAKE_RUNNER = (
    "import json, os, sys\n"
    "args = sys.argv[1:]\n"
    "label = args[0]; out = args[args.index('--out') + 1]\n"
    "os.makedirs(os.path.join(out, label))\n"
    "rc = int(os.environ.get('FAKE_RUNNER_RC', '0'))\n"
    "json.dump({'argv': args, 'r14_final': {'state': 'ENDED', 'why': 'STREAM_ENDED', 'booked': 12, 'pin': 12, 'diff': 0, 'mismatch': False,\n"
    "           'sent_raw': 900, 'board_feeds': 900, 'run_s': 12.0}, 'rc': rc}, open(os.path.join(out, label, 'run.json'), 'w'))\n"
    "print('RESULT OK' if rc == 0 else 'RESULT NOT OK')\n"
    "sys.exit(rc)\n")


class AppWorld(World):
    def __init__(self):
        super().__init__()
        self.build = 25; self.padsel = 0; self.pin_other = "0,0,0,0,0"; self.app = {}; self.app_calls = []
        self.rx = 100; self.rxdrop = 0; self.app_tx = 1070; self.app_tx_reported = None; self.stop_changes = {}; self.feeds = 1070

    def command(self, cmd):
        self.rx += 1                       # the board counts every frame it receives (COM:LINK? rx, CobsTransport)
        if cmd == "COM:LINK?":
            self.events.append(cmd)
            return "LINK:rule=0 rx=%d rxbad=0 rxovf=0 tx=5 skip=0 flap=0 short=0 down=0 rxdrop=%d" % (self.rx, self.rxdrop)
        if cmd == "COM:LIVE?":
            self.events.append(cmd)
            return "LIVE:state=0 live=1 running=0 feeds=%d pose=0,0 booked=0 pad=0 n500=0" % self.feeds
        if cmd == "COM:STOP" and self.state == 0 and self.stop_changes is not None:
            self.events.append(cmd)
            for k, v in self.stop_changes.items(): setattr(self, k, v)
            return "COM:STOP requested; pulse inhibit asserted"
        if cmd.startswith("COM:PADSEL "):
            self.events.append(cmd)
            k = int(cmd.split()[1])
            if self.state == 0 and not self.pos and not self.pad: self.padsel = k   # the firmware: only disarmed with every count 0
            return "PADSEL:set=%d axes=%d" % (self.padsel, {0: 0, 1: 15, 2: 49}[self.padsel])
        if cmd == "COM:STREAM?":
            self.events.append(cmd)
            return ("STREAM:TIMING seq=6 renders=0 render_max_us=0 r_over=0 svc_max_us=0 svc_gap_us=0 wake_max_us=0 lead_min=0 pad_axes=14 "
                    "pin_other=%s heap=1,1 lent=0" % self.pin_other)
        return super().command(cmd)

    def app_step(self, out, label, argv, token):
        assert not self.is_open, "an app step ran while the session still held the port"
        assert argv[0] == "app"
        self.events.append("APP " + label); self.app_calls.append((label, list(argv), token))
        fn = self.app.get(label)
        if fn: return fn(self)
        if not (self.field and self.ref and self.state == 0 and token == self.token): return 2, {"ok": False, "why": "no reference"}, "FAIL " + label
        self.torque = 1; self.reason = "STREAM_DONE_DISARMED_REFERENCE_KEPT"; self.rx += self.app_tx
        tx = self.app_tx if self.app_tx_reported is None else self.app_tx_reported
        return 0, {"ok": True, "why": None, "summary": {"state": "ENDED", "booked": 12, "pin": 12, "diff": 0}, "app_tx": tx}, "RESULT OK " + label


class AppDeps(Deps):
    def app_step(self, out, label, argv, token): return self.w.app_step(out, label, argv, token)
    def step(self, port, out, label, argv): raise AssertionError("an app step went to r14_stream_m0.py")


class AppSession(unittest.TestCase):
    """The session loop with the app steps of the live run (game_m0-live.steps)."""
    e0, at, count, sent_nothing_that_moves = Session.e0, Session.at, Session.count, Session.sent_nothing_that_moves
    assert_field_off_last_after_rest_and_read, stopped = Session.assert_field_off_last_after_rest_and_read, Session.stopped

    def setUp(self):
        import os
        from unittest import mock
        self.tmp = tempfile.TemporaryDirectory(); self.dir = Path(self.tmp.name)
        self.w = AppWorld()
        self.e0(engine0(self.w, pads={"pin": [0, 0, 0, 0, None, None], "diff": [0, 0, 0, 0, None, None], "build": [11, 25],
                                      "record": None, "mismatch_axes": [], "unread": []}))
        (self.dir / "steps.txt").write_text(LIVE_STEPS, encoding="utf-8")
        self.notes = []; real = bench.m0.status_note
        def note(fields): self.notes.append(dict(fields)); real(fields)
        self.status = self.dir / "status.json"
        self.patches = [mock.patch.dict(os.environ, {"R14_CAMHUB": "r14cam_v1", "R14_STATUS_JSON": str(self.status)}),
                        mock.patch.object(bench.m0, "status_note", note)]
        for p in self.patches: p.start()

    def tearDown(self):
        for p in reversed(getattr(self, "patches", [])): p.stop()
        self.tmp.cleanup()

    def go(self, deps=None, **k):
        a = SimpleNamespace(out=str(self.dir / "out"), port="COM10", steps=str(self.dir / "steps.txt"), engine0_result=str(self.dir / "e0.json"),
                            settle=2.0, quiet_wait=10.0, band=0.15, owner_accepts_six_torque_latch=True, view="v", camera_index=1,
                            quiet_python=True, allow_python=[r"C:\bench\full-swing\stream\camhub.py"],
                            fw_build=self.w.build, fw_commit=self.w.commit, stop_check_after=None)
        for key, v in k.items(): setattr(a, key, v)
        code = bench.session(a, (deps or AppDeps)(self.w))
        self.rec = json.loads((self.dir / "out" / "session.json").read_text(encoding="utf-8"))
        return code

    def test_the_live_steps_run_through_the_session_loop(self):
        self.assertEqual(self.go(), 0, self.rec.get("stopped"))
        ev = self.w.events
        self.assertEqual(self.count("COM:REF"), 1); self.assertEqual(self.count("R14:FIELD=1"), 1); self.assertEqual(self.count("COM:STOP"), 0)
        self.assertEqual([c[0] for c in self.w.app_calls], ["L0", "L1", "L2"])
        self.assertTrue(all(c[2] == self.w.token for c in self.w.app_calls), "the app was not handed the session's token")
        last = self.at("COM:REF")
        for i, (label, padsel) in enumerate((("L0", 1), ("L1", 2), ("L2", 1))):
            ps, app = self.at("COM:PADSEL", i), self.at("APP " + label)
            close = max(j for j, e in enumerate(ev[:app]) if e == "CLOSE")
            reopen = app + ev[app:].index("OPEN"); stream = app + ev[app:].index("COM:STREAM?"); cam = app + ev[app:].index("CAMERA")
            self.assertEqual(ev[ps], "COM:PADSEL %d" % padsel)
            self.assertTrue(last < ps < close < app < reopen < stream < cam, (label, ev))
            self.assertIn("PCCHECK", ev[last:ps], "the PC was not checked before " + label)
            self.assertIn("R14:STATUS", ev[reopen:cam]); self.assertIn("COM:STATUS", ev[reopen:cam])
            last = cam
        self.assertLess(last, self.at("R14:FIELD=0"))
        self.assert_field_off_last_after_rest_and_read()
        self.assertFalse((self.dir / "out" / "STOPPED.txt").exists())
        # the status notes of the overlay: run and check of every step, no fixed target for an app step
        self.assertEqual([(n["step"], n["phase"]) for n in self.notes], [(l, p) for l in ("L0", "L1", "L2") for p in ("run", "check")])
        self.assertTrue(all(n["target_pulses"] is None and n.get("target_deg") is None for n in self.notes))
        self.assertTrue(all(n["pin_other"] == "0,0,0,0,0" for n in self.notes if n["phase"] == "check"))
        self.assertEqual(json.loads(self.status.read_text(encoding="utf-8"))["step"], "L2")
        # what session.json keeps of every app step
        self.assertEqual([s["label"] for s in self.rec["steps"]], ["L0", "L1", "L2"])
        for s in self.rec["steps"]:
            self.assertEqual((s["rc"], s["ok"]), (0, True)); self.assertEqual(s["timing"]["pin_other"], "0,0,0,0,0")
            self.assertEqual(s["status"]["ref"], "1"); self.assertEqual(s["argv"][0], "app")
            self.assertNotIn("--camera-view", s["argv"])
        self.assertEqual(set(self.rec["allowed_python_by_step"]), {"L0", "L1", "L2"})

    def test_a_non_zero_app_exit_stops_and_nothing_follows(self):
        for rc in (2, 3, 4):
            with self.subTest(rc=rc):
                self.tearDown(); self.setUp()
                self.w.app["L1"] = lambda w, rc=rc: (rc, {"ok": False, "why": "LIVE GATE NOT MET"}, "RESULT NOT OK")
                self.stopped(self.go())
                self.assertEqual([c[0] for c in self.w.app_calls], ["L0", "L1"])
                self.assertIn("exit %d" % rc, self.rec["stopped"])
                self.assertEqual(self.notes[-1]["verdict"], "STOPPED")

    def test_pin_other_after_an_app_step_stops(self):
        self.w.pin_other = "0,1,0,0,0"
        self.stopped(self.go())
        self.assertEqual([c[0] for c in self.w.app_calls], ["L0"]); self.assertIn("pin_other", self.rec["stopped"])

    def test_padsel_not_taken_stops_before_the_app(self):
        orig = self.w.command
        def no_padsel_2(cmd):
            if cmd == "COM:PADSEL 2": self.w.events.append(cmd); return "PADSEL:set=1 axes=14"
            return orig(cmd)
        self.w.command = no_padsel_2
        self.stopped(self.go())
        self.assertEqual([c[0] for c in self.w.app_calls], ["L0"]); self.assertIn("COM:PADSEL 2 not taken", self.rec["stopped"])

    def test_an_app_step_that_leaves_the_board_away_stops(self):
        for change in ({"ref": 0}, {"pos": 5}, {"pad": -2}, {"token": 9}, {"alarms": "0x02"}, {"state": 6}):
            with self.subTest(change):
                self.tearDown(); self.setUp()
                def odd(w, change=change):
                    w.torque = 1
                    for k, v in change.items(): setattr(w, k, v)
                    return 0, {"ok": True}, "RESULT OK"
                self.w.app["L0"] = odd
                self.stopped(self.go()); self.assertEqual([c[0] for c in self.w.app_calls], ["L0"])

    def test_the_real_run_app_step_against_a_runner_at_bench_app(self):
        # The exact code of run_app_step (command line, --padsel kept from the runner, run.json read back) with a
        # script in place of bench_app_live.py: no app, no LFS, no port.
        import os
        from unittest import mock
        class Real(AppDeps):
            def app_step(self, out, label, argv, token):
                assert not self.w.is_open
                self.w.events.append("APP " + label); self.w.app_calls.append((label, list(argv), token))
                rc, srec, text = bench.run_app_step(out, label, argv, token)
                self.w.torque = 1
                return rc, srec, text
        runner = self.dir / "fake_runner.py"; runner.write_text(FAKE_RUNNER, encoding="utf-8")
        with mock.patch.object(bench, "BENCH_APP", runner):
            self.assertEqual(self.go(deps=Real), 0, self.rec.get("stopped"))
        for label in ("L0", "L1", "L2"):
            got = json.loads((self.dir / "out" / "app" / label / "run.json").read_text(encoding="utf-8"))["argv"]
            self.assertEqual(got[0], label); self.assertEqual(got[got.index("--token") + 1], str(self.w.token))
            self.assertNotIn("--padsel", got); self.assertNotIn("--capture", got)
            self.assertEqual(got[got.index("--out") + 1], str(self.dir / "out" / "app"))
            self.assertEqual("--rec" in got, label != "L0"); self.assertEqual("--live" in got, label != "L0")
        s = self.rec["steps"][1]
        self.assertEqual(s["summary"]["booked"], 12); self.assertEqual(s["summary"]["state"], "ENDED"); self.assertTrue(s["ok"])
        self.assertIn("RESULT OK", (self.dir / "out" / "session.log").read_text(encoding="utf-8"))
        # a runner that fails stops the session
        self.tearDown(); self.setUp()
        runner = self.dir / "fake_runner.py"; runner.write_text(FAKE_RUNNER, encoding="utf-8")
        with mock.patch.object(bench, "BENCH_APP", runner), mock.patch.dict(os.environ, {"FAKE_RUNNER_RC": "4"}):
            self.stopped(self.go(deps=Real))
        self.assertEqual([c[0] for c in self.w.app_calls], ["L0"])

    def test_a_swing_session_refuses_app_steps(self):
        self.assertEqual(self.go(swing=True), 2); self.sent_nothing_that_moves()
        self.assertIn("not app steps", self.rec["refused"])
        self.assertEqual(bench.step_needs(["app", "--live", "--secs", "10"]).n, 0)
        self.assertIsNone(bench.swing_build_fault({"L1": bench.step_needs(["app", "--live"])}, {"rev": "11", "build": "25"}))


class AppSession26(AppSession):
    """pps-game-live26: build 26b (c3a2a98) named on the command line, COM:LINK? around every step, the final COM:LIVE?,
    and the one COM:STOP at rest after L0 (--stop-check-after L0)."""
    def setUp(self):
        super().setUp()
        self.w.build = 26; self.w.commit = "c3a2a98"
        self.e0(engine0(self.w, pads={"pin": [0, 0, 0, 0, None, None], "diff": [0, 0, 0, 0, None, None], "build": [11, 26],
                                      "record": None, "mismatch_axes": [], "unread": []}))

    def go(self, deps=None, **k):
        k.setdefault("stop_check_after", "L0"); k.setdefault("fw_build", 26); k.setdefault("fw_commit", "c3a2a98")
        return super().go(deps, **k)

    def test_the_live_steps_run_through_the_session_loop(self):
        # the build-25 test without the idle STOP (it counts COM:STOP 0)
        self.assertEqual(self.go(stop_check_after=None), 0, self.rec.get("stopped"))
        self.assertEqual(self.count("COM:STOP"), 0); self.assertEqual(self.count("COM:LINK?"), 6)

    def test_build_26b_session_with_link_live_and_the_stop_check(self):
        self.assertEqual(self.go(), 0, self.rec.get("stopped"))
        ev = self.w.events
        self.assertEqual(self.count("COM:REF"), 1); self.assertEqual(self.count("COM:STOP"), 1); self.assertEqual(self.count("COM:LIVE?"), 3)
        for label, argv, token in self.w.app_calls:
            self.assertEqual(argv[argv.index("--expect-build") + 1], "26"); self.assertEqual(argv[argv.index("--expect-commit") + 1], "c3a2a98")
        for i, label in enumerate(("L0", "L1", "L2")):
            app = self.at("APP " + label); close = max(j for j, e in enumerate(ev[:app]) if e == "CLOSE")
            self.assertEqual(ev[close - 1], "COM:LINK?", "COM:LINK? is not the last line before the hand-over of " + label)
            reopen = app + ev[app:].index("OPEN")
            self.assertEqual(ev[reopen + 1], "COM:LINK?", "COM:LINK? is not the first line after the reopen of " + label)
            s = self.rec["steps"][i]
            self.assertEqual(int(s["link"]["after"]["rx"]) - int(s["link"]["before"]["rx"]), self.w.app_tx + 1)
            self.assertEqual(s["live_final"]["feeds"], "1070")
        # the STOP at rest: after L0's camera check, before L1's PADSEL; nothing moves between
        stop = self.at("COM:STOP"); cam0 = self.at("CAMERA", 1); ps1 = self.at("COM:PADSEL", 1)
        self.assertTrue(cam0 < stop < ps1, ev)
        self.assertLess(self.rec["steps"][0]["stop_check"]["reply_ms"], 20.0)
        self.assertEqual(self.rec["steps"][0]["stop_check"]["status"]["ref"], "1")
        self.assertEqual(self.rec["fw"], {"build": 26, "commit": "c3a2a98"})
        self.assert_field_off_last_after_rest_and_read()

    def test_another_image_or_no_named_firmware_is_refused(self):
        for change, kw in (({"commit": "f5377b8"}, {}),            # build 26 without the stacks
                           ({"build": 25, "commit": "366efb8"}, {}),
                           ({"build": 27, "commit": "e22e398"}, {}),
                           ({}, {"fw_build": None, "fw_commit": None}),
                           ({}, {"fw_commit": None}),
                           ({}, {"fw_commit": "c3a2a98-dirty"}),
                           ({"commit": "c3a2a98-dirty"}, {"fw_commit": "c3a2a98"}),
                           ({}, {"fw_build": 25})):
            with self.subTest(change=change, kw=kw):
                self.tearDown(); self.setUp()
                for key, v in change.items(): setattr(self.w, key, v)
                self.assertEqual(self.go(**kw), 2); self.sent_nothing_that_moves()
                self.assertEqual(self.w.app_calls, [])

    def test_a_full_commit_hash_is_accepted(self):
        self.assertEqual(self.go(fw_commit="c3a2a98" + "0" * 33), 0, self.rec.get("stopped"))

    def test_rxdrop_after_a_step_stops(self):
        orig = self.w.app_step
        def dropping(out, label, argv, token):
            r = orig(out, label, argv, token); self.w.rxdrop = 3; return r
        self.w.app_step = dropping
        self.stopped(self.go()); self.assertEqual([c[0] for c in self.w.app_calls], ["L0"]); self.assertIn("rxdrop", self.rec["stopped"])

    def test_rx_growth_other_than_the_frames_the_app_wrote_stops(self):
        for told in (1069, 1071):
            with self.subTest(told=told):
                self.tearDown(); self.setUp()
                self.w.app_tx_reported = told
                self.stopped(self.go()); self.assertIn("rx grew by 1071", self.rec["stopped"])

    def test_no_app_tx_count_stops(self):
        self.w.app["L0"] = lambda w: (setattr(w, "torque", 1), (0, {"ok": True, "summary": {}}, "RESULT OK"))[1]
        self.stopped(self.go()); self.assertIn("app_tx", self.rec["stopped"])

    def test_the_stop_check_stops_when_the_board_changes_or_answers_late(self):
        for changes in ({"ref": 0}, {"state": 6}, {"token": 5}):
            with self.subTest(changes=changes):
                self.tearDown(); self.setUp()
                self.w.stop_changes = changes
                self.stopped(self.go()); self.assertEqual([c[0] for c in self.w.app_calls], ["L0"])
                self.assertIn("idle COM:STOP check", self.rec["stopped"])
        from unittest import mock
        self.tearDown(); self.setUp()
        with mock.patch.object(bench, "STOP_REPLY_MAX_MS", -1.0):
            self.stopped(self.go())
        self.assertIn("over", self.rec["stopped"]); self.assertEqual([c[0] for c in self.w.app_calls], ["L0"])

    def test_no_reply_to_the_stop_check_stops(self):
        self.w.stop_changes = None              # World's COM:STOP: no answer
        self.stopped(self.go()); self.assertEqual([c[0] for c in self.w.app_calls], ["L0"])

    def test_stop_check_of_an_unknown_step_is_refused(self):
        self.assertEqual(self.go(stop_check_after="L9"), 2); self.sent_nothing_that_moves()

    def test_a_steps_file_may_not_name_the_firmware(self):
        with self.assertRaises(bench.Refused):
            bench.parse_steps("L0 app --relay x.bin --secs 12 --gain 45 --limit 3000 --expect-build 26")
        with self.assertRaises(bench.Refused):
            bench.parse_steps("L0 app --relay x.bin --secs 12 --gain 45 --limit 3000 --expect-commit c3a2a98")

    def test_the_real_run_app_step_against_a_runner_at_bench_app(self):
        # build 26: run_app_step hands the runner's app_tx (frames written, from its r14.log) to the session
        from unittest import mock
        runner = self.dir / "fake_runner.py"
        runner.write_text(FAKE_RUNNER.replace("'rc': rc}", "'rc': rc, 'app_tx': {'frames': 1234, 'raw': 1100}}"), encoding="utf-8")
        with mock.patch.object(bench, "BENCH_APP", runner):
            rc, srec, text = bench.run_app_step(str(self.dir / "o"), "L0", ["app", "--relay", "x.bin", "--secs", "12", "--gain", "45", "--limit", "3000",
                                                                           "--padsel", "1", "--expect-build", "26", "--expect-commit", "c3a2a98"], 77)
        self.assertEqual((rc, srec["app_tx"]), (0, 1234))
        got = json.loads((self.dir / "o" / "app" / "L0" / "run.json").read_text(encoding="utf-8"))["argv"]
        self.assertEqual(got[got.index("--expect-build") + 1:got.index("--expect-build") + 4], ["26", "--expect-commit", "c3a2a98"])
        self.assertNotIn("--padsel", got)

    def test_link_fault_rules(self):
        b26, b25 = {"rev": "11", "build": "26"}, {"rev": "11", "build": "25"}
        good = lambda rx: {"rx": str(rx), "rxdrop": "0"}
        self.assertIsNone(bench.link_fault(good(10), good(21), b26, 10))
        self.assertIsNone(bench.link_fault(None, None, b25, None))             # build 25: no rxdrop, not judged
        self.assertIsNotNone(bench.link_fault(good(10), {"rx": "21"}, b26, 10))
        self.assertIsNotNone(bench.link_fault(good(10), good(20), b26, 10))
        self.assertIsNone(bench.link_fault(good(10), good(99), b26, None, check_rx=False))
        self.assertIsNotNone(bench.link_fault(good(10), {"rx": "99", "rxdrop": "1"}, b26, None, check_rx=False))


class Steps(unittest.TestCase):
    def ok(self, line): return bench.parse_steps("a " + line)

    def bad(self, line):
        with self.assertRaises(bench.Refused): bench.parse_steps("a " + line)

    def test_the_ladder_of_the_plan_is_inside_the_bounds(self):
        text = (ROOT / "tools" / "r14_stream_m0_ladder.steps").read_text(encoding="utf-8")
        steps = bench.parse_steps(text)
        self.assertEqual(steps[0][1], ["--rate", "100000", "--n", "400", "--centred", "1", "--cycles", "10", "--pads-set", "1"])
        rates = [int(v[v.index("--rate") + 1]) for _, v in steps]
        self.assertEqual(sorted(set(rates)), [100000, 200000, 250000, 300000, 400000, 500000])
        self.assertEqual(rates, sorted(rates), "the ladder goes up only")
        for _, v in steps:
            self.assertNotIn("--limit", v); self.assertNotIn("--stop", v); self.assertNotIn("--dry", v)

    def test_bounds_of_an_unattended_run(self):
        self.ok("--rate 250000 --n 13888 --cycles 1")
        self.bad("--rate 250000 --n 13890 --cycles 1")
        self.ok("--rate 252000 --n 2000 --cycles 1"); self.bad("--rate 252000 --n 2002 --cycles 1")
        self.ok("--rate 500000 --n 4000 --centred 1 --cycles 1"); self.bad("--rate 500000 --n 4002 --centred 1 --cycles 1")
        self.ok("--rate 500000 --n 2000 --cycles 2000"); self.bad("--rate 500000 --n 2000 --cycles 2400")
        self.bad("--rate 500000 --n 2000 --seconds 60")
        self.bad("--rate 502000 --n 2000 --cycles 1"); self.bad("--rate 100000 --n 100 --cycles 1")
        self.bad("--rate 100000 --n 400")

    def test_what_a_session_never_takes(self):
        base = "--rate 100000 --n 400 --cycles 1 "
        for extra in ("--limit 20000", "--dry", "--stop estop", "--stop estop --home-lost-accepted", "--stop silent", "--home-lost-accepted",
                      "--token 5", "--engmode 0", "--expect refused", "--port COM3", "--out x", "--label y"):
            self.bad(base + extra)
        self.ok(base + "--stop stream --stop-after 0.2")
        with self.assertRaises(bench.Refused): bench.parse_steps("")
        with self.assertRaises(bench.Refused): bench.parse_steps("a --rate 100000 --n 400 --cycles 1\na --rate 100000 --n 400 --cycles 1")

    def test_app_steps_of_build_25(self):
        steps = bench.parse_steps("B1 app --relay R2.bin --gain 225 --w100 3800 --max-s 90 --padsel 2\nB4 app --live --secs 180 --max-s 200")
        self.assertEqual([l for l, _ in steps], ["B1", "B4"])
        n = bench.step_needs(steps[0][1])
        self.assertTrue(n.app); self.assertEqual((n.padsel, n.gain, n.w100, n.limit), (2, 225, 3800, 10500))
        self.assertFalse(n.camera); self.assertIsNone(n.plateau_ref)
        self.assertFalse(bench.step_needs(["--rate", "100000", "--n", "400", "--cycles", "1"]).app)
        for bad in ("app --gain 225", "app --relay R2.bin --live", "app --relay R2.bin --limit 13889", "app --relay R2.bin --gain 2001",
                    "app --relay R2.bin --max-s 241", "app --live --secs 200 --max-s 120", "app --relay R2.bin --w100 3801",
                    "app --relay R2.bin --padsel 3", "app --relay R2.bin --token 5", "app --relay R2.bin --port COM3"):
            with self.assertRaises(bench.Refused): bench.parse_steps("a " + bad)
        text = bench.BENCH_DIR / "game-ai-500k" / "bench" / "game_m0.steps"
        if text.exists():
            self.assertEqual([l for l, _ in bench.parse_steps(text.read_text(encoding="utf-8"))], ["B0", "B1", "B2", "B3", "B4"])

    def test_live_app_steps_of_pps_game_live(self):
        import os
        self.assertTrue(str(bench.BENCH_APP).endswith("live26\\bench_app_live.py"))   # pps-game-live26: the build-26b runner
        old = os.environ.pop("R14_CAMHUB", None)
        try:
            with self.assertRaises(bench.Refused): bench.parse_steps("L1 app --live --secs 120 --rec --max-s 200")
            os.environ["R14_CAMHUB"] = "r14cam_v1"
            steps = bench.parse_steps("L0 app --relay R2.bin --secs 12 --gain 45 --limit 3000 --w100 3800 --max-s 30 --padsel 1\n"
                                      "L1 app --live --secs 120 --gain 225 --limit 8000 --w100 3800 --max-s 200 --padsel 2 --rec")
            n = bench.step_needs(steps[1][1])
            self.assertTrue(n.app and n.live and n.rec); self.assertEqual((n.gain, n.limit, n.w100, n.secs), (225, 8000, 3800, 120.0))
            self.assertFalse(bench.step_needs(steps[0][1]).rec)
            text = bench.BENCH_DIR / "game-ai-500k" / "live" / "game_m0-live.steps"
            if text.exists():
                self.assertEqual([l for l, _ in bench.parse_steps(text.read_text(encoding="utf-8"))], ["L0", "L1", "L2"])
        finally:
            os.environ.pop("R14_CAMHUB", None)
            if old is not None: os.environ["R14_CAMHUB"] = old

    def test_bounds_are_never_wider_than_the_firmware(self):
        import r14_stream_m0 as m0
        self.assertLessEqual(bench.UNATTENDED["n_max"], m0.LIMIT_DEFAULT)
        self.assertEqual(bench.UNATTENDED, {"n_max": 13888, "fast_rate": 250000, "fast_n": 2000, "fast_n_centred": 4000, "seconds_max": 20.0})
        self.assertLessEqual(bench.BAND_DEG, 0.2); self.assertGreaterEqual(bench.SETTLE_MIN_S, 1.0)
        self.assertEqual(bench.MIN_BUILD, (11, 23))
        self.assertEqual(bench.BENCH_SERIAL, os.environ.get("STEWART_BOARD_SERIAL", ""))

    def test_engine0_move_is_the_small_motor_0_move(self):
        a = bench.ENGINE0_ARGS
        self.assertEqual(a[a.index("--axis-mask") + 1], "1")
        self.assertEqual(a[a.index("--amp-deg") + 1], "5")
        self.assertIn("--manual-reference", a)


if __name__ == "__main__":
    unittest.main()
