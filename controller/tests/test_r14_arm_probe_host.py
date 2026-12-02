"""r14_arm_probe.py (P0 arming-only probe, build 26c) against a simulated board on a virtual clock. No port."""
import re
import sys
import types
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import r14_arm_probe as ap  # noqa: E402


class Clock:
    def __init__(self): self.t = 100.0
    def __call__(self): return self.t
    def sleep(self, s): self.t += max(s, 0.0002)


class SimBoard:
    """Answers the probe's lines like the commissioning firmware does, with a console delay. stall_ms: the console
    stops answering for that long from the moment the model reaches ARMED (26b), then answers its backlog in one burst
    and R14IO disarms HOST_LOST once 250 ms passed without a KEEP."""

    def __init__(self, clock, arm_ms=320.0, stall_ms=0.0, field=True, ref_ok=True, build="BUILD:rev=11 build=26 commit=31c7a3d"):
        self.c, self.arm_ms, self.stall_ms, self.field, self.ref_ok, self.build = clock, arm_ms, stall_ms, field, ref_ok, build
        self.out = []; self.sent = []; self.state = "0"; self.reason = "BOOT_LOCKED"; self.ref = "0"; self.token = "0"
        self.arm_id = 0; self.t_arm = None; self.last_keep = None; self.field_on = False; self.stall_until = None
        self.backlog = []; self.reached = None; self.pin_other = "0,0,0,0,0"; self.armdiag = ("0", 1900)

    def us(self): return int(self.c() * 1e6)

    def say(self, line, delay=0.001):
        self.out.append((self.c() + delay, line))

    def tick(self):
        t = self.c()
        if self.t_arm is not None and self.state == "2" and t - self.t_arm >= self.arm_ms / 1000.0:
            self.state = "4"; self.reason = "ARMED_AXIS0_ONLY"; self.reached = t
            if self.stall_ms: self.stall_until = t + self.stall_ms / 1000.0
        if self.state == "4" and self.last_keep is not None and t - self.last_keep > 0.25:
            self.state = "0"; self.reason = "HOST_LOST_DISARMED_REFERENCE_KEPT"
            self.say("COM:HELD phase=0 reason=HOST_LOST_DISARMED_REFERENCE_KEPT", 0.0)
        if self.stall_until and t >= self.stall_until:
            self.stall_until = None
            for cmd in self.backlog: self.handle(cmd)
            self.backlog = []

    def row(self):
        return ("COM:state=%s ready=1 ref=%s token=%s arm_id=%d pos=0 target=0 pad=0 mask=1 goal=0 span=0 perr=0 raw_estop=0 "
                "reason=%s sample_us=%d time_us=%d eng=0" % (self.state, self.ref, self.token, self.arm_id, self.reason, self.us() - 3000, self.us()))

    def send(self, cmd):
        self.sent.append((self.c(), cmd)); self.tick()
        if self.stall_until: self.backlog.append(cmd); return
        self.handle(cmd)

    def handle(self, cmd):
        if cmd == "COM:BUILD?": self.say(self.build)
        elif cmd == "COM:STATUS": self.say(self.row())
        elif cmd == "R14:STATUS":
            self.say("R14:iox=1 adc=1 fresh=1 alarms=0x00 pulse_enable=%d field_good_local=%d field_fault=0 torque_q_all=1" % (
                1 if self.state == "4" else 0, 1 if self.field_on and self.field else 0))
        elif cmd == "COM:LINK?": self.say("LINK:rx=10 rxbad=0 rxovf=0 tx=10 rxdrop=0")
        elif cmd.startswith("COM:ENGMODE"): self.say("ENGMODE:ok=1 mode=1 entry=20 loop_core=0")
        elif cmd == "R14:FIELD=1": self.field_on = True
        elif cmd == "R14:FIELD=0":
            self.field_on = False
            if self.ref == "1": self.ref = "0"; self.reason = "REFERENCE_LOST_POWER"
        elif cmd.startswith("COM:REF "):
            tok = cmd.split()[1]
            if self.field and self.field_on and self.ref_ok:
                self.ref = "1"; self.token = tok; self.say("COM:ACCEPT kind=1 token=%s arm_id=0" % tok)
            else: self.say("COM:REJECT kind=1 token=%s arm_id=0" % tok)
        elif cmd.startswith("COM:PADSEL"): self.say("PADSEL:set=1 axes=14")
        elif cmd.startswith("COM:ARM "):
            if self.ref == "1":
                self.arm_id = 7; self.state = "2"; self.reason = "ARMING_ALL_SIX_TORQUE"; self.t_arm = self.c()
                self.say("COM:ACCEPT kind=2 token=%s arm_id=7" % self.token)
            else: self.say("COM:REJECT kind=2 token=%s arm_id=0" % cmd.split()[1])
        elif cmd.startswith("COM:KEEP "):
            ok = self.state in ("2", "4"); self.last_keep = self.c() if ok else self.last_keep
            self.say("COM:%s kind=3 token=%s arm_id=7" % ("ACCEPT" if ok else "REJECT", self.token), 0.002)
        elif cmd.startswith("COM:DISARM "):
            ok = self.state == "4"
            if ok: self.state = "0"; self.reason = "DISARMED_REFERENCE_KEPT"
            self.say("COM:%s kind=6 token=%s arm_id=7" % ("ACCEPT" if ok else "REJECT", self.token))
        elif cmd == "COM:STOP": self.say("COM:STOP requested; pulse inhibit asserted")
        elif cmd == "COM:STREAM?":
            # The real board: three lines, pin_other only in the STREAM:TIMING line.
            self.say("STREAM:state=0 phase=0 runs=0 pos=0 pad=0"); self.say("STREAM:RESULT seq=0 have=0 booked=0 pin=0 diff=0")
            self.say("STREAM:TIMING seq=0 renders=0 pad_axes=0 pin_other=%s heap=31924,25600" % self.pin_other)
        elif cmd == "COM:ARMDIAG RESET": self.say("ARMDIAG:reset now_us=1")
        elif cmd == "COM:ARMDIAG?": self.say("ARMSPIN:spin_n=0"); self.say("ARMDIAG:con_core=%s con_max_us=%d io_max_us=7900" % self.armdiag)
        else: self.say("COM:ERR unknown " + cmd)

    def lines(self):
        self.tick()
        if self.stall_until: return []
        t = self.c(); due = [l for when, l in self.out if when <= t]; self.out = [(w, l) for w, l in self.out if w > t]
        return due


def args(**kw):
    a = types.SimpleNamespace(spare=False, armdiag=False, hold_s=3.0)
    a.__dict__.update(kw); return a


def run(board_kw=None, **akw):
    c = Clock(); b = SimBoard(c, **(board_kw or {})); p = ap.Probe(b, clock=c, sleep=c.sleep)
    res = ap.session(p, args(**akw), 123456, say=lambda s: None)
    return res, b, p


FORBIDDEN = re.compile(r"^COM:(MOVE|TRACK|POSE|STREAM |RAW|LT|PARK|REARM|BURST)")


class ArmProbe(unittest.TestCase):
    def test_clean_arming_passes_with_the_w_pattern_and_ends_field_off(self):
        res, b, p = run()
        self.assertEqual(res["failed"], [], res["failed"])
        tm = res["timing"]
        self.assertTrue(300 <= tm["armed_ms_host"] <= 345, tm["armed_ms_host"])
        self.assertEqual(tm["keeps_answered"], tm["keeps_sent"]); self.assertGreater(tm["keeps_sent"], 60)
        self.assertLess(tm["keep_ms_max"], 5)
        cmds = [c for _, c in b.sent]
        order = [next(i for i, c in enumerate(cmds) if c.startswith(k)) for k in ("R14:FIELD=1", "COM:REF ", "COM:PADSEL", "COM:ARM ", "COM:DISARM ", "COM:STOP", "R14:FIELD=0")]
        self.assertEqual(order, sorted(order))
        self.assertEqual(sum(1 for c in cmds if c.startswith("COM:REF ")), 1)
        self.assertFalse([c for c in cmds if FORBIDDEN.match(c)])
        # The pattern: COM:STATUS about every 20 ms and COM:KEEP about every 50 ms while arming and armed.
        t_dis = next(t for t, c in b.sent if c.startswith("COM:DISARM"))
        st = [t for t, c in b.sent if c == "COM:STATUS" and b.t_arm + 0.1 < t < t_dis]
        kp = [t for t, c in b.sent if c.startswith("COM:KEEP")]
        self.assertAlmostEqual((st[-1] - st[0]) / (len(st) - 1), 0.02, delta=0.002)
        self.assertAlmostEqual((kp[-1] - kp[0]) / (len(kp) - 1), 0.05, delta=0.003)

    def test_26b_stall_is_caught_stopped_and_ended_in_order(self):
        res, b, p = run({"stall_ms": 251})
        self.assertTrue(res["failed"])
        self.assertTrue(any("HOST_LOST" in f or "DISARMED" in f for f in res["failed"]), res["failed"])
        self.assertTrue(res["timing"]["host_lost"])
        self.assertGreater(res["timing"]["host_reply_gap_max_ms"], 200)
        cmds = [c for _, c in b.sent]
        self.assertIn("COM:STOP", cmds); self.assertEqual(cmds.count("R14:FIELD=0"), 1)
        self.assertLess(cmds.index("COM:STOP"), cmds.index("R14:FIELD=0"))
        self.assertNotIn("COM:DISARM 123456 7", cmds)

    def test_pin_other_is_read_from_the_timing_line(self):
        c = Clock(); b = SimBoard(c); b.pin_other = "0,3,0,0,0"; p = ap.Probe(b, clock=c, sleep=c.sleep)
        res = ap.session(p, args(), 123456, say=lambda s: None)
        self.assertTrue(any(f.startswith("pin_other 0,3,0,0,0") for f in res["failed"]), res["failed"])
        res, _, _ = run()
        self.assertIn("pin_other=0,0,0,0,0", res["end"]["stream"])

    def test_slow_arming_fails_the_window(self):
        res, _, _ = run({"arm_ms": 600})
        self.assertTrue(any(f.startswith("ARMED") for f in res["failed"]), res["failed"])

    def test_no_field_on_the_bench_stops_before_the_reference(self):
        res, b, _ = run({"field": False})
        self.assertEqual(res["why"], "FIELD_NOT_GOOD")
        self.assertFalse([c for _, c in b.sent if c.startswith("COM:REF") or c.startswith("COM:ARM")])
        self.assertEqual([c for _, c in b.sent][-6:].count("R14:FIELD=0"), 1)

    def test_spare_records_the_refusals_and_goes_on(self):
        res, b, _ = run({"field": False}, spare=True)
        cmds = [c for _, c in b.sent]
        self.assertTrue(any(c.startswith("COM:REF ") for c in cmds) and any(c.startswith("COM:ARM ") for c in cmds))
        self.assertTrue(res["ref_reply"].startswith("COM:REJECT kind=1"))
        self.assertEqual(res["failed"][0], "FIELD_NOT_GOOD")
        self.assertFalse([c for c in cmds if FORBIDDEN.match(c)])

    def test_armdiag_reads_counters(self):
        res, b, _ = run(armdiag=True)
        self.assertEqual(res["failed"], [])
        self.assertTrue(res["end"]["armdiag"].startswith("ARMDIAG:con"))

    def test_armdiag_console_on_core_1_or_a_long_gap_fails(self):
        for ad, word in ((("1", 1900), "core 1"), (("0", 251000), "console gap")):
            c = Clock(); b = SimBoard(c); b.armdiag = ad; p = ap.Probe(b, clock=c, sleep=c.sleep)
            res = ap.session(p, args(armdiag=True), 123456, say=lambda s: None)
            self.assertTrue(any(word in f for f in res["failed"]), res["failed"])

    def test_identity_and_rest_rules(self):
        f = ap.fields
        good = f("BUILD:rev=11 build=26 commit=31c7a3d")
        self.assertIsNone(ap.identity_fault(good, 26, "31c7a3d66bec760951914c0f9dd77f40c2af7fbe"))
        self.assertIsNotNone(ap.identity_fault(f("BUILD:rev=11 build=26 commit=c3a2a98"), 26, "31c7a3d"))
        self.assertIsNotNone(ap.identity_fault(f("BUILD:rev=11 build=25 commit=366efb8"), 26, "31c7a3d"))
        self.assertIsNotNone(ap.identity_fault(f("BUILD:rev=11 build=26 commit=31c7a3d-dirty"), 26, "31c7a3d"))
        st = f("COM:state=0 ready=1 ref=0 pos=0 target=0 pad=0 raw_estop=0")
        drv = f("R14:iox=1 alarms=0x00 pulse_enable=0 field_good_local=0"); lk = f("LINK:rxdrop=0")
        self.assertIsNone(ap.rest_fault(st, drv, lk))
        self.assertIn("reference", ap.rest_fault(dict(st, ref="1"), drv, lk))
        self.assertIn("field", ap.rest_fault(st, dict(drv, field_good_local="1"), lk))
        self.assertIn("rxdrop", ap.rest_fault(st, drv, {"rxdrop": "3"}))

    def test_bench_refuses_without_the_latch_ruling_or_the_view(self):
        with self.assertRaises(SystemExit):
            ap.main(["--out", "C:/nonexistent-probe-dir-x", "--fw-build", "26", "--fw-commit", "31c7a3d", "--view", "v.json"])
        with self.assertRaises(SystemExit):
            ap.main(["--out", "C:/nonexistent-probe-dir-x", "--fw-build", "26", "--fw-commit", "31c7a3d", "--owner-accepts-six-torque-latch"])
        with self.assertRaises(SystemExit):
            ap.main(["--out", "C:/nonexistent-probe-dir-x", "--spare", "--port", "COM10", "--fw-build", "26", "--fw-commit", "31c7a3d"])


BENCH = Path(__import__("os").environ.get("STEWART_BENCH_DIR", "bench-local"))   # bench records live outside the repository
W_EVENTS = {
    # The W entry move's own events.json on the bench (outside the repo; skipped where absent).
    "b25_session2": BENCH / "game-ai-500k/live/bench-session2/e0/engine0-a/events.json",
    "b25_session1": BENCH / "game-ai-500k/live/bench-session/e0/engine0-a/events.json",
    "b26b_live26": BENCH / "game-ai-500k/live26/bench-session/e0/engine0-a/events.json",
}


class BenchRecords(unittest.TestCase):
    """The arming criteria against the real bench records: build 25 armed cleanly, 26b stalled (03:38)."""

    def load(self, key):
        import json
        if not W_EVENTS[key].exists(): self.skipTest("bench record absent: %s" % W_EVENTS[key])
        return json.loads(W_EVENTS[key].read_text(encoding="utf-8"))

    def test_build25_w_arming_passes(self):
        for key in ("b25_session2", "b25_session1"):
            tm, bad = ap.analyse_events(self.load(key))
            self.assertEqual(bad, [], (key, bad))
            self.assertTrue(320 <= tm["armed_ms_host"] <= 345, tm["armed_ms_host"])
            self.assertLess(tm["board_time_us_gap_max_ms"], 25)

    def test_build26b_w_arming_fails_on_the_stall(self):
        tm, bad = ap.analyse_events(self.load("b26b_live26"))
        self.assertTrue(tm["host_lost"])
        self.assertGreater(tm["board_time_us_gap_max_ms"], 240)
        self.assertGreater(tm["keep_ms_max"], 200)
        self.assertTrue(any(b.startswith("ARMED") for b in bad))


if __name__ == "__main__":
    unittest.main()
