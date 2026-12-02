"""The --cue flow of tools/r14_pose_run.py and its pulse-rate limits, on a fake serial port (rev 11 build 3).

The tool's own link class and functions run here as they are in the tool source, on the byte-buffer wire and
the stepped clock of test_r14_host_stop_contract: no serial module, no port, no thread. The board is a fake
that answers MCA:preset, COM:CUE, COM:CUE?, COM:CUEDRY, COM:RAW, COM:PARK and COM:RATEMAX? as the firmware
does. The tests that need the board's cue code on the PC (r14-cue-replay) are skipped when it is not built;
ctest passes its path in R14_CUE_REPLAY_EXE.
"""
import ast
import json
import math
import sys
import tempfile
import threading
import time as real_time
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import r14_cue  # noqa: E402
import r14_pads  # noqa: E402
from test_r14_host_stop_contract import MAIN, POSE, PREROLL_CALL, TRACK, Bench, parks, pieces  # noqa: E402

try:
    r14_cue.replay_program()
    HAVE_EXE = True
except ValueError:
    HAVE_EXE = False

NEW = ("ENGAGE_REVS", "RATEMAX_REV", "RATE_FLOOR", "rate_limits", "rate_refusal", "cue_arguments", "cue_plan",
       "cue_expected", "cue_begin", "cue_end")
CONFIG = {"rev": "11", "track_window": "10500", "pose_rate_max": "250000", "cue": "1", "cue_hz": "100"}
LIMIT = 6528                      # 9.4 deg of arm, counts


def bench(**row):
    """The contract bench with the rev 11 build 3 pieces of the tool in its scope."""
    b = Bench(**row)
    b.tool.update(r14_cue=r14_cue, np=np)
    exec(compile(ast.Module(body=pieces(POSE, *NEW), type_ignores=[]), "<tools>", "exec"), b.tool)
    b.link.engage = True
    return b


def arguments(**over):
    a = dict(m6p="lap.m6p", m6p_cue=None, m6p_start=0.0, cue="gentle", cue_gain=None, cue_limit_pct=100.0, cue_in_lp_hz=0.0,
             cue_hz=100, cue_skips=0, stream_ms=10.0, interval_ms=10, axis_mask=1, rate=20000, in_ms=3000, out_ms=3000,
             gap_ms=100, jump_mm=2.0, jump_rad=0.02, interp=True, div=2, lp_hz=0.0, lp_q=0.707, drive_tau_ms=24.0,
             no_preroll=False, rearm_park=False, rearm_resume=False, inject_stall=None, inject_stop=None)
    a.update(over)
    return types.SimpleNamespace(**a)


def sine(seconds=3.0, heave=40.0, pitch=20.0, hz=100):
    t = np.arange(int(seconds * hz) + 1) / hz
    p = np.zeros((len(t), 6))
    p[:, 2] = heave * np.sin(2 * np.pi * 0.5 * t)
    p[:, 4] = pitch * np.sin(2 * np.pi * 0.3 * t)
    return ("synthetic", 0.0, p)


def numbered(frames=200):
    """Frames whose heave carries the frame number, as the host would send them."""
    milli = np.zeros((frames, 6), dtype=int)
    milli[:, 2] = np.arange(frames) + 1000
    return milli


class Board:
    """The cue side of a rev 11 build 3 console on the bench firmware: what the host can observe of it."""

    def __init__(self, fw, built=None, hz=100, in_ms=600, park_ms=500, ratemax=(250000, 250000), bend=None, preset_ok=True):
        self.fw, self.built, self.hz, self.in_ms, self.bend = fw, built, hz, in_ms, bend
        self.preset, self.cue, self.dry, self.raw = "off", None, None, []
        self.c = dict(n=0, frames=0, primes=0, skips=0, soft=0, bound=0, bad=0, dups=0, held=0, clip=0)
        self.first = None
        for name in r14_cue.PRESETS:
            fw.reply["MCA:preset:" + name] = (lambda text, name=name: self.take_preset(name)) if preset_ok else (
                lambda text: fw.say("MCA:preset=off"))
        fw.reply.update({"COM:CUE": self.settings, "COM:CUE?": self.readback, "COM:CUEDRY": self.dry_run, "COM:RAW": self.frame,
                         "COM:REF": self.reference, "COM:ARM": self.arm})
        if ratemax:
            fw.reply["COM:RATEMAX?"] = lambda text: fw.say(
                f"RATEMAX:cur={ratemax[0]} hard={ratemax[1]} min=2000 tune_rate=20000 boot=-1 p1=-1 p2=-1 p3=-1 p4=-1 nvs=1")
        parks(fw, park_ms=park_ms)
        fw.step = self.step

    def take_preset(self, name):
        self.preset = name
        self.fw.say("MCA:preset=" + name)

    def settings(self, text):
        g, lim, lp, hz = (int(v) for v in text.split()[1:])
        self.cue = {"preset": self.preset, "gain_milli": g, "lim_mpct": lim, "in_lp_mhz": lp, "hz": hz}
        self.hz = hz

    def readback(self, text):
        c = self.cue or {"gain_milli": 1000, "lim_mpct": 100000, "in_lp_mhz": 0, "hz": self.hz}
        scale = self.built["prediction"]["scale"] if self.built else (0.0, 0, 0, 0.0)
        k = self.c
        self.fw.say(f"CUE:set={int(self.cue is not None)} run={int(self.fw.row['state'] == '7')} preset={self.preset} "
                    f"id={r14_cue.PRESETS.index(self.preset)} gain_milli={c['gain_milli']} lim_mpct={c['lim_mpct']} knee_milli=800 "
                    f"in_lp_mhz={c['in_lp_mhz']} hz={c['hz']} lin_um={int(round(scale[0] * 1000))} "
                    f"ang_urad={int(round(math.radians(scale[3]) * 1e6))} n={k['n']} frames={k['frames']} primes={k['primes']} "
                    f"skips={k['skips']} soft={k['soft']} bound={k['bound']} bad={k['bad']} peak_mpct=0,0,0,0,0,0 cue_us=0 "
                    f"dups={k['dups']} held={k['held']} clip={k['clip']}")

    def dry_run(self, text):
        part = text.split()
        if part[1] == "RESET":
            n = min(r14_cue.DRY_FRAMES, len(self.built["milli"]))
            self.dry = r14_cue.replay(self.built["milli"][:n], dict(self.cue, preset=self.preset), self.built["tune"],
                                      self.built["mask"], dry=n)["dry"]
            self.fw.say(f"CUEDRY:reset preset={self.preset} gain_milli={self.cue['gain_milli']} hz={self.cue['hz']}")
            return
        row = list(self.dry[int(part[1]) - 1])
        if self.bend and int(part[1]) == self.bend[0]:
            row[3] += self.bend[1]
        self.fw.say("CUEDRY:n={} x={} y={} z={} roll={} pitch={} yaw={} c0={} c1={} c2={} c3={} c4={} c5={} lim={} soft=0".format(*row))

    def reference(self, text):
        _, token, mask = text.split()
        self.fw.set(ref=1, token=token, mask=mask, pos=0, pad=0, target=0, goal=0, state=0)

    def arm(self, text):
        self.fw.set(state=4, reason="ARMED", eng=0, g=0, parked=0, arm_id=int(self.fw.row["arm_id"]) + 1)
        self.c = dict(self.c, n=0, frames=0, primes=0, skips=0, dups=0)

    def frame(self, text):
        fw, part = self.fw, text.split()
        token, arm, interval, n = part[1], part[2], int(part[3]), int(part[4])
        if (len(part) != 11 or token != fw.row["token"] or arm != fw.row["arm_id"] or fw.row["state"] not in ("4", "7", "8")
                or interval * self.hz != 1000):          # a frame during the park is taken, as a pose is (model.pose)
            fw.say(f"COM:REJECT kind=11 token={token} arm_id={arm}")
            return
        self.raw.append((fw.clock.now, n, [int(v) for v in part[5:]]))
        if fw.row["state"] == "4":
            self.first = fw.clock.now
            self.c["primes"] += 1
            fw.set(state=7, eng=1, g=0, reason="TRACKING")
        elif n <= self.c["n"]:
            self.c["dups"] += 1
            return
        else:
            self.c["skips"] += n - self.c["n"] - 1
        self.c["n"] = n
        self.c["frames"] += 1

    def step(self, now):
        if self.fw.row["state"] == "7":
            x = min(1.0, (now - self.first) * 1000.0 / self.in_ms)
            self.fw.set(g=int(1000 * x), eng=2 if x >= 1.0 else 1)


def armed(b, mask=1):
    """COM:REF and COM:ARM as main() sends them."""
    link = b.link
    link.token = 4242
    link.post(f"COM:REF {link.token} {mask}")
    link.wait(lambda r: r.get("ref") == "1" and int(r.get("token", "0")) == link.token and r.get("pos") == "0", what="reference")
    link.mode = "keep"
    link.post(f"COM:ARM {link.token}")
    link.arm_id = int(link.wait(lambda r: r.get("state") == "4", timeout=2.5, what="armed")["arm_id"])


def play(b, seconds, in_ms=600, out_ms=600):
    """Pre-roll, slice and park as main() runs them. -> (t0, parked status row)."""
    link, clock = b.link, b.clock
    link.preroll = True
    link.next_track = clock.now
    link.mode = "pose"
    b.tool["preroll_wait"](link, in_ms, out_ms, {})
    t0 = clock.now + 0.1
    link.t0 = t0
    link.preroll = False
    while clock.now - t0 < seconds + 0.3:
        if link.abort_reason:
            raise RuntimeError("stopped: " + link.abort_reason)
        clock.sleep(0.02)
    return t0, b.tool["park"](link, 3.0)


class RateLimits(unittest.TestCase):
    """The host tool takes the pulse-rate limits from the board."""

    def test_no_rate_figure_of_its_own_in_the_tool(self):
        self.assertNotIn("200000", POSE)
        self.assertNotIn("250000", POSE)
        read = MAIN.index("limits = rate_limits(config, link.ask)")
        self.assertLess(read, MAIN.index("link.post(tune)"), "the tune goes out before the limits were read")
        self.assertLess(read, MAIN.index('link.post(f"COM:REF '))
        self.assertIn("over_rate = rate_refusal(limits, a.rate, peak_rate)", MAIN[read:read + 300])
        self.assertIn('min(a.rate, limits["working"])', MAIN)

    def test_working_maximum_and_ceiling_come_from_the_board(self):
        b = bench()
        Board(b.fw, ratemax=(120000, 250000))
        limits = b.tool["rate_limits"](dict(CONFIG), b.link.ask)
        self.assertEqual((limits["hard"], limits["working"], limits["source"]), (250000, 120000, "COM:RATEMAX?"))
        self.assertEqual(len(b.fw.sent("COM:RATEMAX?")), 1)
        refusal = b.tool["rate_refusal"]
        self.assertIsNone(refusal(limits, 120000, 250000.0))
        self.assertIn("working maximum of 120000", refusal(limits, 120001))
        self.assertIn("250000 pulses/s ceiling", refusal(limits, 20000, 250000.5))

    def test_build_without_the_query_falls_back_to_the_ceiling(self):
        b = bench()
        Board(b.fw, ratemax=None)                         # rev 11 build 2: no reply to COM:RATEMAX?
        before = b.clock.now
        limits = b.tool["rate_limits"](dict(CONFIG, pose_rate_max="200000"), b.link.ask)
        self.assertEqual(limits, {"hard": 200000, "working": 200000, "source": "COM_CONFIG"})
        self.assertLess(b.clock.now - before, 1.2)
        self.assertIsNone(b.tool["rate_refusal"](limits, 200000, 200000.0))
        self.assertIsNotNone(b.tool["rate_refusal"](limits, 200001))

    def test_rev_10_is_not_asked(self):
        b = bench()
        Board(b.fw)
        limits = b.tool["rate_limits"](dict(CONFIG, rev="10", pose_rate_max="200000"), b.link.ask)
        self.assertEqual((limits["hard"], limits["working"]), (200000, 200000))
        self.assertEqual(b.fw.sent("COM:RATEMAX?"), [], "an older console answers COM:ERR to a command it does not know")

    def test_replies_that_do_not_fit_are_refused(self):
        for config, ratemax in ((dict(CONFIG), (120000, 200000)),           # another ceiling than COM_CONFIG
                                (dict(CONFIG), (300000, 250000)),           # working maximum above the ceiling
                                (dict(CONFIG), (1999, 250000))):            # below the floor
            b = bench()
            Board(b.fw, ratemax=ratemax)
            with self.assertRaises(RuntimeError, msg=str(ratemax)):
                b.tool["rate_limits"](config, b.link.ask)
        b = bench()
        for bad in ({}, {"pose_rate_max": "x"}, {"pose_rate_max": "0"}):
            with self.assertRaises(RuntimeError):
                b.tool["rate_limits"](dict(rev="11", **bad), b.link.ask)


class CueArguments(unittest.TestCase):
    def test_refusals(self):
        check = bench().tool["cue_arguments"]
        self.assertIsNone(check(arguments()))
        self.assertIsNone(check(arguments(cue_hz=125, interval_ms=8, stream_ms=8.0, cue_gain=2.0, cue_in_lp_hz=50.0)))
        for over, word in ((dict(m6p=None), "--m6p FILE"), (dict(m6p_cue="gentle"), "not both"),
                           (dict(no_preroll=True), "--no-preroll"), (dict(rearm_resume=True), "re-arm"),
                           (dict(inject_stop=("stop", 1.0)), "injected"), (dict(cue_hz=60), "--cue-hz"),
                           (dict(interval_ms=20), "1000 / hz"), (dict(stream_ms=20.0), "1000 / hz"),
                           (dict(cue_gain=0.0), "--cue-gain"), (dict(cue_gain=2.01), "--cue-gain"),
                           (dict(cue_limit_pct=9.0), "--cue-limit-pct"), (dict(cue_in_lp_hz=41.0), "--cue-in-lp-hz"),
                           (dict(cue_skips=-1), "--cue-skips")):
            self.assertIn(word, check(arguments(**over)) or "", str(over))

    def test_main_takes_the_frame_period_from_the_cue_rate(self):
        self.assertIn("a.interval_ms = 1000 // a.cue_hz if a.cue and a.cue_hz > 0 else 20", MAIN)
        self.assertIn("a.stream_ms = 1000.0 / a.cue_hz if a.cue and a.cue_hz > 0 else 10.0", MAIN)
        self.assertLess(MAIN.index("ap.error(cue_arguments(a))"), MAIN.index("comports()"), "refused before the port is opened")


class RawOnTheWire(unittest.TestCase):
    """PoseLink with a cue stream: COM:RAW token arm_id 10 n s0..s5 every 10 ms, COM:PARK, then COM:CUE?."""

    def start(self, frames=200, **board):
        b = bench()
        fw_board = Board(b.fw, **board)
        b.link.stream_s, b.link.interval_ms = 0.010, 10
        b.link.cue_stream = r14_cue.RawStream(numbered(frames), 100)
        armed(b)
        return b, fw_board

    def test_clean_run(self):
        b, board = self.start()
        t0, done = play(b, 1.99)
        record, dirty = b.tool["cue_end"](b.link, {"cue_before": "CUE:set=1"}, 0)
        raw = b.fw.sent("COM:RAW")
        self.assertEqual(b.fw.sent("COM:POSE"), [], "a cued run sends no pose of its own")
        self.assertTrue(all(text.split()[1:4] == ["4242", str(b.link.arm_id), "10"] and len(text.split()) == 11 for _, text in raw))
        n = [int(text.split()[4]) for _, text in raw]
        self.assertEqual(n, list(range(1, len(n) + 1)), "the index is the sample clock: one per frame, from 1")
        gaps = np.diff([t for t, _ in raw])
        self.assertLess(abs(gaps - 0.010).max(), 0.0011, "one frame every 10 ms")
        frame = [int(text.split()[7]) - 1000 for _, text in raw]
        pre = [k for (t, _), k in zip(raw, frame) if t < t0 - 0.005]
        self.assertGreaterEqual(len(pre), 60)              # the firmware ramp-in of this board: 600 ms
        self.assertEqual(set(pre), {0}, "frame 0 of the file while the firmware ramps in")
        sliced = [k for (t, _), k in zip(raw, frame) if t >= t0 - 0.005]
        self.assertEqual(sliced[:200], list(range(200)), "then the frame that is due, none twice, none left out")
        self.assertEqual(set(sliced[200:]), {199}, "then the last frame is held")
        self.assertGreaterEqual(len(sliced[200:]), 25)
        park = b.fw.sent("COM:PARK")
        self.assertEqual([text for _, text in park], [f"COM:PARK 4242 {b.link.arm_id}"])
        self.assertGreater(park[0][0], raw[-1][0] - 0.011, "the stream holds the last frame up to the park")
        self.assertEqual((done["state"], done["reason"], done["ref"]), ("0", "PARKED_REFERENCE_KEPT", "1"))
        self.assertEqual(b.fw.sent("COM:STOP"), [])
        self.assertEqual(dirty, {})
        self.assertEqual((board.c["primes"], board.c["dups"], board.c["held"], board.c["clip"], board.c["skips"]), (1, 0, 0, 0, 0))
        self.assertEqual((record["raw_sent"], record["raw_skipped_by_host"], record["raw_last_n"]), (len(raw), 0, len(raw)))
        self.assertEqual(board.c["frames"], len(raw))
        self.assertIn("primes=1", record["cue_after"])
        self.assertEqual(b.link.prerolled, len(pre))
        print(f"SCENARIO cue clean: {len(raw)} COM:RAW ({len(pre)} pre-roll, 200 slice, {len(sliced) - 200} held), "
              f"period {gaps.min() * 1000:.2f}..{gaps.max() * 1000:.2f} ms, primes=1 dups=0 held=0 clip=0")

    def test_wrong_interval_is_rejected_and_stops_the_run(self):
        b, board = self.start()
        b.link.interval_ms = 20                             # the tool default before --cue: not 1000 / hz
        with self.assertRaises(RuntimeError) as stopped:
            play(b, 1.0)
        self.assertIn("RAW_REJECTED_BY_FIRMWARE", str(stopped.exception))
        self.assertEqual(b.link.rejects, 1)
        self.assertEqual(len(b.fw.sent("COM:RAW")), 1)
        self.assertEqual(len(b.fw.sent("COM:STOP")), 1)
        self.assertEqual(b.fw.sent("COM:PARK"), [])
        self.assertEqual(board.c["primes"], 0)

    def test_host_stall_shows_as_skips_and_marks_the_run(self):
        b, board = self.start()
        b.link.stall = (120, 0.8)                           # the host stands still for 120 ms inside the slice
        t0, done = play(b, 1.99)
        frames = [(n, f[2] - 1000) for t, n, f in board.raw if t >= t0 - 0.005]
        late = next(i for i in range(1, len(frames)) if frames[i][0] - frames[i - 1][0] > 1)
        self.assertEqual(frames[late][1] - frames[late - 1][1], frames[late][0] - frames[late - 1][0],
                         "after a stall the frame due now goes out, so the playback does not slip behind the file")
        record, dirty = b.tool["cue_end"](b.link, {"cue_before": ""}, 0)
        self.assertEqual(set(dirty), {"skips"})
        self.assertEqual(dirty["skips"], record["raw_skipped_by_host"])
        self.assertGreaterEqual(dirty["skips"], 11)
        self.assertEqual(b.tool["cue_end"](b.link, {"cue_before": ""}, dirty["skips"])[1], {}, "--cue-skips tolerates them")
        self.assertEqual(done["state"], "0")

    def test_not_clean_when_the_firmware_counts_say_so(self):
        for key, value in (("dups", 1), ("held", 2), ("clip", 1), ("primes", 2), ("soft", 3), ("bound", 1), ("bad", 1)):
            b, board = self.start(frames=50)
            play(b, 0.49)
            board.c[key] = value
            self.assertEqual(b.tool["cue_end"](b.link, {"cue_before": ""}, 0)[1], {key: value})

    def test_expected_arm_track_starts_settled_on_frame_0(self):
        built = {"t": np.arange(5) / 100.0, "counts": np.array([[100, 0], [100, 0], [200, 0], [200, 0], [200, 0]])}
        t, c, arm = bench().tool["cue_expected"](built, 24.0)
        self.assertEqual((len(t), list(c), arm[0], arm[1]), (5, [100, 100, 200, 200, 200], 100.0, 100.0))
        self.assertTrue(100 < arm[2] < arm[3] < arm[4] < 200)


class MainOrder(unittest.TestCase):
    """main() runs the cue steps in the order of the flow; nothing that moves comes before the gate."""

    def test_order(self):
        at = [MAIN.index(text) for text in (
            "r14_cue.config_ok(config)", "built = cue_plan(a, config, limits, amp_pulses, window, duration)", "link.post(tune)",
            'result["cue"]["setup"] = cue_begin(link, built)', 'link.post("R14:FIELD=1")', 'link.post(f"COM:REF ', PREROLL_CALL,
            "link.t0 = t0", "done = park(link, ", 'cue_end(link, result["cue"]["setup"], a.cue_skips)')]
        self.assertEqual(at, sorted(at))
        self.assertEqual(MAIN.count('link.post(f"COM:REF '), 1)
        self.assertIn('if a.cue and result["cue"]["dirty"] and result["status"] == "PASS_MOTION_COMPLETE":', MAIN)
        self.assertIn('result["pad_error_peak"] = fields(link.ask("COM:PERR?", "PERR:"))', MAIN.split("finally:", 1)[1])

    def test_a_cued_slice_does_not_wait_for_the_reference_before_the_park(self):
        wait = MAIN.index('what="return to the reference"')
        self.assertIn("if a.cue:", MAIN[wait - 900:wait])
        self.assertIn("else:", MAIN[wait - 700:wait])


@unittest.skipUnless(HAVE_EXE, "r14-cue-replay is not built (" + r14_cue.REPLAY_BUILD + ")")
class WholeFlow(unittest.TestCase):
    """Gate, MCA:preset, COM:CUE, COM:CUE?, COM:CUEDRY, REF / ARM, COM:RAW, COM:PARK, COM:CUE? with the board's cue code."""

    def plan(self, b, a=None, limits=None, config=None, source=None):
        return b.tool["cue_plan"](a or arguments(), config or dict(CONFIG), limits or {"hard": 250000, "working": 250000},
                                  LIMIT, 7000, 3.0, source=source or sine(), say=lambda *_: None)

    def test_whole_flow_clean(self):
        b = bench()
        a = arguments(in_ms=600, out_ms=600)
        Board(b.fw, ratemax=(250000, 250000))
        limits = b.tool["rate_limits"](dict(CONFIG), b.link.ask)
        built = self.plan(b, a, limits)
        board = Board(b.fw, built=built, in_ms=a.in_ms)
        self.assertEqual(len(built["counts"]), len(built["milli"]))
        self.assertEqual(b.fw.sent("MCA:preset:gentle", "COM:CUE", "COM:REF", "COM:RAW"), [], "the gate sends nothing")
        setup = b.tool["cue_begin"](b.link, built)
        self.assertEqual((setup["dry_frames"], b.fw.sent("COM:REF", "COM:ARM", "COM:RAW")), (300, []))
        words = [text.split()[0] for _, text in b.fw.got if not text.startswith(("COM:STATUS", "COM:RATEMAX?"))]
        self.assertEqual(words[:2], ["MCA:preset:gentle", "COM:CUE"])
        self.assertEqual([text for _, text in b.fw.sent("COM:CUE")],
                         [f"COM:CUE {built['cue']['gain_milli']} 100000 0 100"])
        self.assertEqual(words[2:4], ["COM:CUE?", "COM:CUEDRY"])
        self.assertEqual(len(b.fw.sent("COM:CUEDRY")), 301)
        self.assertLessEqual(setup["dry_worst_counts"], r14_cue.DRY_TOL_COUNTS)
        b.link.stream_s, b.link.interval_ms = a.stream_ms / 1000.0, a.interval_ms
        armed(b)
        t0, done = play(b, 3.0, a.in_ms, a.out_ms)
        record, dirty = b.tool["cue_end"](b.link, setup, a.cue_skips)
        self.assertEqual(dirty, {})
        self.assertEqual((board.c["primes"], board.c["dups"], board.c["held"], board.c["clip"]), (1, 0, 0, 0))
        sent = [f for t, n, f in board.raw if t >= t0 - 0.005][:len(built["milli"])]
        self.assertEqual(sent, [[int(v) for v in row] for row in built["milli"]], "the slice went out frame by frame as built")
        self.assertEqual(done["reason"], "PARKED_REFERENCE_KEPT")
        t, c, arm = b.tool["cue_expected"](built, a.drive_tau_ms)
        self.assertEqual((len(t), len(c), len(arm)), (len(built["milli"]),) * 3)
        print(f"SCENARIO cue whole flow: gain {built['cue']['gain_milli'] / 1000:g}, {setup['dry_frames']} dry frames "
              f"(worst {setup['dry_worst_pose']} um/urad, {setup['dry_worst_counts']} counts), {record['raw_sent']} COM:RAW, "
              f"primes=1 dups=0 held=0 clip=0")

    def test_gate_refuses_before_anything_is_sent(self):
        b = bench()
        Board(b.fw)
        with self.assertRaises(r14_cue.Blocked):
            self.plan(b, config=dict(CONFIG, rev="10"))
        with self.assertRaises(r14_cue.Blocked):
            self.plan(b, config=dict(CONFIG, cue="0"))
        with self.assertRaises(r14_cue.Blocked) as blocked:
            self.plan(b, arguments(cue_gain=0.2), {"hard": 250000, "working": 2000})
        self.assertTrue(any(why.startswith("rate:") and "limit 2000" in why for why in blocked.exception.reasons),
                        "the working maximum read from the board is the rate limit of the pre-check")
        self.plan(b, arguments(cue_gain=0.2))               # the same slice fits the default limits
        self.assertEqual([text for _, text in b.fw.got if not text.startswith("COM:STATUS")], [])

    def test_board_that_is_not_the_replay_blocks_before_the_reference(self):
        for board_args, word in ((dict(bend=(40, 9)), "COM:CUEDRY frame 40"), (dict(preset_ok=False), "preset not taken")):
            b = bench()
            built = self.plan(b)
            Board(b.fw, built=built, **board_args)
            with self.assertRaises(r14_cue.Blocked) as blocked:
                b.tool["cue_begin"](b.link, built)
            self.assertIn(word, str(blocked.exception))
            self.assertIsNone(b.link.cue_stream, "no stream is set up on a board that is not as predicted")
            self.assertEqual(b.fw.sent("COM:REF", "COM:ARM", "COM:RAW"), [])


class Camera:
    """Stands where r14_track_run.Camera stands in main(): a steady arm, and a record of the supervision set."""
    every, band, extra, preset = 2, None, (), {}

    def __init__(self, out, index, on_abort, ppd):
        self.ppd = ppd                 # the run's pulses per degree, as main() hands it to the guard
        self.started = threading.Event()
        self.started.set()
        self.error, self.on_abort = None, on_abort
        self.sup, self.blob_sup, self.baseline = None, {}, None
        self.latest, self.blobs, self.extremes, self.templates = None, {}, {}, {}
        self.rt = self.rt_skipped = 0
        self.closed = False

    def median(self, seconds):
        return 10.0, 0.01, 1.0

    def close(self):
        self.closed = True


@unittest.skipUnless(HAVE_EXE, "r14-cue-replay is not built (" + r14_cue.REPLAY_BUILD + ")")
class MainRuns(unittest.TestCase):
    """main() of the tool itself, with --cue, from the argument parser to result.json, on the fake wire.

    Every top-level function, class and constant of r14_pose_run.py runs as it is in the source. Replaced: the
    serial port (the bench wire), the clock, the camera (the class above), the list of ports, ctypes (no process
    priority, no timer period), the telemetry file (cue_plan gets a synthetic source) and the two analysis
    functions that plot the run (analyse, analyse_arms)."""

    def run_main(self, *extra, replies=None):
        b = bench()
        tool, fw, clock = b.tool, b.fw, b.clock
        nodes = [node for node in ast.parse(POSE).body if isinstance(node, (ast.FunctionDef, ast.ClassDef, ast.Assign))]
        nodes = pieces(TRACK, "USB_SERIAL", "sine_profile", "fit_sine") + nodes   # PULSES_PER_DEG: the pose tool's own None
        import argparse, csv, hashlib, secrets  # noqa: E401
        cams, at_park, analysed = [], [], []

        def camera(out, index, on_abort, ppd):
            cams.append(Camera(out, index, on_abort, ppd))
            return cams[-1]
        tool.update(argparse=argparse, csv=csv, hashlib=hashlib, json=json, secrets=secrets, Path=Path, Camera=Camera,
                    r14_m6p=types.SimpleNamespace(CUE_PRESETS=("off",), CUE_LABEL=""), r14_armcam=None, r14_pads=r14_pads,
                    comports=lambda: [types.SimpleNamespace(vid=0x303a, pid=0x1001, serial_number=tool["USB_SERIAL"], device=None)],
                    time=types.SimpleNamespace(perf_counter=clock.perf_counter, sleep=clock.sleep, strftime=real_time.strftime,
                                               gmtime=real_time.gmtime))
        exec(compile(ast.Module(body=nodes, type_ignores=[]), "<tools>", "exec"), tool)
        tool["Camera"] = camera
        camera.every = 2
        tool["analyse"] = lambda *args, **kw: analysed.append(len(args)) or {"stub": True}
        base_init = tool["Link"].__init__

        def init(link, port, out):
            base_init(link, None, None)                # no port: the bench wire
            clock.link, b.link = link, link
        tool["Link"].__init__ = init
        tool["Link"].close = lambda link: None
        clock.link = None
        # The console beside the cue stage.
        tune = {}

        def take_tune(text):
            v = text.split()[1:]
            tune.update(rate=v[0], window=v[1], lp_mhz=v[2], interp=v[4], div=v[5], lead_us=v[8], lead_tau_us=v[9],
                        in_ms=v[10], out_ms=v[11], gap_ms=v[12], jump_um=v[13], jump_urad=v[14])
        six = ",".join(["0"] * 6)
        fw.reply.update({
            "FINGERPRINT?": lambda text: fw.say("FINGERPRINT:" + tool["USB_SERIAL"].replace(":", "").upper() + ",bench"),
            "VERSION?": lambda text: fw.say("VERSION:bench"),
            "FIXTURE?": lambda text: (fw.say("FIXTURE:hall_mask=0 motion_locked=1 estop_present=1"),
                                      fw.say("COM_CONFIG:" + " ".join(f"{k}={v}" for k, v in CONFIG.items()))),
            "R14:STATUS": lambda text: fw.say("R14:iox=1 alarms=0x00 pulse_enable=0 field_good_local=1 field_fault=0"),
            "COM:IK?": lambda text: fw.say("IK:" + " ".join(f"c{i}={int(round(int(text.split()[3]) * 0.2))}" for i in range(6))
                                           + " lim=0 us=30"),
            "COM:ENG?": lambda text: fw.say("ENG:dir_invert=42 dneg=0 dpos=0 dbig=0 mpos=0 booked=0 resync=0 band_skip=0 "
                                            "period=640 skip_max=0 max=100 gap_min=500 cyc=1000 isr=10"),
            "COM:ENGF?": lambda text: fw.say("ENGF:locked=1"),
            "COM:TUNE": take_tune,
            "COM:TUNE?": lambda text: fw.say("TUNE:" + " ".join(f"{k}={v}" for k, v in tune.items())),
            "COM:CAP": lambda text: fw.say("CAP:armed"),
            "COM:CAP?": lambda text: fw.say("CAP:i=0 n=0 t0=0 d=1"),
            "COM:POSE?": lambda text: fw.say("POSE:gaps=0 jumps=0 rejoins=0 clamp=0 lim=0 sat=0"),
            "COM:AXES?": lambda text: fw.say(f"AXES:phase={fw.row['state']} ref=1 away=0 exact=1 pos={six} tgt={six} stop={six} unc={six}"),
            "COM:PERR?": lambda text: fw.say("PERR:peak=3 at_us=1 diff=-3 diff_at_us=1 n=1200 tol=64 arm_id=6 bad=0"),
        })
        fw.reply.update({word: (lambda text, line=line: fw.say(line(text) if callable(line) else line))
                         for word, line in (replies or {}).items()})
        Board(fw)                                      # COM:RATEMAX? before the gate
        plan, boards = tool["cue_plan"], []

        def cue_plan(a, config, limits, amp_pulses, window, duration):
            built = plan(a, config, limits, amp_pulses, window, duration, source=sine(), say=lambda *_: None)
            boards.append((Board(fw, built=built, in_ms=a.in_ms, park_ms=a.out_ms), built))
            park = fw.reply["COM:PARK"]
            fw.reply["COM:PARK"] = lambda text: (at_park.append((cams[-1].sup, dict(cams[-1].blob_sup))), park(text))
            return built
        tool["cue_plan"] = cue_plan
        out = Path(tempfile.mkdtemp(prefix="r14-cue-main-")) / "run"
        argv = ["r14_pose_run.py", "--out", str(out), "--manual-reference", "--amp-deg", "9.4", "--m6p", "lap.m6p", "--cue", "gentle",
                "--m6p-duration", "3", "--interp", "--in-ms", "600", "--out-ms", "600", *extra]
        try:
            import cv2  # noqa: F401 - main() imports it at its end; not under the ctypes stand-in below
        except ImportError:
            pass
        with mock.patch.object(sys, "argv", argv), mock.patch.dict(sys.modules, {"ctypes": mock.MagicMock()}):
            code = tool["main"]()
        result = json.loads((out / "result.json").read_text())
        board, built = boards[-1] if boards else (None, None)
        return types.SimpleNamespace(b=b, code=code, result=result, board=board, built=built, cam=cams[-1] if cams else None,
                                     at_park=at_park, analysed=analysed, out=out)

    PADS = ("PADS:set=1 axes=15 sample_us=123456 tol=64 pos=0,0,0,0,0,0 pin=0,0,0,0,0,0 diff=0,0,0,0,0,0 "
            "perr=0,0,0,0,0,0 peak=3,5,2,1,0,0")
    PADREC = ("PADREC:axis={axis} pos=200 pin=266 diff=66 perr=66 at_us=5550000 state=7 arm_id=3 reason={reason} set=1 eng=0 g=0 "
              "b=0 late_max=12 late_min=1 skip_max=0 late_ticks=2 resync=0 band_skip=0 write_unsure=0 isr_max=900")

    def test_build_13_pin_counts_at_the_end_of_the_run(self):
        r = self.run_main("--pads-set", "1", replies={
            "COM:BUILD?": "BUILD:rev=11 build=13", "COM:PADS?": self.PADS, "COM:PADREC?": self.PADREC.format(axis=-1, reason="NONE"),
            "COM:PADSEL": lambda text: "PADSEL:set=" + text.split()[1] + " axes=15"})
        result, texts = r.result, [text for _, text in r.b.fw.got]
        self.assertNotIn("final_error", result, result.get("final_error"))
        self.assertEqual((r.code, result["status"]), (0, "PASS_MOTION_COMPLETE"))
        self.assertEqual(result["pads_selected"], {"set": 1, "axes": [0, 1, 2, 3]})
        pads = result["pads"]
        self.assertEqual((pads["build"], pads["set"], pads["axes"], pads["record"]), ([11, 13], 1, [0, 1, 2, 3], None))
        self.assertEqual((pads["pin"], pads["diff"], pads["peak"]),
                         ([0, 0, 0, 0, None, None], [0, 0, 0, 0, None, None], [3, 5, 2, 1, None, None]))
        self.assertNotIn("pad_mismatch_stop", result)
        # The selection between the reference and the arm; the counts after the axis-0 peak, at the end.
        first = lambda word: next(i for i, text in enumerate(texts) if text.split()[0] == word)  # noqa: E731
        order = [first("COM:REF"), first("COM:PADSEL"), first("COM:ARM"), first("R14:FIELD=0"), first("COM:PERR?"), first("COM:PADS?"),
                 first("COM:PADREC?")]
        self.assertEqual(order, sorted(order))
        self.assertEqual(texts[first("COM:PADSEL")], "COM:PADSEL 1")

    def test_build_13_mismatch_stop_record_reaches_the_result(self):
        r = self.run_main(replies={"COM:BUILD?": "BUILD:rev=11 build=13", "COM:PADS?": self.PADS,
                                   "COM:PADREC?": self.PADREC.format(axis=2, reason="TRACK_PAD_MISMATCH_AXIS2")})
        result = r.result
        self.assertNotIn("final_error", result, result.get("final_error"))
        self.assertFalse([text for _, text in r.b.fw.got if text.split()[0] == "COM:PADSEL"], "no --pads-set: no selection sent")
        stop = result["pad_mismatch_stop"]
        self.assertEqual((stop["axis"], stop["pos"], stop["pin"], stop["diff"], stop["reason"], stop["state"], stop["late_max"]),
                         (2, 200, 266, 66, "TRACK_PAD_MISMATCH_AXIS2", 7, 12))
        self.assertEqual(result["pads"]["record"], stop)

    def test_pads_set_on_an_older_board_ends_before_the_arm(self):
        r = self.run_main("--pads-set", "2")
        texts = [text for _, text in r.b.fw.got]
        self.assertIn("--pads-set needs rev 11 build 13", str(r.result.get("error")))
        self.assertFalse([text for text in texts if text.split()[0] in ("COM:PADSEL", "COM:ARM", "COM:RAW")])

    def test_cued_run_from_the_arguments_to_the_result_file(self):
        r = self.run_main()
        fw, result = r.b.fw, r.result
        self.assertIsNotNone(r.board, f"main() ended before the cue gate: {result.get('error')} / {result.get('final_error')}")
        self.assertNotIn("error", result, result.get("error"))
        self.assertNotIn("final_error", result, result.get("final_error"))
        self.assertEqual((r.code, result["status"]), (0, "PASS_MOTION_COMPLETE"))
        self.assertTrue(result["cue"]["clean"])
        self.assertEqual(result["cue"]["dirty"], {})
        self.assertEqual(result["rate_limits"]["source"], "COM:RATEMAX?")
        self.assertEqual(result["pad_error_peak"]["peak"], "3")
        self.assertEqual(result["pad_error_peak"]["bad"], "0")
        self.assertEqual(result["parked"]["reason"], "PARKED_REFERENCE_KEPT")
        self.assertTrue(result["engagement"]["clean"])
        # The wire, in the order of the flow.
        texts = [text for _, text in fw.got]
        first = lambda word: next(i for i, text in enumerate(texts) if text.split()[0] == word)  # noqa: E731
        last = lambda word: max(i for i, text in enumerate(texts) if text.split()[0] == word)  # noqa: E731
        order = [first("COM:RATEMAX?"), first("COM:TUNE"), first("MCA:preset:gentle"), first("COM:CUE"), first("COM:CUE?"),
                 first("COM:CUEDRY"), last("COM:CUEDRY"), first("R14:FIELD=1"), first("COM:REF"), first("COM:ARM"), first("COM:RAW"),
                 first("COM:PARK"), last("COM:RAW"), last("COM:CUE?"), first("R14:FIELD=0"), first("COM:PERR?")]
        self.assertEqual(order, sorted(order), "main() left the order of the cued flow")
        # A board older than rev 11 build 13 (this one answers no COM:BUILD?): no pin counter line is sent.
        self.assertNotIn("pads", result)
        self.assertFalse([text for text in texts if text.split()[0] in ("COM:PADSEL", "COM:PADS?", "COM:PADREC?")])
        self.assertEqual((len(fw.sent("COM:REF")), len(fw.sent("COM:ARM")), len(fw.sent("COM:PARK"))), (1, 1, 1))
        self.assertEqual(fw.sent("COM:STOP", "COM:POSE", "COM:DISARM"), [], "a clean cued run sends none of these")
        # The slice went out frame by frame as the gate built it, each frame once.
        stream = r.b.link.cue_stream
        sent = [f for t, n, f in r.board.raw if n >= stream.n0][:len(r.built["milli"])]
        self.assertEqual(sent, [[int(v) for v in row] for row in r.built["milli"]])
        self.assertEqual([n for t, n, f in r.board.raw], list(range(1, len(r.board.raw) + 1)))
        self.assertEqual((r.board.c["primes"], r.board.c["dups"], r.board.c["skips"]), (1, 0, 0))
        self.assertLessEqual(abs(result["cue"]["raw_slice_offset_ms"]), 5.0 + 1e-6)
        # The camera judges the travel limits while COM:PARK moves the arms home, and nothing after the park.
        self.assertEqual(len(r.at_park), 1)
        sup = r.at_park[0][0]
        self.assertIsNotNone(sup, "no camera supervision while the park of a cued slice moves the arms")
        self.assertEqual((sup["limit"], sup["tol"]), (9.4 + 2.0, 2 * (9.4 + 2.0)))
        self.assertIsNone(r.cam.sup)
        self.assertTrue(r.cam.closed)
        self.assertEqual(len(r.analysed), 1, "the run reached its analysis")
        self.assertTrue((r.out / "track.npz").is_file())
        print(f"SCENARIO cue main(): exit {r.code}, {result['status']}, {len(r.board.raw)} COM:RAW, {len(fw.got)} commands, "
              f"slice offset {result['cue']['raw_slice_offset_ms']:+.2f} ms")

    def test_working_maximum_under_the_tune_rate_ends_before_anything_moves(self):
        # The board states a working maximum of 10000: main() refuses the tune rate of 20000 before the tune goes out.
        original = Board.__init__

        def low(board, fw, *args, **kw):
            kw.setdefault("ratemax", (10000, 250000))
            original(board, fw, *args, **kw)
        with mock.patch.object(Board, "__init__", low):
            r = self.run_main()
        fw, result = r.b.fw, r.result
        self.assertIsNone(r.board, "the cue gate was reached")
        self.assertNotEqual(r.code, 0)
        self.assertEqual(result["status"], "BLOCKED")
        self.assertIn("working maximum of 10000", result["error"])
        self.assertEqual(result["rate_limits"]["working"], 10000)
        self.assertEqual(fw.sent("COM:TUNE", "COM:CUE", "COM:RAW", "COM:REF", "COM:ARM", "R14:FIELD=1", "COM:RATEMAX"), [],
                         "nothing is set and nothing moves on a board whose working maximum is under the tune rate")

if __name__ == "__main__":
    unittest.main()
