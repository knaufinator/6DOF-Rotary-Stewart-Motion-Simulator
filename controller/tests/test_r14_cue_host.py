"""Host side of the cued playback (firmware rev 11), without a serial port.

tools/r14_cue.py: COM:RAW wire text and its sample clock, the COM_CONFIG gate, the limit pre-check and
the gain search on r14-cue-replay (the board's C++ on the PC), the COM:CUE? readback and COM:CUEDRY
comparison against a board made of text lines. The tests that need the replay program are skipped
when it has not been built (build-host-tests, target r14-cue-replay).
"""
import math
import re
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import r14_cue  # noqa: E402

HAVE_EXE = r14_cue.REPLAY_EXE.is_file()
LIMIT, RATE = 6528, 20000          # 9.4 deg of arm, default count-rate cap


def sine(seconds=3.0, heave=40.0, pitch=20.0, hz=100):
    t = np.arange(int(seconds * hz) + 1) / hz
    p = np.zeros((len(t), 6))
    p[:, 2] = heave * np.sin(2 * np.pi * 0.5 * t)
    p[:, 4] = pitch * np.sin(2 * np.pi * 0.3 * t)
    return ("synthetic", 0.0, p)


def quiet(*_):
    pass


class Board:
    """The text a rev 11 board answers, with the replay program as its cue engine."""

    def __init__(self, built, lin_um=None, bend=None):
        self.built, self.sent, self.cue, self.preset = built, [], None, "off"
        self.lin_um, self.bend = lin_um, bend
        self.dry = None

    def post(self, command):
        self.sent.append(command)
        if command.startswith("COM:CUE "):
            g, lim, lp, hz = (int(v) for v in command.split()[1:])
            self.cue = {"preset": self.preset, "gain_milli": g, "lim_mpct": lim, "in_lp_mhz": lp, "hz": hz}

    def ask(self, command, prefix):
        self.sent.append(command)
        if command.startswith("MCA:preset:"):
            self.preset = command[11:]
            return "MCA:preset=" + self.preset
        if command == "COM:CUE?":
            c, scale = self.cue, self.built["prediction"]["scale"]
            lin = self.lin_um if self.lin_um is not None else int(round(scale[0] * 1000))
            return (f"CUE:set=1 run=0 preset={self.preset} id={r14_cue.PRESETS.index(self.preset)} gain_milli={c['gain_milli']} "
                    f"lim_mpct={c['lim_mpct']} knee_milli=800 in_lp_mhz={c['in_lp_mhz']} hz={c['hz']} lin_um={lin} "
                    f"ang_urad={int(round(math.radians(scale[3]) * 1e6))} n=0 frames=0 primes=0 skips=0 soft=0 bound=0 bad=0 "
                    "peak_mpct=0,0,0,0,0,0 cue_us=0")
        if command == "COM:CUEDRY RESET":
            n = min(r14_cue.DRY_FRAMES, len(self.built["milli"]))
            self.dry = r14_cue.replay(self.built["milli"][:n], dict(self.cue, preset=self.preset), self.built["tune"], self.built["mask"], dry=n)["dry"]
            return f"CUEDRY:reset preset={self.preset} gain_milli={self.cue['gain_milli']} hz={self.cue['hz']}"
        if command.startswith("COM:CUEDRY "):
            n = int(command.split()[1])
            row = list(self.dry[n - 1])
            if self.bend and n == self.bend[0]:
                row[3] += self.bend[1]
            return ("CUEDRY:n={} x={} y={} z={} roll={} pitch={} yaw={} c0={} c1={} c2={} c3={} c4={} c5={} lim={} soft=0").format(*row)
        raise AssertionError("unexpected command " + command)


class Wire(unittest.TestCase):
    def test_raw_grammar(self):
        line = r14_cue.raw_line(123456, 7, 20, 41, [1500, -250, 0, 99999, -100000, 3])
        self.assertEqual(line, "COM:RAW 123456 7 20 41 1500 -250 0 99999 -100000 3")
        self.assertRegex(line, r"^COM:RAW \d+ \d+ \d+ \d+( -?\d+){6}$")

    def stream(self, frames=200):
        milli = np.zeros((frames, 6), dtype=int)
        milli[:, 2] = np.arange(frames) + 1000          # heave carries the frame number
        return r14_cue.RawStream(milli, 100)

    @staticmethod
    def parts(line):
        v = line.split()
        return int(v[4]), int(v[7]) - 1000              # index n, file frame

    def test_n_follows_the_sample_clock_and_preroll_holds_frame_0(self):
        s, t0 = self.stream(), 50.0
        lines = [s.line(t0 + 0.010 * k, 1, 2, 20) for k in range(300)]         # pre-roll: 3 s
        self.assertEqual([self.parts(x) for x in lines], [(k + 1, 0) for k in range(300)])
        self.assertEqual(s.prerolled, 300)
        s.begin(t0 + 3.0)
        lines = [s.line(t0 + 3.0 + 0.010 * k, 1, 2, 20) for k in range(200)]
        self.assertEqual([self.parts(x) for x in lines], [(301 + k, k) for k in range(200)])
        # After the slice the last frame is held (through COM:PARK), the index still counts.
        lines = [s.line(t0 + 5.0 + 0.010 * k, 1, 2, 20) for k in range(50)]
        self.assertEqual([self.parts(x) for x in lines], [(501 + k, 199) for k in range(50)])
        self.assertEqual(s.skipped, 0)

    def test_slice_start_between_two_sends_with_send_jitter(self):
        # The slice time lies half a period off the send grid (the host sets it 100 ms after the pre-roll,
        # whatever the phase of the stream then is) and the sends jitter by up to 1.5 ms. The frame is a
        # function of the index alone: each file frame once, in order. (Two rounded clocks sent a frame
        # twice and left the next one out here.)
        for offset in (0.004, 0.005, 0.0055, 0.006, 0.0099, 0.0):
            s, t0 = self.stream(), 50.0
            jitter = lambda k: 0.0 if k == 0 else 0.0015 * (1 if k % 3 == 0 else -1 if k % 3 == 1 else 0.4)  # noqa: E731
            lines = [s.line(t0 + 0.010 * k + jitter(k), 1, 2, 10) for k in range(300)]
            self.assertEqual([self.parts(x) for x in lines], [(k + 1, 0) for k in range(300)])
            s.begin(t0 + 3.2 + offset)
            lines = [s.line(t0 + 0.010 * k + jitter(k), 1, 2, 10) for k in range(300, 560)]
            got = [self.parts(x) for x in lines]
            self.assertEqual([n for n, _ in got], list(range(301, 561)), "one index per send")
            frames = [f for _, f in got]
            start = next(i for i, f in enumerate(frames) if f > 0) - 1
            self.assertEqual(frames[start:start + 200], list(range(200)), f"offset {offset}: each frame once, in order")
            self.assertEqual(set(frames[:start]), {0})
            self.assertEqual(set(frames[start + 200:]), {199})
            self.assertEqual(s.skipped, 0)
            self.assertLessEqual(abs(s.slice_at() - s.t_slice), 0.005 + 1e-9, "the slice starts within half a period of its time")
            self.assertEqual(s.prerolled, 300 + start)

    def test_same_sample_is_not_sent_twice(self):
        s = self.stream()
        self.assertIsNotNone(s.line(10.000, 1, 2, 20))
        self.assertIsNone(s.line(10.002, 1, 2, 20))      # still sample 1: an index that does not rise would re-prime the cue
        self.assertEqual(self.parts(s.line(10.011, 1, 2, 20))[0], 2)

    def test_host_stall_skips_indices_and_never_slips(self):
        s = self.stream()
        s.begin(20.0)
        for k in range(50):
            s.line(20.0 + 0.010 * k, 1, 2, 20)
        n, frame = self.parts(s.line(20.0 + 0.49 + 0.250, 1, 2, 20))            # the host stood still for 250 ms
        self.assertEqual((n, frame), (75, 74))           # the frame due now, not the next one in the file
        self.assertEqual(s.skipped, 24)
        n, frame = self.parts(s.line(20.0 + 0.75, 1, 2, 20))
        self.assertEqual((n, frame), (76, 75))

    def test_config_gate(self):
        r14_cue.config_ok({"rev": "11", "cue": "1"})
        for config in ({"rev": "10", "cue": "1"}, {"rev": "10"}, {"rev": "11", "cue": "0"}, {"rev": "11"}, {"rev": "x", "cue": "1"}):
            with self.assertRaises(r14_cue.Blocked):
                r14_cue.config_ok(config)

    def test_after_run(self):
        base = "CUE:set=1 run=0 preset=off id=0 gain_milli=30 n=3500 frames=3500 primes={} skips={} soft={} bound={} bad={}"
        self.assertEqual(r14_cue.after_run(base.format(0, 0, 0, 0, 0), base.format(1, 0, 0, 0, 0))[1], {})
        self.assertEqual(r14_cue.after_run("", base.format(2, 3, 4, 5, 6))[1], {"soft": 4, "bound": 5, "bad": 6, "primes": 2, "skips": 3})
        # Firmware build 2: frames dropped for their index, frames withheld after a prime, a run the
        # firmware ended at the arm window. Any of them marks the run dirty.
        tail = base.format(1, 0, 0, 0, 0) + " cue_us=0 peak_mpct=0,0,0,0,0,0 dups={} held={} clip={}"
        self.assertEqual(r14_cue.after_run("", tail.format(0, 0, 0))[1], {})
        self.assertEqual(r14_cue.after_run("", tail.format(2, 0, 0))[1], {"dups": 2})
        self.assertEqual(r14_cue.after_run("", tail.format(0, 11, 1))[1], {"held": 11, "clip": 1})

    def test_cue_bounds(self):
        for bad in ({"in_lp_hz": 0.2}, {"in_lp_hz": 41.0}, {"hz": 60}, {"hz": 120}, {"lim_pct": 5.0}):
            with self.assertRaises(ValueError):
                r14_cue.build_cue(None, 0, 0, 63, LIMIT, RATE, "off", gain=0.1, source=sine(), **bad)


class Check(unittest.TestCase):
    """check() on a prediction: each limit by itself blocks."""
    clean = {"soft": 0, "bound": 0, "bad": 0, "primes": 1, "skips": 0, "pose_step_mm": 0.5, "pose_step_rad": 0.001,
             "peak_counts": [900] * 6, "peak_rate": [9000] * 6, "run_at_slice": 1, "gaps": 0, "jumps": 0, "rejoins": 0,
             "clamp": 0, "sat": 0, "lim": 0, "peak_pct": [0, 0, 10, 0, 5, 0]}
    cue = {"preset": "off", "gain_milli": 100, "lim_mpct": 100000, "in_lp_mhz": 0, "hz": 100}

    def why(self, **change):
        pred = dict(self.clean, **change)
        return r14_cue.check(pred, r14_cue.figures(pred, 63, 100), self.cue, None, LIMIT, RATE)

    def test_clean(self):
        self.assertEqual(self.why(), [])

    def test_each_limit_blocks(self):
        for change, word in (({"soft": 1}, "soft limit"), ({"peak_pct": [0, 0, 81, 0, 0, 0]}, "soft limit"), ({"bound": 1}, "pose bounds"),
                             ({"bad": 1}, "not finite"), ({"jumps": 1}, "jump"), ({"pose_step_mm": 2.1}, "jump"),
                             ({"pose_step_rad": 0.021}, "jump"), ({"peak_counts": [0, 0, 0, 0, 0, LIMIT + 1]}, "arm angle"),
                             ({"clamp": 1}, "arm angle"), ({"peak_rate": [RATE + 1000] * 6}, "rate"), ({"sat": 1}, "rate"),
                             ({"lim": 1}, "IK limit"), ({"primes": 2}, "not a plain run"), ({"skips": 1}, "not a plain run"),
                             ({"gaps": 1}, "not a plain run"), ({"rejoins": 1}, "not a plain run"), ({"run_at_slice": 0}, "not a plain run")):
            why = self.why(**change)
            self.assertEqual(len(why), 1, (change, why))
            self.assertIn(word, why[0])

    def test_only_driven_arms_count(self):
        pred = dict(self.clean, peak_counts=[900, 9999, 900, 900, 900, 900])
        self.assertEqual(r14_cue.check(pred, r14_cue.figures(pred, 0b100001, 100), self.cue, None, LIMIT, RATE), [])


@unittest.skipUnless(HAVE_EXE, "r14-cue-replay not built")
class Replay(unittest.TestCase):
    def test_gain_search_converges(self):
        b = r14_cue.build_cue(None, 0, 3, 63, LIMIT, RATE, "off", source=sine(), say=quiet)
        fig = b["figures"]
        self.assertLessEqual(len(b["passes"]), 5)
        self.assertEqual(b["passes"][-1]["blocked"], [])
        self.assertTrue(b["passes"][0]["blocked"])                       # gain 1 does not fit this file
        self.assertLess(b["cue"]["gain_milli"], 1000)
        self.assertLessEqual(fig["peak_counts"], LIMIT)
        self.assertLessEqual(fig["demand_rate"], RATE)
        self.assertGreater(max(fig["peak_counts"] / LIMIT, fig["demand_rate"] / RATE), 0.8)   # and it is not timid
        self.assertEqual(len(b["pose"]), len(b["milli"]))
        self.assertEqual(b["counts"].shape, (len(b["milli"]), 6))

    def test_search_never_goes_above_the_ceiling(self):
        b = r14_cue.build_cue(None, 0, 3, 63, LIMIT, RATE, "off", source=sine(heave=1.0, pitch=0.5), say=quiet)
        self.assertEqual(b["cue"]["gain_milli"], 1000)

    def test_fixed_gain_is_checked_not_changed(self):
        with self.assertRaises(r14_cue.Blocked) as e:
            r14_cue.build_cue(None, 0, 3, 63, LIMIT, RATE, "off", gain=1.0, source=sine(), say=quiet)
        self.assertTrue(any("rate" in w for w in e.exception.reasons))
        b = r14_cue.build_cue(None, 0, 3, 63, LIMIT, RATE, "off", gain=0.2, source=sine(), say=quiet)
        self.assertEqual((b["cue"]["gain_milli"], len(b["passes"])), (200, 1))

    def blocked(self, word, **kw):
        args = dict(limit=LIMIT, rate=200000, gain=0.2, lim_pct=100.0, source=sine(), tune=None)
        args.update(kw)
        with self.assertRaises(r14_cue.Blocked) as e:
            r14_cue.build_cue(None, 0, 3, 63, args["limit"], args["rate"], "off", gain=args["gain"], lim_pct=args["lim_pct"],
                              source=args["source"], tune=args["tune"], say=quiet)
        self.assertTrue(any(word in w for w in e.exception.reasons), e.exception.reasons)

    def test_precheck_blocks_on_each_limit(self):
        self.blocked("soft limit", lim_pct=10.0, gain=0.25)                        # 10 % of output against a knee of 8 %
        self.blocked("arm angle", limit=500)
        self.blocked("rate", rate=5000)
        step = sine(heave=0.0, pitch=0.0)
        step[2][150:, 2] = 30.0                                                    # one frame steps by 30 %
        self.blocked("jump", source=step, gain=0.1, tune={"rate": 200000})
        far = sine(heave=0.0, pitch=0.0)
        far[2][:, 2] = np.linspace(0, 100, len(far[2]))                            # heave to the end of the travel
        self.blocked("arm angle", source=far, gain=1.0, tune={"rate": 200000, "window": 10500})

    def test_replay_equals_the_python_reference_with_the_preset_off(self):
        # Preset off, gain g: percent of the axis scale, x = sway, y = surge (r14_m6p.unit_poses).
        rng = np.random.default_rng(11)
        t = np.arange(120) / 100.0
        pct = np.stack([a * np.sin(2 * np.pi * f * t + ph) for a, f, ph in zip(rng.uniform(1, 6, 6), rng.uniform(0.2, 1.0, 6), rng.uniform(0, 6, 6))], axis=1)
        milli = r14_cue.to_milli(pct)
        cue = {"preset": "off", "gain_milli": 400, "lim_mpct": 100000, "in_lp_mhz": 0, "hz": 100}
        dry = np.array(r14_cue.replay(milli, cue, None, 63, dry=len(milli))["dry"])
        p = milli / 1000.0 / 100.0 * 0.4
        lin, ang = r14_m6p_range()
        want = np.stack([p[:, 1] * lin, p[:, 0] * lin, p[:, 2] * lin, p[:, 3] * ang, p[:, 4] * ang, p[:, 5] * ang], axis=1)
        self.assertEqual(list(dry[:, 0]), list(range(1, len(milli) + 1)))
        self.assertLessEqual(np.abs(dry[:, 1:7] - want).max(), 2.0)                 # um, urad
        self.assertEqual(int(dry[:, 13].max()), 0)

    def test_setup_passes_on_a_board_that_is_the_replay(self):
        b = r14_cue.build_cue(None, 0, 3, 63, LIMIT, RATE, "race_pro", source=sine(), say=quiet)
        board = Board(b)
        record = r14_cue.setup(board.ask, board.post, b, dry_frames=60)
        self.assertEqual(board.sent[0], "MCA:preset:race_pro")
        self.assertEqual(board.sent[1], f"COM:CUE {b['cue']['gain_milli']} 100000 0 100")
        self.assertEqual(board.sent[2:4], ["COM:CUE?", "COM:CUEDRY RESET"])
        self.assertEqual(board.sent[4], "COM:CUEDRY 1 " + " ".join(str(int(v)) for v in b["milli"][0]))
        self.assertEqual((record["dry_frames"], record["dry_worst_pose"], record["dry_worst_counts"]), (60, 0, 0))

    def test_cuedry_mismatch_blocks(self):
        b = r14_cue.build_cue(None, 0, 3, 63, LIMIT, RATE, "race_pro", source=sine(), say=quiet)
        board = Board(b, bend=(40, 5))                   # frame 40: z off by 5 um
        with self.assertRaises(r14_cue.Blocked) as e:
            r14_cue.setup(board.ask, board.post, b, dry_frames=60)
        self.assertIn("COM:CUEDRY frame 40", e.exception.reasons[0])
        self.assertEqual(sum(1 for c in board.sent if c.startswith("COM:CUEDRY ") and c != "COM:CUEDRY RESET"), 40)
        board = Board(b, bend=(40, 3))                   # inside the 3 um tolerance
        self.assertEqual(r14_cue.setup(board.ask, board.post, b, dry_frames=60)["dry_worst_pose"], 3)

    def test_readback_mismatch_blocks_before_any_dry_frame(self):
        b = r14_cue.build_cue(None, 0, 3, 63, LIMIT, RATE, "off", source=sine(), say=quiet)
        board = Board(b, lin_um=150000)                  # another geometry on the board
        with self.assertRaises(r14_cue.Blocked) as e:
            r14_cue.setup(board.ask, board.post, b, dry_frames=60)
        self.assertIn("lin_um", e.exception.reasons[0])
        self.assertFalse(any(c.startswith("COM:CUEDRY") for c in board.sent))


def r14_m6p_range():
    import r14_m6p
    return r14_m6p.RANGE_MM * 1000.0, math.radians(r14_m6p.RANGE_DEG) * 1e6


if __name__ == "__main__":
    unittest.main()
