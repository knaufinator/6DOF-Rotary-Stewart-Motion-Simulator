#!/usr/bin/env python3
"""Build 31 host side: r14_gear.py, the one source of pulses per degree and of the arm travel limit for the tools.
  - the limit in pulses at both gears (as R14Gear.h r14limit::counts), from the firmware's own static checks;
  - board(): BUILD? / COM:GEAR? / COM:LIMIT? read and cross-checked on fake boards of builds 26c, 30 and 31, at
    gear 1 and 2; every disagreement refuses;
  - agree(): an operator's pulses per degree against the board; require(); from_record();
  - r14_stream_m0.refusal(ceiling=): the host mirror at the board's ceiling (gear 1 / 60 = 83333);
  - the bench's swing bounds in degrees at the gear (60 = 41666 / 83333; camera 15 degrees);
  - r14_pose_run.read_capture of COM:CAP? w=32 (build 31) and of the 16-bit layout before;
  - every tool that turns counts into degrees takes them from r14_gear (no constant of its own but r14_gear's)."""
import io
import re
import sys
import tokenize
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import r14_gear  # noqa: E402
import r14_stream_m0 as m0  # noqa: E402
import r14_stream_m0_bench as bench  # noqa: E402


def fake_board(build=31, gear=2, limit_md=60000, confirmed=0, lie=None):
    """ask(command, prefix) of a board; lie: one field to get wrong."""
    def ask(cmd, prefix):
        g = gear
        counts = r14_gear.limit_counts(limit_md, g)
        if cmd == "COM:BUILD?":
            line = "BUILD:rev=11 build=%d commit=abc1234" % build
            if build >= 29: line += " mark=b"
            if build >= 30: line += " gear=%d" % (g if lie != "build_gear" else 3 - g)
            if build >= 31: line += " limit_md=%d net=0" % (limit_md if lie != "build_limit" else limit_md - 1000)
            return line
        if cmd == "COM:GEAR?":
            ppd = 694444 if g == 2 else 1388889
            if lie == "ppd": ppd += 5000
            c = counts if build >= 31 else (41000 if g == 2 else 82000)
            line = ("GEAR:gear=%d confirmed=%d arm_ok=1 why=NONE ppd_milli=%d live_max=%d ceiling=%d default=%d m0_window=%d div_default=%d div_max=%d"
                    % (g, confirmed, ppd, c if lie != "live_max" else c + 1, c, min(13888 * (3 - g), c), c, 2000 * (3 - g), 21000 * (3 - g)))
            if build >= 31: line += " limit_md=%d" % limit_md
            return line
        if cmd == "COM:LIMIT?":
            assert build >= 31
            return ("LIMIT:deg=%d.000 milli=%d min_milli=1000 max_milli=60000 default_milli=60000 stored=1 nvs=1 gear=%d counts=%d counts_g1=%d counts_g2=%d"
                    % (limit_md // 1000, limit_md, g, counts if lie != "counts" else counts - 1, r14_gear.limit_counts(limit_md, 1), r14_gear.limit_counts(limit_md, 2)))
        raise AssertionError("unexpected " + cmd)
    return ask


def constant(name, header="R14Gear.h"):
    text = (ROOT / "include" / header).read_text(encoding="utf-8")
    m = re.search(r"[,_ ]%s=(\d+)" % name, text)
    return int(m.group(1))


class Limit(unittest.TestCase):
    def test_counts_as_the_firmware(self):
        self.assertEqual(r14_gear.limit_counts(60000, 2), 41666)
        self.assertEqual(r14_gear.limit_counts(60000, 1), 83333)
        self.assertEqual(r14_gear.limit_counts(59040, 2), 41000)
        self.assertEqual(r14_gear.limit_counts(59040, 1), 82000)
        self.assertEqual(r14_gear.limit_counts(1000, 2), 694)
        self.assertEqual((r14_gear.LIMIT_MILLI_DEFAULT, r14_gear.LIMIT_MILLI_MIN, r14_gear.LIMIT_MILLI_MAX),
                         (constant("kDefaultMilli"), constant("kMinMilli"), constant("kMaxMilli")))
        self.assertEqual(r14_gear.LIMIT_MILLI_BUILD29, constant("kBuild29Milli"))
        self.assertLess(r14_gear.limit_counts(60000, 1), constant("kStaticMax"))

    def test_ppd(self):
        self.assertAlmostEqual(r14_gear.pulses_per_deg(2), 694.4445)
        self.assertAlmostEqual(r14_gear.pulses_per_deg(1), 1388.8889, places=3)
        self.assertEqual(r14_gear.gear_of_ppd(694.44), 2)
        self.assertEqual(r14_gear.gear_of_ppd(1388.889), 1)
        self.assertIsNone(r14_gear.gear_of_ppd(1000))
        with self.assertRaises(ValueError): r14_gear.check_ppd(80)


class Board(unittest.TestCase):
    def test_build31_both_gears(self):
        for g in (1, 2):
            for md in (60000, 45000, 59040):
                info = r14_gear.board(fake_board(31, g, md))
                self.assertEqual((info["build"], info["gear"], info["limit_md"]), (31, g, md))
                self.assertEqual(info["limit_counts"], r14_gear.limit_counts(md, g))
                self.assertEqual(info["ceiling"], info["limit_counts"])
                self.assertAlmostEqual(info["ppd"], r14_gear.pulses_per_deg(g))
                self.assertEqual(info["net"], 0)
                self.assertAlmostEqual(r14_gear.from_board(fake_board(31, g, md)), r14_gear.pulses_per_deg(g))

    def test_build30_and_26c(self):
        info = r14_gear.board(fake_board(30, 1))
        self.assertEqual((info["gear"], info["limit_md"], info["live_max"]), (1, 59040, 82000))
        info = r14_gear.board(fake_board(26, 2))
        self.assertEqual((info["gear"], info["limit_counts"], info["build"]), (2, 41000, 26))

    def test_every_disagreement_refuses(self):
        for lie in ("build_gear", "ppd", "build_limit", "counts", "live_max"):
            with self.assertRaises(RuntimeError, msg=lie): r14_gear.board(fake_board(31, 1, 60000, lie=lie))

    def test_agree_and_require(self):
        self.assertAlmostEqual(r14_gear.agree(fake_board(31, 1), 1388.889), r14_gear.pulses_per_deg(1))
        with self.assertRaises(RuntimeError): r14_gear.agree(fake_board(31, 1), 694.44)
        with self.assertRaises(RuntimeError): r14_gear.agree(fake_board(30, 2), 1388.889)
        self.assertAlmostEqual(r14_gear.agree(fake_board(26, 2), 1388.889), r14_gear.pulses_per_deg(1))   # 26c: the operator's word
        self.assertAlmostEqual(r14_gear.require(fake_board(31, 2), 2), 694.4445)
        with self.assertRaises(RuntimeError): r14_gear.require(fake_board(31, 1), 2)

    def test_from_record(self):
        self.assertAlmostEqual(r14_gear.from_record({"pulses_per_deg": 1388.889}), 1388.889)
        self.assertAlmostEqual(r14_gear.from_record({"gear": 1}), r14_gear.pulses_per_deg(1))
        self.assertAlmostEqual(r14_gear.from_record({"build": {"rev": "11", "build": "31", "gear": "1"}}), r14_gear.pulses_per_deg(1))
        self.assertAlmostEqual(r14_gear.from_record({"build": "BUILD:rev=11 build=26 commit=x"}), r14_gear.pulses_per_deg(2))
        with self.assertRaises(RuntimeError): r14_gear.from_record({})
        self.assertAlmostEqual(r14_gear.from_record({}, 2), r14_gear.pulses_per_deg(2))


class Mirror(unittest.TestCase):
    def test_refusal_at_the_board_ceiling(self):
        self.assertEqual(m0.refusal(10000, 41000, 1, limit=41001), "LIMIT_OVER_CEILING")      # build 29's 41000 by default
        self.assertIsNone(m0.refusal(10000, 83333, 1, limit=83333, ceiling=83333))             # gear 1 / 60
        self.assertEqual(m0.refusal(10000, 83333, 1, limit=83334, ceiling=83333), "LIMIT_OVER_CEILING")
        self.assertIsNone(m0.refusal(10000, 41666, 1, limit=41666, ceiling=41666))             # gear 2 / 60

    def test_swing_bounds_in_degrees(self):
        self.assertEqual(bench.swing_bounds(2), {"n_max_wide": 41666, "camera_n_max": 10416, "owner_bound": 41666})
        self.assertEqual(bench.swing_bounds(1), {"n_max_wide": 83333, "camera_n_max": 20833, "owner_bound": 83333})

        class A: pass
        def step(n, camera=False):
            a = A(); a.n = n; a.cycles = 1; a.centred = False; a.ramp = 0; a.rate_back = 0; a.rate = 20000
            a.hold_ms = 1000; a.limit = abs(n); a.camera = camera; a.stop = None
            return a
        self.assertIsNone(bench.swing_fault("s", step(83333), 1))
        self.assertIsNotNone(bench.swing_fault("s", step(83334), 1))
        self.assertIsNotNone(bench.swing_fault("s", step(41667), 2))
        self.assertIsNone(bench.swing_fault("s", step(41666), 2))
        self.assertIsNone(bench.swing_fault("s", step(20833, True), 1))
        self.assertIsNotNone(bench.swing_fault("s", step(20834, True), 1))


class Capture(unittest.TestCase):
    def test_read_capture_w32_and_16(self):
        stub = "cv2" not in sys.modules
        if stub:
            try:
                import cv2  # noqa: F401
                stub = False
            except ImportError:
                sys.modules["cv2"] = types.ModuleType("cv2")   # the camera modules of the pose tool, not used here
        try:
            import r14_pose_run as pose  # numpy
        except Exception as e:  # noqa: BLE001 - numpy / the camera modules of the pose tool
            self.skipTest("r14_pose_run not importable here: %r" % (e,))
        finally:
            if stub:
                del sys.modules["cv2"]   # never left for another test's own check of cv2

        def hx(v, w): return "%0*x" % (w, v & ((1 << (4 * w)) - 1))

        class L:
            def __init__(self, lines): self.lines = lines
            def ask(self, cmd, prefix):
                first = int(cmd.split()[1])
                return self.lines[first]
        rows = [(1000 * i, 40000 + i, -50000 - i, 83000 - i, 10) for i in range(10)]
        def line(first, w32):
            x = ""
            for r in rows[first:first + 8]:
                x += hx(r[0], 8) + (hx(r[1], 8) + hx(r[2], 8) + hx(r[3], 8) if w32 else hx(r[1], 4) + hx(r[2], 4) + hx(r[3], 4)) + hx(r[4], 4)
            return "CAP:i=%d n=10 t0=5 d=1 a=2%s x=%s" % (first, " w=32" if w32 else "", x)
        cap = pose.read_capture(L({0: line(0, True), 8: line(8, True)}))
        self.assertEqual(list(cap["want"]), [r[1] for r in rows])
        self.assertEqual(list(cap["last"]), [r[2] for r in rows])
        self.assertEqual(list(cap["pos"]), [r[3] for r in rows])
        small = [(r[0], r[1] - 40000, -(r[2] + 50000), 100 + i, 10) for i, r in enumerate(rows)]
        rows[:] = small
        cap = pose.read_capture(L({0: line(0, False), 8: line(8, False)}))
        self.assertEqual(list(cap["pos"]), [r[3] for r in small])


class OneSource(unittest.TestCase):
    TOOLS = ("r14_stream_m0.py", "r14_stream_m0_bench.py", "r14_pose_run.py", "r14_probe.py", "analyze_r14_commission.py")

    def test_every_converting_tool_takes_r14_gear(self):
        for t in self.TOOLS:
            self.assertIn("import r14_gear", (ROOT / "tools" / t).read_text(encoding="utf-8"), t)

    def test_no_bare_divisor_left(self):
        # Counts / 694.44 only through a name that r14_gear (or the board) sets.
        for t in self.TOOLS + ("r14_track_run.py",):
            src = (ROOT / "tools" / t).read_text(encoding="utf-8")
            code = " ".join(tok.string for tok in tokenize.generate_tokens(io.StringIO(src).readline)
                            if tok.type not in (tokenize.STRING, tokenize.COMMENT))
            self.assertIsNone(re.search(r"/\s*(694\.44|1388\.8)", code), t)


if __name__ == "__main__":
    unittest.main()
