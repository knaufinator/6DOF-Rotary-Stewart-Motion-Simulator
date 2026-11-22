"""The live camera guard of r14_track_run.Camera (used by r14_track_run.py and r14_pose_run.py) at drive gear 1 and 2.

Build 31 bench-g31 W1 (2026-11-22 15:30): r14_pose_run.py ran at gear 1 (1388.889 pulses per arm degree) but the guard
it imported divided the command by r14_track_run's own constant 694.4445, expected twice the real angle and stopped a
correct move with CAMERA_COMMAND_DEVIATION camera +1.65 command +3.47. The fix (FIX_GUARD.md): Camera takes the run's
pulses per degree as a constructor argument from r14_gear, and no tool module keeps a figure of its own.

No camera, no port, no thread: Camera.start is replaced, and supervise()/supervise_blob() are fed synthetic camera
series of an arm that follows the command exactly as the drive does (image angle = scale x arm angle after a lag).
"""
import ast
import math
import sys
import unittest
from pathlib import Path

import numpy as np

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))

import r14_gear  # noqa: E402
import r14_track_run as track  # noqa: E402

SCALE, LAG, TOL = 1.244, 0.033, 1.5          # view-m05 scale and the r14_pose_run.py defaults of --cam-lag/--cam-tol
FRAME = np.zeros((4, 4, 3), np.uint8)


class DryCamera(track.Camera):
    """The guard without the capture thread."""
    def start(self):
        pass


def guard(ppd, profile, amp_deg, aborts, tol=TOL):
    cam = DryCamera(Path("."), 0, aborts.append, ppd)
    cam.baseline = 0.0
    cam.sup = {"t0": 0.0, "profile": profile, "lag": LAG, "scale": SCALE, "sign": 1.0, "tol": tol,
               "limit": amp_deg * SCALE + 2.0}
    return cam


def feed(cam, arm_deg, seconds, dt=1 / 60.0, noise=0.02, seed=1):
    """Camera frames every dt s: image angle of an arm at arm_deg(t - lag) degrees, with read noise."""
    rng = np.random.default_rng(seed)
    t = 0.0
    while t < seconds:
        raw = SCALE * arm_deg(t - LAG) + rng.normal(0.0, noise)
        cam.supervise(t, (raw, 220, 1.2), FRAME)
        t += dt


def sine(ppd, amp_deg, period=2.0, ramp=1.0, hold=4.0):
    """r14_pose_run.py's W1 shape: a raised-cosine sine of amp_deg arm degrees, in pulses at this gear."""
    return track.sine_profile(int(round(amp_deg * ppd)), period, ramp, hold)


class GuardAtBothGears(unittest.TestCase):
    def test_true_arm_gives_no_deviation_at_gear_1_and_2(self):
        for gear in (1, 2):
            for amp in (2.0, 5.0, 10.0):
                with self.subTest(gear=gear, amp=amp):
                    ppd = r14_gear.pulses_per_deg(gear)
                    p, total, _ = sine(ppd, amp)
                    aborts = []
                    cam = guard(ppd, p, amp, aborts)
                    feed(cam, lambda t: p(t) / ppd, total + 0.5)       # the arm does what the drive was told
                    self.assertEqual(aborts, [], "false stop at gear %d" % gear)

    def test_stalled_arm_is_caught_at_gear_1_and_2(self):
        for gear in (1, 2):
            with self.subTest(gear=gear):
                ppd = r14_gear.pulses_per_deg(gear)
                p, total, _ = sine(ppd, 2.0)
                aborts = []
                cam = guard(ppd, p, 2.0, aborts)
                feed(cam, lambda t: 0.0, total)                          # the arm never moves
                self.assertTrue(any(r.startswith("CAMERA_COMMAND_DEVIATION") for r in aborts), aborts)

    def test_arm_at_the_other_gear_is_caught_both_ways(self):
        # An arm that moves at half (drive at gear 2 told gear 1) or twice (gear 1 told gear 2) the commanded angle.
        for gear, factor in ((1, 0.5), (2, 2.0)):
            with self.subTest(gear=gear, factor=factor):
                ppd = r14_gear.pulses_per_deg(gear)
                p, total, _ = sine(ppd, 5.0)
                aborts = []
                cam = guard(ppd, p, 5.0, aborts)
                feed(cam, lambda t: factor * p(t) / ppd, total)
                self.assertTrue(aborts, "a wrong-gear arm was not caught at gear %d" % gear)

    def test_the_old_constant_reproduces_the_w1_false_stop(self):
        # The guard as on W1: gear-1 command pulses divided by 694.4445. A correct arm is stopped.
        ppd1 = r14_gear.pulses_per_deg(1)
        p, total, _ = sine(ppd1, 2.0)
        aborts = []
        cam = guard(r14_gear.PULSES_PER_DEG_GEAR2, p, 2.0, aborts)
        feed(cam, lambda t: p(t) / ppd1, total)
        self.assertTrue(any(r.startswith("CAMERA_COMMAND_DEVIATION") for r in aborts), aborts)

    def test_blob_guard_follows_the_run_figure(self):
        # An extra arm judged against its image gain (px per degree) at both gears.
        for gear in (1, 2):
            with self.subTest(gear=gear):
                ppd = r14_gear.pulses_per_deg(gear)
                p, total, _ = sine(ppd, 5.0)
                gain, tol, rel = -14.7, 3.0, 0.3
                for follows, want_stop in ((True, False), (False, True)):
                    aborts = []
                    cam = guard(ppd, p, 5.0, aborts)
                    cam.blob_sup["hub5"] = (330.0, abs(gain) * 5.0 * (1 + rel) + 2 * tol, gain, tol, rel)
                    t = 0.0
                    while t < total:
                        y = 330.0 + (gain * p(t - LAG) / ppd if follows else 0.0)
                        cam.supervise_blob("hub5", t, (y, y, y, 1232.8, 1))
                        t += 1 / 60.0
                    stopped = any("CAMERA_COMMAND_DEVIATION hub5" in r for r in aborts)
                    self.assertEqual(stopped, want_stop, (gear, follows, aborts))


class TheRunsFigureOnly(unittest.TestCase):
    def test_camera_needs_the_runs_figure(self):
        with self.assertRaises(TypeError):
            DryCamera(Path("."), 0, print)                               # no default to fall back on
        with self.assertRaises(ValueError):
            DryCamera(Path("."), 0, print, 1000.0)                       # neither gear
        for g in (1, 2):
            self.assertEqual(DryCamera(Path("."), 0, print, r14_gear.pulses_per_deg(g)).ppd, r14_gear.pulses_per_deg(g))

    def test_no_tool_module_keeps_a_figure_of_its_own(self):
        # A module-level PULSES_PER_DEG / PPD bound to a number, or 694.44 / 1388.8 written in code (not in
        # comments or strings), outside r14_gear.py: none.
        for path in sorted(TOOLS.glob("r14_*.py")) + [TOOLS / "analyze_r14_commission.py"]:
            if path.name == "r14_gear.py":
                continue
            src = path.read_text(encoding="utf-8")
            tree = ast.parse(src)
            for node in tree.body:
                if isinstance(node, ast.Assign):
                    for tgt in node.targets:
                        if isinstance(tgt, ast.Name) and tgt.id in ("PULSES_PER_DEG", "PPD", "PPD_DEFAULT"):
                            self.assertFalse(isinstance(node.value, ast.Constant) and isinstance(node.value.value, float),
                                             "%s: %s = %s" % (path.name, tgt.id, ast.unparse(node.value)))
            for node in ast.walk(tree):
                if isinstance(node, ast.Constant) and isinstance(node.value, float):
                    self.assertFalse(any(abs(node.value - v) < 0.01 for v in (694.44, 694.444, 694.4445, 1388.889, 1388.8889)),
                                     "%s line %d: %r" % (path.name, node.lineno, node.value))

    def test_pose_run_hands_its_figure_to_the_guard(self):
        src = (TOOLS / "r14_pose_run.py").read_text(encoding="utf-8")
        tree = ast.parse(src)
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom) and node.module == "r14_track_run":
                self.assertNotIn("PULSES_PER_DEG", [n.name for n in node.names])
        calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "Camera"]
        self.assertTrue(calls)
        for c in calls:
            self.assertEqual(len(c.args), 4, ast.unparse(c))
            self.assertEqual(ast.unparse(c.args[3]), "PULSES_PER_DEG")
        self.assertIn("PULSES_PER_DEG = r14_gear.pulses_per_deg(a.gear)", src)
        self.assertFalse(hasattr(track, "PULSES_PER_DEG"), "r14_track_run must not export a figure")


if __name__ == "__main__":
    unittest.main()
