"""Baked-run playback with the host preview of the firmware cue engine (r14_pose_run.py --m6p-cue).

The cue program controller/tools/m6p_cue links the real stewart-core MotionCueing.cpp. No port is opened:
the firmware IK is replaced by a fixed linear stand-in. Build the program first (from the repo root):
    cmake -S controller/tools/m6p_cue -B build-m6p-cue && cmake --build build-m6p-cue --config Release
R14_TOOLS_DIR points the tests at another copy of the tools (used to test a copy before it is installed)."""

import ast
import hashlib
import importlib.util
import json
import os
import struct
import tempfile
import unittest
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
TOOLS = Path(os.environ.get("R14_TOOLS_DIR") or REPO / "controller" / "tools")
LAP = REPO / "controller" / "profiles" / "mini" / "laps123_moderate.m6p"

spec = importlib.util.spec_from_file_location("r14_m6p_under_test", TOOLS / "r14_m6p.py")
m6p = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m6p)

try:
    EXE, EXE_SHA = m6p.cue_program()
except ValueError:
    EXE = None
needs_program = unittest.skipUnless(EXE, "m6p_cue is not built (see the module text)")

# Taken with the tool as it was before --m6p-cue existed (r14_m6p.py sha256 345091b4...), lap file sha256 below.
LAP_SHA = "a0194a8605714e2e217f1992dec3570e8bd17d73875f7aaf7359d64bc4f1721b"
GOLDEN_UNIT = "be801ae4739329040cfbff4e526da47060f80e808aa3d555e9ede18de28c5926"      # sha256 of unit_poses(lap, start 0 s, 60 s) pose array, float64 bytes
GOLDEN_POSE = "99e6f6da4b29f73320b57a5f1179fd0abce69963226fbb9fe182f5458ac3f86f"      # sha256 of build(..) pose array as int64 bytes with the stand-in IK
GOLDEN_KEY = "m6p-track-f2e838e13d02f1c2cdd7.json"        # cache file name of that build
LIMIT, RATE_MAX = 6528, 200000


def stand_in_ik(q):
    """Not the firmware IK: a fixed linear map, enough for the scale search and the cache key."""
    x, y, z, roll, pitch, yaw = q
    return [int(round(0.05 * z + 0.02 * (-1) ** i * x + 0.015 * (i % 3 - 1) * y + 0.004 * (1 if i < 3 else -1) * roll
                      + 0.003 * (i % 2 * 2 - 1) * pitch + 0.002 * yaw)) for i in range(6)], 0


def write_m6p(path, frames, rate=50):
    frames = np.asarray(frames, dtype="<f4")
    head = bytearray(64)
    head[:4] = b"M6P2"
    struct.pack_into("<H", head, 6, rate)
    struct.pack_into("<I", head, 8, len(frames))
    head[16:20] = b"test"
    head[48], head[49] = 1, 6
    Path(path).write_bytes(bytes(head) + frames.tobytes())


def digest(array, kind):
    return hashlib.sha256(np.ascontiguousarray(array, dtype=kind).tobytes()).hexdigest()


class DefaultUnchanged(unittest.TestCase):
    """Without --m6p-cue the track is the one the tool built before the option existed."""

    def setUp(self):
        self.assertEqual(hashlib.sha256(LAP.read_bytes()).hexdigest(), LAP_SHA, "the lap file is not the one the hashes were taken on")

    def test_unit_poses(self):
        _, rate, pct = m6p.load(LAP)
        _, unit = m6p.unit_poses(pct, rate, 0.0, 60.0)
        self.assertEqual(digest(unit, "<f8"), GOLDEN_UNIT)

    def test_build_and_cache_key(self):
        with tempfile.TemporaryDirectory() as tmp:
            track = m6p.build(stand_in_ik, LAP, 0.0, 60.0, 63, LIMIT, RATE_MAX, tmp, say=lambda *_: None)
            self.assertEqual(digest(track["pose"], "<i8"), GOLDEN_POSE)
            self.assertEqual([p.name for p in Path(tmp).iterdir()], [GOLDEN_KEY])
            self.assertNotIn("cue", track)

    def test_pose_run_passes_no_preset_by_default(self):
        tree = ast.parse((TOOLS / "r14_pose_run.py").read_text(encoding="utf-8"))
        calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)]
        option = [c for c in calls if c.args and isinstance(c.args[0], ast.Constant) and c.args[0].value == "--m6p-cue"]
        self.assertEqual(len(option), 1)
        default = {k.arg: k.value for k in option[0].keywords}["default"]
        self.assertIsNone(default.value)
        builds = [c for c in calls if isinstance(c.func, ast.Attribute) and c.func.attr == "build"
                  and isinstance(c.func.value, ast.Name) and c.func.value.id == "r14_m6p"]
        self.assertEqual(len(builds), 1)
        self.assertEqual(ast.unparse({k.arg: k.value for k in builds[0].keywords}["cue_preset"]), "a.m6p_cue")


@needs_program
class CueProgram(unittest.TestCase):
    def test_off_reproduces_the_file(self):
        _, rate, pct = m6p.load(LAP)
        cue_rate, cued, info = m6p.cue(LAP, "off")
        self.assertEqual(cue_rate, rate)
        self.assertEqual(info["label"], "host preview of the firmware cue engine")
        self.assertEqual(info["mca_enabled"], 0)
        np.testing.assert_allclose(cued, pct, rtol=0, atol=1e-5)
        self.assertEqual(info["cued_sha256"], LAP_SHA)                    # in fact the same bytes

    def test_every_preset_stays_within_100_percent(self):
        _, _, pct = m6p.load(LAP)
        for preset in m6p.CUE_PRESETS:
            with self.subTest(preset=preset):
                _, cued, info = m6p.cue(LAP, preset)
                self.assertEqual(cued.shape, pct.shape)
                self.assertTrue(np.isfinite(cued).all())
                self.assertLessEqual(np.abs(cued).max(), 100.0)
                self.assertLessEqual(max(info["peak_out_pct"]), 100.0)
                np.testing.assert_allclose(info["peak_in_pct"], np.abs(pct).max(axis=0), rtol=1e-5)
                np.testing.assert_allclose(info["peak_out_pct"], np.abs(cued).max(axis=0), rtol=1e-5)

    def test_half_intensity_is_the_same_shape_without_the_clamp(self):
        _, full, info_full = m6p.cue(LAP, "race_pro")
        _, half, info_half = m6p.cue(LAP, "race_pro", intensity=0.5)
        self.assertGreater(sum(info_full["clamped_frames"]), 0)
        self.assertEqual(sum(info_half["clamped_frames"]), 0)
        free = np.abs(half) < 49.9                                        # where the full-intensity run was not clamped
        np.testing.assert_allclose(full[free], 2 * half[free], rtol=1e-5, atol=1e-4)

    def test_race_pro_washes_a_sustained_input_out(self):
        rate, frames = 50, np.zeros((50 * 21, 6))
        frames[rate:] = 40.0                                              # 1 s at rest, then 20 s held at 40 % on every axis
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "step.m6p"
            write_m6p(path, frames, rate)
            _, off, _ = m6p.cue(path, "off")
            _, cued, info = m6p.cue(path, "race_pro")
        np.testing.assert_allclose(off, frames, atol=1e-5)
        onset = np.abs(cued[rate:2 * rate, :3]).max(axis=0)               # the onset comes through, with the preset gain
        self.assertTrue((onset > 30.0).all(), onset)
        tail = np.abs(cued[-5 * rate:, :3]).max(axis=0)                   # surge, sway, heave back at home
        self.assertTrue((tail < 0.5).all(), tail)
        self.assertLessEqual(np.abs(cued).max(), 100.0)
        self.assertEqual(info["tilt_enabled"], 1)

    def test_filters_start_settled_on_frame_0(self):
        frames = np.full((50 * 10, 6), 30.0)                              # a file that starts away from home
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "held.m6p"
            write_m6p(path, frames)
            _, cued, _ = m6p.cue(path, "race_pro")
        self.assertLess(np.abs(cued[:, :3]).max(), 0.5)

    def test_unknown_preset_and_missing_program_are_refused(self):
        with self.assertRaises(ValueError):
            m6p.cue(LAP, "racy")
        with self.assertRaises(ValueError):
            m6p.cue(LAP, "race_pro", exe=REPO / "no-such-m6p_cue.exe")


@needs_program
class CuedTrack(unittest.TestCase):
    def build(self, tmp, preset, **more):
        return m6p.build(stand_in_ik, LAP, 0.0, 60.0, 63, LIMIT, RATE_MAX, tmp, say=lambda *_: None, cue_preset=preset, **more)

    def test_cache_key_differs_by_preset_and_the_result_is_labelled(self):
        with tempfile.TemporaryDirectory() as tmp:
            plain = m6p.build(stand_in_ik, LAP, 0.0, 60.0, 63, LIMIT, RATE_MAX, tmp, say=lambda *_: None)
            tracks = {preset: self.build(tmp, preset) for preset in m6p.CUE_PRESETS}
            half = self.build(tmp, "race_pro", cue_intensity=0.5)
            names = sorted(p.name for p in Path(tmp).iterdir())
            self.assertEqual(len(names), len(m6p.CUE_PRESETS) + 2)        # one file each: no preset, five presets, half intensity
            self.assertIn(GOLDEN_KEY, names)
            again = self.build(tmp, "race_pro")
            self.assertTrue(again["cached"])
            np.testing.assert_array_equal(again["pose"], tracks["race_pro"]["pose"])
            stored = [json.loads((Path(tmp) / n).read_text()).get("cue", {}).get("preset") for n in names]
            self.assertEqual(sorted(str(s) for s in stored), sorted(["None", "race_pro"] + list(m6p.CUE_PRESETS)))
        for preset, track in tracks.items():
            cue = track["cue"]
            self.assertEqual(cue["label"], "host preview of the firmware cue engine")
            self.assertEqual((cue["preset"], cue["program_sha256"]), (preset, EXE_SHA))
            self.assertEqual(len(cue["slice_peak_in_pct"]), 6)
            self.assertEqual(len(cue["slice_peak_out_pct"]), 6)
            self.assertLessEqual(max(np.abs(track["counts"]).max(axis=0)), LIMIT)
            self.assertTrue((track["pose"][0] == 0).all() and (track["pose"][-1] == 0).all())
        # Preset off is the file itself: the same poses as without the option, under its own cache key.
        np.testing.assert_array_equal(tracks["off"]["pose"], plain["pose"])
        self.assertFalse(np.array_equal(tracks["race_pro"]["pose"], plain["pose"]))
        # Washout leaves more room: the cued lap is scaled up further than the lap as it is.
        self.assertGreater(tracks["race_pro"]["scale"], plain["scale"])
        self.assertGreater(half["scale"], tracks["race_pro"]["scale"])


if __name__ == "__main__":
    unittest.main()
