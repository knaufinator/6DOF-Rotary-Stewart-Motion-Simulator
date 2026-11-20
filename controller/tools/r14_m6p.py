"""Baked run (.m6p) as a pose track for the R14 IK test mode (r14_pose_run.py --m6p).

File -> slice -> percent to pose -> one global scale factor found with the firmware's own IK
(COM:IK?) so that no driven arm exceeds the angle limit or the pulse rate -> pose track that
starts and ends exactly at the home pose. Without --m6p-cue the percentages are used as they are in
the file: no input filter and no motion cueing on the host (an M6P2 file is before cueing).
With --m6p-cue PRESET the whole file is first run through the firmware's cue code on the PC
(controller/tools/m6p_cue, which links stewart-core MotionCueing.cpp): a HOST PREVIEW of the
firmware cue engine. The board itself still applies no cueing in this mode.
Same steps as app/src/baked_run.cpp; see docs/APP_TEST_SEQUENCES.md section 4.
"""
import hashlib
import json
import os
import struct
import subprocess
import tempfile
from pathlib import Path

import numpy as np

# Displacement at 100 % for the default geometry (computeAxisScalesFromGeometry(.., 0.9)):
# surge, sway, heave in mm; roll, pitch, yaw in degrees. App axis order.
RANGE_MM, RANGE_DEG = 177.0, 16.0
FADE_S = 1.0
POSE_LIMIT = (200000, 200000, 200000, 700000, 700000, 700000)   # COM:POSE bounds, um and urad
CUE_PRESETS = ("off", "gentle", "moderate", "aggressive", "race_pro")
CUE_LABEL = "host preview of the firmware cue engine"
CUE_EXE = Path(__file__).resolve().parents[2] / "build-m6p-cue" / "Release" / "m6p_cue.exe"
CUE_BUILD = "cmake -S controller/tools/m6p_cue -B build-m6p-cue && cmake --build build-m6p-cue --config Release"


def load(path):
    """-> name, rate_hz, percent array (frames, 6) in app order surge sway heave roll pitch yaw."""
    data = Path(path).read_bytes()
    if len(data) < 64 or data[:4] != b"M6P2":
        raise ValueError("not an M6P2 file (float32 frames before cueing)")
    rate, = struct.unpack_from("<H", data, 6)
    count, = struct.unpack_from("<I", data, 8)
    if data[48] != 1 or data[49] != 6 or rate == 0 or count == 0 or len(data) < 64 + 24 * count:
        raise ValueError("M6P2 header not understood or file truncated")
    pct = np.frombuffer(data, dtype="<f4", count=6 * count, offset=64).reshape(count, 6).astype(float)
    if not np.isfinite(pct).all() or np.abs(pct).max() > 100.001:
        raise ValueError("frames outside -100..100 percent")
    return data[16:48].split(b"\0")[0].decode("ascii", "replace"), int(rate), pct


def most_active_start(pct, rate, window_s):
    """Start (s) of the window with the largest sum of |change of percent| over the six axes."""
    n = int(round(window_s * rate))
    if len(pct) <= n:
        return 0.0
    change = np.concatenate(([0.0], np.cumsum(np.abs(np.diff(pct, axis=0)).sum(axis=1))))
    return float(np.argmax(change[n:] - change[:-n])) / rate


def unit_poses(pct, rate, start_s, duration_s):
    """Slice at the file rate as COM:POSE values at scale 1: x = sway, y = surge, z = heave (um),
    roll, pitch, yaw (urad), with a cosine fade at both ends so it starts and ends at home."""
    first = int(round(start_s * rate))
    n = int(round(duration_s * rate)) + 1
    if first < 0 or first + n > len(pct) or duration_s < 2 * FADE_S + 1:
        raise ValueError("slice outside the file or shorter than the fades")
    p = pct[first:first + n] / 100.0
    t = np.arange(n) / rate
    lin, ang = RANGE_MM * 1000.0, np.radians(RANGE_DEG) * 1e6
    pose = np.stack([p[:, 1] * lin, p[:, 0] * lin, p[:, 2] * lin, p[:, 3] * ang, p[:, 4] * ang, p[:, 5] * ang], axis=1)
    fade = np.minimum(1.0, np.minimum(t, t[-1] - t) / FADE_S)
    return t, pose * (0.5 - 0.5 * np.cos(np.pi * fade))[:, None]


def cue_program(exe=None):
    """-> path and sha256 of the m6p_cue program (argument, else R14_M6P_CUE_EXE, else the build folder)."""
    exe = Path(exe or os.environ.get("R14_M6P_CUE_EXE") or CUE_EXE)
    if not exe.is_file():
        raise ValueError(f"cue program not found at {exe}; build it from the repo root: {CUE_BUILD}")
    return exe, hashlib.sha256(exe.read_bytes()).hexdigest()


def cue(path, preset, exe=None, intensity=1.0):
    """The whole file through the firmware cue code on the PC (m6p_cue: input filter -> motion cueing ->
    output stage -> clamp, at the file rate, filters settled on frame 0). -> rate, cued percent array
    (frames, 6) in the same convention as load(), and what the program reported."""
    if preset not in CUE_PRESETS:
        raise ValueError("cue preset must be one of " + " ".join(CUE_PRESETS))
    exe, digest = cue_program(exe)
    with tempfile.TemporaryDirectory(prefix="m6p-cue-") as tmp:
        cued = Path(tmp) / "cued.m6p"
        run = subprocess.run([str(exe), "cue", str(path), str(cued), "--preset", preset, "--intensity", repr(float(intensity))],
                             capture_output=True, text=True, timeout=120)
        if run.returncode != 0:
            raise ValueError("cue program failed: " + (run.stderr.strip() or f"exit code {run.returncode}"))
        info = json.loads(run.stdout)
        cued_sha = hashlib.sha256(cued.read_bytes()).hexdigest()
        _, rate, pct = load(cued)
    if info.get("label") != CUE_LABEL or info.get("preset") != preset:
        raise ValueError("cue program answered for another preset: " + run.stdout.strip())
    info.update(program=str(exe), program_sha256=digest, cued_sha256=cued_sha)
    return rate, pct, info


def build(ik, path, start_s, duration_s, mask, limit_counts, rate_max, cache_dir=None, say=print,
          cue_preset=None, cue_exe=None, cue_intensity=1.0):
    """ik(pose six ints) -> (six counts, limit mask). Returns the track: t, pose (int, as sent),
    counts per motor at those poses, scale and the peak figures. cue_preset: the file is cued on the PC
    first (see cue); the slice is still chosen on the file as it is, so every preset plays the same part."""
    name, rate, pct = load(path)
    if start_s < 0:
        start_s = most_active_start(pct, rate, duration_s)
    cue_info = None
    if cue_preset:
        source = pct
        cue_rate, pct, cue_info = cue(path, cue_preset, cue_exe, cue_intensity)
        if cue_rate != rate or pct.shape != source.shape:
            raise ValueError("cue program changed the rate or the frame count")
    t, unit = unit_poses(pct, rate, start_s, duration_s)
    if cue_info:
        first = int(round(start_s * rate))
        cue_info.update(state_note="whole file cued from frame 0 at the file rate; filters settled on frame 0 first",
                        slice_peak_in_pct=[float(v) for v in np.abs(source[first:first + len(t)]).max(axis=0)],
                        slice_peak_out_pct=[float(v) for v in np.abs(pct[first:first + len(t)]).max(axis=0)])
        say(f"m6p cue {cue_preset} ({CUE_LABEL}): slice peak percent in "
            + " ".join(f"{v:.1f}" for v in cue_info["slice_peak_in_pct"]) + " -> out "
            + " ".join(f"{v:.1f}" for v in cue_info["slice_peak_out_pct"])
            + (f"; CLAMPED frames per axis {cue_info['clamped_frames']}" if any(cue_info["clamped_frames"]) else ""))
    driven = [i for i in range(6) if mask >> i & 1]
    probe = [tuple(int(v) for v in ik((0, 0, 10000, 0, 0, 0))[0]), tuple(int(v) for v in ik((3000, -2000, 1000, 9000, -7000, 5000))[0])]
    parts = [hashlib.sha256(Path(path).read_bytes()).hexdigest(), start_s, duration_s, mask, limit_counts,
             rate_max, RANGE_MM, RANGE_DEG, FADE_S, probe]
    if cue_info:          # without a preset the key is the one it always was
        parts.append(["cue", cue_preset, cue_info["program_sha256"], cue_info["intensity"], cue_info["clamp_pct"], cue_info["preroll_s"]])
    key = hashlib.sha256(json.dumps(parts).encode()).hexdigest()[:20]
    cached = Path(cache_dir) / f"m6p-track-{key}.json" if cache_dir else None

    def evaluate(scale, every=1):
        pose = np.rint(unit * scale).astype(int)
        if (np.abs(pose) > np.array(POSE_LIMIT)).any():
            raise ValueError("pose outside the COM:POSE bounds")
        counts = np.zeros((len(pose), 6))
        for k in range(0, len(pose), every):
            c, limited = ik(tuple(int(v) for v in pose[k]))
            if limited:
                raise ValueError(f"IK reports a servo limit at {t[k]:.2f} s")
            counts[k] = c
        angle = np.abs(counts[::every][:, driven]).max()
        speed = np.abs(np.diff(counts[::every][:, driven], axis=0)).max() * rate / every
        return pose, counts, float(angle), float(speed)

    if cached and cached.exists():
        tr = json.loads(cached.read_text())
        pose, counts = np.array(tr["pose"], dtype=int), np.array(tr["counts"], dtype=float)
        for k in np.linspace(0, len(pose) - 1, 25).astype(int):          # the IK still gives the stored counts
            if tuple(int(v) for v in ik(tuple(int(v) for v in pose[k]))[0]) != tuple(int(v) for v in counts[k]):
                raise ValueError("cached track does not match the firmware IK: delete " + str(cached))
        tr.update(t=t, pose=pose, counts=counts, cached=True)
        if cue_info:
            tr["cue"] = cue_info
        return tr
    scale, tries = 0.1, []
    _, _, angle, speed = evaluate(scale, every=5)                         # coarse pass for a first factor
    for _ in range(4):
        scale = min(1.0, scale * min(0.97 * limit_counts / max(angle, 1.0), 0.90 * rate_max / max(speed, 1.0)))
        pose, counts, angle, speed = evaluate(scale)
        tries.append((scale, angle, speed))
        say(f"m6p scale {scale:.4f}: peak {angle:.0f} counts, peak rate {speed:.0f} pulses/s")
        if angle <= limit_counts and speed <= 0.95 * rate_max:
            break
    else:
        raise ValueError("no scale factor found: " + str(tries))
    tr = {"file": str(path), "name": name, "file_rate_hz": rate, "start_s": start_s, "duration_s": duration_s, "scale": scale,
          "limited_by": "angle" if angle > 0.9 * limit_counts else "rate", "mask": mask,
          "peak_counts": [float(np.abs(counts[:, i]).max()) for i in range(6)],
          "peak_pps": [float(np.abs(np.diff(counts[:, i])).max() * rate) for i in range(6)],
          "pose_peak": [int(v) for v in np.abs(pose).max(axis=0)], "tries": tries, "cached": False}
    if cue_info:
        tr["cue"] = cue_info
    if cached:
        cached.parent.mkdir(parents=True, exist_ok=True)
        cached.write_text(json.dumps(dict(tr, pose=pose.tolist(), counts=counts.tolist())))
    tr.update(t=t, pose=pose, counts=counts)
    return tr


def pose_at(tr, time_s):
    """Pose to send at time_s after the start: linear between file frames, home outside the slice."""
    return tuple(int(round(np.interp(time_s, tr["t"], tr["pose"][:, i], left=0, right=0))) for i in range(6))
