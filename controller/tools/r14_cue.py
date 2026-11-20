"""Cued playback on the R14 commissioning interface (firmware rev 11: COM:RAW, COM:CUE, MCA:preset).

The board runs the motion cueing: the host sends telemetry frames (percent, before cueing) with
COM:RAW and the firmware cue stage turns each one into the pose of the existing pose path.
This module is the host side without a serial port in it:
  frames()      slice of an M6P2 file at the stream rate, no fade, no scaling
  replay()      r14-cue-replay: the same C++ the board runs, on the PC, at ideal timing
  build_cue()   gain search (or a fixed gain, checked only) and the limit pre-check
  setup()       MCA:preset, COM:CUE, COM:CUE? readback, COM:CUEDRY comparison with the replay
  RawStream     COM:RAW wire text; the frame index follows the sample clock
  after_run()   what COM:CUE? must say after a clean run
Anything that is not as predicted raises Blocked before any motion.
"""
import json
import math
import os
import subprocess
import tempfile
from pathlib import Path

import numpy as np

import r14_m6p

PRESETS = ("off", "gentle", "moderate", "aggressive", "race_pro")     # firmware kCuePresets, by id
KNEE = 0.8                    # firmware CueTune::kKnee: the soft limit is exactly linear below KNEE * limit
GAIN_MAX = 2.0                # firmware CueTune::kGainMax
MIN_REV = 11                  # COM_CONFIG rev with the cue stage
DRY_FRAMES = 300              # frames compared with COM:CUEDRY before a run
DRY_TOL_POSE, DRY_TOL_COUNTS = 3, 1          # um / urad, counts
REPLAY_EXE = Path(__file__).resolve().parents[2] / "build-host-tests" / "Release" / "r14-cue-replay.exe"
REPLAY_BUILD = "cmake --build build-host-tests --config Release --target r14-cue-replay"
TUNE_DEFAULT = {"rate": 20000, "window": 7000, "in_ms": 3000, "out_ms": 3000, "gap_ms": 100, "jump_um": 2000,
                "jump_urad": 20000, "interp": 1, "div": 2, "pose_lp_hz": 0.0, "pose_lp_q": 0.707}


class Blocked(ValueError):
    """A pre-check failed: no motion. reasons: list of plain sentences."""

    def __init__(self, reasons, prediction=None):
        super().__init__("BLOCKED: " + "; ".join(reasons))
        self.reasons, self.prediction = list(reasons), prediction


def config_ok(config):
    """COM_CONFIG fields -> None, or raises: --cue needs rev >= 11 and cue=1."""
    try:
        rev = int(config.get("rev", "0"))
    except ValueError:
        rev = 0
    if rev < MIN_REV or config.get("cue") != "1":
        raise Blocked([f"--cue needs COM_CONFIG rev >= {MIN_REV} with cue=1; the board says rev={config.get('rev')} cue={config.get('cue')}"])


def frames(path, start_s, duration_s, stream_hz):
    """-> name, start_s, percent array (frames, 6) at stream_hz in app order surge sway heave roll pitch
    yaw: the slice of the file as it is, linear between file frames. No fade and no scaling: the
    firmware ramps in on frame 0 and the gain is the firmware's."""
    name, rate, pct = r14_m6p.load(path)
    if start_s < 0:
        start_s = r14_m6p.most_active_start(pct, rate, duration_s)
    first, n = int(round(start_s * rate)), int(round(duration_s * rate)) + 1
    if first < 0 or first + n > len(pct) or duration_s < 1 or not 50 <= stream_hz <= 200:
        raise ValueError("slice outside the file, shorter than 1 s, or stream rate outside 50..200 Hz")
    part = pct[first:first + n]
    t_file = np.arange(n) / rate
    t = np.arange(int(round(duration_s * stream_hz)) + 1) / stream_hz
    return name, float(start_s), np.stack([np.interp(t, t_file, part[:, i]) for i in range(6)], axis=1)


def to_milli(pct):
    """Percent -> the integers COM:RAW carries (milli-percent)."""
    return np.rint(np.asarray(pct, dtype=float) * 1000.0).astype(int)


def replay_program(exe=None):
    exe = Path(exe or os.environ.get("R14_CUE_REPLAY_EXE") or REPLAY_EXE)
    if not exe.is_file():
        raise ValueError(f"replay program not found at {exe}; build it from the repo root: {REPLAY_BUILD}")
    return exe


def replay(milli, cue, tune, mask, exe=None, poses=False, dry=0):
    """Frames (milli-percent ints) through r14-cue-replay. cue: preset (name), gain_milli, lim_mpct,
    in_lp_mhz, hz. tune: see TUNE_DEFAULT. -> the JSON the program printed."""
    exe = replay_program(exe)
    tune = dict(TUNE_DEFAULT, **(tune or {}))
    with tempfile.TemporaryDirectory(prefix="r14-cue-") as tmp:
        f = Path(tmp) / "frames.f32"
        (np.asarray(milli, dtype=float) / 1000.0).astype("<f4").tofile(f)
        cmd = [str(exe), str(f), "--preset", str(PRESETS.index(cue["preset"])), "--gain", repr(cue["gain_milli"] / 1000.0),
               "--lim", repr(cue["lim_mpct"] / 1000.0), "--lp", repr(cue["in_lp_mhz"] / 1000.0), "--hz", str(cue["hz"]),
               "--interval-ms", str(int(round(1000 / cue["hz"]))), "--in-ms", str(tune["in_ms"]), "--out-ms", str(tune["out_ms"]),
               "--gap-ms", str(tune["gap_ms"]), "--rate", str(tune["rate"]), "--window", str(tune["window"]),
               "--jump-um", str(tune["jump_um"]), "--jump-urad", str(tune["jump_urad"]), "--mask", str(mask),
               "--div", str(tune["div"]), "--pose-lp-hz", repr(float(tune["pose_lp_hz"])), "--pose-lp-q", repr(float(tune["pose_lp_q"]))]
        if tune["interp"]:
            cmd.append("--interp")
        if poses:
            cmd.append("--poses")
        if dry:
            cmd += ["--dry", str(int(dry))]
        run = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
    if run.returncode != 0:
        raise ValueError("replay program failed: " + (run.stderr.strip() or f"exit code {run.returncode}"))
    return json.loads(run.stdout)


def figures(pred, mask, hz):
    """The numbers of a replay the limits are judged on, driven arms only."""
    driven = [i for i in range(6) if mask >> i & 1]
    out = {"peak_counts": max(pred["peak_counts"][i] for i in driven), "peak_pct": max(pred["peak_pct"]),
           "step_mm": pred["pose_step_mm"], "step_rad": pred["pose_step_rad"], "stage_rate": max(pred["peak_rate"][i] for i in driven)}
    if "counts" in pred and len(pred["counts"]) > 1:
        c = np.array(pred["counts"], dtype=float)[:, driven]
        out["demand_rate"] = float(np.abs(np.diff(c, axis=0)).max() * hz)      # counts/s the frames ask for
    else:
        out["demand_rate"] = float(out["stage_rate"])
    return out


def check(pred, fig, cue, tune, limit_counts, rate_max):
    """-> the reasons this replay may not be played (empty list: clean)."""
    tune = dict(TUNE_DEFAULT, **(tune or {}))
    why = []
    if pred["soft"] or fig["peak_pct"] > KNEE * cue["lim_mpct"] / 1000.0:
        why.append(f"soft limit: cue output peaks at {fig['peak_pct']:.2f} %, the knee is {KNEE * cue['lim_mpct'] / 1000.0:.2f} % (soft={pred['soft']})")
    if pred["bound"] or pred["bad"]:
        why.append(f"cue output outside the pose bounds or not finite (bound={pred['bound']} bad={pred['bad']})")
    if pred["jumps"] or fig["step_mm"] * 1000 > tune["jump_um"] or fig["step_rad"] * 1e6 > tune["jump_urad"]:
        why.append(f"jump: largest pose change of one frame {fig['step_mm']:.3f} mm / {fig['step_rad']:.5f} rad, limit "
                   f"{tune['jump_um'] / 1000:g} mm / {tune['jump_urad'] / 1e6:g} rad (jumps={pred['jumps']})")
    if fig["peak_counts"] > limit_counts or pred["clamp"]:
        why.append(f"arm angle: peak {fig['peak_counts']} counts, limit {int(limit_counts)} (clamp={pred['clamp']})")
    if fig["demand_rate"] > rate_max or pred["sat"]:
        why.append(f"rate: frames ask for {fig['demand_rate']:.0f} counts/s, limit {int(rate_max)} (sat={pred['sat']})")
    if pred["lim"]:
        why.append(f"IK limit: {pred['lim']} stage periods at a servo limit")
    if (pred["primes"] != 1 or pred["skips"] or pred["gaps"] or pred["rejoins"] or pred["run_at_slice"] != 1
            or pred.get("dups", 0) or pred.get("held", 0)):
        why.append(f"replay not a plain run: primes={pred['primes']} skips={pred['skips']} gaps={pred['gaps']} "
                   f"rejoins={pred['rejoins']} run_at_slice={pred['run_at_slice']}")
    return why


def build_cue(path, start_s, duration_s, mask, limit_counts, rate_max, preset, gain=None, lim_pct=100.0, in_lp_hz=0.0,
              hz=100, tune=None, exe=None, gain_ceiling=1.0, say=print, source=None):
    """The slice and the gain it may be played with. gain None: searched on the PC (the cue chain is
    linear in gain below the knee, the IK is not: up to 4 passes); a given gain is checked, never
    changed. Raises Blocked when a limit is hit. source: (name, start_s, percent array) instead of a file.
    -> dict: name, start_s, milli (ints as sent), cue (as sent), prediction, figures, t, pose (um, urad
    as the stage gets them), counts."""
    if preset not in PRESETS:
        raise ValueError("cue preset must be one of " + " ".join(PRESETS))
    if int(hz) not in (50, 100, 125, 200):
        raise ValueError("cue rate must be 50, 100, 125 or 200 Hz (a whole number of ms per frame)")
    if not 10 <= lim_pct <= 100 or not (in_lp_hz == 0 or 0.5 <= in_lp_hz <= 0.4 * hz) or (gain is not None and not 0 < gain <= GAIN_MAX):
        raise ValueError("cue limit 10..100 %, input low-pass 0 (off) or 0.5 Hz .. 0.4 * rate, gain above 0 up to 2")
    name, start_s, pct = source if source is not None else frames(path, start_s, duration_s, hz)
    milli = to_milli(pct)
    if np.abs(milli).max() > 100000:
        raise ValueError("frames outside -100..100 percent")
    tune = dict(TUNE_DEFAULT, **(tune or {}))
    cue = {"preset": preset, "gain_milli": int(round((gain if gain is not None else min(1.0, gain_ceiling)) * 1000)),
           "lim_mpct": int(round(lim_pct * 1000)), "in_lp_mhz": int(round(in_lp_hz * 1000)), "hz": int(hz)}
    passes = []
    pred = fig = None
    why = []
    for attempt in range(5):
        if cue["gain_milli"] < 1:
            raise Blocked(["the gain that fits is below 0.001"], pred)
        pred = replay(milli, cue, tune, mask, exe, poses=True)
        fig = figures(pred, mask, hz)
        why = check(pred, fig, cue, tune, limit_counts, rate_max)
        passes.append({"gain_milli": cue["gain_milli"], **fig, "blocked": why})
        if gain is not None or attempt == 4:
            break
        room = min(0.97 * limit_counts / max(fig["peak_counts"], 1), 0.90 * rate_max / max(fig["demand_rate"], 1.0),
                   0.90 * tune["jump_um"] / 1000.0 / max(fig["step_mm"], 1e-9), 0.90 * tune["jump_urad"] / 1e6 / max(fig["step_rad"], 1e-12),
                   0.97 * KNEE * cue["lim_mpct"] / 1000.0 / max(fig["peak_pct"], 1e-9))
        if pred["sat"]:
            room = min(room, 0.85)                  # the stage still met its rate cap: the frame-to-frame figure missed it
        nxt = min(int(math.floor(cue["gain_milli"] * room)), int(round(gain_ceiling * 1000)))
        if nxt == cue["gain_milli"] or (not why and nxt < cue["gain_milli"] * 1.03):
            break                                   # fits, and nothing worth gaining
        cue["gain_milli"] = nxt
    say(f"cue {preset}: gain {cue['gain_milli'] / 1000:g} ({'given' if gain is not None else 'searched'}), peak {fig['peak_counts']} counts, "
        f"{fig['demand_rate']:.0f} counts/s, step {fig['step_mm']:.3f} mm / {fig['step_rad']:.5f} rad, cue peak {fig['peak_pct']:.2f} %")
    if why:
        raise Blocked(why, pred)
    pose = np.array(pred["poses"], dtype=float)
    return {"name": name, "start_s": start_s, "milli": milli, "cue": cue, "tune": tune, "mask": mask, "passes": passes,
            "prediction": {k: v for k, v in pred.items() if k not in ("poses", "counts")}, "figures": fig,
            "t": np.arange(len(milli)) / hz, "pose": np.rint(pose * np.array([1e3] * 3 + [1e6] * 3)).astype(int),
            "counts": np.array(pred["counts"], dtype=int)}


def fields(line):
    return dict(item.split("=", 1) for item in line.replace("CUEDRY:", " ").replace("CUE:", " ").split() if "=" in item)


def readback_diff(row, cue, pred):
    """COM:CUE? fields against the settings sent and the geometry of the replay -> list of differences."""
    want = {"set": 1, "preset": cue["preset"], "gain_milli": cue["gain_milli"], "lim_mpct": cue["lim_mpct"], "knee_milli": int(round(KNEE * 1000)),
            "in_lp_mhz": cue["in_lp_mhz"], "hz": cue["hz"], "lin_um": int(round(pred["scale"][0] * 1000)),
            "ang_urad": int(round(math.radians(pred["scale"][3]) * 1e6))}
    return [f"{k}: board {row.get(k)}, replay {v}" for k, v in want.items() if str(row.get(k)) != str(v)]


def setup(ask, post, built, exe=None, dry_frames=DRY_FRAMES, sleep=None):
    """Before REF/ARM: preset and settings to the board, COM:CUE? readback, then the first frames of the
    slice through COM:CUEDRY against the replay. ask(command, prefix) -> reply line; post(command).
    -> record for the result file. Raises Blocked on any difference."""
    cue, pred = built["cue"], built["prediction"]
    reply = ask("MCA:preset:" + cue["preset"], "MCA:")
    if reply.strip() != "MCA:preset=" + cue["preset"]:
        raise Blocked(["preset not taken: " + reply.strip()])
    post(f"COM:CUE {cue['gain_milli']} {cue['lim_mpct']} {cue['in_lp_mhz']} {cue['hz']}")
    diff, before = ["no COM:CUE? reply"], ""
    for _ in range(5):                               # the settings are taken by the poll task: allow a few periods
        if sleep:
            sleep(0.05)
        before = ask("COM:CUE?", "CUE:")
        diff = readback_diff(fields(before), cue, pred)
        if not diff:
            break
    if diff:
        raise Blocked(["COM:CUE? is not the replay: " + ", ".join(diff)])
    n = min(int(dry_frames), len(built["milli"]))
    want = replay(built["milli"][:n], cue, built["tune"], built["mask"], exe, dry=n)["dry"]
    reset = ask("COM:CUEDRY RESET", "CUEDRY:reset")
    worst_pose = worst_counts = 0
    for k in range(n):
        row = fields(ask(f"COM:CUEDRY {k + 1} " + " ".join(str(int(v)) for v in built["milli"][k]), "CUEDRY:n="))
        got = [int(row[key]) for key in ("n", "x", "y", "z", "roll", "pitch", "yaw", "c0", "c1", "c2", "c3", "c4", "c5", "lim")]
        dp = max(abs(a - b) for a, b in zip(got[1:7], want[k][1:7]))
        dc = max(abs(a - b) for a, b in zip(got[7:13], want[k][7:13]))
        worst_pose, worst_counts = max(worst_pose, dp), max(worst_counts, dc)
        if got[0] != want[k][0] or dp > DRY_TOL_POSE or dc > DRY_TOL_COUNTS or got[13] != 0 or want[k][13] != 0:
            raise Blocked([f"COM:CUEDRY frame {k + 1} is not the replay: board {got}, replay {want[k]}"])
    return {"cue_before": before.strip(), "dry_reset": reset.strip(), "dry_frames": n, "dry_worst_pose": worst_pose, "dry_worst_counts": worst_counts}


def raw_line(token, arm_id, interval_ms, n, frame):
    return f"COM:RAW {token} {arm_id} {interval_ms} {n} " + " ".join(str(int(v)) for v in frame)


class RawStream:
    """Which COM:RAW line goes out now. The index n is the sample clock of the stream:
    n = 1 + round((now - first send) * hz), so a late pass of the host skips indices (the firmware
    interpolates the frames it did not get) and the playback never slips behind the file.
    Before begin() and before the slice the file's frame 0 is held (pre-roll); after the last
    frame the last one is held (through COM:PARK).
    The file frame is a function of the index alone: the slice starts at the index n0 nearest to its
    start time and frame k goes out as n0 + k. (Two clocks, one from the first send and one from the
    slice time, differ by a fraction of a period; rounded apart, send jitter then sent a frame twice
    and left the next one out.) The slice on the wire so starts within half a period of its time."""

    def __init__(self, milli, hz):
        self.milli, self.hz = np.asarray(milli, dtype=int), float(hz)
        self.t_first = self.t_slice = self.n0 = None
        self.last_n = 0
        self.sent = self.skipped = self.prerolled = 0

    def begin(self, t_slice):
        """The slice starts at this host time (frame 0 of the file is due at the index nearest to it)."""
        self.t_slice, self.n0 = t_slice, None

    def index(self, n):
        """File frame of the wire index n."""
        return 0 if self.n0 is None else min(max(n - self.n0, 0), len(self.milli) - 1)

    def slice_at(self):
        """Host time of the index the slice starts on (None before it is known)."""
        return None if self.n0 is None else self.t_first + (self.n0 - 1) / self.hz

    def line(self, now, token, arm_id, interval_ms):
        """-> wire text, or None when this sample has gone out already."""
        if self.t_first is None:
            self.t_first = now
        n = 1 + int(round((now - self.t_first) * self.hz))
        if n <= self.last_n:
            return None
        if self.last_n and n > self.last_n + 1:
            self.skipped += n - self.last_n - 1
        self.last_n = n
        if self.t_slice is not None and self.n0 is None:
            self.n0 = max(1 + int(round((self.t_slice - self.t_first) * self.hz)), 1)
        k = self.index(n)
        if self.n0 is None or n < self.n0:
            self.prerolled += 1
        self.sent += 1
        return raw_line(token, arm_id, interval_ms, n, self.milli[k])


def after_run(before_line, after_line, tolerate_skips=0):
    """COM:CUE? after the run -> (record, dirty dict). Clean: soft, bound, bad zero, one prime, no skips,
    no frame dropped for its index (dups), none withheld after a prime (held), no run ended by the
    firmware at the arm window or an arm limit (clip)."""
    row = fields(after_line)
    dirty = {k: int(row.get(k, 0)) for k in ("soft", "bound", "bad", "dups", "held", "clip") if int(row.get(k, 0))}
    if int(row.get("primes", 0)) != 1:
        dirty["primes"] = int(row.get("primes", 0))
    if int(row.get("skips", 0)) > tolerate_skips:
        dirty["skips"] = int(row.get("skips", 0))
    return {"cue_before": before_line.strip(), "cue_after": after_line.strip()}, dirty
