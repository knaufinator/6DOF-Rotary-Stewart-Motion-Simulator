"""Loads every r14_pose_run.py result under an evidence folder and derives the requested-vs-actual figures of the report."""
import csv
import json
import math
from pathlib import Path

PPD = 694.4445  # pulses per degree at the arm


def g(d, *path, default=None):
    for key in path:
        if not isinstance(d, dict) or key not in d or d[key] is None:
            return default
        d = d[key]
    return d


def count(r, name):
    """One pose-stage counter of the run as an int (the board reports them as text)."""
    v = g(r, "pose_counters", name)
    return None if v is None else int(float(v))


def setting_key(r):
    t = r["tune"]
    lead = float(t.get("lead_ms") or 0.0)
    tau = float(t.get("lead_tau_ms") or 0.0) if lead > 0 else 0.0
    return (bool(t["interp"]), float(r["stream_ms"]), float(r["interval_ms"]), float(t["lp_hz"]), lead, tau)


def setting_name(key):
    interp, stream, interval, lp, lead, tau = key
    parts = [f"interpolate over {interval:g} ms" if interp else "hold", f"stream {stream:g} ms"]
    parts.append(f"low-pass {lp:g} Hz" if lp > 0 else "no low-pass")
    parts.append(f"lead {lead:g} ms (rate smoothing {tau:g} ms)" if lead > 0 else "no lead")
    return ", ".join(parts)


def common(name, r):
    t = r["tune"]
    return {
        "run": name, "num": name.split("-")[1], "fw": "rev 4" if "20:45:14" in r.get("version", "") else "rev 3",
        "status": r["status"], "utc": r.get("utc"), "key": setting_key(r), "kind": r["profile"],
        "rate": t["rate"], "cap_deg_s": t["rate"] / PPD, "window": t["window"], "tune_command": r.get("tune_command"),
        "sat": count(r, "sat"), "clamp": count(r, "clamp"), "ik_us": count(r, "ik_us"), "ik_max_us": count(r, "ik_max"),
        "home_deg": g(r, "camera_after", "relative_deg"), "end_count": int(float(g(r, "final", "pos", default=0))),
        "alarms": g(r, "final_board", "alarms"), "alarms_armed": g(r, "board_armed", "alarms"),
        "cam_noise": g(r, "camera_enabled", "noise_deg"), "enable_shift": g(r, "camera_enabled", "enable_shift_deg"),
        "detect": g(r, "measured", "camera_detection_ratio"),
        "cam_max": g(r, "measured", "camera_max_deg"), "cam_min": g(r, "measured", "camera_min_deg"),
        "fw_max_pos": g(r, "measured", "fw_max_pos"), "fw_min_pos": g(r, "measured", "fw_min_pos"),
        "issued_max": g(r, "measured", "fw_issued_rate_pps", "max"), "issued_p99": g(r, "measured", "fw_issued_rate_pps", "p99"),
        "stream_mean": g(r, "measured", "host_stream_ms", "mean"), "stream_std": g(r, "measured", "host_stream_ms", "std"),
        "stream_max": g(r, "measured", "host_stream_ms", "max"),
        "stage_mean_us": g(r, "measured", "stage_period_us", "mean"), "stage_std_us": g(r, "measured", "stage_period_us", "std"),
        "cam_sample_ms": g(r, "measured", "camera_sample_ms", "mean"),
        "pose_rejects": r.get("pose_rejects"), "abort": r.get("abort_reason") or r.get("error"),
        "hold_s": r.get("hold_s"),
    }


def sine(name, r):
    m = r["measured"]
    c = m["camera"]
    o = common(name, r)
    hz = float(r["hz"])
    period = 1000.0 / hz
    lag_cam, lag_after = c["lag_ms"], c["lag_after_engine_ms"]
    wrapped = lag_cam < 0
    if wrapped:  # the fit of this run landed one period early
        lag_cam += period
        lag_after += period
    o.update({
        "hz": hz, "amp_nominal": r["amp_deg"], "req_amp": m["command_amp_deg"], "req_peak": m["command_peak_rate_deg_s"],
        "req_accel": m["command_peak_accel_deg_s2"], "req_peak_pps": m["command_peak_rate_pps"],
        "eng_amp": m["fw_stages"]["pos"]["amp_pulses"] / PPD, "eng_gain": m["fw_stages"]["pos"]["over_command"],
        "arm_amp": c["amp_deg"], "arm_gain": c["over_command"], "arm_over_eng": c["over_engine"],
        "arm_peak": c["peak_rate_deg_s"], "arm_offset": c["offset_deg"],
        "lag_in": m["fw_lag_ms"]["transport_and_hold"], "lag_filter": m["fw_lag_ms"]["filter"],
        "lag_eng": m["fw_lag_ms"]["total"], "lag_arm": lag_cam, "lag_arm_after_eng": lag_after, "wrapped": wrapped,
        "phase_arm": lag_cam * hz * 0.36,
        "arm_err_rms": c["error_vs_ideal_rms_deg"], "arm_err_max": c["error_vs_ideal_max_deg"], "arm_fit_rms": c["fit_rms_deg"],
        "eng_err_rms": m["fw_error_vs_ideal_pulses"]["rms"] / PPD, "eng_err_max": m["fw_error_vs_ideal_pulses"]["max"] / PPD,
        "ripple": m["fw_rate_ripple_pps"]["rms"],
    })
    return o


def steps(name, r):
    m = r["measured"]
    o = common(name, r)
    o.update({"step_deg": m["command_step_deg"], "swing": bool(r.get("swing")), "edges": []})
    for e in m["edges"]:
        c, p, w = e["camera"], e["fw_pos"], e["fw_want"]
        size = abs(c["to_deg"] - c["from_deg"])
        o["edges"].append({
            "t": c["edge_s"], "from": c["from_deg"], "to": c["to_deg"], "size": size,
            "ramp_ms": size / o["cap_deg_s"] * 1000.0,
            "eng_delay": p["delay_ms"], "eng_t50": p["t50_ms"], "eng_rise": p["rise_ms"], "eng_settle": p["settle_ms"],
            "eng_over": p["overshoot_pct"], "eng_peak": p["peak_speed_deg_s"], "eng_final": p["final_error_deg"],
            "want_over": w["overshoot_pct"],
            "arm_delay": c["delay_ms"], "arm_t50": c["t50_ms"], "arm_rise": c["rise_ms"], "arm_settle": c["settle_ms"],
            "arm_over": c["overshoot_pct"], "arm_peak": c["peak_speed_deg_s"], "arm_final": c["final_error_deg"],
            "band": c["settle_band_deg"], "arm_after_eng": e["camera_t50_after_engine_ms"],
        })
    return o


def load(ev):
    runs = []
    for p in sorted(Path(ev).glob("run-*")):
        f = p / "result.json"
        if not f.exists():
            continue
        r = json.loads(f.read_text())
        runs.append(sine(p.name, r) if r["profile"] == "sine" else steps(p.name, r))
    return runs


def settings(runs):
    """Settings in order of first use: id, key, name, runs."""
    out = {}
    for run in runs:
        out.setdefault(run["key"], []).append(run)
    return [{"id": f"S{i + 1:02d}", "key": k, "name": setting_name(k), "runs": v} for i, (k, v) in enumerate(out.items())]


def drive_model(rows):
    """First-order lag and pure delay of drive + arm + camera from sine rows without lead: (gain k, tau s, delay s, fit rms)."""
    best = None
    for n in range(50, 600):
        tau = n * 1e-4
        h = [1.0 / math.hypot(1.0, 2 * math.pi * r["hz"] * tau) for r in rows]
        k = sum(a * r["arm_over_eng"] for a, r in zip(h, rows)) / sum(a * a for a in h)
        err = sum((k * a - r["arm_over_eng"]) ** 2 for a, r in zip(h, rows))
        if best is None or err < best[0]:
            best = (err, k, tau)
    _, k, tau = best
    delays = [r["lag_arm_after_eng"] / 1000.0 - math.atan(2 * math.pi * r["hz"] * tau) / (2 * math.pi * r["hz"]) for r in rows]
    return k, tau, sum(delays) / len(delays), math.sqrt(best[0] / len(rows))


def trace(ev, run, t0, t1):
    """Requested, engine and arm traces of one run between t0 and t1 seconds of the profile, in degrees; arm_req is the request at the camera sample times."""
    base = Path(ev) / run
    eng, arm, req, arm_req = [], [], [], []
    with open(base / "capture.csv", newline="") as f:
        for row in csv.DictReader(f):
            t = float(row["run_t_s"])
            if t0 <= t <= t1:
                eng.append((t, float(row["engine_pos"]) / PPD))
                req.append((t, float(row["ideal_pulses"]) / PPD))
    with open(base / "camera-angle.csv", newline="") as f:
        for row in csv.DictReader(f):
            t = float(row["host_t_s"])
            if t0 <= t <= t1 and row["camera_deg_relative"] not in ("", "nan"):
                arm.append((t, float(row["camera_deg_relative"])))
                arm_req.append((t, float(row["ideal_deg"])))
    return {"req": req, "eng": eng, "arm": arm, "arm_req": arm_req}


def peaks(ev, run):
    """Extremes of the engine count and of the engine target over one run's capture, in degrees: (engine max, engine min, target max, target min)."""
    eng, want = [], []
    with open(Path(ev) / run / "capture.csv", newline="") as f:
        for row in csv.DictReader(f):
            eng.append(float(row["engine_pos"]) / PPD)
            want.append(float(row["want"]) / PPD)
    return max(eng), min(eng), max(want), min(want)
