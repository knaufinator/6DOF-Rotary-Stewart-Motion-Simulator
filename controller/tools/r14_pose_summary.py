#!/usr/bin/env python3
"""One line per r14_pose_run.py result under a folder; --csv also writes summary.csv there."""
import csv
import json
import sys
from pathlib import Path


def g(d, *path, default=None):
    for key in path:
        if not isinstance(d, dict) or key not in d or d[key] is None:
            return default
        d = d[key]
    return d


def row(path):
    r = json.loads((path / "result.json").read_text())
    m, t = r.get("measured", {}), r.get("tune", {})
    out = {"run": path.name, "status": "PASS" if r["status"].startswith("PASS") else "STOP",
           "kind": r.get("profile"), "amp_deg": r.get("amp_deg"), "hz": r.get("hz"),
           "rate": t.get("rate"), "lp_hz": t.get("lp_hz"), "q": t.get("lp_q"), "interp": int(bool(t.get("interp"))),
           "div": t.get("div"), "slew": t.get("slew_mm_s"), "lead_ms": t.get("lead_ms"), "lead_tau_ms": t.get("lead_tau_ms"), "stream_ms": r.get("stream_ms"), "interval_ms": r.get("interval_ms"),
           "peak_deg_s": g(m, "command_peak_rate_deg_s"), "peak_acc": g(m, "command_peak_accel_deg_s2"),
           "lag_in_ms": g(m, "fw_lag_ms", "transport_and_hold"), "lag_filt_ms": g(m, "fw_lag_ms", "filter"),
           "lag_rate_ms": g(m, "fw_lag_ms", "rate_cap"), "lag_fw_ms": g(m, "fw_lag_ms", "total"),
           "lag_cam_ms": g(m, "camera", "lag_ms"), "cam_after_fw_ms": g(m, "camera", "lag_after_engine_ms"),
           "fw_gain": g(m, "fw_stages", "pos", "over_command"), "cam_gain": g(m, "camera", "over_command"),
           "cam_over_fw": g(m, "camera", "over_engine"), "cam_fit_rms": g(m, "camera", "fit_rms_deg"),
           "cam_err_rms": g(m, "camera", "error_vs_ideal_rms_deg"), "cam_off": g(m, "camera", "offset_deg"),
           "fw_err_rms_p": g(m, "fw_error_vs_ideal_pulses", "rms"), "ripple_pps": g(m, "fw_rate_ripple_pps", "rms"),
           "issued_max_pps": g(m, "fw_issued_rate_pps", "max"),
           "sat": g(r, "pose_counters", "sat"), "clamp": g(r, "pose_counters", "clamp"), "ik_max_us": g(r, "pose_counters", "ik_max"),
           "home_deg": g(r, "camera_after", "relative_deg"), "end_count": g(r, "final", "pos"),
           "alarms": g(r, "final_board", "alarms"), "abort": r.get("abort_reason") or r.get("error")}
    for i, e in enumerate(m.get("edges", [])[:2]):
        out[f"e{i}_cam_after_fw_t50_ms"] = e.get("camera_t50_after_engine_ms")
        for src in ("camera", "fw_pos", "fw_want"):
            for key in ("delay_ms", "t50_ms", "rise_ms", "settle_ms", "overshoot_pct", "peak_speed_deg_s", "final_error_deg"):
                out[f"e{i}_{src}_{key}"] = g(e, src, key)
    return out


def fmt(v):
    if isinstance(v, float):
        return f"{v:.3g}" if abs(v) < 1000 else f"{v:.0f}"
    return "" if v is None else str(v)


def main():
    root = Path(sys.argv[1])
    pattern = sys.argv[2] if len(sys.argv) > 2 and not sys.argv[2].startswith("--") else "run-*"
    rows = [row(p) for p in sorted(root.glob(pattern)) if (p / "result.json").exists()]
    if not rows:
        return 1
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    if "--csv" in sys.argv:
        with open(root / "summary.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
    shown = [k for k in keys if any(r.get(k) not in (None, "") for r in rows)]
    if "--cols" in sys.argv:
        wanted = sys.argv[sys.argv.index("--cols") + 1].split(",")
        shown = ["run"] + [k for k in shown if any(k.startswith(w) for w in wanted)]
    for r in rows:
        print(" | ".join(f"{k}={fmt(r.get(k))}" for k in shown if r.get(k) not in (None, "")))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
