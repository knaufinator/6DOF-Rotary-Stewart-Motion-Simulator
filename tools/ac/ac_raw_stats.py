r"""ac_raw_stats.py: what an ACRAW1 recording (plugin STEWART_AC_REC, or ac_rawrec.py) holds. MEASURED from the file.
  raw     : samples, rate, per-second minimum, arrival-gap percentiles / max, gaps >= 20 / 50 ms, packetId skips, AC status,
            speed range (is the car moving)
  frames  : (plugin recordings) frames handed to the app: rate, tick-index steps (1 = consecutive), REPEATS (the same raw
            sample handed over twice: must be 0), NEWEST (every frame carries the newest raw sample recorded before it:
            must be all), and the percent recomputed here from the raw copy with the plugin's scaling (ac_scale.py) against
            the percent the plugin handed over (max error)
  sat     : share of frames at +-100 % per axis (the plugin's clamp)
  python ac_raw_stats.py FILE.acraw [--inv surge,sway,...] [--json OUT]
"""
import argparse, json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ac_layout as L, ac_scale as S


def pct(v, p):
    return round(v[min(len(v) - 1, int(p * len(v)))], 2) if v else None


def analyze(path, inv=None):
    hdr, recs = L.read_rec(path)
    raw = [r for r in recs if r["type"] == L.REC_RAW]; fr = [r for r in recs if r["type"] == L.REC_FRAME]
    notes = [(round(r["t"] - hdr["t0"], 3), r["text"]) for r in recs if r["type"] == L.REC_NOTE]
    out = {"file": path, "label": "MEASURED", "header": hdr, "notes": notes[:40], "notes_n": len(notes)}
    if raw:
        t = [r["t"] for r in raw]; span = t[-1] - t[0]
        gaps = sorted((b - a) * 1000.0 for a, b in zip(t, t[1:]))
        per_s = {}
        for x in t: per_s[int(x - t[0])] = per_s.get(int(x - t[0]), 0) + 1
        full = [per_s.get(s, 0) for s in range(int(span))] or [len(t)]
        pid = [r["pid"] for r in raw]; d = [b - a for a, b in zip(pid, pid[1:])]
        st = {}
        for r in raw: st[L.STATUS.get(r["status"], r["status"])] = st.get(L.STATUS.get(r["status"], r["status"]), 0) + 1
        sp = [r["phys"].speedKmh for r in raw]
        out["raw"] = {"n": len(raw), "span_s": round(span, 2), "rate_hz": round((len(raw) - 1) / span, 2) if span > 0 else None,
                      "min_1s": min(full), "rate_hz_active": round(sum(g < 50 for g in gaps) / (sum(g for g in gaps if g < 50) / 1000.0), 2) if gaps else None, "gap_p50_ms": pct(gaps, 0.5), "gap_p99_ms": pct(gaps, 0.99), "gap_max_ms": round(gaps[-1], 2) if gaps else None,
                      "gaps_ge_20ms": sum(g >= 20 for g in gaps), "gaps_ge_50ms": sum(g >= 50 for g in gaps),
                      "pid_step_1": sum(x == 1 for x in d), "pid_skipped": sum(x - 1 for x in d if x > 1), "pid_back": sum(x <= 0 for x in d),
                      "status": st, "speed_kmh_max": round(max(sp), 1), "moving_frac": round(sum(s > 10 for s in sp) / len(sp), 3)}
    if fr:
        t = [r["t"] for r in fr]; span = t[-1] - t[0]
        ks = [r["n"] for r in fr]; kd = {}
        for a, b in zip(ks, ks[1:]): kd[b - a] = kd.get(b - a, 0) + 1
        pids = [r["pid"] for r in fr]
        repeats = sum(1 for a, b in zip(pids, pids[1:]) if a == b)
        # NEWEST: in file order, the last raw record before each frame record
        newest_ok = newest_n = 0; last_raw = None; err = 0.0; by_pid = {}
        for r in recs:
            if r["type"] == L.REC_RAW: last_raw = r; by_pid[r["pid"]] = r
            elif r["type"] == L.REC_FRAME and last_raw is not None:
                newest_n += 1; newest_ok += last_raw["pid"] == r["pid"]
                src = by_pid.get(r["pid"])
                if src is not None:
                    p_, _ = S.scale(src["phys"], inv=inv)
                    err = max(err, max(abs(a - b) for a, b in zip(p_, r["pct"])))
        sat = [round(sum(abs(r["pct"][i]) >= 99.9 for r in fr) / len(fr), 4) for i in range(6)]
        late = sorted((r["t"] - (hdr["t0"] if False else 0)) for r in fr)
        out["frames"] = {"n": len(fr), "span_s": round(span, 2), "rate_hz": round((len(fr) - 1) / span, 2) if span > 0 else None,
                         "k_steps": {str(k): v for k, v in sorted(kd.items())}, "repeats": repeats,
                         "newest": "%d/%d" % (newest_ok, newest_n), "newest_all": newest_ok == newest_n,
                         "pct_recompute_max_err": round(err, 6), "sat_frac_surge_sway_heave_roll_pitch_yaw": sat,
                         "age_at_frame_ms_max": round(max((r["t"] - r["t_raw"]) * 1000.0 for r in fr), 2),
                         "resync": sum(1 for r in fr if r["flags"] & 4)}
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("file"); ap.add_argument("--inv", default=""); ap.add_argument("--json", default="")
    a = ap.parse_args()
    r = analyze(a.file, S.parse_inv(a.inv))
    s = json.dumps(r, indent=1, default=str); print(s)
    if a.json: open(a.json, "w").write(s)
