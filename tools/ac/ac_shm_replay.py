r"""ac_shm_replay.py: play an ACRAW1 recording (real AC data from the plugin or ac_rawrec.py) back into the three pages under a
TEST prefix (never the real "Local\acpmf_": refused), at the recording's own sample times, in its OWN process (HIGH priority,
power throttling off). Every physics copy is written as recorded (body,
then packetId); nothing is resampled, filled or invented: a gap in the recording is a gap here. The graphics status follows
the recording.
Protocol (for the runner): prints one JSON "loaded" line, waits for "go" on stdin, plays, prints one JSON summary line
(worst lateness, writes). Without --wait-go it plays at once.
  python ac_shm_replay.py REC.acraw --prefix Local\stewart_acrep_ [--start S] [--secs S] [--wait-go]
"""
import argparse, ctypes, json, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ac_layout as L, ac_win as W


def load(path, start=0.0, secs=0.0):
    hdr, recs = L.read_rec(path)
    raw = [r for r in recs if r["type"] == L.REC_RAW]
    if not raw: raise SystemExit("no raw samples in %s" % path)
    t0 = raw[0]["t"]
    sel = [r for r in raw if r["t"] - t0 >= start and (not secs or r["t"] - t0 < start + secs)]
    info = next((r["text"] for r in recs if r["type"] == L.REC_NOTE and r["text"].startswith("open")), "")
    return sel, info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec"); ap.add_argument("--prefix", default=r"Local\stewart_acrep_")
    ap.add_argument("--start", type=float, default=0.0); ap.add_argument("--secs", type=float, default=0.0)
    ap.add_argument("--wait-go", action="store_true"); ap.add_argument("--csv", default="")
    a = ap.parse_args()
    if a.prefix.lower() == L.REAL_PREFIX.lower(): sys.exit("refused: the real AC page names are never written")
    sel, info = load(a.rec, a.start, a.secs)
    W.set_priority(W.HIGH); tp = W.no_power_throttling()
    phys = W.Mapping(a.prefix + "physics", 4096, create=True); gfx = W.Mapping(a.prefix + "graphics", 1024, create=True)
    sta = W.Mapping(a.prefix + "static", 2048, create=True)
    def wstr(off, s, n): sta.write(off, s.encode("utf-16-le")[: 2 * (n - 1)].ljust(2 * n, b"\0"))
    wstr(L.STATIC_SM, "replay", 15); wstr(L.STATIC_AC, "acraw", 15); wstr(L.STATIC_CAR, os.path.basename(a.rec)[:30], 33); wstr(L.STATIC_TRACK, "replay", 33)
    blobs = [(r["t"] - sel[0]["t"], bytes(r["phys"]), r["status"]) for r in sel]
    gaps = sorted((b[0] - x[0]) * 1000.0 for x, b in zip(blobs, blobs[1:]))
    print(json.dumps({"replay": "loaded", "samples": len(blobs), "span_s": round(blobs[-1][0], 3), "src_gap_max_ms": round(gaps[-1], 2) if gaps else None,
                      "info": info, "throttle_opt_out": tp, "prefix": a.prefix}), flush=True)
    if a.wait_go:
        line = sys.stdin.readline().strip()
        if line != "go": print(json.dumps({"replay": "not started", "got": line}), flush=True); return 1
    t0 = time.perf_counter(); worst = 0.0; late = []; n = 0
    for rel, b, st in blobs:
        due = t0 + rel
        while True:
            d = due - time.perf_counter()
            if d <= 0: break
            time.sleep(d - 0.001 if d > 0.0015 else 0)
        lt = (time.perf_counter() - due) * 1000.0; worst = max(worst, lt)
        if a.csv: late.append((rel, lt))
        gfx.write(L.GFX_STATUS, ctypes.c_int32(st if st >= 0 else 2))
        phys.write(4, b[4:]); phys.write(0, b[:4]); n += 1
    if a.csv:
        with open(a.csv, "w") as f:
            f.write("t,late_ms\n"); [f.write("%.4f,%.3f\n" % x) for x in late]
    time.sleep(0.5)
    print(json.dumps({"replay": "done", "writes": n, "secs": round(time.perf_counter() - t0, 3), "worst_late_ms": round(worst, 3)}), flush=True)
    for m in (phys, gfx, sta): m.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
