r"""ac_rawrec.py: the raw-stream recorder without the app. READ-ONLY on Assetto Corsa's pages (default the real
"Local\acpmf_" names; never written, never created, AC is never started or stopped): polls the physics page about every
1 ms in its own process (HIGH priority, power throttling off), keeps a copy only when packetId changed and two copies around
it agree (the plugin's rule), and writes every new sample to an ACRAW1 file (ac_layout.py; the plugin's own format) plus a
note per status change. Ends after --secs, on Ctrl-C, or when STOP_REC appears beside the output. Prints a JSON summary
(MEASURED: raw rate, arrival gaps, packetId skips, torn copies, AC status seen).
  python ac_rawrec.py --out caps\X.acraw --secs 300 [--wait 600]
"""
import argparse, ctypes, json, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ac_layout as L, ac_win as W


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True); ap.add_argument("--secs", type=float, default=300.0)
    ap.add_argument("--prefix", default=L.REAL_PREFIX); ap.add_argument("--wait", type=float, default=0.0, help="wait up to S s for the page")
    ap.add_argument("--priority", choices=("high", "normal", "below"), default="high")
    a = ap.parse_args()
    W.set_priority({"high": W.HIGH, "normal": 0x20, "below": W.BELOW_NORMAL}[a.priority]); W.no_power_throttling()
    t_w = time.time(); phys = None
    while phys is None:
        try: phys = W.Mapping(a.prefix + "physics", L.PHYS_BYTES)
        except FileNotFoundError:
            if time.time() - t_w > a.wait: print(json.dumps({"error": "no page %sphysics" % a.prefix})); return 2
            time.sleep(1.0)
    try: gfx = W.Mapping(a.prefix + "graphics", 256)
    except FileNotFoundError: gfx = None
    info = {}
    try:
        sta = W.Mapping(a.prefix + "static", 400); raw = sta.read()
        ws = lambda o, n: raw[o:o + 2 * n].decode("utf-16-le", "replace").split("\0", 1)[0]
        info = {"sm": ws(L.STATIC_SM, 15), "ac": ws(L.STATIC_AC, 15), "car": ws(L.STATIC_CAR, 33), "track": ws(L.STATIC_TRACK, 33)}; sta.close()
    except FileNotFoundError: pass
    stop_file = os.path.join(os.path.dirname(os.path.abspath(a.out)), "STOP_REC")
    f = open(a.out, "wb"); t0 = time.perf_counter(); f.write(L.header(t0))
    f.write(L.record(L.REC_NOTE, t0, 0, -1, 0, ("open %s" % json.dumps(info)).encode()[:580]))
    n = torn = skips = back = g20 = g50 = 0; last_pid = None; last_t = None; gmax = 0.0; pgap = 0.0; last_poll = None
    status_seen = {}; last_status = None; buf = []
    pid_addr = phys.p
    while True:
        t = time.perf_counter()
        if t - t0 > a.secs or os.path.exists(stop_file): break
        if last_poll is not None: pgap = max(pgap, (t - last_poll) * 1000.0)
        last_poll = t
        st = gfx.i32(L.GFX_STATUS) if gfx else -1
        if st != last_status:
            buf.append(L.record(L.REC_NOTE, t, 0, st, 0, ("status %s" % L.STATUS.get(st, st)).encode())); last_status = st
        p1 = ctypes.c_int32.from_address(pid_addr).value
        if last_pid is None or p1 != last_pid:
            c1 = phys.read(0, L.PHYS_BYTES); p2 = ctypes.c_int32.from_address(pid_addr).value
            c2 = phys.read(0, L.PHYS_BYTES); p3 = ctypes.c_int32.from_address(pid_addr).value
            ta = time.perf_counter()
            if p1 == p2 == p3 and c1 == c2 and int.from_bytes(c1[:4], "little", signed=True) == p1:
                if last_pid is not None:
                    d = p1 - last_pid; gap = (ta - last_t) * 1000.0
                    if d > 1: skips += d - 1
                    if d <= 0: back += 1
                    gmax = max(gmax, gap); g20 += gap >= 20.0; g50 += gap >= 50.0
                last_pid, last_t = p1, ta; n += 1
                status_seen[L.STATUS.get(st, st)] = status_seen.get(L.STATUS.get(st, st), 0) + 1
                buf.append(L.record(L.REC_RAW, ta, p1, st, n, c1))
            else: torn += 1
        if len(buf) >= 64: f.write(b"".join(buf)); buf = []
        time.sleep(0.0007)
    f.write(b"".join(buf)); f.close(); phys.close()
    span = (last_t - t0) if last_t else 0.0
    print(json.dumps({"out": a.out, "info": info, "samples": n, "span_s": round(time.perf_counter() - t0, 2),
                      "rate_hz": round(n / (time.perf_counter() - t0), 1), "gap_max_ms": round(gmax, 2), "gaps_ge_20ms": g20, "gaps_ge_50ms": g50,
                      "pid_skips": skips, "pid_back": back, "torn": torn, "poll_gap_max_ms": round(pgap, 2), "status_samples": status_seen,
                      "label": "MEASURED"}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
