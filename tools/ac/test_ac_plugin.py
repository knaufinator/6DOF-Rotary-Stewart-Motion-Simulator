r"""test_ac_plugin.py: the built plugin_ac_raw.dll against ac_synth.py (TEST prefix, never the real pages), through its
exports (as the app's PluginManager / InputStreamStage call them): init, process() at ~60 Hz on one thread,
stream_read every ~1 ms on another, get_stats, shutdown. With STEWART_AC_REC the plugin's own recording is then checked
by ac_raw_stats.py. MEASURED on this PC; the source is SYNTHETIC.
Pass: frames at ~100/s; every t_src_us a whole 10 ms step; consecutive steps except across the injected stall / pause; seq
+1 each; no frame carries a sample older than the newest (recording NEWEST all); 0 repeats; the percent equals the Python
recompute; raw rate ~333/s measured by the plugin; a RESYNC frame after each stall.
  python test_ac_plugin.py --dll ...\plugins\plugin_ac_raw.dll --out DIR [--secs 20]
"""
import argparse, ctypes as C, json, os, subprocess, sys, threading, time
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H)
import ac_raw_stats


class Ctx(C.Structure):
    _fields_ = [("timestamp", C.c_double), ("dt", C.c_double), ("frame_number", C.c_int), ("sample_rate", C.c_float),
                ("output", C.c_float * 6), ("raw_input", C.c_float * 6)]
class Smp(C.Structure):
    _fields_ = [("struct_size", C.c_uint32), ("flags", C.c_uint32), ("seq", C.c_uint64), ("t_arrival_s", C.c_double),
                ("t_src_us", C.c_uint64), ("output", C.c_float * 6), ("raw_input", C.c_float * 6)]
class Inf(C.Structure):
    _fields_ = [("struct_size", C.c_uint32), ("reserved", C.c_uint32), ("t_now_s", C.c_double), ("overruns", C.c_uint64),
                ("pending", C.c_uint64), ("last_seq", C.c_uint64)]
class Stat(C.Structure):
    _fields_ = [("name", C.c_char_p), ("value", C.c_double), ("text", C.c_char_p)]
assert C.sizeof(Smp) == 80 and C.sizeof(Inf) == 40


def stats(dll):
    arr = (Stat * 64)(); n = dll.stewart_plugin_get_stats(arr, 64, C.sizeof(Stat))
    return {arr[i].name.decode(): (arr[i].text.decode() if arr[i].text else arr[i].value) for i in range(min(n, 64))}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--dll", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--secs", type=float, default=20.0); ap.add_argument("--prefix", default=r"Local\stewart_acsimT_")
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    rec = os.path.join(a.out, "plugin.acraw")
    os.environ["STEWART_AC_SHM_PREFIX"] = a.prefix; os.environ["STEWART_AC_REC"] = rec
    syn = subprocess.Popen([sys.executable, os.path.join(H, "ac_synth.py"), "--prefix", a.prefix, "--secs", str(a.secs),
                            "--stall-at", "8", "--stall-ms", "300", "--pause-at", "14", "--pause-s", "1.0"], stdout=subprocess.PIPE, text=True)
    print(syn.stdout.readline().strip(), flush=True)
    dll = C.CDLL(a.dll)
    dll.stewart_plugin_init.argtypes = [C.c_float]; dll.stewart_plugin_process.argtypes = [C.POINTER(Ctx)]
    dll.stewart_plugin_stream_read.argtypes = [C.c_void_p, C.c_int, C.c_int, C.POINTER(Inf), C.c_int]
    dll.stewart_plugin_set_param.argtypes = [C.c_char_p, C.c_float]
    for k in ("sway_inv", "yaw_inv"): dll.stewart_plugin_set_param(k.encode(), 1.0)   # the synthetic truth -1,..,-1
    assert dll.stewart_plugin_init(100.0) == 0
    got = []; stop = threading.Event()
    def reader():
        buf = (Smp * 64)(); inf = Inf()
        while not stop.is_set():
            n = dll.stewart_plugin_stream_read(buf, 64, 80, C.byref(inf), 40)
            th = time.perf_counter()
            for i in range(max(0, n)):
                s = buf[i]; got.append((th, s.seq, s.flags, s.t_src_us, tuple(s.output)))
            time.sleep(0.001)
    th = threading.Thread(target=reader, daemon=True); th.start()
    ctx = Ctx(); t_end = time.time() + a.secs + 1.0; n_proc = 0
    while time.time() < t_end and syn.poll() is None:
        dll.stewart_plugin_process(C.byref(ctx)); n_proc += 1; time.sleep(1 / 60.0)
    st = stats(dll); stop.set(); th.join(); dll.stewart_plugin_shutdown()
    print(syn.stdout.read().strip(), flush=True)
    seq = [g[1] for g in got]; src = [g[3] for g in got]
    steps = {}
    for x, y in zip(src, src[1:]): d = (y - x) // 10000; steps[d] = steps.get(d, 0) + 1
    hgap = sorted((b[0] - a_[0]) * 1000 for a_, b in zip(got, got[1:]) if (b[3] - a_[3]) == 10000)
    span = got[-1][0] - got[0][0] if got else 0
    r = {"label": "MEASURED (synthetic source)", "frames": len(got), "rate_hz": round((len(got) - 1) / span, 2) if span else None,
         "seq_consecutive": all(y == x + 1 for x, y in zip(seq, seq[1:])), "src_whole_10ms": all(s % 10000 == 0 for s in src),
         "src_steps": {str(k): v for k, v in sorted(steps.items())}, "resync_frames": sum(1 for g in got if g[2] & 4),
         "host_gap_p50_ms": round(hgap[len(hgap) // 2], 2) if hgap else None, "host_gap_p99_ms": round(hgap[int(0.99 * len(hgap))], 2) if hgap else None,
         "host_gap_max_ms": round(hgap[-1], 2) if hgap else None, "process_calls": n_proc,
         "plugin_stats": {k: st[k] for k in ("rx_total", "accepted", "raw_gap_max_ms", "raw_gaps_over_20ms", "raw_gaps_over_50ms", "pid_skips",
                                             "torn", "ticks", "ticks_empty", "ticks_missed", "tick_late_max_ms", "poll_gap_max_ms", "car", "track",
                                             "rec_written", "rec_dropped", "stream_overruns") if k in st}}
    rs = ac_raw_stats.analyze(rec, (0, 1, 0, 0, 0, 1)); r["recording"] = {"raw": rs.get("raw"), "frames": rs.get("frames"), "notes": rs.get("notes")}
    raw_hz = rs["raw"]["rate_hz_active"]
    checks = {"rate_95_101": r["rate_hz"] is not None and 90.0 <= r["rate_hz"] <= 101.0, "seq": r["seq_consecutive"], "whole_10ms": r["src_whole_10ms"],
              "steps_mostly_1": steps.get(1, 0) >= 0.97 * max(1, len(got) - 1), "resync_after_stalls": r["resync_frames"] >= 3,
              "newest_all": rs["frames"]["newest_all"], "repeats_0": rs["frames"]["repeats"] == 0,
              "pct_recompute": rs["frames"]["pct_recompute_max_err"] < 1e-3, "raw_rate_330": 320.0 <= raw_hz <= 340.0,
              "rec_dropped_0": st.get("rec_dropped") == 0}
    r["checks"] = checks; r["ok"] = all(checks.values())
    json.dump(r, open(os.path.join(a.out, "test_ac_plugin.json"), "w"), indent=1)
    print(json.dumps(r, indent=1)); return 0 if r["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
