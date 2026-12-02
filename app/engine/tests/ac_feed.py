r"""ac_feed.py (TEST ONLY): a synthetic Assetto Corsa physics page at a chosen write rate, for the engine's M1 tests.

The drive of tools/ac/ac_synth.py (kinematically consistent, smooth), written on an absolute schedule with a high-resolution
waitable timer (no spin, like the measurement feed ac_rate_feed.py), under a TEST prefix only (the real "Local\acpmf_" is
refused). One process for the whole test (the plugin keeps the pages mapped). stdin lines: "hz <N>" (0 = paused: no writes,
the game "holds"), "quit". Prints {"feed": "ready"} once the pages exist and {"feed": "done", "writes": n} at the end.
  python -I ac_feed.py --prefix Local\stewart_engtest_123_ [--hz 100]
"""
import argparse, ctypes, ctypes.wintypes as wt, json, math, os, sys, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..", "..", "tools", "ac")))
import ac_layout as L, ac_win as W  # noqa: E402
import ac_synth as S  # noqa: E402

k32 = ctypes.WinDLL("kernel32", use_last_error=True)
k32.CreateWaitableTimerExW.restype = wt.HANDLE
state = {"hz": 0.0, "quit": False, "gen": 0}


def reader():
    for line in sys.stdin:
        p = line.split()
        if not p: continue
        if p[0] == "quit": break
        if p[0] == "hz": state["hz"] = float(p[1]); state["gen"] += 1
    state["quit"] = True


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--prefix", required=True); ap.add_argument("--hz", type=float, default=0.0)
    a = ap.parse_args()
    if a.prefix.lower() == L.REAL_PREFIX.lower(): sys.exit("refused: the real AC page names are never written")
    W.no_power_throttling()
    phys = W.Mapping(a.prefix + "physics", 4096, create=True); gfx = W.Mapping(a.prefix + "graphics", 1024, create=True)
    sta = W.Mapping(a.prefix + "static", 2048, create=True)
    def wstr(off, s, n): sta.write(off, s.encode("utf-16-le")[: 2 * (n - 1)].ljust(2 * n, b"\0"))
    wstr(L.STATIC_SM, "1.7", 15); wstr(L.STATIC_AC, "engine-test", 15); wstr(L.STATIC_CAR, "synthetic_car", 33); wstr(L.STATIC_TRACK, "synthetic_track", 33)
    gfx.write(L.GFX_STATUS, ctypes.c_int32(2))
    timer = k32.CreateWaitableTimerExW(None, None, 2, 0x1F0003)
    state["hz"] = a.hz
    threading.Thread(target=reader, daemon=True).start()
    print(json.dumps({"feed": "ready", "prefix": a.prefix}), flush=True)
    p = L.Physics(); pid = 0; gen = -1; n = 0; start = 0.0; writes = 0; t_play = 0.0; base = 0.0
    while not state["quit"]:
        hz = state["hz"]
        if hz <= 0:
            time.sleep(0.02); gen = -1; continue
        if gen != state["gen"]:
            gen = state["gen"]; start = time.perf_counter(); n = 0; base = t_play
        period = 1.0 / hz
        d = start + n * period - time.perf_counter()
        if d > 0:
            li = ctypes.c_longlong(-int(d * 1e7))
            if k32.SetWaitableTimer(wt.HANDLE(timer), ctypes.byref(li), 0, None, None, False):
                k32.WaitForSingleObject(wt.HANDLE(timer), 1000)
        t_play = base + n * period
        s = S.state(t_play, 1.0)
        p.velocity[:] = [0.0, s["vy"], s["v"]]
        p.accG[:] = [-s["sway"] / S.G, s["up"] / S.G, s["dv"] / S.G]
        p.roll = s["roll"]; p.pitch = s["pitch"]; p.heading = s["psi"]
        p.localAngularVel[:] = [0.0, s["psi_dot"], 0.0]
        p.localVelocity[:] = [0.0, 0.0, s["v"]]; p.speedKmh = s["v"] * 3.6
        pid += 1; p.packetId = pid
        b = bytes(p)
        phys.write(4, b[4:]); phys.write(0, b[:4])   # body first, packetId last
        gfx.write(L.GFX_ICURTIME, ctypes.c_int32(int(t_play * 1000)))
        n += 1; writes += 1
    gfx.write(L.GFX_STATUS, ctypes.c_int32(0))
    print(json.dumps({"feed": "done", "writes": writes}), flush=True)
    for m in (phys, gfx, sta): m.close()


if __name__ == "__main__":
    sys.exit(main())
