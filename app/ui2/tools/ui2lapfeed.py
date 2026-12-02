r"""ui2lapfeed.py (UI2 round 5, TEST ONLY; a copy of g33\engine\tools\from_scratchpad\ac_rate_feed.py): replays the recorded
Assetto Corsa lap (BMW M3 E30, Nordschleife, 300 s, AC-20261125-1238.acraw) for the UI2 scenarios, so graphs show a real drive.
Original note: a game-like AC physics page at a CHOSEN write rate for the app's CPU measurement.
Real recorded AC data (ACRAW1) is played on its own time axis; at every tick of the current rate the newest recorded sample at
that time is written with a fresh packetId (a game writing its page at that rate). TEST prefix only (the real Local\acpmf_ is
refused). One process for the whole run (the app's plugin keeps the pages mapped): stdin lines "hz <N>" change the rate
(0 = paused: no writes), "quit" ends. Waits on a high-resolution waitable timer (absolute schedule, no spin).
  python ac_rate_feed.py REC.acraw [--prefix Local\stewart_perf_] [--hz 0]
"""
import argparse, bisect, ctypes, ctypes.wintypes as wt, json, sys, threading, time
import os
TOOLS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "tools", "ac")   # ac_layout.py, ac_win.py
sys.path.insert(0, TOOLS)
import ac_layout as L, ac_win as W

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
    ap = argparse.ArgumentParser()
    ap.add_argument("rec", nargs="?", default=os.path.join(os.environ.get("STEWART_TEST_DATA", "."), "ac", "caps", "AC-20261125-1238.acraw")); ap.add_argument("--hz", type=float, default=0.0)
    ap.add_argument("--prefix", default=r"Local\stewart_perf_")
    a = ap.parse_args()
    if a.prefix.lower() == L.REAL_PREFIX.lower(): sys.exit("refused: the real AC page names are never written")
    hdr, recs = L.read_rec(a.rec)
    raw = [r for r in recs if r["type"] == L.REC_RAW]
    t0r = raw[0]["t"]; ts = [r["t"] - t0r for r in raw]; span = ts[-1]
    blobs = [bytearray(r["phys"]) for r in raw]
    phys = W.Mapping(a.prefix + "physics", 4096, create=True); gfx = W.Mapping(a.prefix + "graphics", 1024, create=True)
    sta = W.Mapping(a.prefix + "static", 2048, create=True)
    def wstr(off, s, n): sta.write(off, s.encode("utf-16-le")[: 2 * (n - 1)].ljust(2 * n, b"\0"))
    wstr(L.STATIC_SM, "perf", 15); wstr(L.STATIC_AC, "acraw", 15); wstr(L.STATIC_CAR, "perf-feed", 33); wstr(L.STATIC_TRACK, "replay", 33)
    gfx.write(L.GFX_STATUS, ctypes.c_int32(2))
    timer = k32.CreateWaitableTimerExW(None, None, 2, 0x1F0003)
    state["hz"] = a.hz
    threading.Thread(target=reader, daemon=True).start()
    print(json.dumps({"feed": "ready", "samples": len(raw), "span_s": round(span, 1), "prefix": a.prefix}), flush=True)
    pid = 1; tplay = 0.0; gen = -1; n = 0; start = 0.0; writes = 0
    while not state["quit"]:
        hz = state["hz"]
        if hz <= 0:
            time.sleep(0.05); gen = -1; continue
        if gen != state["gen"]:
            gen = state["gen"]; start = time.perf_counter(); n = 0; base = tplay
        period = 1.0 / hz
        due = start + n * period
        d = due - time.perf_counter()
        if d > 0:
            li = ctypes.c_longlong(-int(d * 1e7))
            if k32.SetWaitableTimer(wt.HANDLE(timer), ctypes.byref(li), 0, None, None, False):
                k32.WaitForSingleObject(wt.HANDLE(timer), 1000)
        tplay = (base + n * period) % span
        i = max(0, bisect.bisect_right(ts, tplay) - 1)
        b = blobs[i]; pid += 1
        b[0:4] = int(pid).to_bytes(4, "little", signed=True)
        phys.write(4, bytes(b[4:])); phys.write(0, bytes(b[:4])); n += 1; writes += 1
    gfx.write(L.GFX_STATUS, ctypes.c_int32(0))
    print(json.dumps({"feed": "done", "writes": writes}), flush=True)


if __name__ == "__main__":
    sys.exit(main())
