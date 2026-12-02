r"""measure_ui2.py: CPU / GPU / wakes / memory of the new app (stewart-app.exe, D3D11, on demand) against the same UI on today's
path (stewart-app-gl.exe, GLFW + OpenGL 3, same on-demand loop), and the engine beside them. The method of the engine evidence
(g33\engine\tools\measure_engine.py: NtQuerySystemInformation snapshots; cycles / nominal clock / window = % of one core; context
switches per thread per second = wakes; working set, private bytes) plus the GPU engine counters of the process
(\GPU Engine(pid_<pid>*)\Utilization Percentage, summed over its engines, mean of 1 s samples).

  python -I measure_ui2.py --out DIR [--secs 30 --windows 3]

Cases (each on a fresh harness scenario, simulated board, the AC test feed under a test prefix):
  idle_drive     scenario ready (homed, following, the game not sending): the app open on Drive, nothing changing
  closed         the same with no app at all (the engine alone)
  live_1k        scenario streaming, the feed at 1000 writes/s (the AC plugin hands the engine <= 100 samples/s): the app on the
                 live plot (all six), 12 updates/s
  drive_1k       the same stream, the app on Drive (the Game data tile changes)
  min_1k         the same stream, the app minimized
"""
import argparse, json, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
# measure_engine.py (the engine evidence tool, not in the repository): its folder in STEWART_ENGINE_TOOLS.
if os.environ.get("STEWART_ENGINE_TOOLS"): sys.path.insert(0, os.environ["STEWART_ENGINE_TOOLS"])
sys.path.insert(0, HERE)
import measure_engine as M  # noqa: E402  (snap / window: the same method as the engine evidence)
import ui2scenario as U  # noqa: E402

BIN = U.BIN
user32 = M.user32


def gpu_pct(pid, secs):
    """Mean over 1 s samples of the summed GPU engine utilisation of the process (Windows performance counters)."""
    ps = ("$s = Get-Counter -Counter '\\GPU Engine(pid_%d_*)\\Utilization Percentage' -SampleInterval 1 -MaxSamples %d -ErrorAction SilentlyContinue; "
          "$v = @(); foreach ($x in $s) { $v += ($x.CounterSamples | Measure-Object -Property CookedValue -Sum).Sum }; "
          "if ($v.Count) { ($v | Measure-Object -Average).Average } else { -1 }") % (pid, int(secs))
    return subprocess.Popen(["powershell", "-NoProfile", "-Command", ps], stdout=subprocess.PIPE, text=True)


def measure(pid, secs, label):
    g = gpu_pct(pid, secs)
    r = M.window(pid, secs, label)
    try: r["gpu_pct"] = round(float(g.communicate(timeout=secs + 60)[0].strip() or -1), 3)
    except Exception: r["gpu_pct"] = None
    r.pop("per_thread_full", None)
    return r


def start_variant(st, exe, page, extra=()):
    args = [os.path.join(BIN, exe), "--engine-port", str(st["engine_port"]), "--engine-home", st["home"], "--start-page", page, "--size", "1100x780"] + list(extra)
    p = subprocess.Popen(args, env=U.engine_env(st), cwd=BIN)
    time.sleep(4.0)
    return p


def hwnd_of(pid):
    found = []
    import ctypes, ctypes.wintypes as wt
    @ctypes.WINFUNCTYPE(wt.BOOL, wt.HWND, wt.LPARAM)
    def cb(h, l):
        p = wt.DWORD(); user32.GetWindowThreadProcessId(h, ctypes.byref(p))
        if p.value == pid and user32.IsWindowVisible(h): found.append(h)
        return True
    user32.EnumWindows(cb, 0)
    return found[0] if found else None


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); ap.add_argument("--secs", type=float, default=30); ap.add_argument("--windows", type=int, default=3)
    ap.add_argument("--cases", default="idle_drive,closed,live_1k,drive_1k,min_1k")
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    rows = []
    out = open(os.path.join(a.out, "measure_ui2.txt"), "a")
    def log(r):
        rows.append(r); line = M.fmt(r) + "  gpu %s %%" % r.get("gpu_pct"); print(line, flush=True); out.write(line + "\n"); out.flush()
    for case in a.cases.split(","):
        scen = "ready" if case in ("idle_drive", "closed") else "streaming"
        U.cmd_start(scen)
        st = U.load()
        U.kill(st["app_pid"]); time.sleep(0.5)   # the harness's automation instance is replaced by plain instances
        if scen == "streaming": U.set_feed(st, 1000); time.sleep(2)
        eng = U.call(st["engine_port"], "engine_state")["result"]["pid"]
        variants = [("d3d", "stewart-app.exe"), ("gl", "stewart-app-gl.exe")] if case != "closed" else [("none", None)]
        for tag, exe in variants:
            p = None
            if exe:
                page = "live" if case == "live_1k" else "drive"
                p = start_variant(st, exe, page, ["--automation-port", str(st["auto_port"])] if tag == "d3d" else [])
                if case == "live_1k" and tag == "d3d":
                    pass   # round 2: the live graph opens on "All six"
                if case == "min_1k":
                    h = hwnd_of(p.pid)
                    if h: user32.ShowWindow(h, 6)   # SW_MINIMIZE
                time.sleep(3)
            for w in range(a.windows):
                f0 = None
                if tag == "d3d":
                    try: f0 = U.auto(st["auto_port"], {"cmd": "truth"})["frames"]
                    except OSError: f0 = None
                if p:
                    r = measure(p.pid, a.secs, "%s %s app #%d" % (case, tag, w + 1))
                    if f0 is not None:
                        f1 = U.auto(st["auto_port"], {"cmd": "truth"})["frames"]; r["frames_s"] = round((f1 - f0) / a.secs, 2)
                    r["case"] = case; r["variant"] = tag; r["who"] = "app"; log(r)
                re = M.window(eng, min(10, a.secs), "%s %s engine" % (case, tag)); re["case"] = case; re["variant"] = tag; re["who"] = "engine"; log(re)
            if p:
                p.kill(); p.wait(timeout=10)
        U.cmd_stop(quiet=True)
    with open(os.path.join(a.out, "measure_ui2.json"), "w") as f: json.dump(rows, f, indent=1)


if __name__ == "__main__":
    main()
