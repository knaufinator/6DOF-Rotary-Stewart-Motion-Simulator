"""perf_load.py: repeatable CPU / GPU / frame-time load for the desktop app (stage 1 benchmark, APP_PERFORMANCE_PLAN.md).

Launches ITS OWN copy of the app on a private control port (default 8781, never 8770), with the given working directory
(its own settings, ini and recordings), drives it into fixed states through the control API, and measures each state
over a fixed window:
  - process CPU (GetProcessTimes) and the busiest threads (GetThreadTimes), in % of one core
  - GPU engine use of the process (performance counter "\\GPU Engine(pid_<pid>_*)\\Utilization Percentage")
  - update() rate (frame_count), draw rate and per-phase frame times (control verb `perf`)
No hardware: the R14 link is only ever opened on the simulated board (port "capture:<file>"); no COM port is opened.
Motion is a capture playback of a synthetic recording into a SIL entity. The app is quit with the `quit` verb at the end.

Usage: python perf_load.py --exe <stewart-platform.exe> --workdir <dir> [--port 8781] [--seconds 10] [--out file]
       [--states 1,2,3,4,5] [--latency 200]
States: 1 idle, no link; 2 simulated board link open (PCB Status panel showing); 3 as 2 + motion (capture playback of a
synthetic lap, SIL entity); 4 as 3, main window minimized; 5 as 3 with the Data Streams Spectrogram tab and the Dynamics
window shown. Extra: 3u as 3 with another window in front (the app visible but not focused), when focus can be changed.
"""
import argparse, ctypes, ctypes.wintypes as wt, json, math, os, socket, statistics, struct, subprocess, sys, time

RIG_BUSY = os.environ.get("STEWART_RIG_BUSY", "")   # a file that marks a live rig session (optional)
user32 = ctypes.WinDLL("user32", use_last_error=True)
kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)


# ── control API ─────────────────────────────────────────────────────
class Ctl:
    def __init__(self, port):
        if port == 8770:
            raise SystemExit("refusing port 8770 (the live app)")
        self.port = port

    def call(self, cmd, args=None, timeout=20.0):
        req = {"id": 1, "cmd": cmd}
        if args is not None:
            req["args"] = args
        with socket.create_connection(("127.0.0.1", self.port), timeout=timeout) as s:
            s.sendall((json.dumps(req) + "\n").encode())
            buf = b""
            while not buf.endswith(b"\n"):
                d = s.recv(65536)
                if not d:
                    break
                buf += d
        r = json.loads(buf.decode("utf-8", "replace") or "{}")
        if not r.get("ok"):
            raise RuntimeError("%s: %s" % (cmd, r.get("error")))
        return r.get("result", {})


# ── Win32: times, threads, windows ─────────────────────────────────
class FILETIME(ctypes.Structure):
    _fields_ = [("lo", wt.DWORD), ("hi", wt.DWORD)]


def _ft(f):
    return ((f.hi << 32) | f.lo) / 1e7


def _nominal_hz():
    try:
        import winreg
        k = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DESCRIPTION\System\CentralProcessor\0")
        return float(winreg.QueryValueEx(k, "~MHz")[0]) * 1e6
    except Exception:
        return 2.0e9


CPU_HZ = _nominal_hz()


def process_cpu_s(handle):
    """CPU seconds of the process from its cycle count (QueryProcessCycleTime) at the nominal clock.
    GetProcessTimes is tick-sampled (15.6 ms) and badly undercounts a thread that runs in short bursts between vsync waits."""
    cyc = ctypes.c_ulonglong()
    kernel32.QueryProcessCycleTime(wt.HANDLE(handle), ctypes.byref(cyc))
    return cyc.value / CPU_HZ


class THREADENTRY32(ctypes.Structure):
    _fields_ = [("dwSize", wt.DWORD), ("cntUsage", wt.DWORD), ("th32ThreadID", wt.DWORD), ("th32OwnerProcessID", wt.DWORD),
                ("tpBasePri", wt.LONG), ("tpDeltaPri", wt.LONG), ("dwFlags", wt.DWORD)]


kernel32.CreateToolhelp32Snapshot.restype = wt.HANDLE
kernel32.OpenThread.restype = wt.HANDLE
kernel32.OpenProcess.restype = wt.HANDLE


def thread_times(pid):
    """{tid: (cpu seconds, description)} for every thread of pid."""
    out = {}
    snap = kernel32.CreateToolhelp32Snapshot(0x4, 0)  # TH32CS_SNAPTHREAD
    te = THREADENTRY32(); te.dwSize = ctypes.sizeof(te)
    ok = kernel32.Thread32First(snap, ctypes.byref(te))
    while ok:
        if te.th32OwnerProcessID == pid:
            h = kernel32.OpenThread(0x0800 | 0x0040, False, te.th32ThreadID)  # QUERY_LIMITED_INFORMATION | QUERY_INFORMATION
            if h:
                cyc = ctypes.c_ulonglong()
                if kernel32.QueryThreadCycleTime(wt.HANDLE(h), ctypes.byref(cyc)):
                    desc = ""
                    try:
                        p = ctypes.c_wchar_p()
                        if kernel32.GetThreadDescription(h, ctypes.byref(p)) >= 0 and p.value:
                            desc = p.value
                    except Exception:
                        pass
                    out[te.th32ThreadID] = (cyc.value / CPU_HZ, desc)
                kernel32.CloseHandle(h)
        ok = kernel32.Thread32Next(snap, ctypes.byref(te))
    kernel32.CloseHandle(snap)
    return out


WNDENUMPROC = ctypes.WINFUNCTYPE(wt.BOOL, wt.HWND, wt.LPARAM)


def main_window(pid):
    found = []

    def cb(h, _):
        p = wt.DWORD()
        user32.GetWindowThreadProcessId(h, ctypes.byref(p))
        if p.value == pid and user32.IsWindowVisible(h):
            buf = ctypes.create_unicode_buffer(256)
            user32.GetWindowTextW(h, buf, 256)
            if buf.value.startswith("Stewart Platform Controller"):
                found.append(h)
        return True
    user32.EnumWindows(WNDENUMPROC(cb), 0)
    return found[0] if found else None


def window_state(hwnd):
    return {"minimized": bool(user32.IsIconic(hwnd)), "foreground": user32.GetForegroundWindow() == hwnd}


def try_focus(hwnd):
    """Bring our own window to the front (no synthetic input). Returns True when it is the foreground window."""
    if user32.IsIconic(hwnd):
        user32.ShowWindow(hwnd, 9)  # SW_RESTORE
    for _ in range(3):
        user32.BringWindowToTop(hwnd)
        user32.SetForegroundWindow(hwnd)
        try:
            user32.SwitchToThisWindow(hwnd, True)
        except Exception:
            pass
        time.sleep(0.3)
        if user32.GetForegroundWindow() == hwnd:
            return True
    return False


# ── GPU counter (PowerShell, runs alongside the window) ────────────
GPU_PS = r"""
$ErrorActionPreference='SilentlyContinue'
$s = Get-Counter "\GPU Engine(pid_{pid}_*)\Utilization Percentage" -SampleInterval 1 -MaxSamples {n}
$tot = @{{}}
foreach ($set in $s) {{ foreach ($c in $set.CounterSamples) {{ $e = ($c.InstanceName -split 'engtype_')[1]; if (-not $tot.ContainsKey($e)) {{ $tot[$e] = 0.0 }}; $tot[$e] += $c.CookedValue }} }}
$o = @{{}}; foreach ($k in $tot.Keys) {{ $o[$k] = $tot[$k] / [math]::Max(1, $s.Count) }}
$o | ConvertTo-Json -Compress
"""


def start_gpu(pid, n):
    return subprocess.Popen(["powershell", "-NoProfile", "-NonInteractive", "-Command", GPU_PS.format(pid=pid, n=n)],
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)


def finish_gpu(p):
    try:
        out, _ = p.communicate(timeout=60)
        d = json.loads(out.strip() or "{}")
        return d if isinstance(d, dict) else {}
    except Exception:
        return {}


# ── synthetic recording (a lap-like six-axis signal, 100 Hz, 120 s) ──
REC_NAME = "PERF synthetic lap"


def ensure_recording(workdir):
    rdir = os.path.join(workdir, "recordings")
    man = os.path.join(rdir, "manifest.json")
    if os.path.exists(man):
        with open(man) as f:
            names = [m["name"] if isinstance(m, dict) else m for m in json.load(f)]
        if REC_NAME in names:
            return
        raise SystemExit("workdir has other recordings; use an empty workdir")
    os.makedirs(rdir, exist_ok=True)
    rate, dur = 100.0, 120.0
    n = int(rate * dur) + 1
    with open(os.path.join(rdir, "000.bin"), "wb") as f:   # legacy format: int count + RecordSample {double t; float in[6]}
        f.write(struct.pack("<i", n))
        for i in range(n):
            t = i / rate
            v = []
            for a in range(6):
                f1, f2, f3 = 0.11 + 0.03 * a, 0.7 + 0.2 * a, 2.3 + 0.5 * a
                x = 30 * math.sin(2 * math.pi * f1 * t) + 10 * math.sin(2 * math.pi * f2 * t + a) + 3 * math.sin(2 * math.pi * f3 * t)
                if a == 2 and int(t / 7) % 2:  # a heave step every 7 s
                    x += 12
                v.append(max(-60.0, min(60.0, x)))
            f.write(struct.pack("<d6f", t, *v))
    with open(man, "w") as f:
        json.dump([{"name": REC_NAME, "sample_rate_hz": rate, "created_time": 0, "source": "synthetic-perf"}], f)


# ── one measured window ─────────────────────────────────────────────
def measure(ctl, label, pid, hproc, hwnd, seconds, ncpu):
    time.sleep(1.5)  # settle after the state change
    gpu = start_gpu(pid, seconds)
    time.sleep(1.0)  # Get-Counter's first sample needs ~1 s to start
    ctl.call("perf_reset")
    s0 = ctl.call("status"); th0 = thread_times(pid); c0 = process_cpu_s(hproc); w0 = time.perf_counter()
    ws0 = window_state(hwnd)
    time.sleep(seconds - 1.0)
    el = time.perf_counter() - w0
    c1 = process_cpu_s(hproc); th1 = thread_times(pid); s1 = ctl.call("status"); pf = ctl.call("perf")
    ws1 = window_state(hwnd)
    g = finish_gpu(gpu)
    cpu = (c1 - c0) / el * 100.0
    thr = []
    for tid, (t1, desc) in th1.items():
        if tid in th0:
            thr.append(((t1 - th0[tid][0]) / el * 100.0, tid, desc))
    thr.sort(reverse=True)
    ph = pf.get("phases_ms", {})
    return {
        "label": label, "seconds": round(el, 1),
        "minimized": ws0["minimized"] and ws1["minimized"], "foreground": ws0["foreground"] and ws1["foreground"],
        "cpu_core_pct": round(cpu, 2), "cpu_machine_pct": round(cpu / ncpu, 2),
        "threads": [(round(p, 2), tid, d) for p, tid, d in thr[:5]],
        "gpu_pct": round(sum(g.values()), 1), "gpu": {k: round(v, 1) for k, v in g.items() if v >= 0.05},
        "update_hz": round((s1["frame_count"] - s0["frame_count"]) / el, 1), "draw_hz": round(pf.get("draw_hz", 0), 1),
        "fps_field": round(s1.get("fps", 0), 1),
        "phases": {k: (round(v["mean"], 3), round(v["p95"], 3), round(v["max"], 3)) for k, v in ph.items()},
        "max_tick_interval_ms": round(pf.get("max_tick_interval_ms", 0), 1),
    }


def latency(ctl, n):
    """Request -> reply time on one open connection (blocking socket, TCP_NODELAY): the app's own latency.
    (A Python socket with a timeout adds a ~15 ms select() wait on Windows, so Ctl.call is not used here.)"""
    out = {}
    s = socket.create_connection(("127.0.0.1", ctl.port))
    s.settimeout(None)
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    try:
        for cmd in ("ping", "status"):
            ms = []
            req = (json.dumps({"id": 1, "cmd": cmd}) + "\n").encode()
            for _ in range(n):
                t = time.perf_counter()
                s.sendall(req); buf = b""
                while not buf.endswith(b"\n"):
                    d = s.recv(65536)
                    if not d:
                        raise RuntimeError("connection closed")
                    buf += d
                ms.append((time.perf_counter() - t) * 1000.0)
                time.sleep(0.003)  # spread the calls over the tick phase
            out[cmd] = (round(statistics.median(ms), 2), round(max(ms), 2))
    finally:
        s.close()
    return out


def table(rows, lat):
    L = []
    L.append("%-34s %5s %5s %7s %7s %6s %6s %6s  %-23s %-23s %-23s %-23s %7s  %s" % (
        "state", "min", "fg", "cpu%1c", "gpu%", "upd/s", "draw/s", "maxgap", "update ms mean/p95/max", "ui_build ms", "gl_draw ms",
        "swap ms", "drain", "busiest threads %core (tid)"))
    for r in rows:
        f = lambda k: "%.2f/%.2f/%.2f" % r["phases"].get(k, (0, 0, 0))
        L.append("%-34s %5s %5s %7.2f %7.1f %6.1f %6.1f %6.1f  %-23s %-23s %-23s %-23s %7.3f  %s" % (
            r["label"], "yes" if r["minimized"] else "no", "yes" if r["foreground"] else "no", r["cpu_core_pct"], r["gpu_pct"],
            r["update_hz"], r["draw_hz"], r["max_tick_interval_ms"], f("update"), f("ui_build"), f("gl_draw"), f("swap"),
            r["phases"].get("control_drain", (0, 0, 0))[0], " ".join("%.1f(%d)" % (p, t) for p, t, _ in r["threads"][:4])))
    L.append("")
    L.append("gpu per engine: " + "; ".join("%s: %s" % (r["label"].split()[0], r["gpu"]) for r in rows))
    if lat:
        L.append("")
        L.append("control API latency, ms (median / max over N calls each):")
        for k, v in lat.items():
            L.append("  %-12s ping %s / %s   status %s / %s" % (k, v["ping"][0], v["ping"][1], v["status"][0], v["status"][1]))
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exe", required=True); ap.add_argument("--workdir", required=True)
    ap.add_argument("--port", type=int, default=8781); ap.add_argument("--seconds", type=int, default=10)
    ap.add_argument("--states", default="1,2,3,3u,4,5"); ap.add_argument("--latency", type=int, default=0)
    ap.add_argument("--out", default=""); ap.add_argument("--label", default="")
    a = ap.parse_args()
    if a.port == 8770:
        raise SystemExit("refusing port 8770")
    while os.path.exists(RIG_BUSY):
        print("RIG_BUSY present; waiting 60 s", flush=True); time.sleep(60)
    os.makedirs(a.workdir, exist_ok=True)
    # Same start every run: no saved layout / panel state from an earlier run (state 5 leaves Dynamics floating).
    for f in ("stewart_imgui.ini", "stewart_settings.json"):
        p = os.path.join(a.workdir, f)
        if os.path.exists(p):
            os.remove(p)
    ensure_recording(a.workdir)
    ctl = Ctl(a.port)
    try:
        ctl.call("ping", timeout=1.0)
        raise SystemExit("something already answers on port %d" % a.port)
    except (OSError, RuntimeError):
        pass
    env = dict(os.environ, STEWART_CTRL_PORT=str(a.port))
    env.pop("STEWART_DOCUMENTATION_MODE", None)
    proc = subprocess.Popen([a.exe], cwd=a.workdir, env=env)
    hproc = kernel32.OpenProcess(0x1000, False, proc.pid)
    ncpu = os.cpu_count() or 1
    rows, lat = [], {}
    try:
        for _ in range(100):
            try:
                ctl.call("ping", timeout=1.0); break
            except Exception:
                time.sleep(0.2)
        hwnd = None
        for _ in range(50):
            hwnd = main_window(proc.pid)
            if hwnd: break
            time.sleep(0.2)
        if not hwnd:
            raise RuntimeError("main window not found")
        states = a.states.split(",")
        try_focus(hwnd)
        time.sleep(2.0)
        if "1" in states:
            rows.append(measure(ctl, "1 idle, no link", proc.pid, hproc, hwnd, a.seconds, ncpu))
        if a.latency:
            try_focus(hwnd); time.sleep(0.5)
            lat["focused?" if user32.GetForegroundWindow() != hwnd else "focused"] = latency(ctl, a.latency)
        ctl.call("r14_open", {"port": "capture:perf-sim.log", "token_auto": True, "sim_build": 37, "sim_homing": "39"})
        if "2" in states:
            rows.append(measure(ctl, "2 sim link open, PCB panel", proc.pid, hproc, hwnd, a.seconds, ncpu))
        recs = ctl.call("recordings_list")["recordings"]
        idx = [r["index"] for r in recs if r["name"] == REC_NAME][0]
        ctl.call("play", {"index": idx, "loop": True})
        time.sleep(3.0)  # past the start ramp
        if "3" in states:
            try_focus(hwnd)
            rows.append(measure(ctl, "3 motion (playback), visible", proc.pid, hproc, hwnd, a.seconds, ncpu))
        if "3u" in states or a.latency:
            # Another window in front: our own console / the shell; we cannot pick one, so minimise-restore
            # without activation (SW_SHOWNOACTIVATE) after focusing the desktop shell window.
            user32.SetForegroundWindow(user32.GetShellWindow())
            time.sleep(0.5)
            if user32.GetForegroundWindow() == hwnd:
                user32.ShowWindow(hwnd, 6)          # SW_MINIMIZE (activates the next window)
                time.sleep(0.5)
                user32.ShowWindow(hwnd, 4)          # SW_SHOWNOACTIVATE
                time.sleep(0.5)
            if "3u" in states:
                rows.append(measure(ctl, "3u motion, visible, not focused", proc.pid, hproc, hwnd, a.seconds, ncpu))
            if a.latency:
                key = "unfocused" if user32.GetForegroundWindow() != hwnd else "unfocused?(fg)"
                lat[key] = latency(ctl, a.latency)
        if "4" in states or a.latency:
            user32.ShowWindow(hwnd, 6)              # SW_MINIMIZE
            time.sleep(1.0)
            if "4" in states:
                rows.append(measure(ctl, "4 motion, minimized", proc.pid, hproc, hwnd, a.seconds, ncpu))
            if a.latency:
                lat["minimized"] = latency(ctl, a.latency)
            user32.ShowWindow(hwnd, 9)              # SW_RESTORE
            time.sleep(1.0)
        if "5" in states:
            ctl.call("ui_set", {"data_tab": "Spectrogram", "panels": {"dynamics": True, "data": True}})
            try_focus(hwnd)
            rows.append(measure(ctl, "5 motion, spectrogram + dynamics", proc.pid, hproc, hwnd, a.seconds, ncpu))
        ctl.call("stop")
        ctl.call("motion", {"on": False})
        ctl.call("r14_close")
    finally:
        try:
            ctl.call("quit", timeout=5.0)
        except Exception as e:
            print("quit failed:", e)
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            print("app did not exit after quit; terminating our own instance pid", proc.pid)
            proc.terminate()
    hdr = ("perf_load %s  exe=%s  port=%d  window=%d s  cpus=%d  %s\n"
           "cpu%%1c: %% of one core from cycle counts at the nominal %.0f MHz; gpu%%: sum over engines of the process; "
           "upd/s draw/s: update() ticks and drawn frames per second; maxgap: longest tick-to-tick gap (ms); phase ms: mean/p95/max") % (
        a.label, a.exe, a.port, a.seconds, ncpu, time.strftime("%Y-%m-%d %H:%M:%S"), CPU_HZ / 1e6)
    txt = hdr + "\n" + table(rows, lat) + "\n"
    print(txt)
    if a.out:
        with open(a.out, "w") as f:
            f.write(txt)
            f.write("\nraw:\n" + json.dumps({"rows": rows, "latency": lat}, indent=1) + "\n")


if __name__ == "__main__":
    main()
