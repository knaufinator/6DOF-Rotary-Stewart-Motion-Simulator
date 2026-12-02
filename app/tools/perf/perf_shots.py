"""perf_shots.py: screenshots of the main states of ITS OWN app instance (private port, simulated board only), for checking
that the panels still look right after the stage 1 changes. Usage: perf_shots.py --exe <exe> --workdir <dir> --out <dir>
States: idle (PCB Status column, link closed), sim link open, motion + console, Data Streams Spectrogram / Time-Series,
Dynamics, unfocused (background redraw), and a screenshot taken while unfocused must still be a fresh frame."""
import argparse, json, os, subprocess, time
import perf_load as P


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exe", required=True); ap.add_argument("--workdir", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--port", type=int, default=8782)
    a = ap.parse_args()
    if a.port == 8770:
        raise SystemExit("refusing port 8770")
    if os.path.exists(P.RIG_BUSY):
        raise SystemExit("RIG_BUSY present")
    os.makedirs(a.out, exist_ok=True)
    for f in ("stewart_imgui.ini", "stewart_settings.json"):
        p = os.path.join(a.workdir, f)
        if os.path.exists(p):
            os.remove(p)
    P.ensure_recording(a.workdir)
    ctl = P.Ctl(a.port)
    env = dict(os.environ, STEWART_CTRL_PORT=str(a.port)); env.pop("STEWART_DOCUMENTATION_MODE", None)
    proc = subprocess.Popen([a.exe], cwd=a.workdir, env=env)
    log = []
    try:
        for _ in range(100):
            try:
                ctl.call("ping", timeout=1.0); break
            except Exception:
                time.sleep(0.2)
        hwnd = None
        while not hwnd:
            hwnd = P.main_window(proc.pid); time.sleep(0.2)
        P.try_focus(hwnd); time.sleep(2.5)

        def shot(name):
            path = os.path.join(a.out, name + ".png")
            r = ctl.call("screenshot", {"path": path})
            pf = ctl.call("perf")
            log.append((name, r.get("frame_count"), round(pf["update_hz"], 1), round(pf["draw_hz"], 1), pf["window"]["focused"]))
            print(name, log[-1], flush=True)

        shot("01_idle_pcb_closed")
        ctl.call("r14_open", {"port": "capture:perf-sim.log", "token_auto": True, "sim_build": 37, "sim_homing": "39"})
        time.sleep(2.0)
        shot("02_sim_link_open")
        recs = ctl.call("recordings_list")["recordings"]
        idx = [r["index"] for r in recs if r["name"] == P.REC_NAME][0]
        ctl.call("console_rate", {"rate": 2})
        ctl.call("play", {"index": idx, "loop": True})
        ctl.call("ui_set", {"panels": {"console": True}})
        time.sleep(4.0)
        shot("03_motion_console")
        ctl.call("ui_set", {"data_tab": "Spectrogram"})
        time.sleep(6.0)
        shot("04_spectrogram")
        ctl.call("ui_set", {"data_tab": "Time-Series"})
        time.sleep(2.0)
        shot("05_timeseries")
        ctl.call("ui_set", {"layout": "dynamics"})
        time.sleep(3.0)
        shot("06_dynamics_layout")
        ctl.call("ui_set", {"layout": "data"})
        ctl.call("ui_set", {"data_tab": "Spectrogram"})
        time.sleep(1.0)
        # Unfocused: the shell in front; wait past the 2 s full-rate hold, then a screenshot must still be fresh.
        P.user32.SetForegroundWindow(P.user32.GetShellWindow()); time.sleep(0.5)
        if P.user32.GetForegroundWindow() == hwnd:
            P.user32.ShowWindow(hwnd, 6); time.sleep(0.5); P.user32.ShowWindow(hwnd, 4); time.sleep(0.5)
        time.sleep(4.0)
        ctl.call("perf_reset"); time.sleep(3.0)
        pf = ctl.call("perf")
        print("unfocused before shot:", round(pf["update_hz"], 1), round(pf["draw_hz"], 1), pf["window"]["focused"], flush=True)
        f0 = ctl.call("status")["frame_count"]
        shot("07_unfocused_fresh")
        ctl.call("stop"); ctl.call("motion", {"on": False}); ctl.call("r14_close")
    finally:
        try:
            ctl.call("quit", timeout=5.0)
        except Exception as e:
            print("quit failed:", e)
        proc.wait(timeout=30)
    with open(os.path.join(a.out, "shots.json"), "w") as f:
        json.dump(log, f, indent=1)


if __name__ == "__main__":
    main()
