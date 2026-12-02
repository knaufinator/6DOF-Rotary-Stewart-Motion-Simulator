r"""lap_rms.py (UI2 round 5, judge tool): what the shipped Assetto Corsa profile does with a REAL lap.
Starts the 'streaming' scenario (the recorded lap: BMW M3 E30, Nordschleife, 300 s, replayed at 100 samples/s by ui2lapfeed.py),
lets the rig software follow it for --secs seconds, takes the cue trace (every game sample and the rig-line value the rig
controller's own motion code gave for it, debug_cue_trace) and replays it through the independent checker (ui2_cue_check.exe).
Prints the game / rig RMS and peak per motion, and the rig/game ratio. Writes evidence\round5\lap_rms.json. App-free.
  python -I lap_rms.py [--secs 300]
"""
import argparse, json, math, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ui2scenario as U  # noqa: E402

TOOL = os.path.join(os.path.dirname(HERE), "build-app", "Release", "testtools", "ui2_cue_check.exe")
AX = ["accel/brake (surge)", "cornering (sway)", "bumps (heave)", "lean (roll)", "nose (pitch)", "turning (yaw)"]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--secs", type=float, default=300.0); a = ap.parse_args()
    out = os.path.join(os.path.dirname(HERE), "evidence", "round5"); os.makedirs(out, exist_ok=True)
    U.cmd_start("streaming"); st = U.load()
    # the app is not needed: close it so it costs nothing (the engine and the feed keep running)
    try: U.auto(st["auto_port"], {"cmd": "quit"}, timeout=3)
    except OSError: pass
    t0 = time.time()
    while time.time() - t0 < a.secs: time.sleep(5)
    tr = U.call(st["engine_port"], "debug_cue_trace", {}, U.token(st), timeout=120)["result"]
    U.cmd_stop(quiet=True)
    path = os.path.join(out, "lap_trace.json")
    with open(path, "w") as f: json.dump(tr, f)
    rows = tr["rows"]
    pk_g = [max(abs(r[2 + i]) for r in rows) for i in range(6)]; pk_r = [max(abs(r[8 + i]) for r in rows) for i in range(6)]
    p = subprocess.run([TOOL, path], capture_output=True, text=True)
    res = json.loads(p.stdout.strip().splitlines()[-1])
    res["peak_game"] = [round(x, 2) for x in pk_g]; res["peak_rig"] = [round(x, 2) for x in pk_r]; res["secs"] = round((rows[-1][1] - rows[0][1]) / 1e6, 1) if rows else 0
    res["profile"] = {"gain_milli": tr["profile"]["cue"]["gain_milli"], "tilt": tr["profile"]["cue"]["tilt"]["level"],
                      "wash_hp_mhz": tr["profile"]["cue"]["washout"]["hp_mhz"], "cueax_lp": tr["profile"]["cue"]["cueax"]["lp_mhz"]}
    with open(os.path.join(out, "lap_rms.json"), "w") as f: json.dump(res, f, indent=1)
    print("samples %d over %.0f s; preview == independent replay: max diff %g" % (res["n"], res["secs"], res["max_abs_diff"]))
    print("%-22s %9s %9s %9s %9s %7s" % ("motion", "game RMS", "rig RMS", "game pk", "rig pk", "ratio"))
    for i in range(6):
        g, r = res["rms_game"][i], res["rms_rig"][i]
        print("%-22s %9.2f %9.3f %9.1f %9.2f %7.3f" % (AX[i], g, r, pk_g[i], pk_r[i], r / g if g > 1e-6 else 0))
    # round 5 (surge lost in builds 43-46): the game line per motion against the offline study of the SAME capture
    # (g33\cue1k\in\fr_lap_100_clean.txt: the plugin's scaler, inversion 0,1,0,1,0,0): surge must not be zero, and every
    # motion's game RMS must be within a factor 1.5 of the study's (an axis read from the wrong channel is off by far more).
    study = [25.03, 43.55, 17.89, 8.68, 12.26, 14.86]
    ok = res["rms_game"][0] > 5.0 and all(abs(math.log(max(1e-6, g) / s)) < math.log(1.5) for g, s in zip(res["rms_game"], study))
    print("game RMS vs the cue1k study (%s): %s" % (" ".join("%.1f/%.1f" % (g, s) for g, s in zip(res["rms_game"], study)), "OK" if ok else "MISMATCH"))
    return 0 if (p.returncode == 0 and ok) else 1


if __name__ == "__main__":
    sys.exit(main())
