r"""designer_walk.py: the UI designer's own regression walk (NOT a naive test): for each task, the scenario, the clicks a user who
reads the screen would make on the current layout, a screenshot after every step, and the judge's verdict.
  python designer_walk.py <round-folder-name> [task ids...]
Writes shots\<round>\<task>_<n>.png and shots\<round>\walk.txt.
"""
import json, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
SHOTS = os.path.join(os.path.dirname(HERE), "shots")
PY = sys.executable

# step: ("click", x, y) | ("scroll", x, y, dy) | ("wait", ms) | ("feed", hz)
PLANS = {
    # round 8 layout (UI2 round 6): status card 300 px in EVERY state, action row y=347; automatic line fixed; tiles y=521;
    # "Change in Settings >" (973,422); +5 (974,661); Settings: auto-home (230,263); Adjust: smoothing y=331, return y=562
    "T01": [],
    # APP48: a board setting is taken between runs: STOP first (the switch says so while the rig follows)
    "T31": [("click", 990, 38), ("wait", 3500), ("click", 973, 422), ("wait", 700), ("click", 230, 263), ("wait", 2500)],
    "T06": [("click", 990, 38), ("wait", 2000)],
    "T21": [("click", 390, 347), ("wait", 1500), ("rect", "autohome_later"), ("wait", 1500), ("click", 339, 347), ("wait", 1500)],
    "T02": [("click", 390, 347), ("wait", 1500), ("rect", "autohome_later"), ("wait", 1500), ("click", 339, 347), ("wait", 15000)],
    "T03": [("click", 339, 347), ("wait", 11000)],
    "T09": [], "T22": [], "T30": [], "T34": [],
    "T05": [],
    "T10": [("physical", "motor-power-cycle"), ("wait", 16000), ("click", 339, 347), ("wait", 5000)],
    "T32": [], "T23": [], "T27": [],
    "T04": [("click", 974, 661), ("wait", 3000)],
    "T07": [("click", 339, 347), ("wait", 5000)],
    "T11": [("click", 360, 347), ("wait", 6000)],
    "T12": [("click", 359, 208), ("wait", 5000)],
    "T29": [],
    "T08": [("click", 742, 347), ("wait", 1500), ("rect", "autohome_later"), ("wait", 1500), ("click", 339, 347), ("wait", 2500), ("rect", "home_below"), ("wait", 2000)],
    "T26": [("click", 339, 347), ("wait", 2500), ("rect", "home_below"), ("wait", 15000), ("click", 339, 347), ("wait", 5000)],
    "T13": [("click", 85, 188), ("wait", 600), ("click", 698, 284), ("wait", 3000)],
    "T14": [("click", 85, 188), ("wait", 600), ("click", 477, 693), ("wait", 3000)],
    "T15": [("click", 85, 188), ("wait", 600), ("click", 774, 390), ("wait", 1200), ("click", 416, 331), ("wait", 3000)],
    "T35": [("click", 85, 188), ("wait", 600), ("click", 774, 390), ("wait", 1200), ("click", 558, 331), ("wait", 3500), ("scroll", 600, 500, -10), ("rect", "undo"), ("wait", 3000)],
    "T16": [("click", 85, 188), ("wait", 600), ("click", 573, 390), ("wait", 1200), ("click", 700, 562), ("wait", 3000)],
    "T17": [("click", 635, 521), ("wait", 800), ("click", 436, 163), ("wait", 2500)],
    "T28": [("click", 635, 521), ("wait", 800), ("click", 532, 163), ("wait", 2500)],
    "T33": [("click", 635, 521), ("wait", 800), ("click", 436, 163), ("wait", 2500)],
    "T25": [("click", 973, 422), ("wait", 700), ("click", 230, 171), ("wait", 1500)],
    "T18": [("click", 990, 38), ("wait", 3500), ("click", 85, 398), ("wait", 600), ("click", 230, 263), ("wait", 2500)],
    "T24": [("click", 85, 328), ("wait", 800), ("click", 560, 392), ("wait", 2000)],
    "T19": [("click", 85, 398), ("wait", 600), ("scroll", 600, 400, -10), ("wait", 600), ("rect", "export_logs"), ("wait", 3000)],   # APP48: Settings is longer (pause choice)
    "T20": [("click", 85, 328), ("wait", 800), ("click", 289, 392), ("wait", 800), ("click", 339, 424), ("wait", 1300), ("click", 469, 505), ("wait", 2000)],
    "B01": [("click", 85, 258), ("wait", 800)],
}


def run(*a):
    return subprocess.run([PY, "-I"] + list(a), cwd=HERE, capture_output=True, text=True).stdout.strip()


def main():
    if HERE not in sys.path: sys.path.insert(0, HERE)   # python -I does not put the script's folder on the path
    rnd = sys.argv[1]; ids = sys.argv[2:] or list(PLANS)
    if ids == ["first"]:   # the first screen of every scenario only (to plan the clicks of a new layout)
        out = os.path.join(SHOTS, rnd); os.makedirs(out, exist_ok=True)
        import ui2scenario as U
        for sc in U.SCENARIOS:
            run("ui2scenario.py", "start", sc); run("ui2drive.py", "screenshot", os.path.join(out, "scenario_%s.png" % sc))
        run("ui2scenario.py", "stop"); return
    out = os.path.join(SHOTS, rnd); os.makedirs(out, exist_ok=True)
    with open(os.path.join(HERE, "tasks.json")) as f: tasks = {t["id"]: t for t in json.load(f)["tasks"]}
    log = open(os.path.join(out, "walk.txt"), "a")
    for tid in ids:
        t = tasks[tid]; plan = PLANS[tid]
        run("ui2scenario.py", "start", t["scenario"])
        n = 0; clicks = 0
        run("ui2drive.py", "screenshot", os.path.join(out, "%s_%d.png" % (tid, n)))
        for st in plan:
            if st[0] == "click": run("ui2drive.py", "click", str(st[1]), str(st[2])); clicks += 1
            elif st[0] == "physical": run("ui2scenario.py", "physical", st[1])
            elif st[0] == "scroll": run("ui2drive.py", "scroll", str(st[1]), str(st[2]), str(st[3]))
            elif st[0] == "rect":   # round 6: click the centre of a control the app reports (below-the-fold controls)
                import ui2scenario as U
                time.sleep(0.4); r = U.auto(U.load()["auto_port"], {"cmd": "truth"})["app"]["rects"][st[1]]
                run("ui2drive.py", "click", str(int((r[0] + r[2]) / 2)), str(int((r[1] + r[3]) / 2))); clicks += 1
            elif st[0] == "wait": time.sleep(st[1] / 1000.0); n += 1; run("ui2drive.py", "screenshot", os.path.join(out, "%s_%d.png" % (tid, n)))
        verdict = run("ui2scenario.py", "judge", tid).splitlines()[-1]
        line = "%s %s clicks=%d budget=%d | %s" % (time.strftime("%H:%M:%S"), tid, clicks, t["budget"], verdict)
        print(line, flush=True); log.write(line + "\n"); log.flush()
    run("ui2scenario.py", "stop")


if __name__ == "__main__":
    main()

