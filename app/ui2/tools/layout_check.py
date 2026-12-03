r"""layout_check.py (UI2 judge tool; round 4, extended in round 5).
Part 1 (round 4): the persistent controls of the Drive page (STOP, the 'Change in Settings' link, the three tiles, the strength
slider) sit at the same pixels in every non-fault phase, so nothing jumps when a button appears or the phase changes. Fault phases
(motor diagram in the card) are listed separately; STOP must not move in any phase.
Part 2 (round 5): on Feel, Adjust and the game page no control moves when another appears (the Undo button after a change, the
copy confirm row): the controls are recorded before and after the change and compared. Feel must fit the window (the Turning row
fully visible). Part 3 (round 5): the return-to-the-middle time shown on the Adjust page and in the graph's explanation are the
same number, and equal the rig software's profile_get.return_s (one definition, ui2_return.h).
Part 5: on Drive and Rig in every steady phase, and on Rig with a rig controller waiting for approval (a made-up
one through the test seam) at 1100, 1000 and 900 px wide, no button covers another and none runs past its card's edge.
  python -I layout_check.py [--rig-only]
"""
import json, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ui2scenario as U  # noqa: E402

# Round 6: the alarm view, setup and bench are held to the same pixels as every other state (one status-card height).
STEADY = ["fresh", "needs_home", "ready", "streaming", "stopped", "data_lost_hold", "profile_mismatch", "bench_needs_home", "restarted",
          "fault_drive_alarm", "refused_unloaded_choice",
          # APP48: the board's own states
          "first_question", "motor_power_off", "paused", "old_firmware"]
FAULT = []
OUT = os.path.join(os.path.dirname(HERE), "shots", "layout")


def truth(st):
    return U.auto(st["auto_port"], {"cmd": "truth"})["app"]


def shot(st, name):
    U.auto(st["auto_port"], {"cmd": "screenshot", "path": os.path.join(OUT, name + ".png")})


def click(x, y, wait=1.0):
    subprocess.run([sys.executable, "-I", os.path.join(HERE, "ui2drive.py"), "click", str(int(x)), str(int(y))], check=True, capture_output=True)
    time.sleep(wait)


def center(r): return (r[0] + r[2]) / 2, (r[1] + r[3]) / 2


def same(a, b, keys):
    return [(k, a.get(k), b.get(k)) for k in keys if a.get(k) is None or b.get(k) is None or max(abs(x - y) for x, y in zip(a[k], b[k])) > 1]


def overlaps(where, t, bad):
    """Part 5: on the page as drawn, no button covers another and none runs past the edge of the card (window)
    it sits in. Until then only named controls were compared between states, never against each other, and the Rig page was
    never visited with a controller waiting for approval (the Approve button sat under "Technical details >")."""
    b = t.get("buttons") or []
    for x in b:
        if x[3] > x[6] + 1 or x[1] < x[5] - 1: bad.append((where, "button past its card's edge: %r" % x[0], x[1:5], x[5:7]))
    for i in range(len(b)):
        for j in range(i + 1, len(b)):
            p, q = b[i], b[j]
            if min(p[3], q[3]) - max(p[1], q[1]) > 1 and min(p[4], q[4]) - max(p[2], q[2]) > 1:
                bad.append((where, "buttons overlap: %r and %r" % (p[0], q[0]), p[1:5], q[1:5]))
    return len(b)


def button(t, label):
    for x in t.get("buttons") or []:
        if x[0] == label: return x
    return None


def to_page(st, label, wait=2.0):
    b = button(truth(st), label)
    if b: click((b[1] + b[3]) / 2, (b[2] + b[4]) / 2, wait)
    return b is not None


# A made-up rig controller (never opened; listed through the test seam): the first-connection line with its Approve button.
FAKE_BOARD = [{"serial": "LAYOUTCHECK00001"}]


def rig_page(st, where, bad, info):
    U.scen(st, usb_present=FAKE_BOARD)
    if not to_page(st, "Rig", 4.0): bad.append((where, "no Rig button in the navigation", None, None)); return
    t = truth(st)
    if not button(t, "Approve as the rig") or not button(t, "Technical details >"):
        bad.append((where, "Rig page without the Approve and Technical details buttons", None, None))
    info.setdefault("buttons_checked", {})[where] = overlaps(where, t, bad)
    return t


def part1(res, bad, info):
    for sc in STEADY + FAULT:
        U.cmd_start(sc); st = U.load(); time.sleep(1.5)
        shot(st, sc); t = truth(st); res[sc] = t["rects"]
        info.setdefault("buttons_checked", {})["drive " + sc] = overlaps("drive " + sc, t, bad)
        rig_page(st, "rig " + sc, bad, info); shot(st, "rig_" + sc)
    ref = res[STEADY[0]]
    keys = [k for k in ("auto_change", "stop", "tgame", "tmotion", "trig") if k in ref]   # the strength slider is one line in a fault (by design)
    for sc in STEADY:
        for d in same(ref, res[sc], keys): bad.append(("drive " + sc,) + d)
    for sc in FAULT:
        if res[sc].get("stop") != ref.get("stop"): bad.append((sc, "stop", ref.get("stop"), res[sc].get("stop")))
    return len(keys)


def part2_3(bad, info):
    U.cmd_start("streaming"); st = U.load(); time.sleep(2)
    port = st["engine_port"]
    # Feel: fits; nothing moves when the Undo appears (Turning +10)
    click(85, 188); t0 = truth(st)
    info["feel_turning_row_bottom"] = t0["rects"]["feel_adjust5"][3]
    if t0["rects"]["feel_adjust5"][3] > 780 - 8: bad.append(("feel", "Turning row below the window edge", t0["rects"]["feel_adjust5"], None))
    y = center(t0["rects"]["feel_adjust5"])[1]
    click(192 + 392 + 23, y, 2.5); shot(st, "feel_after_change"); t1 = truth(st)
    if "undo" not in t1["rects"]: bad.append(("feel", "no Undo after a change", None, None))
    for d in same(t0["rects"], t1["rects"], ["feel_reset", "sym_corner", "feel_adjust5"]): bad.append(("feel",) + d)
    # Adjust (Cornering, via the symptom shortcut): the reset stays when the Undo appears (smoothing Light)
    click(*center(t1["rects"]["sym_corner"]), 1.2); a0 = truth(st)
    info["return_feel_1"] = a0["shown"].get("return_feel_1")
    sx, sy = center(a0["rects"]["axis_smooth0"]); click(sx + 142, sy, 2.5); shot(st, "adjust_after_change"); a1 = truth(st)
    for d in same(a0["rects"], a1["rects"], ["axis_reset", "axis_smooth0"]): bad.append(("adjust",) + d)
    # APP48 part 4: the before/after caption names the change in the same direction as the marker on the graph, and the sign line
    # under the panel is the plugin contract's, in the right words for this game's setting (AC cornering is inverted).
    if "compare" in a1["rects"]:
        time.sleep(1.0); cr = a1["rects"]["compare"]; ar = a1
        if cr[3] > 780 - 4:   # below the window edge: scroll down to it (the wheel), then the rect as drawn now
            subprocess.run([sys.executable, "-I", os.path.join(HERE, "ui2drive.py"), "scroll", "600", "400", "-10"], check=True, capture_output=True)
            time.sleep(1.0); ar = truth(st); cr = ar["rects"]["compare"]
        click(*center(cr), 2.5); shot(st, "adjust_compare"); a2 = truth(st)
        info["compare_change"] = a2.get("compare_change"); info["marks"] = a2.get("marks"); info["sign_line"] = a2.get("sign_line")
        if not a2.get("marks") or a2.get("compare_change") != a2["marks"][-1]:
            bad.append(("compare", "caption %r vs marker %r" % (a2.get("compare_change"), (a2.get("marks") or [None])[-1]), None, None))
        sl = a2.get("sign_line") or ""
        if not (("right-hand turn" in sl and "LEFT side" in sl) or ("left-hand turn" in sl and "RIGHT side" in sl)):
            bad.append(("sign", "cornering sign words: %r" % sl, None, None))
    else: bad.append(("compare", "no Compare button rect", None, None))
    if "undo" not in a1["rects"] or a1["rects"]["undo"][0] < a1["rects"]["axis_reset"][2]: bad.append(("adjust", "Undo not after Reset this motion", a1["rects"].get("undo"), a1["rects"]["axis_reset"]))
    # Part 3: the graph's explanation for Cornering shows the same number
    click(85, 118, 0.8); dr = truth(st)
    click(*center(dr["rects"]["tmotion"]), 1.2)   # the Motion tile
    click(436, 163, 2.0); g = truth(st)
    info["return_why_1"] = g["shown"].get("return_why_1")
    pg = U.call(port, "profile_get", {"key": "assetto_corsa"})["result"]
    info["profile_get_return_s_1"] = pg["return_s"][1]
    if info["return_feel_1"] is None or info["return_why_1"] is None or info["return_feel_1"] != info["return_why_1"] or abs(info["return_feel_1"] - round(pg["return_s"][1], 1)) > 0.051:
        bad.append(("return time", "Adjust %s vs graph %s vs engine %s" % (info["return_feel_1"], info["return_why_1"], pg["return_s"][1]), None, None))
    # Games > iRacing: the copy confirm row and the Undo do not move the copy button or the reset
    click(85, 328, 1.0); gl = truth(st)
    click(*center(gl["rects"]["open_iracing"]), 1.2); d0 = truth(st)
    cx, cy = center(d0["rects"]["copy_assetto_corsa"]); click(cx, cy, 0.3)
    click(cx, cy, 0.3); d_dbl = truth(st)   # a double click must not confirm
    st2 = U.call(port, "profile_get", {"key": "iracing"})["result"]["profile"]
    if (st2.get("note") or "").startswith("settings copied from"): bad.append(("games", "a double click confirmed the copy", None, None))
    time.sleep(1.2); shot(st, "games_confirm")
    d1 = truth(st)
    # round 6: confirm the copy, then for 1.5 s no control may move into the place of the just-clicked button
    rp = d1["rects"].get("replace")
    if rp:
        click(*center(rp), 1.5); shot(st, "games_after_copy"); d2 = truth(st)
        info["games_after_copy_controls"] = {k: v for k, v in d2["rects"].items() if k in ("mark_tested", "game_reset", "copy_assetto_corsa", "undo")}
        for k, v in d2["rects"].items():
            if not (k in ("mark_tested", "game_reset", "undo") or k.startswith("copy_")): continue   # this page's controls (the map keeps old pages too)
            if v[0] < rp[2] and rp[0] < v[2] and v[1] < rp[3] and rp[1] < v[3] and k != "replace":
                bad.append(("games after copy", "%s moved into the place of the Replace button" % k, rp, v))
    else: bad.append(("games", "no Replace button rect", None, None))
    for dd in same(d0["rects"], d1["rects"], ["copy_assetto_corsa"]): bad.append(("games confirm",) + dd)
    info["games_double_click_confirmed"] = (st2.get("note") or "").startswith("settings copied from")
    U.cmd_stop(quiet=True)


def part5(bad, info):
    """The Rig page with a controller waiting for approval at the app's own size and at the narrowest window Windows allows."""
    U.cmd_start("ready"); st = U.load(); time.sleep(1.5)
    rig_page(st, "rig 1100", bad, info); shot(st, "rig_found_1100")
    for w in (1000, 900):
        r = U.auto(st["auto_port"], {"cmd": "resize", "width": w, "height": 780}); time.sleep(1.0)
        if not r.get("ok"): bad.append(("rig %d" % w, "resize: %r" % r, None, None)); continue
        t = truth(st); where = "rig %d" % r["width"]
        info.setdefault("buttons_checked", {})[where] = overlaps(where, t, bad); shot(st, "rig_found_%d" % w)
        if not button(t, "Approve as the rig") or not button(t, "Technical details >"): bad.append((where, "Approve or Technical details missing", None, None))
    U.cmd_stop(quiet=True)


def main():
    os.makedirs(OUT, exist_ok=True)
    res, bad, info = {}, [], {}
    only5 = "--rig-only" in sys.argv
    n = 0
    if not only5:
        n = part1(res, bad, info)
        part2_3(bad, info)
    part5(bad, info)
    U.cmd_stop(quiet=True)
    print(json.dumps({"differences": bad, "info": info}, indent=1, default=str))
    with open(os.path.join(OUT, "layout_check.json"), "w") as f: json.dump({"drive": res, "info": info, "differences": bad}, f, indent=1, default=str)
    print("LAYOUT %s: Drive %d controls x %d steady phases; Feel / Adjust / Games before-after; return time one number; "
          "no button over another or past its card (Drive and Rig in every steady phase, Rig with a controller to approve at 1100/1000/900 px)%s"
          % ("PASS" if not bad else "FAIL", n, len(STEADY), "" if not bad else (", %d differences" % len(bad))))
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())
