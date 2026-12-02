r"""ui2_tests.py: the engine's UI2 rig model (api 5 since APP48, engine_rig.cpp) on the simulated build-47 board, with the AC test feed.
  ui2_rig   phases and their words in order (seat choice -> needs home -> homing -> auto-follow -> following -> holding -> stopped),
            refusals carry a reason and a fix, profile_set while moving re-arms, the rig and plot topics push.
"""
import time

import engine_client as E
import m1_tests as M


def phase(e):
    return e.ok("rig_state")


def wait_phase(e, want, secs=20):
    t0 = time.time(); r = {}
    while time.time() - t0 < secs:
        r = phase(e)
        if r["phase"] in want: return r
        time.sleep(0.1)
    raise AssertionError("phase %s not in %s: %s" % (r.get("phase"), want, r.get("headline")))


def t_ui2_rig():
    # APP48: the same walk on the simulated BUILD-47 board: every board fact is the board's (no MOCK; debug_scenario drives only the
    # simulated hardware: drive lines, the Pause button, the plant).
    import app48_tests as X
    check = M.check
    f = M.Feed("ui2"); f.hz(0)
    e = X.eng48("ui2_rig", feed=f)
    h = e.ok("hello", {"client": "test", "api": 5})
    check(h["api"] == 5 and "rig" in h["topics"] and "plot" in h["topics"], "hello: api 5 with the rig and plot topics")
    X.sc(e, plant=1)
    r = wait_phase(e, ("choose_load",))
    check(r["level"] == "warn" and "load" in r["actions"] and r["fix"], "no rig setup on the board: phase choose_load, a fix and the load action")
    x = e.call("home", tok=True)
    check(not x["ok"] and x["code"] == "REFUSED" and "rig setup" in x["error"], "home refused with the reason and the fix: %s" % x.get("error"))
    x = e.call("follow", tok=True)
    check(not x["ok"] and x["code"] == "REFUSED", "follow refused before homing")
    e.ok("rig_load_set", {"load": "loaded"}, tok=True)
    wait_phase(e, ("autohome_question",)); e.ok("autohome_offer", {"answer": "later"}, tok=True)
    r = wait_phase(e, ("needs_home",)); check("home" in r["actions"], "setup stored: needs_home with the home action")
    c = E.Conn(e.port); rid = c.send("subscribe", {"topics": ["rig"], "hz": 20}); c.reply(rid)
    first = c.line(5)
    check(first["topic"] == "rig" and first["data"]["phase"] == "needs_home", "rig topic: the current state at once")
    time.sleep(3.5); f.hz(100)
    e.ok("home", tok=True)
    seen = set(); t0 = time.time()
    while time.time() - t0 < 60 and "following" not in seen:
        m = c.line(10)
        if m.get("topic") == "rig" and m.get("changed"): seen.add(m["data"]["phase"])
    c.close()
    check("no_board" not in seen, "no 'not connected' flash (seen %s)" % sorted(seen))
    check({"homing", "following"} <= seen, "pushed on change: homing -> (auto-follow after the driver's homing) following, seen %s" % sorted(seen))
    r = phase(e)
    check(r["game"]["name"] == "Assetto Corsa" and r["profile"]["board"] == "confirmed" and r["game"]["data_flowing"], "following AC, settings confirmed by the board, data flowing")
    time.sleep(2.5)
    p = E.Conn(e.port); rid = p.send("subscribe", {"topics": ["plot"], "hz": 12}); p.reply(rid)
    m = p.line(3); hist = len(m.get("rows", []))
    check(len(m["rows"][0]) == 13 and any(abs(x[9]) > 0.01 for x in m["rows"]), "plot rows carry the rig's motion after the settings (13 columns, rig heave moves)")
    check(m.get("topic") == "plot" and hist >= 100, "plot topic: the first push carries history (%d rows)" % hist)
    n = 0; t0 = time.time()
    while time.time() - t0 < 2.0:
        m = p.line(3)
        if m.get("topic") == "plot": n += len(m["rows"])
    p.close()
    check(150 <= n <= 260, "plot topic: then the plugin's samples (%d in 2 s at 100 /s)" % n)
    g0 = e.ok("profile_get", {"key": "assetto_corsa"})["profile"]["cue"]["gain_milli"]
    x = e.ok("profile_set", {"key": "assetto_corsa", "gain_milli": g0 + 50}, tok=True)
    check(x["rearmed"] and x["profile"]["cue"]["gain_milli"] == g0 + 50, "profile_set while moving: saved and re-armed")
    t0 = time.time(); seen_applying = False; phases = set(); r = {}
    while time.time() - t0 < 15:
        r = phase(e); phases.add(r["phase"])
        if r["motion"]["applying"]: seen_applying = True
        elif seen_applying and r["phase"] == "following": break
        time.sleep(0.05)
    check(seen_applying and not r["motion"]["applying"] and r["profile"]["board"] == "confirmed" and phases <= {"following", "easing_in"},
          "a feel change while following: 'applying', never 'starting', back with the new profile (phases %s)" % sorted(phases))
    u = e.ok("profile_undo", {"key": "assetto_corsa"}, tok=True)
    check(u["profile"]["cue"]["gain_milli"] == g0, "profile_undo puts the previous strength back")
    time.sleep(4); wait_phase(e, ("following",), 15)
    check(e.ok("profile_state")["next"]["digest"] == e.ok("profile_get", {"key": "assetto_corsa"})["digest"], "the board binds the new profile")
    time.sleep(1.0)
    x = e.ok("profile_set", {"key": "assetto_corsa", "axis": 2, "axis_lp_mhz": 6000}, tok=True)
    u = [v for v in phase(e)["undo"] if v["key"] == "assetto_corsa"][0]
    check(u["kind"] == "one" and u["label"] == "Undo: Bumps smoothing Medium -> Off" and x["changed"] == 1, "undo names the one change: %s" % u["label"])
    e.ok("profile_undo", {"key": "assetto_corsa"}, tok=True)
    check(e.ok("profile_get", {"key": "assetto_corsa"})["profile"]["cue"]["cueax"]["lp_mhz"][2] == -1, "undo restored exactly that (Bumps smoothing Off)")
    t0 = time.time()
    while time.time() - t0 < 20 and not (phase(e)["phase"] == "following" and not phase(e)["motion"]["applying"]): time.sleep(0.2)
    time.sleep(1.5)
    x = e.call("profile_set", {"key": "assetto_corsa", "gain_milli": 99999}, tok=True)
    check(not x["ok"] and x["code"] == "REFUSED", "an out-of-range value is refused by the profile rules")
    #  on the board: data lost -> holding -> (the board's 3 s) walking home -> waiting in the middle; data back -> following
    f.hz(0); r = wait_phase(e, ("holding",), 10)
    check("back to the middle" in r["next"]["now"], "holding: the next-up line says it moves back to the middle after the silence time")
    wait_phase(e, ("walking_home",), 8); r = wait_phase(e, ("waiting_home",), 8)
    check("as long as the game is silent" in r["detail"], "then waiting in the middle for as long as the game is silent")
    time.sleep(3); check(phase(e)["phase"] == "waiting_home", "still waiting 3 s later")
    f.hz(100); wait_phase(e, ("following",), 10)
    e.call("stop")
    r = wait_phase(e, ("stopped",), 15); time.sleep(4)
    check(phase(e)["phase"] == "stopped" and r["stop_reason"] == "you" and "You stopped" in r["detail"], "a stop is 'by you' and not undone by auto-follow")
    # a motor driver alarm (homing by itself is OFF here): power off -> on -> needs homing -> Home -> waits for Start once
    e.ok("follow", tok=True); wait_phase(e, ("following",), 15)
    X.sc(e, alarm_drive=3)
    r = wait_phase(e, ("fault",), 8); check(r["headline"].startswith("Motor 3"), "fault names Motor 3 (0-based): %s" % r["headline"])
    X.sc(e, motors_on=False); wait_phase(e, ("motors_off",), 8)
    time.sleep(2.0); X.sc(e, motors_on=True); r = wait_phase(e, ("needs_home",), 10)
    check("after the motor alarm" in r["detail"], "homing by itself off: needs homing after the alarm (%s)" % r["detail"])
    e.ok("home", tok=True); X.wait_homed(e)
    r = wait_phase(e, ("stopped",), 10); time.sleep(4)
    check(phase(e)["phase"] == "stopped" and r["stop_reason"] == "alarm" and r["drives"]["alarm_drive"] == -1, "after the power cycle and homing: waits for Start once")
    x = e.call("rig_settings_set", {"silence_s": 0.2}, tok=True); check(not x["ok"], "silence time outside 0 / 0.5..600 s refused")
    check(r["home"]["homed_mask"] == 63, "homed after the alarm")
    e.ok("rig_load_set", {"load": "unloaded"}, tok=True)
    e.ok("home", tok=True); X.wait_homed(e); r = wait_phase(e, ("stopped",), 10); time.sleep(4)
    check(phase(e)["phase"] == "stopped" and r["stop_reason"] == "bench", "bare arms: homed, then waits for Start (no automatic follow)")
    e.ok("rig_load_set", {"load": "loaded"}, tok=True)
    e.ok("follow", tok=True); r = wait_phase(e, ("easing_in", "following"), 15)
    x = e.call("home", tok=True); check(not x["ok"], "home refused while following (no stop_first)")
    x = e.ok("home", {"stop_first": True}, tok=True, timeout=60); check(x["homing"], "home {stop_first}: stops following, then homes")
    X.wait_homed(e)
    x = e.ok("logs_export", tok=True)
    import os, zipfile
    check(x["files"] >= 3 and x["file"].endswith(".zip") and zipfile.is_zipfile(x["file"]) and len(zipfile.ZipFile(x["file"]).namelist()) == x["files"],
          "logs_export wrote one valid .zip with %d files" % x["files"])
    x = e.call("board_command", {"line": "COM:STATUS"}, tok=True); check(x["code"] == "NOT_IN_ENGINE", "raw board commands refused (M4)")
    b = e.ok("boards_list"); check(any(v["kind"] == "mini" and not v["supported"] for v in b["boards"]), "Mini reserved, not supported")
    check(e.stop() == 0, "quit 0")


# ── round 4 ─────────────────────────────────────────────────────────
def contradictions(r):
    """Every text the rig software sends at one moment must agree with the one rule (rig_state.next) and with the phase."""
    nx = r["next"]
    texts = [r["headline"], r["detail"], r["fix"], r["short"], nx["now"]]
    joined = " ".join(texts)
    errs = []
    if not nx["home_then_follow"] and "eases in to the game by itself" in joined:
        errs.append("says it eases in by itself, but the rule says it waits for Start: " + nx["after_home"])
    if r["phase"] not in ("following", "easing_in") and (r["headline"].startswith("Following") or r["short"].startswith("Following")):
        errs.append("says Following in phase " + r["phase"])
    if r["phase"] in ("following", "easing_in") and "not following" in joined.lower():
        errs.append("says not following while following")
    if r["phase"] in ("waiting_game", "holding", "walking_home", "waiting_home", "following", "easing_in") and not r["attached"]:
        errs.append("phase %s but not attached" % r["phase"])
    if r["drives"]["alarm_drive"] >= 0 and r["home"]["homed_mask"] == 63:
        errs.append("homed during an alarm")
    if r["phase"] == "stopped" and "waits for Start" not in nx["now"]:
        errs.append("stopped but next does not say it waits for Start")
    if r["phase"] in ("needs_home", "homing") and nx["after_home"] not in joined:
        errs.append("homing texts do not carry the rule's after-home sentence")
    if r["phase"] in ("paused", "resuming", "re_referencing") and r["level"] == "error":
        errs.append("a pause shown as an error")
    if r["phase"] in ("fault", "motors_off") and r["drives"]["alarm_drive"] >= 0 and nx["power_on"] not in joined:
        errs.append("alarm texts do not carry the rule's power-on sentence")
    # round 5: the "Automatic: ..." summary is about NOW, from the same rule (tester 4: T32_1, T03, T08_2)
    sm = nx["summary"]
    if not nx["home_then_follow"] and r["phase"] in ("needs_home", "homing", "fault", "motors_off") and "follows the game after homing" in sm:
        errs.append("summary says it follows after homing, the rule says it waits: " + sm)
    if "never follows" in sm and "follows the game after homing" in sm:
        errs.append("summary says both 'never follows' and 'follows after homing'")
    if r["rig_load"] == "unloaded" and "never follows the game by itself" not in sm:
        errs.append("bench, but the summary does not say it never follows by itself: " + sm)
    st = r["settings"]
    if st["auto_home_power"] and "does not home by itself" in sm:
        errs.append("the board's switch is on, the summary says it does not home by itself: " + sm)
    if st.get("board_known") and not st["auto_home_power"] and "homes by itself when the motor power comes on" in sm:
        errs.append("the board's switch is off, the summary says it homes by itself: " + sm)
    if "alarm" in sm and r["drives"]["alarm_drive"] < 0 and r["stop_reason"] != "alarm" and not r["drives"].get("alarm_episode"):
        errs.append("the automatic line names an alarm that is not there: " + sm)
    if r["phase"] == "stopped" and "follows the game after homing" in sm:
        errs.append("stopped (waits for Start), but the summary says it follows after homing: " + sm)
    return errs


def t_ui2_consistency():
    """For every phase reachable on the simulated build-47 board: all texts shown at one moment agree, and every 'what happens
    next' sentence comes from the one rule (APP48: the board's own states, incl. the pause, the board homing by itself)."""
    import app48_tests as X
    check = M.check
    f = M.Feed("ui2c"); f.hz(0)
    e = X.eng48("ui2_consistency", feed=f)
    seen = {}

    def visit(label, want, secs=20):
        r = wait_phase(e, want, secs)
        errs = contradictions(r)
        seen[label] = r["phase"]
        check(not errs, "%s (%s): texts agree; next = %s%s" % (label, r["phase"], r["next"]["now"], ("  ERR " + "; ".join(errs)) if errs else ""))
        return r

    X.sc(e, plant=1)
    visit("setup needed", ("choose_load",))
    e.ok("rig_load_set", {"load": "loaded"}, tok=True)
    visit("the first-run question", ("autohome_question",))
    e.ok("autohome_offer", {"answer": "yes"}, tok=True)
    r = visit("needs homing, auto-home on", ("needs_home",))
    t0 = time.time()   # the board's boot decision (2 s after its start) is read with COM:AUTOHOME? every 1.5 s
    while time.time() - t0 < 8 and "did not home by itself" not in r["detail"]: time.sleep(0.3); r = phase(e)
    check("homes by itself" in r["next"]["summary"] and "did not home by itself" in r["detail"], "needs homing: why the board did not home by itself (%s)" % r["detail"])
    for load, af in (("loaded", True), ("loaded", False), ("unloaded", True)):
        e.ok("rig_load_set", {"load": load}, tok=True); X.sc(e, settings={"auto_follow": af})
        r = visit("needs homing %s follow=%s" % (load, af), ("needs_home",))
        check(r["next"]["home_then_follow"] == (load == "loaded" and af), "rule: follows after homing only when mounted and automatic follow is on")
    e.ok("rig_load_set", {"load": "loaded"}, tok=True); X.sc(e, settings={"auto_follow": True})
    time.sleep(3.5)
    e.ok("home", tok=True); visit("homing", ("homing",), 5)
    visit("waiting for the game", ("waiting_game",), 60)
    f.hz(100); visit("easing in", ("easing_in", "following"), 10); visit("following", ("following",), 10)
    f.hz(0); visit("holding", ("holding",), 5); visit("back to the middle", ("walking_home",), 8); visit("in the middle", ("waiting_home",), 8)
    f.hz(100); visit("following again", ("following", "easing_in"), 10)
    X.sc(e, estop=True); r = visit("paused", ("paused",), 8)
    check(r["level"] == "info", "the pause is a state (info), not a fault")
    X.sc(e, estop=False); visit("re-finding home after the pause", ("re_referencing", "resuming"), 8); visit("following after the pause", ("following", "easing_in"), 25)
    e.call("stop"); visit("stopped by you", ("stopped",), 15)
    e.ok("follow", tok=True); visit("following after Start", ("following", "easing_in"), 15)
    X.sc(e, alarm_drive=3); r = visit("motor alarm", ("fault",), 8)
    check(r["home"]["homed_mask"] != 63, "the alarm loses home")
    check("waits for Start once" in r["next"]["summary"] and "follows the game after" not in r["next"]["summary"], "alarm: the summary says it waits for Start once (%s)" % r["next"]["summary"])
    X.sc(e, motors_on=False); visit("power off after the alarm", ("motors_off",), 8)
    time.sleep(2.0); X.sc(e, motors_on=True); visit("the board homing by itself after the alarm", ("homing",), 15); r = visit("after the alarm", ("stopped",), 90)
    check(r["stop_reason"] == "alarm", "waits for Start once after the alarm")
    X.sc(e, motors_on=False); r = visit("motor power off", ("motors_off",), 8)
    time.sleep(2.0); X.sc(e, motors_on=True); r = visit("homing by itself at power-on", ("homing",), 15)
    r = visit("homed by the board", ("waiting_game", "following", "easing_in"), 90)
    check(r["motion"]["want_follow"], "after the board's own homing (automatic follow on): it follows the game by itself")
    e.call("stop"); r = visit("stopped by you", ("stopped",), 15)
    e.ok("rig_load_set", {"load": "unloaded"}, tok=True)
    e.ok("home", tok=True); X.wait_homed(e); r = visit("bench homed", ("stopped",), 10)
    check(r["stop_reason"] == "bench", "bench: waits for Start")
    check("follows the game after" not in r["next"]["summary"], "bench: the summary never says it follows after homing (%s)" % r["next"]["summary"])
    e.ok("follow", tok=True); r = visit("bench following", ("following", "easing_in"), 15)
    check("(bench test)" in r["headline"], "bench: the Following banner says (bench test)")
    X.sc(e, mismatch=True); e.ok("profile_resend", tok=True); r = visit("settings refused", ("settings_not_accepted",), 15)
    check("alarm" not in r["next"]["summary"] and ("accepts the settings" in r["next"]["summary"] or r["rig_load"] == "unloaded"),
          "settings refused: the automatic line says why (%s)" % r["next"]["summary"])
    X.sc(e, mismatch=False)
    check(e.stop() == 0, "quit 0 (%d states visited)" % len(seen))


def t_ui2_graph():
    """The graph's rig line is correct: an independent CueStage replay of the exact samples the preview took gives the same values,
    sample for sample. Also the units: with strength 100 %, return-to-middle and smoothing off on one motion, the rig line follows
    the game line (RMS ratio near 1); with the shipped settings it is smaller for the stated reasons."""
    check = M.check
    import json, os, subprocess
    tool = os.path.join(os.path.dirname(M.A.exe), "testtools", "ui2_cue_check.exe")
    if not os.path.exists(tool): print("SKIP: no", tool); raise SystemExit(77)
    import app48_tests as X
    f = M.Feed("ui2g"); f.hz(0)
    e = X.eng48("ui2_graph", feed=f)
    X.follow_ready(e, f)
    results = {}

    def run(label):
        time.sleep(12.0)
        tr = e.ok("debug_cue_trace", tok=True, timeout=30)
        path = os.path.join(M.A.work, "ui2_graph_%s.json" % label.replace(" ", "_"))
        with open(path, "w") as fp: json.dump(tr, fp)
        p = subprocess.run([tool, path], capture_output=True, text=True)
        res = json.loads(p.stdout.strip().splitlines()[-1]); results[label] = res
        print("  %-34s n=%d max|diff|=%g gain=%.2f rms game %s rig %s" % (label, res["n"], res["max_abs_diff"], res["gain"], res["rms_game"], res["rms_rig"]))
        check(p.returncode == 0 and res["n"] >= 800, "%s: the preview equals the independent replay, sample for sample (%d samples, max diff %g)" % (label, res["n"], res["max_abs_diff"]))
        return res

    # round 5 (surge lost, builds 43-46): the shipped AC profile maps every axis to its plugin channel (ac_shm.h AC_CH_*), so the
    # game's accelerate/brake reaches the rig: surge channel 1 (not 0 = none) and a non-zero game surge line.
    pp = e.ok("profile_get", {"key": "assetto_corsa"})["profile"]["plugin_params"]
    chs = [pp[k + "_ch"] for k in ("surge", "sway", "heave", "roll", "pitch", "yaw")]
    check(chs == [1, 2, 3, 4, 5, 8], "AC profile channels are the plugin's (surge 1 .. yaw rate 8): %s" % chs)
    shipped = run("shipped settings")
    # round 6 (tester 5, T17_3): the game and rig lines have the SAME sign at the onset of a push, every motion; the later
    # opposite swing is the return to the middle (a fraction of the push). Shipped profile, and with seat tilt 2.
    trace = os.path.join(M.A.work, "ui2_graph_shipped_settings.json")
    p = subprocess.run([tool, "--signs", trace], capture_output=True, text=True)
    sg = json.loads(p.stdout.strip().splitlines()[-1])["signs"]; results["signs"] = sg
    check(p.returncode == 0, "onset signs match on all six motions: " + ", ".join("%d: %+.1f (swing %+.1f)" % (x["axis"], x["onset"], x["min"]) for x in sg))
    check(all(x["min"] > -0.4 * x["onset"] for x in sg), "the opposite swing is the return to the middle: under 40 %% of the onset on every motion")
    check(shipped["rms_game"][0] > 1.0, "the game's surge (accelerate/brake) is not zero: RMS %.2f %%" % shipped["rms_game"][0])
    # round 5: ONE definition of "back to the middle in about X s" (ui2::return_time_s, used by the Feel page, the graph's
    # explanation and profile_get.return_s) against the real cue code: a steady push through an independent CueStage.
    pg = e.ok("profile_get", {"key": "assetto_corsa"})
    trace = os.path.join(M.A.work, "ui2_graph_shipped_settings.json")
    for ax in (1, 2, 3):
        p = subprocess.run([tool, "--step", str(ax), trace], capture_output=True, text=True)
        st = json.loads(p.stdout.strip().splitlines()[-1]); results["return_axis_%d" % ax] = st
        check(abs(pg["return_s"][ax] - st["measured_s"]) < 0.011 and abs(st["formula_s"] - st["measured_s"]) <= 0.25 * st["measured_s"],
              "axis %d: back to the middle in %.2f s (profile_get; an independent replay of the cue code measures %.2f s; the washout high-pass "
              "alone, hp %d mHz Q %.2f, gives %.2f s)" % (ax, pg["return_s"][ax], st["measured_s"], st["hp_mhz"], st["q_milli"] / 1000.0, st["formula_s"]))
    # Units: strength 100 %, heave (axis 2) without return-to-middle and without extra smoothing.
    e.ok("profile_set", {"key": "assetto_corsa", "gain_milli": 1000}, tok=True); time.sleep(1)
    e.ok("profile_set", {"key": "assetto_corsa", "axis": 2, "axis_wash_hp_mhz": 0, "axis_lp_mhz": 0}, tok=True)
    raw = run("strength 100, heave raw")
    ratio = raw["rms_rig"][2] / max(1e-6, raw["rms_game"][2])
    # the moderate preset's washout channel gain for heave is 1.2 (cue.washout.gain_milli[2] = 1200), so about 1.2 is expected
    check(0.6 <= ratio <= 1.3, "units: with strength 100 %% and return-to-middle off, the rig's heave follows the game's (RMS ratio %.2f; heave channel gain 1.2)" % ratio)
    ratio_s = shipped["rms_rig"][2] / max(1e-6, shipped["rms_game"][2])
    print("  heave RMS ratio rig/game: shipped %.3f (x%.2f strength, return to the middle), raw %.3f" % (ratio_s, shipped["gain"], ratio))
    with open(os.path.join(M.A.work, "ui2_graph_results.json"), "w") as fp: json.dump(results, fp, indent=1)
    check(e.stop() == 0, "quit 0")
    # migration: a profile saved by builds 43-46 (channels 0..5) is repaired on load and saved back
    pf = os.path.join(e.home, "profiles", "assetto_corsa.json")
    with open(pf, encoding="utf-8") as fp: pj = json.load(fp)
    for i, k in enumerate(("surge", "sway", "heave", "roll", "pitch", "yaw")): pj["plugin_params"][k + "_ch"] = i
    with open(pf, "w", encoding="utf-8") as fp: json.dump(pj, fp, indent=1)
    e2 = M.eng("ui2_graph_mig", home=e.home, env={"STEWART_AC_SHM_PREFIX": f.prefix, "STEWART_EXPORT_DIR": os.path.join(M.A.work, "ui2g_exports")}).start(); M.wait_board(e2)
    pp = e2.ok("profile_get", {"key": "assetto_corsa"})["profile"]["plugin_params"]
    chs = [pp[k + "_ch"] for k in ("surge", "sway", "heave", "roll", "pitch", "yaw")]
    check(e2.stop() == 0, "quit 0 (migration engine)")
    with open(pf, encoding="utf-8") as fp: spp = json.load(fp)["plugin_params"]
    saved = [spp[k + "_ch"] for k in ("surge", "sway", "heave", "roll", "pitch", "yaw")]
    check(chs == [1, 2, 3, 4, 5, 8] and saved == [1, 2, 3, 4, 5, 8], "a builds-43-46 profile (channels 0..5) is repaired on load: %s, saved %s" % (chs, saved))


TESTS = {"ui2_rig": t_ui2_rig, "ui2_consistency": t_ui2_consistency, "ui2_graph": t_ui2_graph}
