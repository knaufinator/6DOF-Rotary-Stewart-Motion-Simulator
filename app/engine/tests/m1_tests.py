r"""m1_tests.py: ENGINE M1 tests: the engine streams a game plugin to the simulated board (homing=41, profile=1, dry live6).

The AC Raw SHM plugin inside the engine reads a synthetic AC page written by ac_feed.py under a test prefix
(STEWART_AC_SHM_PREFIX, the plugin's test seam; never the real AC pages). Nothing touches a COM port.
"""
import json, os, statistics, subprocess, sys, time

import engine_client as E

HERE = os.path.dirname(os.path.abspath(__file__))
A = eng = check = wait_board = None
FEEDS = []
CLIENTS = []
SOAK_S = float(os.environ.get("ENGINE_SOAK_S", "1200"))


def setup(a, e, c, w):
    global A, eng, check, wait_board
    A, eng, check, wait_board = a, e, c, w


def cleanup():
    for f in FEEDS: f.close()
    for p in CLIENTS:
        if p.poll() is None: p.kill()


class Feed:
    def __init__(self, tag):
        self.prefix = "Local\\stewart_engtest_%d_%s_" % (os.getpid(), tag)
        self.p = subprocess.Popen([sys.executable, "-I", os.path.join(HERE, "ac_feed.py"), "--prefix", self.prefix], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, text=True)
        l = self.p.stdout.readline()
        assert '"ready"' in l, l
        FEEDS.append(self)

    def hz(self, v):
        self.p.stdin.write("hz %g\n" % v); self.p.stdin.flush()

    def close(self):
        if self.p.poll() is None:
            try: self.p.stdin.write("quit\n"); self.p.stdin.flush(); self.p.wait(timeout=5)
            except Exception: self.p.kill()


def m1_engine(name, feed, **kw):
    return eng(name, env={"STEWART_AC_SHM_PREFIX": feed.prefix}, **kw).start()


def link(e):
    return e.ok("r14_status")


def wait_link(e, want, secs=10.0):
    t0 = time.time(); s = {}
    while time.time() - t0 < secs:
        s = link(e)
        if s["state"] in want: return s
        time.sleep(0.02)
    raise AssertionError("link %s not in %s: %s" % (s.get("state"), want, {k: s.get(k) for k in ("state", "why", "profile_state", "profile_why", "build_why")}))


def session(e, log, sim_profile=True, extra=None):
    a = {"log": log, "dry": True, "sim_profile": sim_profile, "expect_gear": 0}
    if extra: a.update(extra)
    r = e.call("session_arm", a, tok=True, timeout=60)
    if not r["ok"]: raise AssertionError("session_arm: %s | link %s" % (r, {k: link(e).get(k) for k in ("state", "why", "profile_why")}))
    return wait_link(e, ("STREAMING",), 15)


def tx_lines(path):
    out = []
    with open(path, errors="replace") as f:
        for l in f:
            l = l.rstrip("\r\n")
            k = l.find(" TX ")
            if k < 0: continue
            t = float(l[:k]); rest = l[k + 4:]
            c = rest.find(" ")
            out.append((t, rest[c + 1:] if c >= 0 else ""))
    return out


def raw_frames(lines):
    """frame index n of every COM:RAW (COM:RAW token arm interval n s0..s5 [tag])."""
    return [int(c.split()[4]) for _, c in lines if c.startswith("COM:RAW ")]


def pct(v, q):
    v = sorted(v); return v[min(len(v) - 1, int(round(q * (len(v) - 1))))]


# ── tests ───────────────────────────────────────────────────────────
def t_stream():
    f = Feed("stream"); f.hz(100)
    e = m1_engine("m1_stream", f)
    wait_board(e)
    log = os.path.join(e.home, "logs", "session-stream.log")
    e.ok("debug_sim_cued", {"clear": True}, tok=True)
    s = session(e, log)
    check(s["profile_state"] == "VERIFIED" and s["profile_digest_board"] == s["profile_digest_app"] == "afda4597",
          "AC profile handshake VERIFIED on the simulated profile board (digest afda4597 both sides)")
    rows = []
    for hz in (60, 250, 1000):
        f.hz(hz); time.sleep(2.0)
        s0 = link(e); ss0 = e.ok("stream_stats"); t0 = time.perf_counter()
        time.sleep(8.0)
        s1 = link(e); ss1 = e.ok("stream_stats"); dt = time.perf_counter() - t0
        raw = (s1["sent_raw"] - s0["sent_raw"]) / dt; smp = (s1["samples_in"] - s0["samples_in"]) / dt
        rows.append((hz, smp, raw, s1["tx_gap_max_ms"], ss1["seq_missing"] - ss0["seq_missing"]))
        print("  feed %4d Hz: plugin samples to the link %.1f /s, COM:RAW %.1f /s, state %s, decimated %d, seq missing %d" %
              (hz, smp, raw, s1["state"], s1["decimated"] - s0["decimated"], ss1["seq_missing"] - ss0["seq_missing"]))
        check(s1["state"] == "STREAMING", "still streaming at %d Hz" % hz)
        want = min(hz, 100)   # the AC plugin hands over at most 100 samples / s (its rate parameter; the board's COM:CUE rate)
        check(abs(smp - want) / want < 0.05, "samples reach the link at min(feed, 100) /s (%.1f of %d /s)" % (smp, want))
        check(raw > 0.9 * min(hz, 100), "COM:RAW goes out (%.1f /s)" % raw)
    e.call("stop")
    wait_link(e, ("ENDED", "READY"), 15)
    c = e.ok("debug_sim_cued", tok=True)
    print("  board model: %s" % c)
    check(c["total"] > 500 and c["not_cued"] == 0 and c["out_of_order"] == 0 and c["wrong_tag"] == 0, "every frame the board took was cued, in order, AC-tagged")
    check(e.stop() == 0, "quit 0")
    tx = tx_lines(log)
    check(any(cmd.startswith("COM:STREAM STOP") for _, cmd in tx), "ordered end COM:STREAM STOP in the TX log")
    print("  rows:", rows)


def t_stop_latency():
    f = Feed("stoplat"); f.hz(250)
    e = m1_engine("m1_stoplat", f); wait_board(e)
    log = os.path.join(e.home, "logs", "session-stoplat.log")
    session(e, log)
    stopper = E.Conn(e.port)
    t_stop = []
    for i in range(20):
        if i:
            e.ok("motion", {"on": True}, tok=True); e.ok("r14_arm", tok=True); wait_link(e, ("STREAMING",), 10)
        time.sleep(0.6)
        t0 = E.qpc(); r = stopper.reply(stopper.send("stop")); t1 = E.qpc()
        assert r["ok"], r
        t_stop.append((t0, t1))
        wait_link(e, ("ENDED", "READY"), 15)
    stopper.close()
    # the E-stop while streaming (5 times; each faults the link: the session is armed afresh)
    t_est = []
    for i in range(5):
        session(e, os.path.join(e.home, "logs", "session-estop-%d.log" % i)) if i else None
        if i == 0:
            e.ok("motion", {"on": True}, tok=True); e.ok("r14_arm", tok=True); wait_link(e, ("STREAMING",), 10)
        time.sleep(0.6)
        t0 = E.qpc(); r = e.call("estop"); t1 = E.qpc()
        s = wait_link(e, ("FAULT",), 10)
        t_est.append((s["estop_tx_s"] - t0) * 1000)
    check(e.stop() == 0, "quit 0")
    tx = tx_lines(log)
    stops = [t for t, c in tx if c.startswith("COM:STREAM STOP")]
    lat = []
    for t0, t1 in t_stop:
        later = [t for t in stops if t >= t0]
        if not later: raise AssertionError("no COM:STREAM STOP after %.6f" % t0)
        lat.append((later[0] - t0) * 1000)
    print("  ordered stop API -> COM:STREAM STOP while streaming 250 Hz (n=%d): p50 %.2f ms p99 %.2f ms max %.2f ms" % (len(lat), pct(lat, .5), pct(lat, .99), max(lat)))
    print("  E-stop API -> COM:STOP while streaming (n=%d, new connection each): p50 %.2f ms max %.2f ms" % (len(t_est), pct(t_est, .5), max(t_est)))
    check(max(lat) < 10.0, "every ordered stop on the wire within 10 ms (max %.2f ms)" % max(lat))
    check(max(t_est) < 50.0, "every E-stop on the wire within 50 ms incl. a new TCP connect (max %.2f ms)" % max(t_est))


def t_plugin_switch():
    f = Feed("switch"); f.hz(100)
    e = m1_engine("m1_switch", f); wait_board(e)
    log = os.path.join(e.home, "logs", "session-switch.log")
    session(e, log)
    time.sleep(1.0)
    r = e.ok("plugin", {"action": "activate", "name": "iRacing", "rate": 100}, tok=True)
    check(r["game"] == 2, "iRacing plugin active (game 2)")
    s = wait_link(e, ("ENDED", "READY", "FAULT"), 10)
    check(s["state"] == "ENDED", "the AC run ended in order when the plugin switched (%s %s)" % (s["state"], s["why"]))
    nx = e.ok("profile_state")["next"]
    check(nx["key"] == "iracing" and nx["game"] == 2, "the link's next profile is iRacing's (%s %s)" % (nx["key"], nx["digest"]))
    r = e.call("r14_arm", tok=True)
    s = wait_link(e, ("STREAMING", "FAULT", "ENDED", "READY"), 5) if r["ok"] else link(e)
    print("  re-arm after the switch: %s %s / link %s %s %s" % (r["ok"], r.get("error", ""), s["state"], s["why"], s["profile_state"]))
    check(e.stop() == 0, "quit 0")
    tx = tx_lines(log)
    tags = set(c.split()[-1] for _, c in tx if c.startswith("COM:RAW "))
    check(tags == {"1"}, "every COM:RAW of the run carried AC's tag 1: %s" % tags)
    check(any(c.startswith("COM:STREAM STOP") for _, c in tx), "COM:STREAM STOP (ordered end)")


def t_kill():
    f = Feed("kill"); f.hz(250)
    e = m1_engine("m1_kill", f); wait_board(e)
    log = os.path.join(e.home, "logs", "session-kill.log")
    session(e, log)
    time.sleep(2.0)
    s0 = link(e)
    t_flush = e.ok("debug_flush_board_log", tok=True)["t"]   # the board log on disk up to now
    e.proc.kill(); e.proc.wait(timeout=10)
    t_kill = E.qpc()
    print("  killed %.1f ms after the log flush" % ((t_kill - t_flush) * 1000))
    check(E.port_free(e.port), "engine killed while streaming (state %s, %d COM:RAW sent): port free" % (s0["state"], s0["sent_raw"]))
    tx = tx_lines(log)
    nraw = sum(1 for _, c in tx if c.startswith("COM:RAW "))
    check(nraw > 150, "the board log holds the run up to the flush (%d TX lines, %d COM:RAW)" % (len(tx), nraw))
    check(not any(c.startswith("COM:STOP") or c.startswith("COM:STREAM STOP") for _, c in tx),
          "no stop went out: the board is left to its build-41 rule (hold the last pose, no lease; the hold itself: r14_homing_unit six41)")
    # A new engine on the same data folder: opens the board for status only, never arms by itself.
    e2 = eng("m1_kill_restart", home=e.home, env={"STEWART_AC_SHM_PREFIX": f.prefix}).start(); wait_board(e2)
    time.sleep(3.0)
    s = link(e2)
    # APP48: the engine opens its board once with the session's token (not token_auto); "status only" now means: nothing armed,
    # no stream line, the gate closed (the engine arms only on a verb).
    check(s["state"] in ("READY", "FAULT") and s["sent_raw"] == 0 and not s["gate"] and s["runs"] == 0, "the restarted engine: board open for status, nothing armed, gate closed")
    check(e2.stop() == 0, "quit 0")


def t_client_kill():
    f = Feed("ckill"); f.hz(1000)
    e = m1_engine("m1_ckill", f); wait_board(e)
    session(e, os.path.join(e.home, "logs", "session-ckill.log"))
    code = ("import sys, socket, json, time\n"
            "s = socket.create_connection(('127.0.0.1', %d)); s.sendall((json.dumps({'id':1,'cmd':'subscribe','args':{'topics':['status','log'],'hz':100}})+'\\n').encode())\n"
            "while True: s.recv(65536)\n" % e.port)
    clients = [subprocess.Popen([sys.executable, "-I", "-c", code]) for _ in range(3)]
    CLIENTS.extend(clients)
    time.sleep(2.0)
    n0 = e.ok("engine_state")["api"]["connections"]
    s0 = link(e); t0 = time.perf_counter()
    for c in clients: c.kill()
    time.sleep(3.0)
    s1 = link(e); dt = time.perf_counter() - t0
    raw = (s1["sent_raw"] - s0["sent_raw"]) / dt
    n1 = e.ok("engine_state")["api"]["connections"]
    print("  3 clients subscribed at 100 Hz killed: connections %d -> %d, COM:RAW %.1f /s across the kill, tx gap max %.1f ms" % (n0, n1, raw, s1["tx_gap_max_ms"]))
    check(s1["state"] == "STREAMING" and raw > 90, "the stream went on (%.1f COM:RAW /s)" % raw)
    check(s1["tx_gap_max_ms"] < 40, "no TX gap over 40 ms (%.1f)" % s1["tx_gap_max_ms"])
    check(n1 <= n0 - 3 + 1, "the dead connections were dropped")
    check(e.stop() == 0, "quit 0")


def t_session_lines():
    """The engine's session (recipe file) sends exactly the lines the AC runner + the app send, on a board without the profile
    rule (the app's r14_open cannot make the simulated profile board); and on the profile board the profile's lines carry the
    same values. Compared: every TX line except COM:RAW (game data) and queries (timing-dependent polls)."""
    exe_dir = os.path.dirname(os.path.abspath(A.exe))
    app = os.path.join(exe_dir, "stewart-platform.exe")
    if not os.path.exists(app): print("SKIP: no app exe"); sys.exit(77)
    f = Feed("lines"); f.hz(100)
    sess = json.load(open(os.path.join(exe_dir, "config", "game_session_ac.json")))
    # 1. the app, as the runner drives it (bench_app_ac36.py: activate, r14_open, motion, arm), on its own port, simulated board
    work = os.path.join(A.work, "m1_session_lines", "app")
    os.makedirs(work, exist_ok=True)
    import shutil
    if os.path.exists(os.path.join(work, "plugins")): shutil.rmtree(os.path.join(work, "plugins"))
    shutil.copytree(os.path.join(exe_dir, "plugins"), os.path.join(work, "plugins"))
    port = E.pick_port()
    env = dict(os.environ, STEWART_CTRL_PORT=str(port), STEWART_AC_SHM_PREFIX=f.prefix, STEWART_PROFILE_DIR=os.path.join(work, "profiles"))
    for k in ("STEWART_DOCUMENTATION_MODE", "STEWART_AC_REC"): env.pop(k, None)
    p = subprocess.Popen([app], cwd=work, env=env)
    CLIENTS.append(p)
    app_log = os.path.join(work, "app-r14.log")
    try:
        for _ in range(150):
            try:
                if E.call(port, "ping", timeout=1.0)["ok"]: break
            except OSError: time.sleep(0.2)
        E.call(port, "plugin", {"action": "activate", "name": sess["plugin"], "rate": sess["plugin_rate"]})
        ro = dict(sess["r14_open"], port="capture:" + app_log, dry=True, sim_build=37, sim_homing="41", expect_build=[37], expect_gear=0)
        r = E.call(port, "r14_open", ro); assert r["ok"], r
        for _ in range(200):
            if E.call(port, "r14_status")["result"]["state"] in ("READY", "FAULT"): break
            time.sleep(0.02)
        E.call(port, "motion", {"on": True})
        r = E.call(port, "r14_arm"); assert r["ok"], r
        for _ in range(500):
            st = E.call(port, "r14_status")["result"]
            if st["state"] == "STREAMING": break
            time.sleep(0.02)
        check(st["state"] == "STREAMING", "the app streams on the simulated board (profile %s)" % st.get("profile_state"))
        time.sleep(2.0)
        E.call(port, "r14_stop")
        for _ in range(500):
            if E.call(port, "r14_status")["result"]["state"] in ("ENDED", "READY"): break
            time.sleep(0.02)
        E.call(port, "r14_close", timeout=30)
    finally:
        try: E.call(port, "quit", timeout=5)
        except Exception: pass
        try: p.wait(timeout=30)
        except subprocess.TimeoutExpired: p.kill()
    # 2. the engine, from the recipe file, on the same board (no profile rule)
    e = m1_engine("m1_lines", f); wait_board(e)
    eng_log = os.path.join(e.home, "logs", "session-lines.log")
    session(e, eng_log, sim_profile=False)
    time.sleep(2.0)
    e.call("stop"); wait_link(e, ("ENDED", "READY"), 15)
    # 3. and on the profile board
    e.ok("r14_close", tok=True)
    prof_log = os.path.join(e.home, "logs", "session-lines-profile.log")
    session(e, prof_log, sim_profile=True)
    time.sleep(1.0)
    e.call("stop"); wait_link(e, ("ENDED", "READY"), 15)
    check(e.stop() == 0, "quit 0")
    def cmds(path):
        # status polls (COM:STATUS, queries, R14:STATUS) depend on timing: left out; every command line is compared
        return [c for _, c in tx_lines(path) if not c.startswith("COM:RAW ") and "?" not in c.split(" ")[0] and c not in ("R14:STATUS", "COM:STATUS")]
    a, b = cmds(app_log), cmds(eng_log)
    print("  app   :", a)
    print("  engine:", b)
    check(a == b and len(a) >= 5, "identical command lines (%d): the app + runner flow and the engine's recipe" % len(a))
    pc = cmds(prof_log)
    print("  engine on the profile board:", pc)
    for l in ("MCA:preset:moderate", "COM:CUE 450 100000 0 100", "COM:TUNE 20000 10500 40000 707 1 8 0 0 0 0 3000 3000 100 50000 500000"):
        check(l in pc, "profile board: %s (the AC profile = the runner's values)" % l)
    check(any(c.startswith("COM:PROFILE 11 1 afda4597") for c in pc), "profile board: COM:PROFILE 11 1 afda4597 before the arm")


def t_soak():
    """ENGINE_SOAK_S (default 1200 s) at 1 kHz: re-armed whenever a run ends (max_s 200); every frame the board model took is
    cued, in order, AC-tagged; the link never refused a frame."""
    f = Feed("soak"); f.hz(1000)
    e = m1_engine("m1_soak", f); wait_board(e)
    e.ok("debug_sim_cued", {"clear": True}, tok=True)
    session(e, os.path.join(e.home, "logs", "session-soak.log"))
    t0 = time.time(); runs = 1; last = time.time(); sent = 0; gaps = []
    while time.time() - t0 < SOAK_S:
        time.sleep(1.0)
        s = link(e)
        if s["state"] in ("ENDED", "READY"):
            runs += 1; gaps.append(s["tx_gap_max_ms"])
            e.ok("motion", {"on": True}, tok=True); e.ok("r14_arm", tok=True); wait_link(e, ("STREAMING",), 10)
        elif s["state"] != "STREAMING":
            raise AssertionError("soak: link %s %s after %.0f s" % (s["state"], s["why"], time.time() - t0))
        if time.time() - last > 60:
            last = time.time(); print("  soak %.0f s: runs %d, COM:RAW %d, state %s" % (time.time() - t0, runs, s["sent_raw"], s["state"]), flush=True)
    s = link(e); ss = e.ok("stream_stats")
    e.call("stop"); wait_link(e, ("ENDED", "READY"), 15)
    c = e.ok("debug_sim_cued", tok=True)
    print("  soak %.0f s at 1 kHz: %d runs, board model %s, stream %s" % (SOAK_S, runs, c, ss))
    check(c["total"] > SOAK_S * 80 and c["not_cued"] == 0 and c["out_of_order"] == 0 and c["wrong_tag"] == 0, "zero dropped / out-of-order frames at the board model")
    check(ss["seq_missing"] == 0 and ss["overruns"] == 0, "no plugin sample lost before the link (seq missing %d, overruns %d)" % (ss["seq_missing"], ss["overruns"]))
    check(e.stop() == 0, "quit 0")


def t_tick():
    """The motion tick: parked while nothing moves; while a run is in hand it ticks at the asked rate on its own thread;
    lateness (actual wake - scheduled time) p50 / p99 / max at 250 and 1000 Hz while streaming a 1 kHz feed."""
    f = Feed("tick"); f.hz(1000)
    e = m1_engine("m1_tick", f); wait_board(e)
    time.sleep(1.5)
    tk = e.ok("engine_state")["tick"]
    check(not tk["running"] and tk["ticks"] == 0, "the tick is parked while nothing moves (ticks %d)" % tk["ticks"])
    out = []
    for i, hz in enumerate((250, 1000)):
        e.ok("tick_set", {"hz": hz}, tok=True)          # at rest
        if i == 0: session(e, os.path.join(e.home, "logs", "session-tick.log"))
        else:
            e.ok("motion", {"on": True}, tok=True); e.ok("r14_arm", tok=True); wait_link(e, ("STREAMING",), 10)
        r = e.call("tick_set", {"hz": 500}, tok=True)
        check(not r["ok"] and r["code"] == "REFUSED", "tick_set refused while a run is in hand")
        time.sleep(1.0)
        t0 = e.ok("engine_state")["tick"]; secs = 20.0; time.sleep(secs)
        t1 = e.ok("engine_state")["tick"]; l = t1["lateness"]
        rate = (t1["ticks"] - t0["ticks"]) / secs
        out.append((hz, rate, l.get("p50_ms"), l.get("p99_ms"), l.get("max_ms"), t1["late_over_1ms"], t1["missed"]))
        print("  tick %4d Hz while streaming: %.1f ticks/s, lateness p50 %.3f ms p99 %.3f ms p99.9 %.3f ms max %.3f ms, late>1ms %d, missed %d (window %d ticks)" %
              (hz, rate, l["p50_ms"], l["p99_ms"], l["p999_ms"], l["max_ms"], t1["late_over_1ms"], t1["missed"], l["window_ticks"]))
        check(t1["running"] and abs(rate - hz) / hz < 0.03, "ticks at %d Hz (%.1f /s)" % (hz, rate))
        check(l["p99_ms"] < 2.0, "lateness p99 under 2 ms at %d Hz (%.3f ms)" % (hz, l["p99_ms"]))
        st = e.ok("engine_state")
        check(st["tick"]["profile_syncs"] >= 1, "the tick synced the next arm's profile (%d)" % st["tick"]["profile_syncs"])
        e.call("stop"); wait_link(e, ("ENDED", "READY"), 15)
        time.sleep(2.5)
    check(not e.ok("engine_state")["tick"]["running"], "parked again after the stop (gate closed, no run)")
    check(e.stop() == 0, "quit 0")


TESTS = {"m1_tick": t_tick, "m1_stream": t_stream, "m1_stop_latency": t_stop_latency, "m1_plugin_switch": t_plugin_switch, "m1_kill": t_kill,
         "m1_client_kill": t_client_kill, "m1_session_lines": t_session_lines, "m1_soak": t_soak}
