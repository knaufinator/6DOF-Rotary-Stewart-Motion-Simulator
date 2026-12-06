r"""test_engine.py: the stewart-engine tests (ENGINE M0 / M1; docs/ENGINE_ARCHITECTURE.md, "Tests").

  python -I test_engine.py <test> --exe <stewart-engine.exe> --work <dir>

Every test starts its own engine instance(s) on a port in 8791..8799 (never 8770), with STEWART_ENGINE_HOME in <work>, the
simulated board only (no COM port), and stops every instance it started (quit with the token; kill only its own process if
it does not end). Exit 0 pass, 1 fail, 77 skipped (no desktop for the tray test). Each test prints its measured numbers.
"""
import argparse, ctypes, ctypes.wintypes as wt, json, os, re, shutil, socket, statistics, subprocess, sys, threading, time, winreg

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import engine_client as E

A = None
STARTED = []


def eng(name, **kw):
    e = E.Engine(A.exe, A.work, name, **kw)
    STARTED.append(e)
    return e


def check(cond, msg):
    if not cond: raise AssertionError(msg)
    print("  ok:", msg)


def wait_board(e, secs=10.0):
    t0 = time.time()
    while time.time() - t0 < secs:
        s = e.ok("r14_status")
        if s["open"] and s["state"] in ("READY", "FAULT"): return s
        time.sleep(0.05)
    raise AssertionError("board not open: %s" % e.ok("r14_status"))


# ── M0 ──────────────────────────────────────────────────────────────
def t_smoke():
    e = eng("smoke").start()
    h = e.ok("hello", {"client": "test", "api": 3})
    check(h["app"] == "stewart-engine" and h["api"] == 5 and h["api_min"] == 2, "hello: engine api 5 (APP48: the real board model), serves api >= 2")
    r = e.call("hello", {"client": "old", "api": 1})
    check(not r["ok"] and r["code"] == "VERSION", "hello from an api-1 client refused VERSION")
    check(e.ok("ping")["app"] == "stewart-engine", "ping (app-compatible fields)")
    s = wait_board(e)
    # APP48: one open of the simulated build-47 board for the engine's life (it never arms by itself: the gate stays closed)
    check(s["simulated"] and not s["token_auto"] and "homing=42" in s["build_line"] and "estop_pause=1" in s["build_line"] and not s["gate"],
          "the engine opens the simulated build-47 board at start (gate closed, nothing armed)")
    st = e.wait_state(("needs_home",))
    check(st["state"] == "needs_home", "engine state %s (the simulated board boots not homed)" % st["state"])
    caps = e.ok("capabilities")
    classes = {v["verb"]: v["class"] for v in caps["verbs"]}
    check(classes["r14_arm"] == "motion" and classes["r14_open"] == "state" and classes["estop"] == "stop" and classes["engine_state"] == "read", "capabilities carry the verb classes")
    pl = e.ok("plugin_list")
    check(any(p["name"] == "AC Raw SHM" and p["game_id"] == 1 for p in pl["plugins"]), "plugins scanned from <exe_dir>\\plugins: AC Raw SHM game 1")
    check(any(p["key"] == "assetto_corsa" for p in e.ok("profile_list")["profiles"]), "game profiles made in the engine's data folder")
    check(e.ok("profile_get", {"key": "assetto_corsa"})["digest"] == "afda4597", "AC profile digest afda4597 (docs/GAME_PROFILES.md)")
    pf = e.ok("perf")
    check(pf["threads"] > 0 and pf["working_set_mb"] > 0, "perf: %d threads, %.1f MB working set, %d handles" % (pf["threads"], pf["working_set_mb"], pf["handles"]))
    for v, code in (("screenshot", "UI_ONLY"), ("ui_set", "UI_ONLY"), ("r14_home_all", "NOT_IN_ENGINE"), ("no_such_verb", "UNKNOWN_VERB")):
        r = e.call(v)
        check(not r["ok"] and r["code"] == code, "%s -> %s" % (v, code))
    t0 = time.perf_counter(); c = e.ok("r14_close", tok=True)
    check(not e.ok("r14_status")["open"], "r14_close (token) closes the link in %.0f ms" % ((time.perf_counter() - t0) * 1000))
    check(e.wait_state(("no_board",))["state"] == "no_board", "engine state no_board after the close")
    e.ok("board_status_open", tok=True); wait_board(e)
    check(e.ok("r14_status")["open"], "board_status_open opens it again")
    r = e.call("r14_open", {"port": "COM10", "token_auto": True}, tok=True)
    check(not r["ok"] and "REAL_PORT_REFUSED" in r["error"] or "already open" in r["error"], "a COM port is refused (%s)" % r.get("error", "")[:60])
    e.ok("r14_close", tok=True)
    r = e.call("r14_open", {"port": "COM10", "token_auto": True}, tok=True)
    check(not r["ok"] and "REAL_PORT_REFUSED" in r["error"], "COM10 refused without --allow-real-port: REAL_PORT_REFUSED")
    rc = e.stop()
    check(rc == 0, "quit: exit code 0")
    check(E.port_free(e.port), "port %d free after the quit" % e.port)


def t_modules():
    e = eng("modules").start()
    wait_board(e)
    mods = [os.path.basename(m).lower() for m in E.modules(e.proc.pid)]
    print("  modules (%d):" % len(mods), " ".join(sorted(mods)))
    for bad in ("opengl32.dll", "glu32.dll", "glfw3.dll", "glfw.dll", "d3d11.dll", "d3d9.dll", "dxgi.dll", "nvoglv64.dll", "atio6axx.dll", "ig9icd64.dll"):
        check(bad not in mods, "%s not loaded" % bad)
    with open(A.exe, "rb") as f: img = f.read()
    for s in (b"OPENGL32.dll", b"opengl32.dll", b"glfwInit", b"ImGui", b"glClear"):
        check(s not in img, "%s not in the exe image (no graphics linked)" % s.decode())
    check(e.stop() == 0, "quit 0")


def t_single_instance():
    inst = "t-single-%d" % os.getpid()
    a = eng("single_a", instance=inst).start()
    pb = E.pick_port(exclude=(a.port,))
    b = eng("single_b", instance=inst, port=pb)
    b.start(wait=False)
    rc = b.proc.wait(timeout=15)
    check(rc == 3, "a second launch of the same instance exits 3")
    t0 = time.time(); n = 0
    while time.time() - t0 < 5:
        n = a.ok("engine_state")["second_launches"]
        if n: break
        time.sleep(0.05)
    check(n == 1, "the first engine was told (second_launches %d)" % n)
    check(E.port_free(pb), "the second launch never bound its port")
    c = eng("single_c", port=pb).start()   # another instance name runs beside it
    check(c.ok("hello")["instance"] != a.ok("hello")["instance"], "another instance name runs beside it")
    check(c.stop() == 0 and a.stop() == 0, "both quit 0")


def t_token():
    e = eng("token").start()
    tok = e.token()
    check(re.fullmatch(r"[0-9a-f]{64}", tok) is not None, "token file: 64 hex characters in the engine's data folder")
    for v in ("engine_state", "r14_status", "log_tail", "perf", "capabilities", "plugin_list", "profile_list", "settings_get"):
        check(e.call(v)["ok"], "read-only %s without a token" % v)
    for v, a in (("r14_close", {}), ("r14_arm", {}), ("motion", {"on": True}), ("plugin", {"action": "activate", "name": "AC"}), ("quit", {}), ("debug_sleep", {"ms": 1})):
        r = e.call(v, a)
        check(not r["ok"] and r["code"] == "TOKEN_REQUIRED", "%s without a token: TOKEN_REQUIRED" % v)
        r = E.call(e.port, v, a, token="0" * 64)
        check(not r["ok"] and r["code"] == "TOKEN_BAD", "%s with a wrong token: TOKEN_BAD" % v)
    for v, a in (("stop", {}), ("estop", {}), ("r14_stop", {}), ("motion", {"on": False})):
        check(e.call(v, a)["ok"], "stop verb %s %s without a token (stops are always allowed)" % (v, a))
    check(e.ok("motion", {"on": True}, tok=True)["motion_started"], "motion on with the token")
    st = e.ok("engine_state")
    check(st["api"]["token_refused"] >= 12, "refusals counted (%d)" % st["api"]["token_refused"])
    logs = "".join(open(os.path.join(e.home, "logs", f), errors="replace").read() for f in os.listdir(os.path.join(e.home, "logs")) if f.startswith("engine-"))
    check(tok not in logs, "the token never appears in the engine log")
    check(e.stop() == 0, "quit 0")


def raw_probe(port, data, wait=2.0):
    s = socket.create_connection(("127.0.0.1", port), timeout=wait)
    try:
        s.sendall(data); got = b""; t0 = time.time()
        while time.time() - t0 < wait:
            try:
                d = s.recv(4096)
            except socket.timeout: return got, False
            except ConnectionResetError: return got, True
            if not d: return got, True
            got += d
        return got, False
    finally:
        s.close()


def t_http():
    e = eng("http").start()
    for name, data in (("GET", b"GET / HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n"),
                       ("POST from a page", b"POST /x HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Type: text/plain\r\nContent-Length: 40\r\n\r\n{\"id\":1,\"cmd\":\"estop\",\"args\":{}}\n"),
                       ("OPTIONS preflight", b"OPTIONS / HTTP/1.1\r\nOrigin: http://evil.example\r\n\r\n"),
                       ("not JSON", b"hello engine\n")):
        got, closed = raw_probe(e.port, data)
        check(got == b"" and closed, "%s: closed with no reply" % name)
    st = e.ok("engine_state")
    check(st["api"]["http_rejected"] == 4 and st["estops"] == 0, "4 rejected, the E-STOP inside the POST body never ran")
    check(e.ok("ping")["app"] == "stewart-engine", "the engine still answers")
    check(e.stop() == 0, "quit 0")


def t_exclusive_port():
    e = eng("excl").start()
    for opt in ("SO_REUSEADDR", "none"):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if opt == "SO_REUSEADDR": s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(("127.0.0.1", e.port)); bound = True
        except OSError: bound = False
        finally: s.close()
        check(not bound, "a second bind of 127.0.0.1:%d with %s fails" % (e.port, opt))
    # A wildcard bind (0.0.0.0) by another program is allowed by Windows beside a specific-address exclusive bind, but it can
    # never take the loopback connections: the most specific binding wins. Proven: with a 0.0.0.0 listener present, a client
    # of 127.0.0.1:<port> still reaches the engine.
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.bind(("0.0.0.0", e.port)); s.listen(4); wild = True
    except OSError: wild = False
    try:
        r = E.call(e.port, "hello", {"client": "test"})
        check(r["ok"] and r["result"]["app"] == "stewart-engine", "a 0.0.0.0:%d listener (bound: %s) cannot take 127.0.0.1 connections: the engine answers" % (e.port, wild))
    finally: s.close()
    f = eng("excl2", port=e.port)
    f.proc = subprocess.Popen(f.args, env=f.env, cwd=f.cwd)
    rc = f.proc.wait(timeout=20)
    check(rc == 4, "a second engine (another instance) on the same port exits 4")
    check(e.ok("ping")["app"] == "stewart-engine", "the first still answers")
    check(e.stop() == 0, "quit 0")


def sub_count(port, topics, hz, secs, action=None):
    c = E.Conn(port); rid = c.send("subscribe", {"topics": topics, "hz": hz})
    r = c.reply(rid); assert r["ok"], r
    times = []; logs = []; t0 = time.perf_counter(); acted = False
    while time.perf_counter() - t0 < secs:
        m = c.line(timeout=2.0)
        if m.get("topic") == "status": times.append(time.perf_counter())
        elif m.get("topic") == "log": logs.extend(m["lines"])
        if action and not acted and time.perf_counter() - t0 > secs / 2: action(); acted = True
    c.close()
    return times, logs


def t_subscribe():
    e = eng("subscribe").start(); wait_board(e)
    rows = []
    for hz in (10, 50, 100):
        secs = 6.0
        times, _ = sub_count(e.port, ["status"], hz, secs)
        dts = [b - a for a, b in zip(times, times[1:])]
        rate = (len(times) - 1) / (times[-1] - times[0])
        rows.append((hz, len(times), rate, statistics.median(dts) * 1000, max(dts) * 1000))
        print("  %3d Hz asked: %d pushes in %.1f s, %.2f Hz, dt median %.2f ms max %.2f ms" % (hz, len(times), secs, rate, statistics.median(dts) * 1000, max(dts) * 1000))
        check(abs(rate - hz) / hz < 0.03, "status at %d Hz delivered at %.2f Hz (within 3 %%)" % (hz, rate))
        check(max(dts) < 3.0 / hz + 0.05, "no push gap over 3 periods + 50 ms at %d Hz (max %.1f ms)" % (hz, max(dts) * 1000))
    times, logs = sub_count(e.port, ["status", "log"], 20, 4.0, action=lambda: e.call("stop"))
    check(any("STOP from api:stop" in l["msg"] for l in logs), "the log topic delivered the stop's log line")
    r = E.call(e.port, "subscribe", {"topics": ["nope"], "hz": 10})
    check(not r["ok"] and r["code"] == "BAD_ARGS", "unknown topic refused")
    r = E.call(e.port, "subscribe", {"topics": ["status"], "hz": 1000})
    check(not r["ok"] and r["code"] == "BAD_ARGS", "hz over 100 refused")
    check(e.stop() == 0, "quit 0")


def t_foreign_cwd():
    cwd = os.path.join(A.work, "foreign_cwd", "elsewhere")
    if os.path.exists(cwd): shutil.rmtree(cwd)
    os.makedirs(cwd)
    e = eng("foreign_cwd", cwd=cwd).start(); wait_board(e)
    p = e.ok("settings_get")["paths"]
    exe_dir = os.path.dirname(os.path.abspath(A.exe))
    check(os.path.normcase(p["exe_dir"]) == os.path.normcase(exe_dir), "exe_dir from the exe, not the working directory")
    check(os.path.normcase(p["plugin_dir"]) == os.path.normcase(os.path.join(exe_dir, "plugins")), "plugins from <exe_dir>\\plugins")
    check(os.path.normcase(p["working_dir_not_used"]) == os.path.normcase(cwd), "it really ran in the foreign directory")
    check(len(e.ok("plugin_list")["plugins"]) >= 2, "plugins found from a foreign working directory")
    check(e.stop() == 0, "quit 0")
    check(os.listdir(cwd) == [], "nothing written into the working directory")


user32 = ctypes.WinDLL("user32", use_last_error=True)
user32.FindWindowW.restype = wt.HWND
user32.FindWindowExW.restype = wt.HWND


def engine_windows(pid):
    out = []; h = None
    while True:
        h = user32.FindWindowExW(None, h, "StewartEngineTrayWindow", None)
        if not h: break
        p = wt.DWORD(); user32.GetWindowThreadProcessId(h, ctypes.byref(p))
        if p.value == pid: out.append(h)
    return out


def t_tray():
    if not user32.FindWindowW("Shell_TrayWnd", None):
        print("SKIP: no taskbar (no interactive desktop)"); sys.exit(77)
    e = eng("tray", tray=True).start(); wait_board(e)
    st = e.ok("engine_state")["tray"]
    check(st["enabled"] and st["added"] and st["adds"] == 1, "tray icon added (Shell_NotifyIconW NIM_ADD)")
    ws = engine_windows(e.proc.pid)
    check(len(ws) == 1 and not user32.IsWindowVisible(ws[0]), "one hidden tray window, never shown")
    msg = user32.RegisterWindowMessageW("TaskbarCreated")
    user32.PostMessageW(ws[0], msg, 0, 0)    # as Explorer does after a restart
    t0 = time.time(); n = 0
    while time.time() - t0 < 5:
        n = e.ok("engine_state")["tray"]["readds"]
        if n: break
        time.sleep(0.1)
    check(n == 1, "TaskbarCreated: the icon is added again (readds %d)" % n)
    e.call("estop")
    # The tooltip follows the state at the engine's 1 Hz housekeeping, and the same housekeeping clears the link's FAULT again
    # (APP48): whether one fixed sample 1.5 s later still sees FAULT depends on that tick's phase. Polled for 3 s instead.
    t0 = time.time(); seen = ""
    while time.time() - t0 < 3.0:
        st = e.ok("engine_state"); seen = st["tooltip"]
        if "FAULT" in seen or st["state"] == "fault": break
        time.sleep(0.05)
    check("FAULT" in seen or st["state"] == "fault", "tooltip follows the state: %s" % seen)
    pid = e.proc.pid
    check(e.stop() == 0, "quit 0")
    check(engine_windows(pid) == [], "the tray window is gone after the quit")


def t_stop_latency():
    e = eng("stop_latency").start(); wait_board(e)
    board_log = e.ok("r14_status")["port"][8:]
    p = lambda v, q: sorted(v)[min(len(v) - 1, int(round(q * (len(v) - 1))))]
    res = {}
    stopper = E.Conn(e.port)          # a client that keeps its connection (the UI, a hotkey helper)
    for mode in ("kept connection", "new connection"):
        lat = []; reply = []
        for i in range(20):
            c = E.Conn(e.port); rid = c.send("debug_sleep", {"ms": 1000}, token=e.token())   # the core thread is busy for 1 s
            # APP48: deterministic setup. The fixed 150 ms wait of before failed in 2 of 8 runs ("busy ''"): the debug_sleep was still
            # queued behind the core thread's 1 Hz housekeeping (the rig model's file save, board reads), which this PC's periodic
            # ~120-260 ms stalls can stretch. Now: wait until the core thread reports it is IN the command (up to 3 s), then stop.
            busy = ""; tw = time.time()
            while time.time() - tw < 3.0:
                busy = e.ok("engine_state")["core_busy"]
                if busy == "debug_sleep": break
                time.sleep(0.01)
            time.sleep(0.05)
            t0 = E.qpc()
            if mode == "kept connection": r = stopper.reply(stopper.send("estop"))
            else: r = e.call("estop")
            t1 = E.qpc()
            assert r["ok"], r
            t_tx = 0
            for _ in range(200):
                t_tx = e.ok("r14_status")["estop_tx_s"]
                if t_tx >= t0: break
                time.sleep(0.005)
            if busy != "debug_sleep" or t_tx < t0: raise AssertionError("round %d: busy %r estop_tx_s %.6f t0 %.6f" % (i, busy, t_tx, t0))
            lat.append((t_tx - t0) * 1000); reply.append((t1 - t0) * 1000)
            c.reply(rid, timeout=10); c.close()
        res[mode] = lat
        print("  estop (%s) -> COM:STOP on the simulated board while the core thread runs a 1 s command (n=20): p50 %.2f ms p99 %.2f ms max %.2f ms; reply p50 %.2f max %.2f ms"
              % (mode, p(lat, .5), p(lat, .99), max(lat), p(reply, .5), max(reply)))
    stopper.close()
    check(max(res["kept connection"]) < 10.0, "kept connection: every COM:STOP within 10 ms of the verb while the core thread was busy (max %.2f ms)" % max(res["kept connection"]))
    check(max(res["new connection"]) < 50.0, "new connection (incl. the client's TCP connect): within 50 ms (max %.2f ms)" % max(res["new connection"]))
    check(e.stop() == 0, "quit 0")
    log = open(board_log, errors="replace").read()
    n = sum(1 for l in log.splitlines() if " TX " in l and l.endswith("COM:STOP"))
    check(n >= 40, "%d COM:STOP lines in the simulated board's TX log (flushed at the close)" % n)


def t_shutdown():
    e = eng("shutdown").start(); s = wait_board(e)
    c = E.Conn(e.port); rid = c.send("subscribe", {"topics": ["status", "log"], "hz": 20}); c.reply(rid)
    pid = e.proc.pid; port = e.port
    t0 = time.time(); rc = e.stop(); dt = time.time() - t0
    check(rc == 0, "quit with a subscribed client: exit 0 in %.2f s" % dt)
    try:
        while True: c.line(timeout=2.0)
    except (ConnectionError, OSError, ValueError): pass
    c.close()
    check(E.port_free(port), "port %d free" % port)
    h = E.k32.OpenProcess(0x1000, False, pid)
    alive = False
    if h:
        code = wt.DWORD(); E.k32.GetExitCodeProcess(wt.HANDLE(h), ctypes.byref(code)); alive = code.value == 259; E.k32.CloseHandle(h)
    check(not alive, "no process left (pid %d)" % pid)
    log = open(s["port"][8:], errors="replace").read()
    check("EV close" in log, "the board link closed in order (EV close in its log)")


def t_crash():
    e = eng("crash").start(); wait_board(e)
    r = None
    try: r = e.call("debug_crash", tok=True, timeout=5)
    except Exception: pass
    rc = e.proc.wait(timeout=20)
    check(rc != 0, "the engine ended after the access violation (exit 0x%08X)" % (rc & 0xFFFFFFFF))
    cd = os.path.join(e.home, "crash")
    files = os.listdir(cd)
    check(any(f.endswith(".log") for f in files) and any(f.endswith(".dmp") for f in files), "crash log and minidump in the data folder: %s" % files)
    logs = "".join(open(os.path.join(e.home, "logs", f), errors="replace").read() for f in os.listdir(os.path.join(e.home, "logs")) if f.startswith("engine-"))
    check("last gasp" in logs, "the last gasp ran (engine log)")
    check(E.port_free(e.port), "port free after the crash")


def t_ui_launch():
    e = eng("ui_launch").start()
    r = e.ok("ui_launch", tok=True)
    check(r["dry_run"] and not r["started"] and r["exe"].lower().endswith("stewart-platform.exe"), "Open full UI: the launch hook computes the app's path, dry-run (test seams)")
    check(r["env"] == "STEWART_CTRL_PORT=8776", "the app would get its own control port 8776 (never 8770)")
    check(os.path.normcase(r["cwd"]) == os.path.normcase(os.path.dirname(os.path.abspath(A.exe))), "working directory: the exe's folder")
    check(e.stop() == 0, "quit 0")


def run_key_value():
    try:
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, r"Software\Microsoft\Windows\CurrentVersion\Run") as k:
            return winreg.QueryValueEx(k, "StewartEngine")[0]
    except OSError: return None


def t_autostart():
    before = run_key_value()
    e = eng("autostart").start()
    r = e.ok("autostart_set", {"on": True}, tok=True)
    check(not r["real_registry"] and r["done"], "auto-start on: recorded as a dry run")
    exe = os.path.abspath(A.exe)
    check(r["key"] == r"Software\Microsoft\Windows\CurrentVersion\Run" and os.path.normcase(r["value"]) == os.path.normcase('"%s" --tray --allow-real-port' % exe),
          "the entry it would write: HKCU Run StewartEngine = \"<exe>\" --tray --allow-real-port (as the desktop shortcut runs the engine for the real board): %s" % r["value"])
    check("--port" not in r["value"] and "--test-seams" not in r["value"] and "--instance" not in r["value"], "no test option of this engine is written (port, instance, seams from the settings / defaults)")
    rec = json.load(open(os.path.join(e.home, "autostart_dryrun.json")))
    check(rec["on"] and rec["name"] == "StewartEngine" and rec["value"] == r["value"], "dry-run record file written (the same command)")
    check(run_key_value() == before, "the registry Run key is unchanged (no StewartEngine value written)")
    startup = os.path.join(os.environ["APPDATA"], r"Microsoft\Windows\Start Menu\Programs\Startup")
    check(not any("stewart" in f.lower() for f in os.listdir(startup)), "nothing in the Startup folder")
    r = e.ok("autostart_set", {"on": False}, tok=True)
    check(not r["on"] and run_key_value() == before, "auto-start off: still no registry change")
    check(e.stop() == 0, "quit 0")


APP_VERBS = ("ping status capabilities ui_get ui_set window_get window_set docs_fixture screenshot log_tail recordings_list recordings_reload "
             "play stop playback_status playback_seek playback_speed playback_loop mca_presets mca_apply_preset mca_get mca_set mca_tilt intensity "
             "axis_set state entities_list entity_add entity_remove hil_connect plugin plugin_params plugin_param_set serial_ports settings_save motion "
             "analyze export_sequence hil_command hil_status hil_raw_mode hil_tx_rate estop entity_enable record recording_delete recording_rename "
             "recordings_save geometry_get geometry_set geometry_push mca_push mca_save console_rate plugin_stats plugin_stream_dump r14_open r14_arm "
             "r14_stop r14_estop r14_close r14_status r14_tilt r14_gear r14_limit r14_css r14_cueax r14_live_tune r14_live_get r14_metrics r14_env "
             "r14_hall r14_seek r14_seek_status r14_home_ref r14_homecal_set r14_homecal_max r14_homecal_off r14_homecal_save r14_homecal_load "
             "r14_homecal_read r14_home_stop r14_home_finetune r14_home_all r14_home_all_status r14_pcb_status r14_field profile_list profile_get "
             "profile_set profile_save profile_state debug_stall perf perf_reset quit").split()


def t_verbs():
    e = eng("verbs", board=False).start()
    caps = {v["verb"]: v["class"] for v in e.ok("capabilities")["verbs"]}
    unknown = [v for v in APP_VERBS if v not in caps]
    print("  app verbs the engine table does not name (answered UNKNOWN_VERB):", unknown)
    # every app verb must have an explicit answer except the homing-calibration family (documented as M3 / M4 work)
    allowed_unknown = {"r14_seek_status", "r14_homecal_set", "r14_homecal_max", "r14_homecal_off", "r14_homecal_save", "r14_homecal_load", "r14_homecal_read", "r14_home_finetune"}
    check(set(unknown) <= allowed_unknown, "every app verb is classified (except the homing-calibration family: %d)" % len(unknown))
    n = {}
    for v, c in caps.items(): n[c] = n.get(c, 0) + 1
    print("  classes:", n)
    check(e.stop() == 0, "quit 0")


# ── M1 (the simulated board streams) ────────────────────────────────
import m1_tests  # noqa: E402  (the M1 tests live in m1_tests.py: they need the AC feed tooling)

TESTS = {"smoke": t_smoke, "modules": t_modules, "single_instance": t_single_instance, "token": t_token, "http": t_http,
         "exclusive_port": t_exclusive_port, "subscribe": t_subscribe, "foreign_cwd": t_foreign_cwd, "tray": t_tray,
         "stop_latency": t_stop_latency, "shutdown": t_shutdown, "crash": t_crash, "ui_launch": t_ui_launch, "autostart": t_autostart,
         "verbs": t_verbs}
TESTS.update(m1_tests.TESTS)
import ui2_tests  # noqa: E402  (UI2: the rig model, api 4)
TESTS.update(ui2_tests.TESTS)
import app48_tests  # noqa: E402  (APP48: the engine on the simulated build-47 board, no MOCK)
TESTS.update(app48_tests.TESTS)
import games_tests  # noqa: E402  (game plugin packages: the shipped games, a dropped-in game, bad packages)
TESTS.update(games_tests.TESTS)


def main():
    global A
    ap = argparse.ArgumentParser(); ap.add_argument("test"); ap.add_argument("--exe", required=True); ap.add_argument("--work", required=True)
    A = ap.parse_args()
    A.exe = os.path.abspath(A.exe)
    os.makedirs(A.work, exist_ok=True)
    if os.environ.get("STEWART_RIG_BUSY") and os.path.exists(os.environ["STEWART_RIG_BUSY"]): print("SKIP: RIG_BUSY"); sys.exit(77)
    d = os.path.join(A.work, A.test)
    if os.path.exists(d): shutil.rmtree(d, ignore_errors=True)
    m1_tests.setup(A, eng, check, wait_board)
    games_tests.setup(A, eng, check, wait_board)
    print("engine test %s (%s)" % (A.test, A.exe))
    rc = 0
    try:
        TESTS[A.test]()
        print("PASS", A.test)
    except AssertionError as ex:
        print("FAIL", A.test, ex); rc = 1
    except Exception as ex:  # noqa: BLE001
        import traceback; traceback.print_exc(); print("FAIL", A.test, repr(ex)); rc = 1
    finally:
        for e in STARTED:
            try:
                if e.proc and e.proc.poll() is None:
                    print("  cleanup: quitting instance", e.name); e.stop()
            except Exception as ex:  # noqa: BLE001
                print("  cleanup:", ex); e.kill()
        m1_tests.cleanup()
    sys.exit(rc)


if __name__ == "__main__":
    main()
