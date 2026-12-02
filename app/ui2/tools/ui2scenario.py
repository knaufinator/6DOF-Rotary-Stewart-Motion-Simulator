r"""ui2scenario.py: start / stop a fresh engine (SIMULATED board) + the new app (stewart-app.exe) in a named scenario, for usability
trials. Nothing here touches a COM port, port 8770 or any process it did not start. Ports 8791-8799 only.

  python ui2scenario.py list
  python ui2scenario.py start <scenario>        fresh engine + app; previous run of this harness stopped first
  python ui2scenario.py stop                    app and engine quit (killed only if they do not end), feed ended
  python ui2scenario.py status                  what runs (pids, ports) - no rig state
  python ui2scenario.py truth                   TEST JUDGE ONLY: engine + app state as JSON (testers must not use it)
  python ui2scenario.py judge <task-id>         TEST JUDGE ONLY: PASS / FAIL of one task's check (tasks.json)
  python ui2scenario.py feed <hz>               the synthetic game's motion rate (0 = the game sends nothing)
  python ui2scenario.py kill-app | kill-engine  resilience tests (hard kill of our own process)
  python ui2scenario.py start-app | start-engine
  python ui2scenario.py physical <action>       what the person at the rig does with his HANDS (testers may use it):
                                                motor-power-off | motor-power-on | motor-power-cycle | pause-press | pause-release |
                                                motor-3-alarm | game-pause | game-resume

Run folder: <this tools folder>\..\run (current.json, home\ = the engine's data folder, logs).
APP48: the scenarios are reached on the simulated BUILD-47 board through the real verbs (rig setup stored on the board, homing,
the board's own auto-home, its silence walk, the Pause button); debug_scenario only moves the simulated HARDWARE (drive power
lines, an alarm, the Pause button, the plant). Homing in the scenarios uses fast test values (engine_settings.json).
"""
import ctypes, json, os, shutil, socket, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
BIN = os.path.join(ROOT, "bin")
RUN = os.path.join(ROOT, "run")
STATE = os.path.join(RUN, "current.json")
ENGINE = os.path.join(BIN, "stewart-engine.exe")
APP = os.path.join(BIN, "stewart-app.exe")
ENGINE_PORTS = range(8791, 8796)
AUTO_PORTS = range(8796, 8800)
SIZE = os.environ.get("UI2_SIZE", "1100x780")
DETACHED = 0x00000008 | 0x00000200   # DETACHED_PROCESS | CREATE_NEW_PROCESS_GROUP
NO_WINDOW = 0x08000000

SCENARIOS = {
    "fresh": "first start: the rig controller is blank (rig setup not chosen, homing by itself off), motors on, the game not running",
    "first_question": "rig setup chosen (platform mounted); the one first-run question: home by itself when the motor power comes on?",
    "needs_home": "platform mounted, homing by itself on, motors on, not homed (the controller started with the power on); the game is running",
    "ready": "homed by you, platform mounted, automatic follow on, the game is not sending yet (start-of-session)",
    "streaming": "homed and following Assetto Corsa, game data arriving",
    "stopped": "homed, the driver pressed STOP earlier; the game is running",
    "refused_unloaded_choice": "not homed, rig setup NOT chosen (so the controller cannot home); the game is running",
    "data_lost_hold": "was following, then the game stopped sending (pause menu): the controller held, walked to the middle (its 3 s) and waits",
    "fault_drive_alarm": "was following; motor 3's motor driver reported an alarm: motion stopped",
    "motor_power_off": "homed and idle; the motor power was switched off at the supply",
    "paused": "following; the Pause (E-stop) button is pressed",
    "engine_down": "the rig software (engine) is not running; only the app is open",
    "profile_mismatch": "homed, following on, the rig controller refuses the game's settings (a lying simulated controller)",
    "copied_by_mistake": "following AC; iRacing had its own settings (strength 30 %, tilt 2) and they were just overwritten by a copy from AC",
    "bench_needs_home": "arms bare on the bench (setup stored), motors on, not homed; the game is running",
    "restarted": "the rig was following AC; the rig software was restarted (with the simulated controller inside it, the controller restarts too: setup kept, homing needed)",
    "old_firmware": "the rig controller runs build 41 (the rig today): status only",
}
PHYSICAL = {"motor-power-off": [{"motors_on": False}], "motor-power-on": [{"motors_on": True}],
            "motor-power-cycle": [{"motors_on": False}, {"motors_on": True}],
            "pause-press": [{"estop": True}], "pause-release": [{"estop": False}], "motor-3-alarm": [{"alarm_drive": 3}]}
FAST = {"format": "stewart-engine-settings", "version": 1, "home_speed_dps": 20.0, "home_approach_dps": 2.0, "home_travel_deg": 110.0,
        "home_reps": 1, "home_timeout_s": 120, "home_far": True}


def port_free(p):
    s = socket.socket(); s.settimeout(0.3)
    try: return s.connect_ex(("127.0.0.1", p)) != 0
    finally: s.close()


def call(port, cmd, args=None, token=None, timeout=20.0):
    s = socket.create_connection(("127.0.0.1", port), timeout=timeout)
    try:
        req = {"id": 1, "cmd": cmd, "args": args or {}}
        if token: req["token"] = token
        s.sendall((json.dumps(req) + "\n").encode()); buf = b""
        while b"\n" not in buf:
            d = s.recv(1 << 20)
            if not d: raise ConnectionError("closed")
            buf += d
        return json.loads(buf.split(b"\n", 1)[0])
    finally: s.close()


def auto(port, obj, timeout=60.0):
    s = socket.create_connection(("127.0.0.1", port), timeout=timeout)
    try:
        s.sendall((json.dumps(obj) + "\n").encode()); buf = b""
        while b"\n" not in buf:
            d = s.recv(65536)
            if not d: raise ConnectionError("closed")
            buf += d
        return json.loads(buf.split(b"\n", 1)[0])
    finally: s.close()


def load():
    try:
        with open(STATE) as f: return json.load(f)
    except (OSError, ValueError): return None


def save(st):
    os.makedirs(RUN, exist_ok=True)
    with open(STATE, "w") as f: json.dump(st, f, indent=1)


def token(st):
    with open(os.path.join(st["home"], "token")) as f: return f.read().strip()


def alive(pid):
    if not pid: return False
    h = ctypes.windll.kernel32.OpenProcess(0x1000, False, pid)
    if not h: return False
    code = ctypes.c_ulong(); ctypes.windll.kernel32.GetExitCodeProcess(h, ctypes.byref(code)); ctypes.windll.kernel32.CloseHandle(h)
    return code.value == 259


def kill(pid):
    h = ctypes.windll.kernel32.OpenProcess(0x0001, False, pid)
    if h: ctypes.windll.kernel32.TerminateProcess(h, 1); ctypes.windll.kernel32.CloseHandle(h)


def engine_env(st):
    e = dict(os.environ)
    for k in ("STEWART_DOCUMENTATION_MODE", "STEWART_CTRL_PORT", "STEWART_PROFILE_DIR", "STEWART_ENGINE_PLUGIN_DIR", "STEWART_AC_REC", "STEWART_HOLDPROBE_OUT"): e.pop(k, None)
    e["STEWART_ENGINE_HOME"] = st["home"]; e["STEWART_AC_SHM_PREFIX"] = st["prefix"]
    e["STEWART_EXPORT_DIR"] = os.path.join(st["home"], "exports")   # round 3: the engine exports to Documents unless told otherwise
    return e


def engine_args(st):
    return ["--port", str(st["engine_port"]), "--instance", st["instance"], "--no-tray", "--test-seams"] + (["--sim-level", "41"] if st.get("scenario") == "old_firmware" else [])


def start_engine(st):
    assert st["engine_port"] != 8770
    if not port_free(st["engine_port"]): raise RuntimeError("engine port %d taken" % st["engine_port"])
    p = subprocess.Popen([ENGINE] + engine_args(st), env=engine_env(st), cwd=BIN, creationflags=DETACHED)
    st["engine_pid"] = p.pid
    for _ in range(200):
        try:
            if call(st["engine_port"], "hello", {"client": "ui2scenario", "api": 5}, timeout=1)["ok"]: break
        except OSError: pass
        time.sleep(0.1)
    else: raise RuntimeError("engine did not come up")
    for _ in range(100):   # the engine's open of the simulated board
        r = call(st["engine_port"], "rig_state")["result"]
        if r["board"]["connected"]: break
        time.sleep(0.1)
    save(st)


def start_app(st):
    args = [APP, "--engine-port", str(st["engine_port"]), "--engine-home", st["home"], "--engine-exe", ENGINE,
            "--engine-args", " ".join(engine_args(st)), "--automation-port", str(st["auto_port"]), "--size", SIZE, "--pos", "60,40"]
    p = subprocess.Popen(args, env=engine_env(st), cwd=BIN, creationflags=DETACHED)
    st["app_pid"] = p.pid
    for _ in range(100):
        try:
            if auto(st["auto_port"], {"cmd": "size"}, timeout=2)["ok"]: break
        except OSError: pass
        time.sleep(0.1)
    else: raise RuntimeError("app automation did not come up")
    save(st)


def set_feed(st, hz):
    with open(st["feed_control"], "w") as f: f.write(str(hz))
    st["feed_hz"] = hz; save(st)


def scen(st, **kw):
    r = call(st["engine_port"], "debug_scenario", kw, token(st))
    if not r["ok"]: raise RuntimeError("debug_scenario: %s" % r)
    return r["result"]


def wait_phase(st, want, secs=60):
    t0 = time.time(); ph = None
    while time.time() - t0 < secs:
        ph = call(st["engine_port"], "rig_state")["result"]["phase"]
        if ph in want: return ph
        time.sleep(0.2)
    raise RuntimeError("phase %s, wanted %s" % (ph, want))


def verb(st, cmd, args=None, timeout=60):
    r = call(st["engine_port"], cmd, args or {}, token(st), timeout=timeout)
    if not r["ok"]: raise RuntimeError("%s: %s" % (cmd, r))
    return r["result"]


def wait_homed(st, secs=90):
    t0 = time.time()
    while time.time() - t0 < secs:
        r = call(st["engine_port"], "rig_state")["result"]
        if r["home"]["homed_mask"] == 63 and not r["home"]["homing"]: return
        time.sleep(0.2)
    raise RuntimeError("not homed")


def setup(st, load="loaded", offer="yes", home=True):
    """The rig as the owner sets it up once (stored on the simulated controller), then homed by him (Home the rig)."""
    scen(st, plant=1 if load == "loaded" else 0)
    wait_phase(st, ("choose_load",)); verb(st, "rig_load_set", {"load": load})
    wait_phase(st, ("autohome_question",)); verb(st, "autohome_offer", {"answer": offer})
    if home:
        time.sleep(3.5); verb(st, "home"); wait_homed(st)


def cmd_stop(quiet=False):
    st = load()
    if not st: return
    if st.get("app_pid") and alive(st["app_pid"]):
        try: auto(st["auto_port"], {"cmd": "quit"}, timeout=3)
        except OSError: pass
        for _ in range(50):
            if not alive(st["app_pid"]): break
            time.sleep(0.1)
        if alive(st["app_pid"]): kill(st["app_pid"])
    # The engine: ours by its port (a start from the app's "Start the engine" button runs with our instance and home).
    pid = st.get("engine_pid")
    try:
        es = call(st["engine_port"], "engine_state", timeout=2)["result"]
        if es.get("instance") == st["instance"]:
            pid = es["pid"]
            call(st["engine_port"], "quit", token=token(st), timeout=5)
    except OSError: pass
    for _ in range(100):
        if not pid or not alive(pid): break
        time.sleep(0.1)
    if pid and alive(pid): kill(pid)
    try:
        with open(st["feed_control"], "w") as f: f.write("quit")
    except OSError: pass
    for _ in range(50):
        if not alive(st.get("feed_pid")): break
        time.sleep(0.1)
    if alive(st.get("feed_pid")): kill(st["feed_pid"])
    st["stopped"] = time.time(); st["app_pid"] = st["engine_pid"] = st["feed_pid"] = None; save(st)
    if not quiet: print("stopped")


def cmd_start(name):
    if os.environ.get("STEWART_RIG_BUSY") and os.path.exists(os.environ["STEWART_RIG_BUSY"]): sys.exit("RIG_BUSY present: not starting")
    if name not in SCENARIOS: sys.exit("unknown scenario; see: list")
    cmd_stop(quiet=True)
    n = int(time.time()) % 100000
    home = os.path.join(RUN, "home")
    if os.path.exists(home): shutil.rmtree(home, ignore_errors=True)
    os.makedirs(home, exist_ok=True)
    ep = next(p for p in ENGINE_PORTS if port_free(p)); ap = next(p for p in AUTO_PORTS if port_free(p))
    st = {"scenario": name, "home": home, "engine_port": ep, "auto_port": ap, "instance": "ui2t-%d" % n,
          "prefix": "Local\\stewart_ui2_%d_" % n, "feed_control": os.path.join(RUN, "feed_hz.txt"), "started": time.time()}
    with open(st["feed_control"], "w") as f: f.write("0")
    fl = open(os.path.join(RUN, "feed.log"), "w")
    fp = subprocess.Popen([sys.executable, "-I", os.path.join(HERE, "ui2feed.py"), "--prefix", st["prefix"], "--control", st["feed_control"]]
                          + (["--synth"] if os.environ.get("UI2_FEED") == "synth" else []),
                          stdout=fl, stderr=subprocess.STDOUT, creationflags=DETACHED | NO_WINDOW)
    st["feed_pid"] = fp.pid; st["feed_hz"] = 0; save(st)
    for _ in range(100):   # round 5: the lap feed loads the recording first (its "ready" line)
        try:
            if "feed" in open(os.path.join(RUN, "feed.log")).read(): break
        except OSError: pass
        time.sleep(0.1)
    time.sleep(0.5)
    with open(os.path.join(home, "engine_settings.json"), "w") as f: json.dump(FAST, f)   # fast test homing values
    start_engine(st)
    if name == "engine_down":
        # The rig software ran before (setup stored on the controller, homed), then stopped: a restart must not re-ask.
        setup(st)
        call(st["engine_port"], "quit", token=token(st), timeout=5)
        for _ in range(100):
            if port_free(st["engine_port"]): break
            time.sleep(0.1)
        time.sleep(0.5)
    elif name == "fresh": pass
    elif name == "old_firmware": wait_phase(st, ("firmware_old",))
    elif name == "refused_unloaded_choice": set_feed(st, 100)
    elif name == "first_question": scen(st, plant=1); wait_phase(st, ("choose_load",)); verb(st, "rig_load_set", {"load": "loaded"}); wait_phase(st, ("autohome_question",))
    elif name == "needs_home": setup(st, home=False); set_feed(st, 100)
    elif name == "bench_needs_home": setup(st, load="unloaded", home=False); set_feed(st, 100)
    elif name == "motor_power_off": setup(st); scen(st, motors_on=False); wait_phase(st, ("motors_off",))
    else:
        setup(st)
        if name == "ready": wait_phase(st, ("waiting_game",))
        else:
            set_feed(st, 100); wait_phase(st, ("following",))
            if name == "stopped": call(st["engine_port"], "stop"); wait_phase(st, ("stopped",))
            elif name == "data_lost_hold": set_feed(st, 0); wait_phase(st, ("waiting_home",), 30)
            elif name == "paused": scen(st, estop=True); wait_phase(st, ("paused",))
            elif name == "restarted":
                pid = call(st["engine_port"], "engine_state")["result"]["pid"]; kill(pid)
                for _ in range(100):
                    if port_free(st["engine_port"]): break
                    time.sleep(0.1)
                start_engine(st); wait_phase(st, ("needs_home", "motors_off", "stopped"))
            elif name == "copied_by_mistake":
                tk = token(st)
                for a in ({"key": "iracing", "gain_milli": 300, "tilt_level": 2, "what": "owner's own iRacing tuning"}, {"key": "iracing", "copy_from": "assetto_corsa"}):
                    r = call(st["engine_port"], "profile_set", a, tk)
                    if not r["ok"]: raise RuntimeError("profile_set: %s" % r)
            elif name == "fault_drive_alarm": scen(st, alarm_drive=3); wait_phase(st, ("fault",))
            elif name == "profile_mismatch":   # the simulated controller lies once (the refusal is real); "Send settings again" then works
                scen(st, mismatch=True); verb(st, "profile_resend"); wait_phase(st, ("settings_not_accepted",)); scen(st, mismatch=False)
    if name != "engine_down": st["truth0"] = truth(st); save(st)
    start_app(st)
    time.sleep(1.0)
    print("scenario %s running: app window '6DOF Rig (test mode)'; drive it with ui2drive.py" % name)


def truth(st):
    out = {"scenario": st.get("scenario"), "engine_up": False}
    try:
        r = call(st["engine_port"], "rig_state", timeout=3)
        out["engine_up"] = True; out["rig"] = r["result"]
        es = call(st["engine_port"], "engine_state", timeout=3)["result"]
        out["engine"] = {"pid": es["pid"], "state": es["state"], "stops": es["stops"], "estops": es["estops"], "instance": es["instance"]}
        out["profiles"] = {}
        for p in call(st["engine_port"], "profile_list")["result"]["profiles"]:
            g = call(st["engine_port"], "profile_get", {"key": p["key"]})["result"]["profile"]
            c = g["cue"]
            out["profiles"][p["key"]] = {"verified": g["verified"], "note": g["note"], "gain_milli": c["gain_milli"], "tilt_level": c["tilt"]["level"],
                                         "cueax_gain": c["cueax"]["gain_milli"], "cueax_lp": c["cueax"]["lp_mhz"], "wash_custom": c["washout"]["custom"],
                                         "wash_hp": c["washout"]["hp_mhz"]}
        ex = os.path.join(st["home"], "exports")
        out["exports"] = sorted(os.listdir(ex)) if os.path.isdir(ex) else []
    except (OSError, KeyError) as e: out["engine_error"] = repr(e)
    try: out["app"] = auto(st["auto_port"], {"cmd": "truth"}, timeout=3)
    except OSError: out["app"] = None
    return out


def main():
    a = sys.argv[1:]
    if not a or a[0] in ("-h", "--help"): print(__doc__); return
    c = a[0]
    if c == "list":
        for k, v in SCENARIOS.items(): print("%-26s %s" % (k, v))
    elif c == "start": cmd_start(a[1])
    elif c == "stop": cmd_stop()
    elif c == "status":
        st = load(); print(json.dumps({k: st.get(k) for k in ("scenario", "engine_port", "auto_port", "engine_pid", "app_pid", "feed_pid", "feed_hz")} if st else {}, indent=1))
    elif c == "truth": print(json.dumps(truth(load()), indent=1))
    elif c == "judge":
        with open(os.path.join(HERE, "tasks.json")) as f: tasks = {t["id"]: t for t in json.load(f)["tasks"]}
        t = tasks[a[1]]; st = load(); now = truth(st); t0 = st.get("truth0") or {}
        try: ok = bool(eval(t["check"], {"t": now, "t0": t0}))
        except Exception as e: ok = False; print("check error:", repr(e))
        print("%s %s: %s" % ("PASS" if ok else "FAIL", t["id"], t["check"]))
    elif c == "feed": st = load(); set_feed(st, float(a[1])); print("feed", a[1])
    elif c == "physical":
        st = load(); act = a[1] if len(a) > 1 else ""
        if act == "game-pause": set_feed(st, 0); print("the game is paused (it sends no motion)")
        elif act == "game-resume": set_feed(st, 100); print("the game is running again (it sends motion)")
        elif act in PHYSICAL:
            for i, step in enumerate(PHYSICAL[act]):
                if i: time.sleep(2.5)   # the controller debounces the power lines (0.5 s off, 2 s on)
                scen(st, **step)
            print({"motor-power-off": "motor power switched OFF at the power supply", "motor-power-on": "motor power switched ON at the power supply",
                   "motor-power-cycle": "motor power switched OFF, then ON again at the power supply", "pause-press": "the Pause (E-stop) button is PRESSED",
                   "pause-release": "the Pause (E-stop) button is RELEASED", "motor-3-alarm": "motor 3's driver goes into alarm"}[act])
        else: print("physical actions: motor-power-off | motor-power-on | motor-power-cycle | pause-press | pause-release | motor-3-alarm | game-pause | game-resume")
    elif c == "kill-app": st = load(); kill(st["app_pid"]); print("app killed")
    elif c == "kill-engine":
        st = load(); pid = call(st["engine_port"], "engine_state")["result"]["pid"]; kill(pid); print("engine killed", pid)
    elif c == "start-app": st = load(); start_app(st); print("app started")
    elif c == "start-engine": st = load(); start_engine(st); print("engine started")
    else: print(__doc__)


if __name__ == "__main__":
    main()
