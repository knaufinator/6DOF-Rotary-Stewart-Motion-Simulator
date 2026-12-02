r"""try_it.py (UI2 + APP48, the OWNER's own trial of the new app with his real mouse; started by g33\app48\TRY_IT.cmd).

What it starts (and only this; everything is closed on Q, on closing the window, or if this script dies):
  - the rig software (bin\stewart-engine.exe) on 127.0.0.1:8791 against the SIMULATED build-47 rig controller (its real
    functions: the rig setup and "home by itself" stored on the controller, its homing rules, its walk to the middle when the game
    stops, the Pause button), home folder g33\app48\run\owner\home (never Documents: exports go to run\owner\home\exports);
  - the recorded Assetto Corsa lap (Nordschleife, 300 s, looped) as the "game" (tools\ui2lapfeed.py, a test page prefix);
  - the app (bin\stewart-app.exe) in NORMAL input mode (real mouse and keyboard), first-run state.
All children are in one Windows job object with "kill on close": when this script ends for any reason, they end too.
Nothing here opens a COM port; port 8770 and the real rig software are never touched. No registry, no Startup entry
("Start the rig software when Windows starts" is switched off and is only a dry-run record in this build anyway).

Keys (in this console window):  P pause/resume the game   M motor power off, then on   A motor driver alarm (motor 3)
  B press / release the Pause (E-stop) button
  K close the app (the rig software keeps running)   O open the app again   E stop the rig software (the app shows it)
  R reset the trial to the first-run state   Q quit and close everything
Test hook: python -I try_it.py --script "P,P,M,A,B,B,K,O,E,R,Q" [--step-wait 6]   (keys from the list, no console needed)
"""
import argparse, ctypes, ctypes.wintypes as wt, json, os, shutil, socket, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
BIN = os.environ.get("STEWART_APP_BIN") or os.path.join(ROOT, "bin")   # make_bin.ps1 fills app/ui2/bin
OWNER = os.path.join(ROOT, "run", "owner")
HOME = os.path.join(OWNER, "home")
ENGINE = os.path.join(BIN, "stewart-engine.exe")
APP = os.path.join(BIN, "stewart-app.exe")
LAPFEED = os.path.join(HERE, "ui2lapfeed.py")
PORT = 8791
INSTANCE = "owner-trial"
PREFIX = "Local\\stewart_owner_trial_"
RIG_BUSY = os.environ.get("STEWART_RIG_BUSY", "")   # a file that marks a live rig session (optional)
TESTER_STATE = os.path.join(ROOT, "run", "current.json")
ENGINE_ARGS = ["--port", str(PORT), "--instance", INSTANCE, "--test-seams"]   # tray icon allowed: the real thing
LOG = os.path.join(OWNER, "trial.log")

k32 = ctypes.WinDLL("kernel32", use_last_error=True)


# ── a job object: every child dies with this script ────────────────────
class IO_COUNTERS(ctypes.Structure):
    _fields_ = [(n, ctypes.c_ulonglong) for n in ("r", "w", "o", "rb", "wb", "ob")]


class BASIC(ctypes.Structure):
    _fields_ = [("PerProcessUserTimeLimit", ctypes.c_int64), ("PerJobUserTimeLimit", ctypes.c_int64), ("LimitFlags", wt.DWORD),
                ("MinimumWorkingSetSize", ctypes.c_size_t), ("MaximumWorkingSetSize", ctypes.c_size_t), ("ActiveProcessLimit", wt.DWORD),
                ("Affinity", ctypes.c_size_t), ("PriorityClass", wt.DWORD), ("SchedulingClass", wt.DWORD)]


class EXTENDED(ctypes.Structure):
    _fields_ = [("Basic", BASIC), ("Io", IO_COUNTERS), ("ProcessMemoryLimit", ctypes.c_size_t), ("JobMemoryLimit", ctypes.c_size_t),
                ("PeakProcessMemoryUsed", ctypes.c_size_t), ("PeakJobMemoryUsed", ctypes.c_size_t)]


k32.CreateJobObjectW.restype = wt.HANDLE
k32.OpenProcess.restype = wt.HANDLE
JOB = k32.CreateJobObjectW(None, None)
_info = EXTENDED(); _info.Basic.LimitFlags = 0x2000   # JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE (no breakaway allowed)
k32.SetInformationJobObject(JOB, 9, ctypes.byref(_info), ctypes.sizeof(_info))


def in_job(pid):
    h = k32.OpenProcess(0x0001 | 0x0100, False, pid)   # TERMINATE | SET_QUOTA
    if h: k32.AssignProcessToJobObject(JOB, h); k32.CloseHandle(h)


def log(msg):
    with open(LOG, "a", encoding="utf-8") as f: f.write(time.strftime("%H:%M:%S ") + msg + "\n")


def say(msg):
    print(msg, flush=True); log(msg)


def port_free(p):
    s = socket.socket(); s.settimeout(0.3)
    try: return s.connect_ex(("127.0.0.1", p)) != 0
    finally: s.close()


def alive(pid):
    if not pid: return False
    h = k32.OpenProcess(0x1000, False, pid)
    if not h: return False
    code = wt.DWORD(); k32.GetExitCodeProcess(h, ctypes.byref(code)); k32.CloseHandle(h)
    return code.value == 259


def kill(pid):
    h = k32.OpenProcess(0x0001, False, pid)
    if h: k32.TerminateProcess(h, 1); k32.CloseHandle(h)


def call(cmd, args=None, tok=False, timeout=10.0):
    s = socket.create_connection(("127.0.0.1", PORT), timeout=timeout)
    try:
        req = {"id": 1, "cmd": cmd, "args": args or {}}
        if tok:
            with open(os.path.join(HOME, "token")) as f: req["token"] = f.read().strip()
        s.sendall((json.dumps(req) + "\n").encode()); buf = b""
        while b"\n" not in buf:
            d = s.recv(1 << 20)
            if not d: raise ConnectionError("closed")
            buf += d
        return json.loads(buf.split(b"\n", 1)[0])
    finally: s.close()


def env():
    e = dict(os.environ)
    for k in ("STEWART_DOCUMENTATION_MODE", "STEWART_CTRL_PORT", "STEWART_PROFILE_DIR", "STEWART_ENGINE_PLUGIN_DIR", "STEWART_AC_REC", "STEWART_HOLDPROBE_OUT"): e.pop(k, None)
    e["STEWART_ENGINE_HOME"] = HOME; e["STEWART_AC_SHM_PREFIX"] = PREFIX
    e["STEWART_EXPORT_DIR"] = os.path.join(HOME, "exports")   # never Documents in a trial
    return e


NOWIN = 0x08000000; DETACH = 0x00000008 | 0x00000200


class Trial:
    def __init__(self):
        self.feed = None; self.app = None; self.engine_pid = None; self.paused = False

    # the game
    def start_feed(self):
        self.feed = subprocess.Popen([sys.executable, "-I", LAPFEED, "--prefix", PREFIX], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, cwd=OWNER, creationflags=NOWIN)
        in_job(self.feed.pid)
        self.feed.stdout.readline()   # {"feed": "ready"}
        self.set_game(True)

    def set_game(self, on):
        self.paused = not on
        try: self.feed.stdin.write("hz %d\n" % (100 if on else 0)); self.feed.stdin.flush()
        except OSError: pass

    # the rig software
    def start_engine(self):
        p = subprocess.Popen([ENGINE] + ENGINE_ARGS, env=env(), cwd=BIN, creationflags=DETACH)
        in_job(p.pid); self.engine_pid = p.pid
        for _ in range(200):
            try:
                if call("hello", {"client": "try_it", "api": 5}, timeout=1)["ok"]: break
            except OSError: pass
            time.sleep(0.1)
        else: raise RuntimeError("the rig software did not start")
        for _ in range(100):
            if call("rig_state")["result"]["board"]["connected"]: break
            time.sleep(0.1)

    def engine_ours(self):
        try:
            es = call("engine_state", timeout=2)["result"]
            return es.get("pid") if es.get("instance") == INSTANCE else None
        except OSError: return None

    def first_run(self):
        # APP48: a BLANK simulated rig controller (nothing stored: no rig setup, "home by itself" off, as a new controller), the
        # platform mounted (the arms drop when the torque is off), motors on; automatic start OFF (no Windows start entry).
        r = call("debug_scenario", {"plant": 1, "motors_on": True, "estop": False, "settings": {"auto_start": False, "auto_follow": True}}, tok=True)
        if not r["ok"]: raise RuntimeError("could not set the first-run state: %s" % r)

    # the app
    def start_app(self):
        args = [APP, "--engine-port", str(PORT), "--engine-home", HOME, "--engine-exe", ENGINE, "--engine-args", " ".join(ENGINE_ARGS), "--size", "1100x780"]
        self.app = subprocess.Popen(args, env=env(), cwd=BIN, creationflags=DETACH)
        in_job(self.app.pid)

    def stop_app(self):
        if self.app and alive(self.app.pid): kill(self.app.pid)
        self.app = None

    def stop_engine(self):
        pid = self.engine_ours() or self.engine_pid
        try: call("quit", tok=True, timeout=5)
        except OSError: pass
        for _ in range(60):
            if not pid or not alive(pid): break
            time.sleep(0.1)
        if pid and alive(pid): kill(pid)

    def start_all(self, wipe):
        if wipe and os.path.isdir(HOME): shutil.rmtree(HOME, ignore_errors=True)
        os.makedirs(HOME, exist_ok=True)
        if wipe:   # the rig software reads this at its start: "start with Windows" OFF from the first second (a dry-run record anyway)
            with open(os.path.join(HOME, "ui2_rig.json"), "w") as f:
                json.dump({"format": "stewart-engine-rig", "version": 3,
                           "settings": {"auto_start": False, "auto_follow": True, "notify": True, "keep_awake": True}}, f, indent=1)
            # The owner's homing values (6 / 0.5 deg/s) are slow in real time; the trial homes at the test values (20 / 2 deg/s).
            with open(os.path.join(HOME, "engine_settings.json"), "w") as f:
                json.dump({"format": "stewart-engine-settings", "version": 1, "home_speed_dps": 20.0, "home_approach_dps": 2.0, "home_travel_deg": 110.0,
                           "home_reps": 1, "home_timeout_s": 120, "home_far": True}, f, indent=1)
        if not self.feed or self.feed.poll() is not None: self.start_feed()
        self.start_engine(); self.first_run(); self.start_app()

    def stop_all(self):
        self.stop_app(); self.stop_engine()
        if self.feed and self.feed.poll() is None:
            try: self.feed.stdin.write("quit\n"); self.feed.stdin.flush(); self.feed.wait(timeout=5)
            except Exception: self.feed.kill()

    # the keys
    def key(self, k):
        k = k.upper()
        if k == "P":
            self.set_game(self.paused); say("The game is %s." % ("running again (it sends motion)" if not self.paused else "PAUSED (it sends nothing)"))
        elif k == "M":
            say("Motor power: OFF ..."); call("debug_scenario", {"motors_on": False}, tok=True); time.sleep(3.0)
            call("debug_scenario", {"motors_on": True}, tok=True); say("Motor power: ON again (as if you switched it off and on at the supply).")
        elif k == "A":
            call("debug_scenario", {"alarm_drive": 3}, tok=True); say("Motor 3's driver now reports an ALARM (as a blocked arm would). Fix it with M (power off and on).")
        elif k == "B":
            self.pause = not getattr(self, "pause", False)
            call("debug_scenario", {"estop": self.pause}, tok=True)
            say("The Pause (E-stop) button is %s." % ("PRESSED: the rig pauses" if self.pause else "RELEASED: the rig re-finds its home, then eases back in"))
        elif k == "K":
            self.stop_app(); say("The app is closed. The rig software keeps running (its tray icon stays). Press O to open the app again.")
        elif k == "O":
            if self.app and alive(self.app.pid): say("The app is already open.")
            else: self.start_app(); say("The app is open again.")
        elif k == "E":
            pid = self.engine_ours() or self.engine_pid
            if pid and alive(pid): kill(pid); say("The rig software was stopped (as if it crashed). Look at the app; it offers to start it again.")
            else: say("The rig software is not running.")
        elif k == "R":
            say("Resetting the trial to the first run ..."); self.stop_app(); self.stop_engine(); self.start_all(wipe=True); say("Reset done: first-run state.")
        elif k == "Q":
            return False
        return True


BANNER = r"""
==============================================================================
 6DOF Rig: TRY THE NEW APP YOURSELF (APP48: the real functions, simulated controller)
==============================================================================
 Running now:
   - the rig software, against a SIMULATED build-47 rig controller (no real
     hardware): its rig setup and "home by itself" are stored on it, it homes
     by its own rules, walks to the middle when the game stops, pauses on the
     Pause button;
   - a recorded Assetto Corsa lap (Nordschleife) playing as "the game", in a loop;
   - the app "6DOF Rig" in its own window: use it with your mouse.
 NOTHING here can move the real rig: the controller is simulated; the real
 board on COM10 and the running rig app are not touched.
 A tray icon of the rig software may appear: that is the real thing.
 The app starts as on a brand-new controller: choose the rig setup, answer
 the one question (home by itself at motor power-on?), then home it.

 Keys in THIS window (your "hands at the rig"):
   P  pause / resume the game          M  motor power off, then on
   A  motor driver alarm on motor 3    B  press / release the Pause button
   K  close the app (rig software keeps running)
   O  open the app again               E  stop the rig software (the app shows it)
   R  reset to the first run           Q  quit and close everything
 Closing this window also closes everything it started.
==============================================================================
"""


def refuse(msg):
    print("\n NOT STARTED: " + msg + "\n", flush=True)
    return 2


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--script", default=""); ap.add_argument("--step-wait", type=float, default=6.0)
    a = ap.parse_args()
    if RIG_BUSY and os.path.exists(RIG_BUSY): return refuse(RIG_BUSY + " exists (a rig session is running). Try again later.")
    try:
        with open(TESTER_STATE) as f: st = json.load(f)
        if any(alive(st.get(k)) for k in ("app_pid", "engine_pid", "feed_pid")):
            return refuse("a tester scenario is running (run\\current.json). Wait until it is stopped.")
    except (OSError, ValueError): pass
    if not port_free(PORT): return refuse("port %d is in use by another program. Close it first." % PORT)
    for f in (ENGINE, APP, LAPFEED):
        if not os.path.exists(f): return refuse("missing " + f)
    os.makedirs(OWNER, exist_ok=True)
    t = Trial()
    try:
        print(" Starting (about 10 s) ...", flush=True)
        t.start_all(wipe=True)
        print(BANNER, flush=True); log("started")
        if a.script:
            for k in [x.strip() for x in a.script.split(",") if x.strip()]:
                print(" [script] key %s" % k, flush=True)
                if not t.key(k): break
                time.sleep(a.step_wait)
        else:
            import msvcrt
            while True:
                if msvcrt.kbhit():
                    if not t.key(msvcrt.getwch()): break
                else: time.sleep(0.1)
    except KeyboardInterrupt: pass
    finally:
        print(" Closing everything this trial started ...", flush=True)
        t.stop_all(); log("stopped")
        k32.CloseHandle(JOB)   # kill-on-close: anything left of ours ends here
        print(" Done. Nothing of the trial is running.", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
