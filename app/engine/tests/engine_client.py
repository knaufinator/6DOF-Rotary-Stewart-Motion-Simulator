r"""engine_client.py: a small client of the stewart-engine control API and an instance launcher for tests and measurements.

Every instance it starts has its own STEWART_ENGINE_HOME (a folder under the test work dir), its own instance name and a
port of its own (8791..8799 by default, never 8770); stop() asks it to quit with the token and kills it only if it does not
end (it never touches a process it did not start). No COM port: the engine opens only the simulated board.
"""
import ctypes, ctypes.wintypes as wt, json, os, socket, subprocess, sys, time, uuid

PORTS = list(range(8791, 8800))


def port_free(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.settimeout(0.3)
        return s.connect_ex(("127.0.0.1", port)) != 0
    finally:
        s.close()


def pick_port(exclude=()):
    for p in PORTS:
        if p == 8770 or p in exclude: continue
        if port_free(p): return p
    raise RuntimeError("no free port in 8791..8799")


def connect(port, timeout):
    """A loopback connection. Every call opens one, so a PC where other programs also open many short connections can run out of
    local ports for a moment (WinError 10048 / 10055 on connect, thousands of TIME_WAIT): that is waited out (up to 20 s), never
    reported as an engine failure."""
    t0 = time.time()
    while True:
        try:
            return socket.create_connection(("127.0.0.1", port), timeout=timeout)
        except OSError as ex:
            if getattr(ex, "winerror", None) not in (10048, 10055) or time.time() - t0 > 20.0: raise
            time.sleep(0.05)


def call(port, cmd, args=None, token=None, timeout=15.0, rid=1):
    s = connect(port, timeout)
    try:
        req = {"id": rid, "cmd": cmd, "args": args or {}}
        if token: req["token"] = token
        s.sendall((json.dumps(req) + "\n").encode())
        buf = b""
        while b"\n" not in buf:
            d = s.recv(65536)
            if not d: raise ConnectionError("closed before a reply")
            buf += d
        return json.loads(buf.split(b"\n", 1)[0])
    finally:
        s.close()


class Conn:
    """A persistent connection (subscribe, or several requests on one connection)."""
    def __init__(self, port, timeout=10.0):
        self.s = connect(port, timeout)
        self.buf = b""; self.rid = 100

    def send(self, cmd, args=None, token=None):
        self.rid += 1
        req = {"id": self.rid, "cmd": cmd, "args": args or {}}
        if token: req["token"] = token
        self.s.sendall((json.dumps(req) + "\n").encode())
        return self.rid

    def line(self, timeout=None):
        if timeout is not None: self.s.settimeout(timeout)
        while b"\n" not in self.buf:
            d = self.s.recv(65536)
            if not d: raise ConnectionError("closed")
            self.buf += d
        l, self.buf = self.buf.split(b"\n", 1)
        return json.loads(l)

    def reply(self, rid, timeout=10.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            m = self.line(timeout)
            if m.get("id") == rid: return m
        raise TimeoutError("no reply %d" % rid)

    def close(self):
        try: self.s.close()
        except OSError: pass


class Engine:
    def __init__(self, exe, work, name, port=None, tray=False, test_seams=True, board=True, extra=(), env=None, cwd=None, instance=None, home=None):
        self.exe = exe; self.name = name
        self.home = home or os.path.join(work, name, "home")
        os.makedirs(self.home, exist_ok=True)
        self.port = port or pick_port()
        self.instance = instance or ("t-" + name + "-" + uuid.uuid4().hex[:8])
        self.args = [exe, "--port", str(self.port), "--instance", self.instance] + ([] if tray else ["--no-tray"]) + (["--test-seams"] if test_seams else []) + ([] if board else ["--no-board"]) + list(extra)
        e = dict(os.environ)
        for k in ("STEWART_DOCUMENTATION_MODE", "STEWART_CTRL_PORT", "STEWART_PROFILE_DIR", "STEWART_ENGINE_PLUGIN_DIR", "STEWART_AC_REC", "STEWART_HOLDPROBE_OUT"): e.pop(k, None)
        e["STEWART_ENGINE_HOME"] = self.home
        if env: e.update(env)
        self.env = e; self.cwd = cwd or os.path.dirname(exe); self.proc = None

    def start(self, wait=True):
        assert self.port != 8770
        if not port_free(self.port): raise RuntimeError("port %d is taken before the start" % self.port)
        self.proc = subprocess.Popen(self.args, env=self.env, cwd=self.cwd)
        if wait: self.wait_up()
        return self

    def wait_up(self, secs=20.0):
        t0 = time.time(); last = None
        while time.time() - t0 < secs:
            if self.proc.poll() is not None: raise RuntimeError("engine exited %s during start" % self.proc.returncode)
            try:
                r = call(self.port, "hello", {"client": "test", "api": 3}, timeout=1.0)
                if r.get("ok"): return r
            except OSError as ex: last = ex
            time.sleep(0.1)
        raise RuntimeError("engine not up on %d: %r" % (self.port, last))

    def token(self):
        with open(os.path.join(self.home, "token")) as f: return f.read().strip()

    def call(self, cmd, args=None, tok=False, timeout=15.0):
        return call(self.port, cmd, args, self.token() if tok else None, timeout)

    def ok(self, cmd, args=None, tok=False, timeout=15.0):
        r = self.call(cmd, args, tok, timeout)
        if not r.get("ok"): raise AssertionError("%s failed: %s" % (cmd, r))
        return r["result"]

    def wait_state(self, want, secs=10.0, key="state"):
        t0 = time.time(); s = {}
        while time.time() - t0 < secs:
            s = self.ok("r14_status") if key == "link" else self.ok("engine_state")
            v = s["state"]
            if v in want: return s
            time.sleep(0.05)
        raise AssertionError("state %s not in %s after %.0f s: %s" % (s.get("state"), want, secs, json.dumps(s)[:600]))

    def stop(self, secs=30.0):
        """Quit with the token; returns the exit code. Kills our own process only if it does not end."""
        if self.proc is None: return None
        if self.proc.poll() is None:
            try: self.call("quit", tok=True, timeout=5.0)
            except Exception: pass
            try: self.proc.wait(timeout=secs)
            except subprocess.TimeoutExpired:
                self.proc.kill(); self.proc.wait(timeout=10)
                raise AssertionError("engine pid %d did not quit in %.0f s: killed" % (self.proc.pid, secs))
        return self.proc.returncode

    def kill(self):
        if self.proc and self.proc.poll() is None:
            self.proc.kill(); self.proc.wait(timeout=10)


# ── Win32 process facts (modules, threads) ──────────────────────────
k32 = ctypes.WinDLL("kernel32", use_last_error=True)
psapi = ctypes.WinDLL("psapi")
k32.OpenProcess.restype = wt.HANDLE


def modules(pid):
    h = k32.OpenProcess(0x0400 | 0x0010, False, pid)
    if not h: raise OSError("OpenProcess %d" % pid)
    try:
        arr = (ctypes.c_void_p * 2048)(); need = wt.DWORD()
        psapi.EnumProcessModulesEx(wt.HANDLE(h), arr, ctypes.sizeof(arr), ctypes.byref(need), 3)
        out = []
        for i in range(need.value // ctypes.sizeof(ctypes.c_void_p)):
            name = ctypes.create_unicode_buffer(520)
            psapi.GetModuleFileNameExW(wt.HANDLE(h), ctypes.c_void_p(arr[i]), name, 520)
            out.append(name.value)
        return out
    finally:
        k32.CloseHandle(h)


def qpc():
    return time.perf_counter()   # CPython on Windows: QueryPerformanceCounter / frequency, the clock of the engine and r14 logs
