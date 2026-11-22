"""r14_camsrc.py: one owner of the bench camera, shared by the bench tools and the live overlay stream.

On Windows a webcam is opened by one process at a time. The bench tools (camera_home of r14_stream_m0_bench.py,
CameraSampler of r14_stream_m0.py, Camera of r14_track_run.py) each open it themselves. With the live stream
running, the camera belongs to ONE process, camhub (C:\\6dof-soak\\full-swing\\stream\\camhub.py), which puts
every frame into a named shared-memory ring. The tools read that ring through HubCapture, which has the
surface of cv2.VideoCapture they use (isOpened, set, read, release).

  open_camera(index)   HubCapture when the environment has R14_CAMHUB=<ring name> (e.g. r14cam_v1); otherwise
                       cv2.VideoCapture(index, CAP_DSHOW) with the three set() calls of the tools, exactly as
                       before (the call sequence the tools had, nothing else).

HubCapture.read() returns the NEXT frame after the last one it returned (in order, as the driver's own buffer
does), a private copy. A reader more than 3 frames behind jumps to the newest and counts the frames it skipped
(drops). It NEVER returns (False, None): no new frame within 0.5 s, a heartbeat older than 0.5 s or a hub
that reports FAILED raise RuntimeError, so a camera guard cannot go blind silently.

The ring (one writer, any number of readers, the writer never waits for a reader):
  header (4096 bytes): magic, version, width, height, channels, slots, hub pid, status, frame counter, newest
  slot, heartbeat (wall clock), the capture settings read back, then per slot (seq, frame number, wall time of
  capture) and a lease table (pid, kind, wall time of the last read) of up to 8 readers.
  slots: width*height*channels bytes each. seq is odd while the writer fills the slot (a seqlock).
"""
import os, struct, time

MAGIC, VERSION = 0x43343152, 1          # "R14C"
RUNNING, STOPPING, FAILED = 1, 2, 3
SLOTS, HEADER = 4, 4096
STALE_S, WAIT_S, BEHIND_MAX = 0.5, 0.5, 3
LEASES, LEASE_OFF = 8, 1024
KIND = {"bench": 1, "overlay": 2, "probe": 3}
# Offsets in the header (all 8-byte aligned for the 64-bit fields).
_O_MAGIC, _O_VER, _O_W, _O_H, _O_CH, _O_SLOTS, _O_PID, _O_STATUS = 0, 4, 8, 12, 16, 20, 24, 28
_O_COUNT, _O_NEWEST, _O_BEAT, _O_FOURCC, _O_RW, _O_RH, _O_FPS = 32, 40, 48, 56, 64, 72, 80
_O_TEXT, _TEXT_LEN = 128, 256           # status text (utf-8, zero padded)
_O_SLOT = 512                           # per slot: seq u64, frame u64, wall f64
_SLOT_REC = 24


def _settings_ok(fourcc, w, h):
    return fourcc == "MJPG" and (w, h) == (1280, 720)


class Ring:
    """The shared memory itself; writer=True creates it (and fails if it exists: one hub)."""
    def __init__(self, name, writer=False, w=1280, h=720, ch=3):
        from multiprocessing import shared_memory
        import numpy as np
        self.np = np
        self.name = name
        if writer:
            self.frame_bytes = w * h * ch
            try:
                probe = shared_memory.SharedMemory(name=name, create=False)
                probe.close()
                raise RuntimeError("the ring %s exists already: another camhub runs" % name)
            except FileNotFoundError:
                pass
            self.shm = shared_memory.SharedMemory(name=name, create=True, size=HEADER + SLOTS * self.frame_bytes)
            self.buf = self.shm.buf
            self.buf[:HEADER] = bytes(HEADER)
            struct.pack_into("<IIIIIIII", self.buf, 0, 0, VERSION, w, h, ch, SLOTS, os.getpid(), 0)
        else:
            self.shm = shared_memory.SharedMemory(name=name, create=False)
            self.buf = self.shm.buf
            magic, ver, w, h, ch, slots = struct.unpack_from("<IIIIII", self.buf, 0)
            if magic != MAGIC or ver != VERSION or slots != SLOTS: raise RuntimeError("the ring %s is not a camhub ring of version %d" % (name, VERSION))
            self.frame_bytes = w * h * ch
        self.w, self.h, self.ch = w, h, ch
        self.u64 = np.ndarray((HEADER // 8,), dtype=np.uint64, buffer=self.buf, offset=0)
        self.f64 = np.ndarray((HEADER // 8,), dtype=np.float64, buffer=self.buf, offset=0)
        self.frames = [np.ndarray((h, w, ch), dtype=np.uint8, buffer=self.buf, offset=HEADER + i * self.frame_bytes) for i in range(SLOTS)]

    # -- header fields --
    def u(self, off): return int(self.u64[off // 8])
    def f(self, off): return float(self.f64[off // 8])
    def set_u(self, off, v): self.u64[off // 8] = v
    def set_f(self, off, v): self.f64[off // 8] = v
    def status(self): return struct.unpack_from("<I", self.buf, _O_STATUS)[0]
    def pid(self): return struct.unpack_from("<I", self.buf, _O_PID)[0]
    def text(self): return bytes(self.buf[_O_TEXT:_O_TEXT + _TEXT_LEN]).split(b"\0", 1)[0].decode("utf-8", "replace")
    def set_status(self, status, text=""):
        t = text.encode("utf-8")[:_TEXT_LEN - 1]
        self.buf[_O_TEXT:_O_TEXT + _TEXT_LEN] = t + bytes(_TEXT_LEN - len(t))
        struct.pack_into("<I", self.buf, _O_STATUS, status)
    def slot_rec(self, i): return _O_SLOT + i * _SLOT_REC
    def settings(self):
        fcc = self.u(_O_FOURCC)
        return {"fourcc": struct.pack("<I", fcc).decode("ascii", "replace") if fcc else "", "width": self.u(_O_RW), "height": self.u(_O_RH), "fps": self.f(_O_FPS)}

    # -- writer --
    def publish_settings(self, fourcc, w, h, fps):
        self.set_u(_O_FOURCC, struct.unpack("<I", fourcc.encode("ascii")[:4].ljust(4, b" "))[0]); self.set_u(_O_RW, w); self.set_u(_O_RH, h); self.set_f(_O_FPS, fps)
        struct.pack_into("<I", self.buf, _O_MAGIC, MAGIC)     # readers accept the ring from here on

    def write(self, frame, wall):
        """One frame into the next slot under its seqlock. Never waits for a reader."""
        n = self.u(_O_COUNT) + 1
        i = n % SLOTS; r = self.slot_rec(i)
        self.set_u(r, self.u(r) + 1)                          # odd: being written
        self.np.copyto(self.frames[i], frame, casting="no")
        self.set_u(r + 8, n); self.set_f(r + 16, wall)
        self.set_u(r, self.u(r) + 1)                          # even: done
        self.set_u(_O_NEWEST, i); self.set_u(_O_COUNT, n); self.set_f(_O_BEAT, wall)
        return n

    def beat(self, wall): self.set_f(_O_BEAT, wall)

    def leases(self, now=None):
        now = time.time() if now is None else now
        out = []
        for k in range(LEASES):
            pid, kind = struct.unpack_from("<II", self.buf, LEASE_OFF + 16 * k)
            t = struct.unpack_from("<d", self.buf, LEASE_OFF + 16 * k + 8)[0]
            if pid: out.append({"pid": pid, "kind": {v: n for n, v in KIND.items()}.get(kind, kind), "age_s": round(now - t, 3)})
        return out

    # -- reader --
    def read_slot(self, i, out):
        """(frame number, wall) of slot i copied into out, None when the writer was in it (try again)."""
        r = self.slot_rec(i)
        s1 = self.u(r)
        if s1 & 1: return None
        self.np.copyto(out, self.frames[i])
        n = self.u(r + 8); t = self.f(r + 16)
        if self.u(r) != s1: return None
        return n, t

    def take_lease(self, kind):
        me = os.getpid()
        free = None
        for k in range(LEASES):
            pid = struct.unpack_from("<I", self.buf, LEASE_OFF + 16 * k)[0]
            if pid == me: free = k; break
            if pid == 0 and free is None: free = k
        if free is None:
            # a lease older than 10 s belongs to a reader that is gone
            for k in range(LEASES):
                if time.time() - struct.unpack_from("<d", self.buf, LEASE_OFF + 16 * k + 8)[0] > 10: free = k; break
        if free is None: raise RuntimeError("camhub: no free reader lease")
        struct.pack_into("<IId", self.buf, LEASE_OFF + 16 * free, me, KIND.get(kind, 0), time.time())
        return free

    def renew(self, k): struct.pack_into("<d", self.buf, LEASE_OFF + 16 * k + 8, time.time())
    def drop_lease(self, k): struct.pack_into("<IId", self.buf, LEASE_OFF + 16 * k, 0, 0, 0.0)

    def close(self, unlink=False):
        # numpy views hold exports of the buffer: drop them before the mapping is closed
        self.frames = []; self.u64 = None; self.f64 = None; self.buf = None
        try: self.shm.close()
        except BufferError: pass
        if unlink:
            try: self.shm.unlink()
            except Exception: pass   # noqa: BLE001 - Windows frees the mapping with its last handle


class HubCapture:
    """cv2.VideoCapture as the tools use it, fed by camhub's ring. Raises instead of returning False."""
    def __init__(self, name, kind="bench"):
        import numpy as np
        try:
            self.ring = Ring(name)
        except FileNotFoundError:
            raise RuntimeError("camhub ring %s not found: is camhub running? (R14_CAMHUB is set, so the camera is not opened directly)" % name)
        self.np = np
        self.kind = kind
        self.check_alive()
        self.lease = self.ring.take_lease(kind)
        self.last = self.ring.u(_O_COUNT)                 # the next read returns a frame newer than this
        self.drops = 0; self.reads = 0; self.last_qpc = None; self.last_wall = None
        self.out = np.empty((self.ring.h, self.ring.w, self.ring.ch), dtype=np.uint8)
        self.opened = True

    def check_alive(self):
        st = self.ring.status()
        if st == FAILED: raise RuntimeError("camhub FAILED: %s" % self.ring.text())
        if st != RUNNING: raise RuntimeError("camhub not running (status %d %s)" % (st, self.ring.text()))
        age = time.time() - self.ring.f(_O_BEAT)
        if age > STALE_S: raise RuntimeError("camhub stale: heartbeat %.2f s old" % age)

    def isOpened(self): return self.opened

    def set(self, prop, value):
        """The tools set FOURCC MJPG and 1280x720; the hub opened the camera so: a different wish raises."""
        import cv2
        s = self.ring.settings()
        if prop == cv2.CAP_PROP_FOURCC:
            want = struct.pack("<I", int(value)).decode("ascii", "replace")
            if want != s["fourcc"]: raise RuntimeError("camhub camera is %s, asked for %s" % (s["fourcc"], want))
        elif prop == cv2.CAP_PROP_FRAME_WIDTH:
            if int(value) != s["width"]: raise RuntimeError("camhub width %d, asked for %d" % (s["width"], int(value)))
        elif prop == cv2.CAP_PROP_FRAME_HEIGHT:
            if int(value) != s["height"]: raise RuntimeError("camhub height %d, asked for %d" % (s["height"], int(value)))
        else:
            raise RuntimeError("camhub: property %s cannot be set through the hub" % prop)
        return True

    def get(self, prop):
        import cv2
        s = self.ring.settings()
        return {cv2.CAP_PROP_FRAME_WIDTH: s["width"], cv2.CAP_PROP_FRAME_HEIGHT: s["height"], cv2.CAP_PROP_FPS: s["fps"]}.get(prop, 0.0)

    def read(self):
        if not self.opened: raise RuntimeError("camhub capture released")
        deadline = time.perf_counter() + WAIT_S
        while True:
            count = self.ring.u(_O_COUNT)
            if count > self.last:
                want = self.last + 1
                if count - want >= BEHIND_MAX:                 # too far behind: the newest, the rest counted as dropped
                    self.drops += count - want; want = count
                frame = self.np.empty((self.ring.h, self.ring.w, self.ring.ch), dtype=self.np.uint8)
                got = self.ring.read_slot(want % SLOTS, frame)
                if got is not None and got[0] == want:
                    self.last = want; self.reads += 1; self.last_wall = got[1]
                    if self.reads % 10 == 1: self.ring.renew(self.lease)
                    return True, frame
                if got is not None and got[0] > want:          # overwritten under us: take the newest next time
                    self.drops += got[0] - want; self.last = got[0] - 1
                    continue
            if time.perf_counter() > deadline:
                self.check_alive()
                raise RuntimeError("camhub: no new frame in %.1f s (frame %d)" % (WAIT_S, count))
            if self.ring.status() != RUNNING: self.check_alive()
            time.sleep(0.001)

    def read_newest(self):
        """The newest frame (overlay use): (frame number, wall time, frame). Same raises as read()."""
        self.check_alive()
        for _ in range(4):
            i = self.ring.u(_O_NEWEST)
            got = self.ring.read_slot(i, self.out)
            if got is not None:
                self.ring.renew(self.lease); self.last = got[0]
                return got[0], got[1], self.out
            time.sleep(0.001)
        raise RuntimeError("camhub: could not read the newest slot")

    def release(self):
        if self.opened:
            self.opened = False
            try: self.ring.drop_lease(self.lease)
            except Exception: pass   # noqa: BLE001
            self.ring.close()


def hub_name():
    return os.environ.get("R14_CAMHUB") or None


def open_camera(index, kind="bench"):
    """The camera for a tool: through camhub when R14_CAMHUB is set, else opened directly as the tools always did."""
    name = hub_name()
    if name: return HubCapture(name, kind)
    import cv2
    c = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")); c.set(cv2.CAP_PROP_FRAME_WIDTH, 1280); c.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    return c
