r"""ac_layout.py: Assetto Corsa shared-memory page layout (the prefix plugin_ac_raw.dll maps, app/plugins/ac_shm.h) and the
raw-recording format (ACRAW1) the plugin and ac_rawrec.py write. Pure ctypes / struct; no Windows calls here.

READ-FROM-CODE: AC shared memory documentation v1.7 + the 1.10-1.12 additions (= plugin_assetto_corsa.c, ac_shm.h; the C unit
test test_ac_shm.c checks the same offsets). check() asserts the two agree."""
import ctypes, struct

REAL_PREFIX = r"Local\acpmf_"
F, I = ctypes.c_float, ctypes.c_int32
V3 = F * 3


class Physics(ctypes.Structure):
    _pack_ = 4
    _fields_ = [("packetId", I), ("gas", F), ("brake", F), ("fuel", F), ("gear", I), ("rpms", I), ("steerAngle", F), ("speedKmh", F),
                ("velocity", V3), ("accG", V3), ("wheelSlip", F * 4), ("wheelLoad", F * 4), ("wheelsPressure", F * 4),
                ("wheelAngularSpeed", F * 4), ("tyreWear", F * 4), ("tyreDirtyLevel", F * 4), ("tyreCoreTemperature", F * 4),
                ("camberRAD", F * 4), ("suspensionTravel", F * 4), ("drs", F), ("tc", F), ("heading", F), ("pitch", F), ("roll", F),
                ("cgHeight", F), ("carDamage", F * 5), ("numberOfTyresOut", I), ("pitLimiterOn", I), ("abs", F), ("kersCharge", F),
                ("kersInput", F), ("autoShifterOn", I), ("rideHeight", F * 2), ("turboBoost", F), ("ballast", F), ("airDensity", F),
                ("airTemp", F), ("roadTemp", F), ("localAngularVel", V3), ("finalFF", F), ("performanceMeter", F), ("engineBrake", I),
                ("ersRecoveryLevel", I), ("ersPowerLevel", I), ("ersHeatCharging", I), ("ersIsCharging", I), ("kersCurrentKJ", F),
                ("drsAvailable", I), ("drsEnabled", I), ("brakeTemp", F * 4), ("clutch", F), ("tyreTempI", F * 4), ("tyreTempM", F * 4),
                ("tyreTempO", F * 4), ("isAIControlled", I), ("tyreContactPoint", V3 * 4), ("tyreContactNormal", V3 * 4),
                ("tyreContactHeading", V3 * 4), ("brakeBias", F), ("localVelocity", V3)]


PHYS_BYTES = ctypes.sizeof(Physics)
GFX_STATUS, GFX_SESSION, GFX_ICURTIME, GFX_CARCOORD = 4, 8, 140, 252   # SPageFileGraphic offsets (status, session, iCurrentTime, carCoordinates)
STATUS = {0: "OFF", 1: "REPLAY", 2: "LIVE", 3: "PAUSE", -1: "NO_PAGE"}
# static page (SPageFileStatic): wchar smVersion[15] @0, acVersion[15] @30, numberOfSessions @60, numCars @64, carModel[33] @68, track[33] @134
STATIC_SM, STATIC_AC, STATIC_CAR, STATIC_TRACK = 0, 30, 68, 134

# ACRAW1 recording (ac_shm.h)
REC_MAGIC = b"ACRAW1\0\0"; REC_HEADER = 64; REC_HEAD = 32; REC_BYTES = 616
REC_RAW, REC_FRAME, REC_NOTE = 1, 2, 3
_HEAD = struct.Struct("<IIdiiQ")       # type, flags, t, pid, status, n


def check():
    assert PHYS_BYTES == 580, PHYS_BYTES
    assert Physics.localVelocity.offset == 568 and Physics.tyreContactPoint.offset == 420 and Physics.localAngularVel.offset == 296
    assert Physics.accG.offset == 44 and Physics.heading.offset == 208 and Physics.velocity.offset == 32
    assert _HEAD.size == REC_HEAD


check()


def header(t0):
    return REC_MAGIC + struct.pack("<IIII d", 1, REC_BYTES, PHYS_BYTES, 0, t0).ljust(REC_HEADER - 8, b"\0")


def record(typ, t, pid, status, n, payload=b"", flags=0):
    b = _HEAD.pack(typ, flags, t, pid, status, n) + payload
    return b.ljust(REC_BYTES, b"\0")


def read_rec(path):
    """-> (header dict, list of records). A record: dict(type, flags, t, pid, status, n, phys|pct/raw/t_raw|text)."""
    data = open(path, "rb").read()
    if data[:8] != REC_MAGIC: raise ValueError("%s: not an ACRAW1 file" % path)
    ver, rb, pb, _, t0 = struct.unpack_from("<IIIId", data, 8)
    if (rb, pb) != (REC_BYTES, PHYS_BYTES): raise ValueError("record %d / physics %d bytes, this reader knows %d / %d" % (rb, pb, REC_BYTES, PHYS_BYTES))
    out = []; n_full = (len(data) - REC_HEADER) // REC_BYTES
    for i in range(n_full):
        o = REC_HEADER + i * REC_BYTES
        typ, fl, t, pid, st, n = _HEAD.unpack_from(data, o)
        r = {"type": typ, "flags": fl, "t": t, "pid": pid, "status": st, "n": n}
        p = o + REC_HEAD
        if typ == REC_RAW: r["phys"] = Physics.from_buffer_copy(data, p)
        elif typ == REC_FRAME:
            v = struct.unpack_from("<12fd", data, p); r["pct"] = v[:6]; r["raw"] = v[6:12]; r["t_raw"] = v[12]
        elif typ == REC_NOTE: r["text"] = data[p:o + REC_BYTES].split(b"\0", 1)[0].decode("utf-8", "replace")
        out.append(r)
    return {"version": ver, "t0": t0, "records": n_full, "tail_bytes": len(data) - REC_HEADER - n_full * REC_BYTES}, out
