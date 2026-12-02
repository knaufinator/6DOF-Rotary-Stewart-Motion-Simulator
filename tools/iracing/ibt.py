r"""ibt.py: read and write iRacing telemetry files (.ibt) and dumps of the live memory map, with no iRacing SDK code.

The layout is the one app/plugins/ir_shm.h documents (written from the public descriptions of the SDK, see
docs/IRACING.md, Sources): little endian,
  header (112 bytes) at 0:
    i32 ver, status, tickRate, sessionInfoUpdate, sessionInfoLen, sessionInfoOffset, numVars, varHeaderOffset,
        numBuf, bufLen, pad[2]; then 4 x { i32 tickCount, bufOffset, pad[2] }
  .ibt only: disk sub header (32 bytes) at 112:
    i64 sessionStartDate (time_t), f64 sessionStartTime, f64 sessionEndTime, i32 sessionLapCount, i32 sessionRecordCount
  var headers (144 bytes each) at varHeaderOffset:
    i32 type, offset, count; u8 countAsTime; pad[3]; char name[32], desc[64], unit[32]
  .ibt rows: record i at varBuf[0].bufOffset + i * bufLen. Live map: numBuf rows, the one with the highest tickCount
  is the newest.
Types: 0 char(1) 1 bool(1) 2 int(4) 3 bitfield(4) 4 float(4) 5 double(8).

  python ibt.py FILE                 summary + the motion variables of the first/last record
  python ibt.py FILE --vars          every variable (name, type, count, unit, description)
"""
import argparse, struct, sys

HDR = struct.Struct("<10i2i")          # 10 fields + pad[2]
VARBUF = struct.Struct("<4i")
SUBHDR = struct.Struct("<qddii")
VARHDR = struct.Struct("<3iB3x32s64s32s")
assert HDR.size == 48 and VARBUF.size == 16 and SUBHDR.size == 32 and VARHDR.size == 144
HEADER_BYTES = 112
TYPES = {0: ("c", 1), 1: ("?", 1), 2: ("i", 4), 3: ("I", 4), 4: ("f", 4), 5: ("d", 8)}
TYPE_NAMES = {0: "char", 1: "bool", 2: "int", 3: "bitfield", 4: "float", 5: "double"}
LIVE_MAP_BYTES = 1164 * 1024


def _cstr(b):
    return b.split(b"\0", 1)[0].decode("latin-1")


class Var:
    __slots__ = ("type", "offset", "count", "count_as_time", "name", "desc", "unit")

    def __init__(self, raw):
        self.type, self.offset, self.count, self.count_as_time, n, d, u = VARHDR.unpack(raw)
        self.name, self.desc, self.unit = _cstr(n), _cstr(d), _cstr(u)


class Ibt:
    """An .ibt file or a live map dump, fully in memory."""

    def __init__(self, path=None, data=None):
        self.data = data if data is not None else open(path, "rb").read()
        f = HDR.unpack_from(self.data, 0)
        (self.ver, self.status, self.tick_rate, self.session_info_update, self.session_info_len,
         self.session_info_offset, self.num_vars, self.var_header_offset, self.num_buf, self.buf_len) = f[:10]
        self.bufs = [VARBUF.unpack_from(self.data, 48 + 16 * i)[:2] for i in range(4)]   # (tickCount, bufOffset)
        # A live dump has the session string right after the header and numBuf > 1; a disk file has a sub header.
        self.is_live = self.num_buf > 1 or self.session_info_offset == HEADER_BYTES
        if not self.is_live:
            (self.start_date, self.start_time, self.end_time, self.lap_count,
             self.record_count) = SUBHDR.unpack_from(self.data, HEADER_BYTES)
        else:
            self.record_count = self.num_buf
        self.vars = [Var(self.data[self.var_header_offset + 144 * i: self.var_header_offset + 144 * (i + 1)])
                     for i in range(self.num_vars)]
        self.by_name = {v.name: v for v in self.vars}

    def session_yaml(self):
        b = self.data[self.session_info_offset: self.session_info_offset + self.session_info_len]
        return _cstr(b)

    def row_offset(self, i):
        """Byte offset of record i (.ibt) or of the i-th newest buffer (live dump: 0 = newest)."""
        if self.is_live:
            order = sorted(range(self.num_buf), key=lambda k: -self.bufs[k][0])
            return self.bufs[order[i]][1]
        return self.bufs[0][1] + i * self.buf_len

    def value(self, name, i, index=None):
        v = self.by_name[name]
        code, size = TYPES[v.type]
        base = self.row_offset(i) + v.offset
        if v.count == 1 or index is not None:
            return struct.unpack_from("<" + code, self.data, base + size * (index or 0))[0]
        return list(struct.unpack_from("<%d%s" % (v.count, code), self.data, base))

    def column(self, name, index=None):
        return [self.value(name, i, index) for i in range(self.record_count)]


def write_ibt(path, vars_, rows, tick_rate=60, session_yaml="---\n...\n", first_tick=0):
    """Synthesise an .ibt: vars_ = [(name, type, count, unit, desc)], rows = [dict name -> value or list]."""
    offs, at = [], 0
    for name, typ, count, unit, desc in vars_:
        size = TYPES[typ][1] * count
        offs.append(at)
        at += size
    buf_len = (at + 15) & ~15
    var_hdr_off = HEADER_BYTES + SUBHDR.size
    yaml_b = session_yaml.encode("latin-1") + b"\0"
    yaml_off = var_hdr_off + 144 * len(vars_)
    data_off = yaml_off + len(yaml_b)
    out = bytearray(data_off + buf_len * len(rows))
    HDR.pack_into(out, 0, 2, 1, tick_rate, 0, len(yaml_b), yaml_off, len(vars_), var_hdr_off, 1, buf_len, 0, 0)
    VARBUF.pack_into(out, 48, first_tick + len(rows) - 1, data_off, 0, 0)
    SUBHDR.pack_into(out, HEADER_BYTES, 0, 0.0, len(rows) / float(tick_rate), 1, len(rows))
    for k, (name, typ, count, unit, desc) in enumerate(vars_):
        VARHDR.pack_into(out, var_hdr_off + 144 * k, typ, offs[k], count, 0, name.encode(), desc.encode(), unit.encode())
    out[yaml_off: yaml_off + len(yaml_b)] = yaml_b
    for r, row in enumerate(rows):
        base = data_off + r * buf_len
        for k, (name, typ, count, unit, desc) in enumerate(vars_):
            if name not in row: continue
            val = row[name]
            vals = val if isinstance(val, (list, tuple)) else [val]
            struct.pack_into("<%d%s" % (count, TYPES[typ][0]), out, base + offs[k], *vals)
    with open(path, "wb") as f:
        f.write(out)


MOTION = ("SessionTick", "SessionTime", "IsOnTrack", "IsOnTrackCar", "IsInGarage", "IsReplayPlaying", "Speed",
          "RPM", "Gear", "LongAccel", "LatAccel", "VertAccel", "Roll", "Pitch", "Yaw", "RollRate", "PitchRate",
          "YawRate", "VelocityX", "VelocityY", "VelocityZ")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file")
    ap.add_argument("--vars", action="store_true")
    a = ap.parse_args()
    f = Ibt(a.file)
    print("%s: ver %d status %d tickRate %d sessionInfoUpdate %d numVars %d bufLen %d numBuf %d records %d live %s"
          % (a.file, f.ver, f.status, f.tick_rate, f.session_info_update, f.num_vars, f.buf_len, f.num_buf,
             f.record_count, f.is_live))
    if a.vars:
        for v in f.vars:
            print("%-28s %-8s %3d %-10s %s" % (v.name, TYPE_NAMES.get(v.type, v.type), v.count, v.unit, v.desc))
        return 0
    for name in MOTION:
        if name in f.by_name:
            print("%-16s first %-14s last %s" % (name, f.value(name, 0), f.value(name, f.record_count - 1)))
        else:
            print("%-16s MISSING" % name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
