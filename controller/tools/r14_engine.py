"""r14_engine.py --port P STEP ... : drive the stream engine tests (COM:PRB ENG, build 20) on a
dry board and print every reply in full with a time stamp.

Steps:
  "COM:..."               send, print the replies of 0.6 s
  "sleep:x"               wait x seconds
  "T:RUN 10 1"            a test: send COM:PRB ENG RUN 10 1, wait until it is done, print its result
  "F:RUN 60 1 0 5"        a test that must end in a fault with the counts exact (the control of a load
                          the stream cannot stand): passes on ok=0, fault not 0, exact=1
  "D:PANIC 5 100 1 0"     downs: kind (PANIC HANG WDT RESET), n, first seed, counter set, where (as OPEN: 0..3), [seed step, 1 if not given];
                          each one: ENTER, OPEN, the down, wait for the boot, COM:PRB ENG LAST?
Exit code 1 if a result line has ok=0 or a step got no answer. Spare board or a dry bench only.
"""
import argparse, re, sys, time
import serial
from r14_preflight import encode, decode

class Board:
    def __init__(self, port):
        self.port = port; self.s = None; self.buf = bytearray(); self.t0 = time.monotonic(); self.open()
    def open(self, tries=60):
        for _ in range(tries):
            try:
                self.s = serial.Serial(self.port, 115200, timeout=0.005); self.buf = bytearray(); return
            except (serial.SerialException, OSError):
                time.sleep(0.5)
        raise SystemExit("port does not open")
    def out(self, text):
        print("%9.3f %s" % (time.monotonic() - self.t0, text), flush=True)
    def pump(self, t, want=None):
        """Replies of t seconds; returns early with the first line that starts with `want`."""
        end = time.monotonic() + t; lines = []
        while time.monotonic() < end:
            try:
                self.buf.extend(self.s.read(max(1, self.s.in_waiting)))
            except (serial.SerialException, OSError):
                self.out("# port lost"); time.sleep(1.0); self.open(); continue
            while 0 in self.buf:
                i = self.buf.index(0); w = bytes(self.buf[:i]); del self.buf[:i + 1]
                if not w: continue
                try: d = decode(w)
                except ValueError: continue
                if d and d[0] == 5:
                    line = d[1:].decode(errors="replace").rstrip(); self.out("  " + line); lines.append(line)
                    if want and line.startswith(want): return lines
        return lines
    def send(self, cmd, t=0.6, want=None):
        self.out("> " + cmd)
        try:
            self.s.write(encode(bytes([2]) + cmd.encode()) + b"\0"); self.s.flush()
        except (serial.SerialException, OSError):
            self.out("# port lost on write"); time.sleep(1.0); self.open(); return []
        return self.pump(t, want)

def field(line, key):
    m = re.search(r"(?:^|[ :])" + re.escape(key) + r"=(\S+)", line)
    return m.group(1) if m else None

def result(b, args, limit):
    """The result line of one test, or None."""
    r = b.send("COM:PRB ENG " + args, 1.0, "ENG:START")
    if not any(x.startswith("ENG:START") for x in r): return None
    end = time.monotonic() + limit; last = 0.0
    while time.monotonic() < end:
        r = b.pump(2.0)
        for x in r:
            if x.startswith("ENG:") and field(x, "ok") is not None and not x.startswith("ENG:hold"):
                return x
        if time.monotonic() - last > 30:
            last = time.monotonic()
            st = b.send("COM:PRB ENG?", 0.6, "ENG:hold")
            if any(field(x, "busy") == "0" for x in st if x.startswith("ENG:hold")):
                r = b.send("COM:PRB ENG RESULT?", 0.6)
                return next((x for x in r if x.startswith("ENG:") and field(x, "ok") is not None), None)
    b.out("# no result in time"); return None

def test(b, args, limit):
    x = result(b, args, limit)
    return x is not None and field(x, "ok") == "1"

def fault_test(b, args, limit):
    """The control: the test must end in a fault, and the counts must still be exact."""
    x = result(b, args, limit)
    return x is not None and field(x, "ok") == "0" and field(x, "fault") not in (None, "0") and field(x, "exact") == "1"

def downs(b, kind, n, seed, cset, core, step=1):
    good = 0; seed0 = seed
    for i in range(n):
        seed = seed0 + i * step - i
        b.send("COM:PRB ENTER", 0.6)
        if not test(b, "OPEN %d %d" % (cset, core), 20): b.out("# open failed"); break
        b.send("COM:PRB ENG %s REBOOT %d" % (kind, seed + i), 1.0, "ENG:DOWN")
        time.sleep(4.0 if kind != "WDT" else 8.0)
        try: b.s.close()
        except Exception: pass
        b.open(); line = None
        for _ in range(20):
            r = b.send("COM:PRB ENG LAST?", 1.0, "ENG:LAST")
            line = next((x for x in r if x.startswith("ENG:LAST")), None)
            if line: break
            time.sleep(1.0)
        ok = bool(line) and field(line, "ok") == "1" and field(line, "fresh") == "1" and field(line, "kind") == kind.lower()
        good += ok
        b.out("# down %s %d/%d seed=%d ok=%d" % (kind, i + 1, n, seed + i, ok))
    b.out("# DOWNS kind=%s n=%d good=%d" % (kind, n, good))
    return good == n

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--port", required=True); ap.add_argument("--limit", type=float, default=0)
    ap.add_argument("steps", nargs="+"); a = ap.parse_args()
    b = Board(a.port); b.pump(0.2); bad = 0
    for st in a.steps:
        if st.startswith("sleep:"): b.pump(float(st[6:]))
        elif st.startswith("T:") or st.startswith("F:"):
            w = st[2:].split(); secs = float(w[1]) if w[0] == "RUN" else float(w[1]) * 0.35 if w[0] in ("STOPS", "STALL") else 10
            if st[0] == "F":
                ok = fault_test(b, st[2:], a.limit or secs + 60); bad += not ok; b.out("# FAULT-TEST %s as_expected=%d" % (st[2:], ok))
            else:
                ok = test(b, st[2:], a.limit or secs + 60); bad += not ok; b.out("# TEST %s ok=%d" % (st[2:], ok))
        elif st.startswith("D:"):
            w = st[2:].split(); bad += not downs(b, w[0], int(w[1]), int(w[2]), int(w[3]), int(w[4]) if len(w) > 4 else 0, int(w[5]) if len(w) > 5 else 1)
        else: b.send(st)
    b.out("# END bad=%d" % bad)
    return 1 if bad else 0

if __name__ == "__main__":
    sys.exit(main())
