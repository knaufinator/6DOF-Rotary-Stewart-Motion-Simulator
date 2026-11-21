"""r14_stream_m0.py: one early-reversal pattern of the stream engine on MOTOR 0 ALONE (rev 11 build 23,
COM:STREAM), with a log of the run.

The pattern is a triangle in position on axis 0: --rate pulses/s on every leg, --n pulses out and --n back
(--centred: legs of n about the start), --cycles whole cycles, so it ends where it began. --ramp R makes the
rate change by R pulses per 500 us block, per block (0: constant rate). The firmware bounds it (--limit, not
given 13888 pulses = 20 degrees of the arm at gear 2/1; never above 34722 = 50 degrees, nor above 29000, the
pin counter) and refuses anything else; no pulse of axes 1-5 can be made by this stream.

Two ways:
  motor (default)  the board is referenced AT HOME and disarmed (COM:STATUS state=0 ref=1 pos=0 pad=0). This
                   script arms axis 0 (mask 1), sends COM:STREAM, keeps the heartbeat, and waits for the end:
                   the firmware walks the booked count home with engine 0 and disarms with the reference
                   kept. It never sends COM:REF and never touches a drive parameter.
  --dry            a board without field supply (the spare): COM:STREAM DRY, the dry rule in place of the
                   drive permissions. No reference is needed or allowed.

Stops, for the tests of the stop paths (--stop-after seconds from the accept):
  --stop stream    COM:STREAM STOP: the ordered end; what is linked plays out, engine 0 walks home.
                   Dry: a stopped stream ends where it stands (STREAM_DRY_ENDED_AWAY, booked == pin); the E-stop
                   input of a board without field supply is in and engine 0 walks nothing there.
  --stop estop     COM:STOP: inhibit first, then the revoke. Dry: ends in a fault. Motor (build 22): the hard
                   stop of a stream ends in a FAULT with the REFERENCE DROPPED - pulses that were booked and
                   counted on the pin may not have reached the drive behind the closed inhibit, so home is not
                   known any more, the motor stays where it stands and there is no way home by command. It is
                   refused here unless --home-lost-accepted is given (the owner at the bench, who sets home by
                   hand afterwards). The same end follows a COM:STOP this script sends when it fails.
  --stop silent    the host stops the heartbeat: the firmware ends the stream in order after 250 ms.

Per run, in --out: <label>.json (build and commit, the parameters, pulses booked, the pin counter of axis 0,
their difference, the counters of the other axes, render worst and r_over, the worst service gap, underruns,
the verdict of the engine, the position before and after, the drive-side readings R14:STATUS before and
after) and <label>.log (every line of the console, time stamped).

Exit code 0: the run ended as expected with booked == pin, the other axes at 0 and (ordered ends) the
position and the pin counter back at 0. 1: anything else - STOP THE TESTING and read the log; do not retry.
2: refused before anything was played (as asked for with --expect refused: 0).
"""
import argparse, json, re, sys, time
from pathlib import Path

OFF, ARMED, FAULT, HELD, STREAM = 0, 4, 6, 9, 11
MIN_BUILD = (11, 23)
LIMIT_DEFAULT, LIMIT_CEILING, COUNTER_MAX = 13888, 34722, 29000
RATE_MIN, RATE_MAX, BLOCK_RATE, N_MIN, RAMP_MAX, CYCLES_MAX = 2000, 500000, 2000, 200, 250, 20000000


def refusal(rate, n, cycles, centred=False, ramp=0, limit=LIMIT_DEFAULT):
    """The refusal the firmware would give (r14m0::refusal, R14StreamM0Model.h), None when allowed."""
    if rate < RATE_MIN or rate > RATE_MAX or rate % BLOCK_RATE: return "RATE"
    if limit < 1 or limit > LIMIT_CEILING: return "LIMIT_OVER_CEILING"
    if limit > COUNTER_MAX: return "LIMIT_OVER_PIN_COUNTER"
    if abs(n) < N_MIN: return "N_TOO_SMALL"
    if centred and (n & 1): return "N_ODD_CENTRED"
    if (abs(n) // 2 if centred else abs(n)) > limit: return "N_OVER_LIMIT"
    if cycles < 1 or cycles > CYCLES_MAX: return "CYCLES"
    if ramp < 0 or ramp > RAMP_MAX: return "RAMP"
    return None


def total_pulses(n, cycles):
    return 2 * abs(n) * cycles


def expected_seconds(rate, n, cycles, ramp=0):
    """About how long the pattern plays: its pulses at the rate and one block of DIR hold and setup a reversal."""
    run = total_pulses(n, cycles) / rate
    return (run * 2.5 if ramp else run) + 2 * cycles * 0.0005 + 0.3


def row(line):
    return dict(re.findall(r"(\w+)=(\S+)", line))


def num(text):
    try:
        return int(text)
    except (TypeError, ValueError):
        return text


def verdict(a, res, tim, before, after, pads_after, refused, drive=None):
    """(ok, reasons). The rules of a run; nothing here is ever loosened to make a run pass."""
    why = []
    if refused:
        return (a.expect == "refused", ["refused: " + refused])
    if a.expect == "refused":
        return (False, ["the firmware took a pattern that had to be refused"])
    if not res or num(res.get("have")) != 1:
        return (False, ["no result of the engine"])
    r = {k: num(v) for k, v in res.items()}
    if r["open_step"]: why.append("the engine did not open: step %s detail %s" % (r["open_step"], r["detail"]))
    if r["diff"] != 0: why.append("DISAGREEMENT between booked count and pin pulse counter: booked %s pin %s" % (r["booked"], r["pin"]))
    if r["refused"]: why.append("blocks refused by the firmware: %s" % r["refused"])
    if r["bracket_bad"] or r["addr_bad"]: why.append("bracket_bad %s addr_bad %s" % (r["bracket_bad"], r["addr_bad"]))
    if a.stop != "estop" and (r["fault"] not in (0,) or r["dead"]): why.append("engine fault %s dead %s" % (r["fault"], r["dead"]))
    if a.stop != "estop" and r["underruns"]: why.append("underruns %s" % r["underruns"])
    if not r["quiet"]: why.append("the chain did not come to rest")
    if a.stop is None:
        if not r["done"]: why.append("the pattern did not end")
        if r["pulses"] != total_pulses(a.n, a.cycles): why.append("pulses %s, the pattern has %s" % (r["pulses"], total_pulses(a.n, a.cycles)))
        if r["booked"] != 0: why.append("the pattern ended at %s, not at its start" % r["booked"])
    others = [num(v) for v in (tim or {}).get("pin_other", "0,0,0,0,0").split(",")]
    if any(others): why.append("a pin counter of axes 1-5 is not 0: %s" % others)
    if pads_after:
        bad = [i for i in range(1, 6) if pads_after["pin"][i] not in (None, 0)]
        if bad: why.append("pin counter not 0 on axes %s" % bad)
    st = {k: num(v) for k, v in after.items()}
    # A dry stream that was stopped ends where it stands (STREAM_DRY_ENDED_AWAY): a board without field
    # supply has its E-stop input in, and engine 0 walks nothing there.
    dry_stop = a.dry and a.stop is not None and r["booked"] != 0
    ordered = a.stop != "estop" and not dry_stop
    if dry_stop:
        if st.get("pos") != r["booked"]: why.append("after the dry stop pos %s, booked %s" % (st.get("pos"), r["booked"]))
        if a.stop != "estop" and (st.get("state") != OFF or st.get("reason") != "STREAM_DRY_ENDED_AWAY"):
            why.append("state %s reason %s after the dry stop" % (st.get("state"), st.get("reason")))
    if ordered:
        want = OFF
        if st.get("state") != want: why.append("state %s reason %s, not disarmed at the end" % (st.get("state"), st.get("reason")))
        if st.get("pos") != 0 or st.get("pad") != 0: why.append("not home at the end: pos %s pad %s" % (st.get("pos"), st.get("pad")))
        if not a.dry and st.get("ref") != 1: why.append("the reference was not kept")
        # Build 23: a motor run is judged by its drives too (R14:STATUS after the run): no alarm, the field
        # good, the torque latch still set. A drive that tripped is a failed run whatever the counts say.
        if not a.dry:
            d = row(drive or "")
            if d.get("alarms") != "0x00": why.append("drive alarm after the run: alarms=%s" % d.get("alarms"))
            if d.get("field_good_local") != "1" or d.get("field_fault") != "0": why.append("the field rail is not good after the run: good=%s fault=%s" % (d.get("field_good_local"), d.get("field_fault")))
            if d.get("torque_q_all") != "1": why.append("the torque latch is not set after the run: torque_q_all=%s" % d.get("torque_q_all"))
    else:
        if st.get("pos") != st.get("pad"): why.append("after the hard stop pos %s and pad %s disagree" % (st.get("pos"), st.get("pad")))
        # Build 22: the hard stop of a motor stream is a fault and the reference is gone.
        if not a.dry and (st.get("state") != FAULT or st.get("ref") != 0):
            why.append("state %s ref %s reason %s after the hard stop of a stream: a fault with the reference dropped is required" % (st.get("state"), st.get("ref"), st.get("reason")))
    return (not why, why)


class Board:
    def __init__(self, port, log):
        import serial  # here, so the rules of this file can be tested on a PC without a port
        from r14_preflight import encode, decode
        self.encode, self.decode = encode, decode
        self.s = serial.Serial(port=None, baudrate=115200, timeout=0.005)
        self.s.port = port; self.s.dtr = True; self.s.rts = False; self.s.open()
        self.buf = bytearray(); self.t0 = time.monotonic(); self.log = log; self.lines = []

    def out(self, text):
        line = "%9.3f %s" % (time.monotonic() - self.t0, text)
        self.log.write(line + "\n"); self.log.flush()

    def pump(self, t, want=None):
        end = time.monotonic() + t; got = []
        while time.monotonic() < end:
            self.buf.extend(self.s.read(max(1, self.s.in_waiting)))
            while 0 in self.buf:
                i = self.buf.index(0); w = bytes(self.buf[:i]); del self.buf[:i + 1]
                if not w: continue
                try: d = self.decode(w)
                except ValueError: continue
                if d and d[0] == 5:
                    for line in d[1:].decode(errors="replace").splitlines():
                        line = line.rstrip(); self.out("  " + line); got.append(line); self.lines.append(line)
            if want and any(l.startswith(want) for l in got): break
        return got

    def post(self, cmd, quiet=False):
        if not quiet: self.out("> " + cmd)
        self.s.write(self.encode(bytes([2]) + cmd.encode()) + b"\0"); self.s.flush()

    def close(self):
        self.s.close()

    def ask(self, cmd, prefix, t=1.0):
        self.post(cmd)
        got = [l for l in self.pump(t, prefix) if l.startswith(prefix)]
        if not got: raise RuntimeError("no answer to " + cmd)
        return got[-1]


def run(a):
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    log = open(out / (a.label + ".log"), "w", encoding="utf-8")
    b = Board(a.port, log)
    rec = {"label": a.label, "started": time.strftime("%Y-%m-%d %H:%M:%S"), "dry": a.dry, "rate": a.rate, "n": a.n, "cycles": a.cycles,
           "centred": a.centred, "ramp": a.ramp, "limit": a.limit, "stop": a.stop, "stop_after": a.stop_after,
           "pattern_pulses": total_pulses(a.n, a.cycles)}
    refused = None; res = tim = None; pads_after = None; after = {}
    try:
        b.pump(0.3)
        build = row(b.ask("COM:BUILD?", "BUILD:"))
        rec["build"] = build
        if (int(build["rev"]), int(build["build"])) < MIN_BUILD:
            raise RuntimeError("the board is rev %s build %s; this script needs build 23" % (build["rev"], build["build"]))
        if a.engmode:
            rec["engmode"] = b.ask("COM:ENGMODE " + a.engmode, "ENGMODE:")
        rec["engmode_now"] = b.ask("COM:ENGMODE?", "ENGMODE:")
        rec["drive_before"] = b.ask("R14:STATUS", "R14:")
        before = row(b.ask("COM:STATUS", "COM:state"))
        rec["status_before"] = before
        token = int(before["token"]); arm_id = None
        if a.pads_set is not None:
            rec["padsel"] = b.ask("COM:PADSEL %d" % a.pads_set, "PADSEL:")
        rec["pads_before"] = b.ask("COM:PADS?", "PADS:")
        tail = "%d %d %d %d %d %d" % (a.rate, a.n, a.cycles, 1 if a.centred else 0, a.ramp, a.limit)
        if a.dry:
            if int(before["ref"]): raise RuntimeError("--dry on a referenced board: refused by this script")
            token = a.token
            cmd = "COM:STREAM DRY %d %s" % (token, tail)
        else:
            # The reference must stand, untouched, at home: this script never declares one.
            if not (int(before["state"]) == OFF and int(before["ref"]) == 1 and int(before["pos"]) == 0 and int(before["pad"]) == 0):
                raise RuntimeError("not disarmed at the untouched reference (state=0 ref=1 pos=0 pad=0): " + str(before))
            line = b.ask("COM:ARM %d" % token, "COM:", 2.0)
            if "ACCEPT" not in line: raise RuntimeError("COM:ARM: " + line)
            arm_id = int(row(line)["arm_id"])
            end = time.monotonic() + 3.0
            while True:
                b.post("COM:KEEP %d %d" % (token, arm_id), quiet=True)
                st = row(b.ask("COM:STATUS", "COM:state", 0.5))
                if int(st["state"]) == ARMED: break
                if int(st["state"]) in (FAULT, OFF) or time.monotonic() > end: raise RuntimeError("did not arm: " + str(st))
                time.sleep(0.05)
            cmd = "COM:STREAM %d %d %s" % (token, arm_id, tail)
        b.post(cmd)
        got = b.pump(1.0, "COM:")
        for l in got:
            if l.startswith("STREAM:REFUSED"): refused = row(l).get("reason", "?")
        answer = [l for l in got if l.startswith("COM:")]
        if not answer: raise RuntimeError("no answer to " + cmd)
        rec["answer"] = answer[-1]
        if "ACCEPT" not in answer[-1] and not refused: refused = answer[-1]
        if not refused:
            arm_id = int(row(answer[-1])["arm_id"])
            t0 = time.monotonic(); stopped = False; last_keep = 0.0; last_poll = 0.0; silent = False
            limit = t0 + expected_seconds(a.rate, a.n, a.cycles, a.ramp) * 1.5 + 40 + abs(a.n) / 20000.0
            while True:
                now = time.monotonic()
                if not silent and now - last_keep >= 0.08:
                    b.post("COM:KEEP %d %d" % (token, arm_id), quiet=True); last_keep = now
                if a.stop and not stopped and now - t0 >= a.stop_after:
                    stopped = True; rec["stop_sent_s"] = round(now - t0, 4)
                    if a.stop == "stream": b.post("COM:STREAM STOP %d %d" % (token, arm_id))
                    elif a.stop == "estop": b.post("COM:STOP")
                    else: silent = True; b.out("# heartbeat stopped")
                b.pump(0.01)
                if now - last_poll >= 0.2:
                    last_poll = now
                    s = row(b.ask("COM:STREAM?", "STREAM:state", 0.5))
                    if int(s["state"]) == 0 and int(s["phase"]) in (OFF, FAULT, HELD):
                        break
                if now > limit: raise RuntimeError("the run did not end in time")
            rec["seconds"] = round(time.monotonic() - t0, 3)
        time.sleep(0.05)
        # The three lines of one answer: lines of the last poll may still be on the way, so they are read off
        # first, and an answer counts only with its state, result and timing line in this order.
        for _ in range(4):
            b.pump(0.25)
            b.post("COM:STREAM?"); got = b.pump(0.8, "STREAM:TIMING")
            kinds = [l.split(" ")[0].split("=")[0] for l in got if l.startswith("STREAM:")]
            if kinds[-3:] == ["STREAM:state", "STREAM:RESULT", "STREAM:TIMING"]:
                rows3 = [l for l in got if l.startswith("STREAM:")][-3:]
                rec["stream"] = row(rows3[0]); res = row(rows3[1]); tim = row(rows3[2])
                break
        after = row(b.ask("COM:STATUS", "COM:state"))
        rec["status_after"] = after
        rec["pads_after"] = b.ask("COM:PADS?", "PADS:")
        try:
            import r14_pads
            pads_after = r14_pads.parse_pads(rec["pads_after"])
        except Exception:  # noqa: BLE001 - the raw line stands in the record
            pads_after = None
        rec["axes_after"] = b.ask("COM:AXES?", "AXES:")
        rec["drive_after"] = b.ask("R14:STATUS", "R14:")
        rec["link"] = b.ask("COM:LINK?", "LINK:")
    except Exception as e:  # noqa: BLE001 - every failure ends the run with the inhibit asked for
        rec["error"] = str(e)
        try:
            b.post("COM:STOP"); b.pump(0.5)
        except Exception:  # noqa: BLE001
            pass
    rec["result"] = res; rec["timing"] = tim; rec["refused"] = refused
    rec["stream_end"] = [l for l in b.lines if l.startswith("STREAM:END")]
    rec["held"] = [l for l in b.lines if l.startswith("COM:HELD")]
    if "error" in rec: ok, why = False, [rec["error"]]
    else: ok, why = verdict(a, res, tim, rec.get("status_before", {}), after, pads_after, refused, rec.get("drive_after"))
    rec["ok"] = ok; rec["why"] = why
    if res:
        r = {k: num(v) for k, v in res.items()}; t = {k: num(v) for k, v in (tim or {}).items()}
        rec["summary"] = {"booked": r.get("booked"), "pin": r.get("pin"), "diff": r.get("diff"), "pulses": r.get("pulses"), "cycles_done": r.get("cycles"),
                          "underruns": r.get("underruns"), "fault": r.get("fault"), "pin_other": t.get("pin_other"), "render_max_us": t.get("render_max_us"),
                          "r_over": t.get("r_over"), "svc_gap_us": t.get("svc_gap_us"), "svc_max_us": t.get("svc_max_us"), "lead_min": t.get("lead_min"),
                          "pos_after": num(after.get("pos")), "pad_after": num(after.get("pad")), "state_after": num(after.get("state")), "reason": after.get("reason")}
    json.dump(rec, open(out / (a.label + ".json"), "w", encoding="utf-8"), indent=1)
    s = rec.get("summary", {})
    print("%s %s rate=%d n=%d cycles=%d centred=%d ramp=%d stop=%s | pulses=%s booked=%s pin=%s diff=%s others=%s under=%s fault=%s r_max=%s r_over=%s gap=%s | pos=%s pad=%s state=%s %s %s" % (
        "PASS" if ok else "FAIL", a.label, a.rate, a.n, a.cycles, a.centred, a.ramp, a.stop, s.get("pulses"), s.get("booked"), s.get("pin"), s.get("diff"),
        s.get("pin_other"), s.get("underruns"), s.get("fault"), s.get("render_max_us"), s.get("r_over"), s.get("svc_gap_us"), s.get("pos_after"), s.get("pad_after"),
        s.get("state_after"), s.get("reason"), "; ".join(why)), flush=True)
    log.close(); b.s.close()
    return 0 if ok else (2 if refused else 1)


def parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--label", default=None)
    p.add_argument("--rate", type=int, required=True, help="pulses/s of a leg (2000..500000, steps of 2000)")
    p.add_argument("--n", type=int, required=True, help="pulses of a leg, negative: down first")
    p.add_argument("--cycles", type=int, default=None)
    p.add_argument("--seconds", type=float, default=None, help="in place of --cycles: whole cycles for about this long")
    p.add_argument("--centred", type=int, nargs="?", const=1, default=0, choices=(0, 1), help="legs about the start; --centred and --centred 1 are the same")
    p.add_argument("--ramp", type=int, default=0)
    p.add_argument("--limit", type=int, default=LIMIT_DEFAULT)
    p.add_argument("--dry", action="store_true")
    p.add_argument("--token", type=int, default=21, help="--dry only: the token of the run")
    p.add_argument("--engmode", default=None, help='e.g. "1 20": sent as COM:ENGMODE before the run (only while engine 0 is stopped)')
    p.add_argument("--pads-set", type=int, default=None, choices=(0, 1, 2), help="COM:PADSEL: count axes 1 2 3 (1) or 4 5 (2) on their STEP pins")
    p.add_argument("--stop", default=None, choices=("stream", "estop", "silent"))
    p.add_argument("--stop-after", type=float, default=0.5)
    p.add_argument("--home-lost-accepted", action="store_true", help="motor, --stop estop: the reference will be dropped and home set by hand afterwards (owner at the bench)")
    p.add_argument("--expect", default="done", choices=("done", "refused"))
    return p


def main(argv=None):
    a = parser().parse_args(argv)
    if a.stop == "estop" and not a.dry and not a.home_lost_accepted:
        raise SystemExit("--stop estop on the motor ends with the reference dropped and the motor away from home: "
                         "not for an unattended run (--home-lost-accepted, with the owner at the bench)")
    if a.cycles is None:
        if a.seconds is None: raise SystemExit("--cycles or --seconds")
        a.cycles = max(1, int(a.seconds * a.rate / (2 * abs(a.n))))
    if a.label is None:
        a.label = "m0-%s-r%d-n%d-c%d%s%s%s-%s" % ("dry" if a.dry else "motor", a.rate, a.n, a.cycles, "-centred" if a.centred else "",
                                               "-ramp%d" % a.ramp if a.ramp else "", "-" + a.stop if a.stop else "", time.strftime("%H%M%S"))
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
