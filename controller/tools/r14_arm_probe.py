#!/usr/bin/env python3
"""r14_arm_probe.py: the arming-only probe (P0) of build 26c. NO PULSES: no COM:MOVE / TRACK / POSE / STREAM / RAW.

What it does, in order (bench, COM10):
  refusal phase (nothing sent that changes the board): out folder new, no STOPPED.txt, PC quiet, camera at home,
  COM:BUILD? = rev 11 / --fw-build / --fw-commit (not dirty), board at rest (state 0, ref 0, counts 0, alarms 0x00,
  pulse_enable 0, E-stop out), COM:LINK? (rxdrop 0), COM:ENGMODE 1 20 taken, COM:ENGMODE? loop_core=0.
  then: R14:FIELD=1, field good; ONE COM:REF <random token> 1 at camera home; COM:PADSEL 1 (as the W entry move);
  COM:ARM <token>; from here the pattern of the W entry move (r14_pose_run.py Link.run): COM:STATUS every 20 ms
  (50 Hz) and COM:KEEP <token> <arm_id> every 50 ms once the arm id is known; ARMED (state 4) within 2.5 s;
  hold ARMED --hold-s seconds (engine 0 resumed with no target: it steps nothing); COM:DISARM; COM:STOP (idle:
  the pulse inhibit); R14:FIELD=0 (the reference drops: REFERENCE_LOST_POWER); final COM:STATUS, R14:STATUS,
  COM:STREAM? (pin_other), COM:LINK? (rxdrop), COM:ARMDIAG? (only with --armdiag), camera after.
Any fault, held stop, disarm by the board (HOST_LOST ...), KEEP refused, COM:ERR, a count that is not 0, or no
ARMED in 2.5 s: COM:STOP at once, then the same orderly end (field off), STOPPED.txt, exit 1.

Timing record (result.json, events.json): ARM -> ACCEPT kind=2, -> first state 2, -> first state 4 (host and board
time_us); every KEEP -> its COM:ACCEPT/REJECT kind=3 (R14IO prints it, so this is the whole console + queue +
R14IO path); status reply gaps (host) and time_us / sample_us gaps (board) from ARM to the disarm.

Pass (all of them): ARMED 250-400 ms after ARM (build 25 armed in about 320 ms); every KEEP answered, the slowest
<= 25 ms; board time_us gap between status replies <= 50 ms and host reply gap <= 60 ms while armed and arming; no
HOST_LOST / FAULT / HELD; pos, target and pad 0 in every status row; pin_other 0,0,0,0,0; alarms 0x00; rxdrop 0;
camera within --band of home before and after. With --armdiag (26c-diag) also: COM:ARMDIAG? con_core=0, console pass
gap <= 25 ms and R14IO pass gap <= 15 ms over the whole probe.

--spare: the dry spare on a Linux test host (by-id port only, never a COM port): no camera, no rest or field checks; every
command is still sent in the same order and whatever the board answers is recorded (it refuses COM:REF and COM:ARM
without the field). Exit 0 when the record is complete.

usage (bench): r14_arm_probe.py --out DIR --view VIEW --fw-build 26 --fw-commit <sha> --owner-accepts-six-torque-latch
               [--port COM10] [--hold-s 3] [--armdiag] [--quiet-python]
usage (spare): r14_arm_probe.py --spare --out DIR --fw-build 26 --fw-commit <sha> [--port /dev/serial/by-id/...]
usage (read only): r14_arm_probe.py --analyse-events <events.json of the W entry move>   the same arming criteria
"""
import argparse, json, re, secrets, sys, time
from pathlib import Path

SPARE_PORT = __import__("os").environ.get("STEWART_SPARE_PORT", "")   # the spare board's /dev/serial/by-id path (local setting)
STATUS_S, KEEP_S = 0.02, 0.05          # r14_pose_run.py Link.run: COM:STATUS every 20 ms, COM:KEEP every 50 ms
ARM_TIMEOUT_S = 2.5                    # r14_pose_run.py: link.wait(state 4, timeout=2.5)
ARMED_MS = (250.0, 400.0)
KEEP_MAX_MS = 25.0
BOARD_GAP_MAX_MS = 50.0
HOST_GAP_MAX_MS = 60.0
OFF, ARMING_STATES, ARMED, FAULT, HELD = "0", ("1", "2", "3"), "4", "6", "9"
SIX_LATCH = ("COM:ARM clocks the one torque latch of ALL SIX drives (R14Hardware.cpp r14_hardware_torque_clock); "
             "this probe needs --owner-accepts-six-torque-latch (the owner's standing ruling for motor-0 sessions)")


def fields(line):
    return dict(re.findall(r"(\w+)=(\S+)", line or ""))


def identity_fault(build, fw_build, fw_commit):
    """Why the COM:BUILD? row is not the named firmware, None when it is (r14_stream_m0_bench.fw_identity_fault rule)."""
    if not re.fullmatch(r"[0-9a-f]{7,40}", fw_commit or ""): return "--fw-commit %s is not a commit" % fw_commit
    got = (str(build.get("rev")), str(build.get("build")), build.get("commit", ""))
    if got[0] != "11" or got[1] != str(fw_build) or len(got[2]) < 7 or "dirty" in got[2] or not fw_commit.startswith(got[2]):
        return "the board answers rev %s build %s commit %s; this probe is for rev 11 build %s commit %s" % (got + (fw_build, fw_commit))
    return None


def rest_fault(st, drv, link):
    """Why the board is not at rest before the probe, None when it is."""
    if st.get("state") != OFF: return "state %s (%s), not disarmed" % (st.get("state"), st.get("reason"))
    if st.get("ref") != "0": return "a reference stands already (ref=%s): this probe declares the one reference itself" % st.get("ref")
    if any(st.get(k) != "0" for k in ("pos", "target", "pad")): return "a count is not 0: %s" % {k: st.get(k) for k in ("pos", "target", "pad")}
    if st.get("raw_estop") != "0": return "the E-stop input is in"
    if st.get("ready") != "1": return "board not ready"
    if drv.get("alarms") != "0x00": return "drive alarm %s" % drv.get("alarms")
    if drv.get("pulse_enable") != "0": return "pulse permission on at rest"
    if drv.get("field_good_local") == "1": return "the field is on before the probe"
    if link.get("rxdrop") != "0": return "COM:LINK? rxdrop=%s before the probe" % link.get("rxdrop")
    return None


class Link:
    """The board over USB (COBS frames, channel 2 out, channel 5 in); every line with its host time."""

    def __init__(self, port):
        import serial  # here, so the rules of this file can be tested without a port
        self.s = serial.Serial(port=None, baudrate=115200, timeout=0)
        self.s.port = port; self.s.dtr = True; self.s.rts = False; self.s.open()
        self.buf = bytearray()

    @staticmethod
    def enc(data):
        out = bytearray(); i = 0
        while True:
            j = data.find(b"\0", i)
            chunk = data[i:] if j < 0 else data[i:j]
            while len(chunk) >= 254:
                out += bytes([255]) + chunk[:254]; chunk = chunk[254:]
            out += bytes([len(chunk) + 1]) + chunk
            if j < 0: break
            i = j + 1
        return bytes(out) + b"\0"

    @staticmethod
    def dec(b):
        out = bytearray(); i = 0
        while i < len(b):
            k = b[i]
            if k == 0 or i + k > len(b): return None
            out += b[i + 1:i + k]; i += k
            if k < 0xff and i < len(b): out.append(0)
        return bytes(out)

    def send(self, cmd):
        self.s.write(self.enc(bytes([2]) + cmd.encode())); self.s.flush()

    def lines(self):
        d = self.s.read(65536)
        out = []
        if d:
            self.buf.extend(d)
            while 0 in self.buf:
                i = self.buf.index(0); w = bytes(self.buf[:i]); del self.buf[:i + 1]
                y = self.dec(w) if w else None
                if y and y[0] == 5:
                    out += [l.rstrip() for l in y[1:].decode("ascii", "replace").splitlines() if l.strip()]
        return out

    def close(self):
        self.s.close()


class Probe:
    """The probe on a link (Link, or a simulated board in the tests). clock() is the host time in s."""

    def __init__(self, link, clock=time.perf_counter, sleep=time.sleep):
        self.link, self.clock, self.sleep = link, clock, sleep
        self.t0 = clock(); self.events = []; self.rows = []

    def now(self): return self.clock() - self.t0

    def tx(self, cmd):
        self.link.send(cmd); self.events.append({"t": round(self.now(), 6), "tx": cmd})

    def pump(self, t=0.0):
        end = self.clock() + t; got = []
        while True:
            for l in self.link.lines():
                e = {"t": round(self.now(), 6), "rx": l}; self.events.append(e); got.append(e)
                if l.startswith("COM:state="): self.rows.append((e["t"], fields(l)))
            if self.clock() >= end: return got
            self.sleep(0.0005)

    def ask(self, cmd, prefix, t=1.0):
        self.tx(cmd); end = self.clock() + t
        while self.clock() < end:
            for e in self.pump(0.002):
                if e["rx"].startswith(prefix): return e["rx"]
        return None

    def keep_pattern(self, token, until, stop_when, arm_id=None):
        """COM:STATUS every 20 ms, COM:KEEP every 50 ms once arm_id is known, until the clock passes until or
        stop_when(line, arm_id) returns a reason. -> (reason or None, arm_id)."""
        next_status = self.clock(); last_keep = -1.0
        while self.clock() < until:
            tnow = self.clock()
            if tnow >= next_status:
                self.tx("COM:STATUS"); next_status = max(next_status + STATUS_S, tnow - STATUS_S)
            if arm_id and tnow - last_keep >= KEEP_S:
                self.tx("COM:KEEP %d %d" % (token, arm_id)); last_keep = tnow
            for e in self.pump(0.0):
                l = e["rx"]
                if l.startswith("COM:ACCEPT kind=2 ") and not arm_id:
                    arm_id = int(fields(l).get("arm_id", "0")) or None
                why = stop_when(l, arm_id)
                if why: return why, arm_id
            self.sleep(0.0005)
        return None, arm_id


def abort_reason(line, phase):
    """Why a line ends the probe, None when it does not. phase: 'arming' (after COM:ARM) or 'armed'."""
    if line.startswith("COM:ERR"): return "FIRMWARE_ERROR " + line
    if line.startswith("COM:REJECT kind=3"): return "KEEP_REFUSED"
    if line.startswith("COM:REJECT kind=2"): return "ARM_REFUSED"
    if line.startswith("COM:HELD"): return "FIRMWARE_HELD " + fields(line).get("reason", "?")
    if line.startswith("COM:state="):
        r = fields(line)
        if r.get("state") == FAULT: return "FIRMWARE_FAULT " + r.get("reason", "?")
        if r.get("state") == HELD: return "FIRMWARE_HELD " + r.get("reason", "?")
        if r.get("state") == OFF and (phase == "armed" or "HOST_LOST" in r.get("reason", "")): return "FIRMWARE_DISARMED " + r.get("reason", "?")
        if any(r.get(k, "0") != "0" for k in ("pos", "target", "pad")): return "COUNT_NOT_ZERO pos=%s target=%s pad=%s" % (r.get("pos"), r.get("target"), r.get("pad"))
    return None


def timing(events, rows, t_arm, t_end):
    """The timing record from the events between COM:ARM and the disarm."""
    out = {}
    acc2 = next((e["t"] for e in events if e["t"] >= t_arm and "rx" in e and e["rx"].startswith("COM:ACCEPT kind=2 ")), None)
    out["arm_accept_ms"] = None if acc2 is None else round(1000 * (acc2 - t_arm), 2)
    win = [(t, r) for t, r in rows if t_arm <= t <= t_end]
    s2 = next(((t, r) for t, r in win if r.get("state") in ARMING_STATES), None)
    s4 = next(((t, r) for t, r in win if r.get("state") == ARMED), None)
    out["first_arming_ms"] = None if not s2 else round(1000 * (s2[0] - t_arm), 2)
    out["armed_ms_host"] = None if not s4 else round(1000 * (s4[0] - t_arm), 2)
    pre = [(t, r) for t, r in rows if t <= t_arm]
    if s4 and pre:
        out["armed_ms_board"] = round((int(s4[1]["time_us"]) - int(pre[-1][1]["time_us"])) / 1000.0, 2)
        out["armed_ms_board_note"] = "time_us of the first ARMED row minus that of the last row before COM:ARM"
    # KEEP -> its ACCEPT/REJECT kind=3, in order (R14IO answers every KEEP once).
    keeps = [e["t"] for e in events if e.get("tx", "").startswith("COM:KEEP ") and t_arm <= e["t"] <= t_end]
    answers = [e["t"] for e in events if "rx" in e and (e["rx"].startswith("COM:ACCEPT kind=3 ") or e["rx"].startswith("COM:REJECT kind=3 ")) and e["t"] >= t_arm]
    lat = [round(1000 * (a - k), 2) for k, a in zip(keeps, answers)]
    out["keeps_sent"] = len(keeps); out["keeps_answered"] = min(len(answers), len(keeps))
    out["keep_ms_max"] = max(lat) if lat else None
    out["keep_ms_median"] = sorted(lat)[len(lat) // 2] if lat else None
    ht = [t for t, _ in win]
    hg = [b - a for a, b in zip(ht, ht[1:])]
    out["status_rows"] = len(win)
    out["host_reply_gap_max_ms"] = round(1000 * max(hg), 2) if hg else None
    tu = [int(r["time_us"]) for _, r in win if "time_us" in r]
    su = [int(r["sample_us"]) for _, r in win if "sample_us" in r]
    bg = [b - a for a, b in zip(tu, tu[1:])]
    sg = [b - a for a, b in zip(su, su[1:])]
    out["board_time_us_gap_max_ms"] = round(max(bg) / 1000.0, 2) if bg else None
    out["board_sample_us_gap_max_ms"] = round(max(sg) / 1000.0, 2) if sg else None
    if bg:
        i = bg.index(max(bg)); out["board_gap_at_ms_after_arm"] = round(1000 * (win[i][0] - t_arm), 2)
    out["states"] = []
    for t, r in win:
        if not out["states"] or out["states"][-1][1] != r.get("state"):
            out["states"].append((round(1000 * (t - t_arm), 2), r.get("state"), r.get("reason")))
    out["counts_nonzero"] = sum(1 for _, r in win if any(r.get(k, "0") != "0" for k in ("pos", "target", "pad")))
    out["host_lost"] = any("HOST_LOST" in (r.get("reason") or "") for _, r in win) or \
        any("HOST_LOST" in e.get("rx", "") for e in events if e["t"] >= t_arm)
    return out


def verdict(tm, end, spare=False):
    """The list of failed pass criteria (empty: PASS)."""
    bad = []
    if spare: return bad
    a = tm.get("armed_ms_host")
    if a is None or not (ARMED_MS[0] <= a <= ARMED_MS[1]): bad.append("ARMED %s ms after ARM, wanted %g-%g" % (a, *ARMED_MS))
    if tm.get("keeps_sent", 0) == 0 or tm.get("keeps_answered") != tm.get("keeps_sent"): bad.append("KEEP answered %s of %s" % (tm.get("keeps_answered"), tm.get("keeps_sent")))
    if tm.get("keep_ms_max") is None or tm["keep_ms_max"] > KEEP_MAX_MS: bad.append("slowest KEEP %s ms > %g" % (tm.get("keep_ms_max"), KEEP_MAX_MS))
    if tm.get("board_time_us_gap_max_ms") is None or tm["board_time_us_gap_max_ms"] > BOARD_GAP_MAX_MS: bad.append("board status gap %s ms > %g" % (tm.get("board_time_us_gap_max_ms"), BOARD_GAP_MAX_MS))
    if tm.get("host_reply_gap_max_ms") is None or tm["host_reply_gap_max_ms"] > HOST_GAP_MAX_MS: bad.append("host reply gap %s ms > %g" % (tm.get("host_reply_gap_max_ms"), HOST_GAP_MAX_MS))
    if tm.get("host_lost"): bad.append("HOST_LOST")
    if tm.get("counts_nonzero"): bad.append("%d status rows with a count not 0" % tm["counts_nonzero"])
    stream = fields(end.get("stream")); link = fields(end.get("link")); drv = fields(end.get("r14"))
    if stream.get("pin_other") != "0,0,0,0,0": bad.append("pin_other %s (COM:STREAM? STREAM:TIMING)" % stream.get("pin_other"))
    if link.get("rxdrop") != "0": bad.append("rxdrop %s" % link.get("rxdrop"))
    if drv.get("alarms") != "0x00": bad.append("alarms %s" % drv.get("alarms"))
    if end.get("armdiag") is not None or end.get("armspin") is not None:
        # The ARMDIAG image (26c-diag): the console on core 0, no console pass gap over 25 ms, no R14IO gap over 15 ms.
        ad = fields(end.get("armdiag"))
        if ad.get("con_core") != "0": bad.append("ARMDIAG console core %s" % ad.get("con_core"))
        if int(ad.get("con_max_us", "999999999")) > 25000: bad.append("ARMDIAG console gap %s us > 25000" % ad.get("con_max_us"))
        if int(ad.get("io_max_us", "999999999")) > 15000: bad.append("ARMDIAG R14IO gap %s us > 15000" % ad.get("io_max_us"))
    st = fields(end.get("status"))
    if st.get("state") != OFF or any(st.get(k) != "0" for k in ("pos", "target", "pad")): bad.append("end state %s pos %s target %s pad %s" % (st.get("state"), st.get("pos"), st.get("target"), st.get("pad")))
    return bad


def session(p, a, token, say=print):
    """Field on .. field off on a Probe. -> result dict (no camera, no refusal phase)."""
    res = {"token_set": True, "hold_s": a.hold_s}
    if a.armdiag: res["armdiag_reset"] = p.ask("COM:ARMDIAG RESET", "ARMDIAG:reset")
    p.tx("R14:FIELD=1")
    until = p.clock() + 3.0; drv = {}
    while p.clock() < until:
        drv = fields(p.ask("R14:STATUS", "R14:iox=", 0.5))
        if drv.get("field_good_local") == "1" and drv.get("field_fault") == "0": break
        p.sleep(0.05)
    res["field_on"] = drv
    why = None
    if not (drv.get("field_good_local") == "1" and drv.get("field_fault") == "0"):
        why = "FIELD_NOT_GOOD"
        if not a.spare: return end_in_order(p, a, res, why, None, token, say)
    p.tx("COM:REF %d 1" % token)
    until = p.clock() + 2.0; ref = None
    while p.clock() < until and not ref:
        for e in p.pump(0.002):
            l = e["rx"]
            if l.startswith("COM:REJECT kind=1 ") or l.startswith("COM:ERR"): ref = l
            elif l.startswith("COM:ACCEPT kind=1 "): ref = l
    res["ref_reply"] = ref
    st = fields(p.ask("COM:STATUS", "COM:state"))
    res["after_ref"] = st
    ref_ok = ref and ref.startswith("COM:ACCEPT") and st.get("ref") == "1" and st.get("token") == str(token) and st.get("pos") == "0" and st.get("pad") == "0"
    if not ref_ok:
        why = why or "REFERENCE_NOT_TAKEN %s" % ref
        if not a.spare: return end_in_order(p, a, res, why, None, token, say)
    res["padsel"] = p.ask("COM:PADSEL 1", "PADSEL:")
    say("reference %s, PADSEL %s" % ("taken" if ref_ok else "NOT taken (%s)" % ref, res["padsel"]))
    # COM:ARM and the W pattern.
    t_arm = p.now(); p.tx("COM:ARM %d" % token); res["t_arm"] = t_arm
    armed = {}

    def until_armed(l, arm_id):
        r = abort_reason(l, "arming")
        if r: return r
        if l.startswith("COM:state=") and fields(l).get("state") == ARMED: armed.update(fields(l)); return "ARMED"
        return None
    r, arm_id = p.keep_pattern(token, p.clock() + ARM_TIMEOUT_S, until_armed)
    res["arm_id"] = arm_id
    if r != "ARMED":
        return end_in_order(p, a, res, why or (r or "NOT_ARMED_IN_2.5_S"), arm_id, token, say, t_arm)
    say("ARMED %.1f ms after COM:ARM (host)" % (1000 * (p.now() - t_arm)))
    res["r14_armed"] = p.ask("R14:STATUS", "R14:iox=", 0.5)
    r, arm_id = p.keep_pattern(token, p.clock() + a.hold_s, lambda l, i: abort_reason(l, "armed"), arm_id)
    if r: return end_in_order(p, a, res, r, arm_id, token, say, t_arm)
    return end_in_order(p, a, res, why, arm_id, token, say, t_arm)


def end_in_order(p, a, res, why, arm_id, token, say, t_arm=None):
    """COM:STOP first on a failure; COM:DISARM on a clean hold; then field off and the final reads."""
    if why:
        p.tx("COM:STOP"); res["stop_reply"] = next((e["rx"] for e in p.pump(0.3) if e["rx"].startswith("COM:STOP")), None)
    elif arm_id:
        p.tx("COM:DISARM %d %d" % (token, arm_id))
        until = p.clock() + 1.0; res["disarm_reply"] = None
        while p.clock() < until and not res["disarm_reply"]:
            for e in p.pump(0.002):
                if " kind=6 " in e["rx"]: res["disarm_reply"] = e["rx"]
        if not (res["disarm_reply"] or "").startswith("COM:ACCEPT"): why = "DISARM_NOT_TAKEN %s" % res["disarm_reply"]
        p.tx("COM:STOP"); res["stop_reply"] = next((e["rx"] for e in p.pump(0.3) if e["rx"].startswith("COM:STOP")), None)
    t_end = p.now()
    p.tx("R14:FIELD=0"); p.pump(0.5)
    end = {"status": p.ask("COM:STATUS", "COM:state"), "r14": p.ask("R14:STATUS", "R14:iox="),
           "stream": p.ask("COM:STREAM?", "STREAM:TIMING"), "link": p.ask("COM:LINK?", "LINK:")}
    if a.armdiag:
        end["armspin"] = p.ask("COM:ARMDIAG?", "ARMSPIN:"); p.pump(0.15)
        end["armdiag"] = next((e["rx"] for e in reversed(p.events) if "rx" in e and e["rx"].startswith("ARMDIAG:con")), None)
    res["end"] = end
    res["timing"] = timing(p.events, p.rows, t_arm, t_end) if t_arm is not None else {}
    res["why"] = why
    res["failed"] = ([why] if why else []) + (verdict(res["timing"], end, a.spare) if t_arm is not None else [])
    return res


def analyse_events(events):
    """The arming of another tool's events.json (the W entry move, r14_pose_run.py: the same {t, tx} / {t, rx} rows):
    the window runs from COM:ARM to the first COM:POSE / COM:TRACK / COM:MOVE / COM:STOP / COM:DISARM / R14:FIELD=0
    after it (at most 4 s). -> (timing, failed criteria of the arming alone)."""
    t_arm = next((e["t"] for e in events if e.get("tx", "").startswith("COM:ARM ")), None)
    if t_arm is None: return {}, ["no COM:ARM in the events"]
    ends = ("COM:POSE ", "COM:TRACK ", "COM:MOVE ", "COM:STOP", "COM:DISARM ", "R14:FIELD=0")
    t_end = next((e["t"] for e in events if e["t"] > t_arm and e.get("tx", "").startswith(ends)), t_arm + 4.0)
    t_end = min(t_end, t_arm + 4.0)
    rows = [(e["t"], fields(e["rx"])) for e in events if e.get("rx", "").startswith("COM:state=")]
    tm = timing(events, rows, t_arm, t_end)
    tm["window_ms"] = round(1000 * (t_end - t_arm), 1)
    bad = []
    a = tm.get("armed_ms_host")
    if a is None or not (ARMED_MS[0] <= a <= ARMED_MS[1]): bad.append("ARMED %s ms after ARM, wanted %g-%g" % (a, *ARMED_MS))
    if tm.get("keeps_answered") != tm.get("keeps_sent"): bad.append("KEEP answered %s of %s" % (tm.get("keeps_answered"), tm.get("keeps_sent")))
    if tm.get("keep_ms_max") is not None and tm["keep_ms_max"] > KEEP_MAX_MS: bad.append("slowest KEEP %s ms > %g" % (tm["keep_ms_max"], KEEP_MAX_MS))
    if tm.get("board_time_us_gap_max_ms") is None or tm["board_time_us_gap_max_ms"] > BOARD_GAP_MAX_MS: bad.append("board status gap %s ms > %g" % (tm.get("board_time_us_gap_max_ms"), BOARD_GAP_MAX_MS))
    if tm.get("host_reply_gap_max_ms") is None or tm["host_reply_gap_max_ms"] > HOST_GAP_MAX_MS: bad.append("host reply gap %s ms > %g" % (tm.get("host_reply_gap_max_ms"), HOST_GAP_MAX_MS))
    if tm.get("host_lost"): bad.append("HOST_LOST")
    return tm, bad


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv[:1] == ["--analyse-events"]:
        # Read only: the arming window of an events.json (the W entry move after the flash). Exit 0 / 1.
        tm, bad = analyse_events(json.loads(Path(argv[1]).read_text(encoding="utf-8")))
        print(json.dumps(tm, default=str)); print("ARMING " + ("PASS" if not bad else "FAIL " + "; ".join(bad)))
        return 0 if not bad else 1
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--port", default=None)
    ap.add_argument("--fw-build", type=int, required=True)
    ap.add_argument("--fw-commit", required=True)
    ap.add_argument("--hold-s", type=float, default=3.0)
    ap.add_argument("--armdiag", action="store_true", help="the ARMDIAG diagnostic image: COM:ARMDIAG RESET before, COM:ARMDIAG? after")
    ap.add_argument("--spare", action="store_true")
    ap.add_argument("--view", default=None)
    ap.add_argument("--camera-index", type=int, default=1)
    ap.add_argument("--band", type=float, default=0.15)
    ap.add_argument("--owner-accepts-six-torque-latch", action="store_true")
    ap.add_argument("--quiet-python", action="store_true")
    a = ap.parse_args(argv)
    if not 0.5 <= a.hold_s <= 10: raise SystemExit("--hold-s 0.5-10")
    out = Path(a.out)
    if out.exists(): raise SystemExit("%s exists: one probe, one folder" % out)
    if (out.parent / "STOPPED.txt").exists(): raise SystemExit("STOPPED.txt stands in %s: no retry" % out.parent)
    if a.spare:
        if not SPARE_PORT: raise SystemExit("--spare needs STEWART_SPARE_PORT (the spare's /dev/serial/by-id path)")
        port = a.port or SPARE_PORT
        if port != SPARE_PORT: raise SystemExit("--spare runs on the spare's by-id port only")
    else:
        port = a.port or "COM10"
        if "by-id" in port: raise SystemExit("the bench probe does not run on the spare's port")
        if not a.owner_accepts_six_torque_latch: raise SystemExit(SIX_LATCH)
        if not a.view: raise SystemExit("--view is required on the bench (camera at home before and after)")
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import r14_stream_m0_bench as bench
        busy = bench.pc_busy(a.quiet_python)
        if busy: raise SystemExit("the PC is busy (%s): no bench work" % busy)
        cam0 = bench.camera_home(a.view, a.camera_index); why = bench.camera_fault(cam0, a.band)
        print("camera before: %s" % cam0, flush=True)
        if why: raise SystemExit(why + ": no probe")
    out.mkdir(parents=True)
    link = Link(port); p = Probe(link)
    res = {"tool": "r14_arm_probe.py", "spare": a.spare, "port": port, "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    if not a.spare: res["camera_before"] = cam0
    rc = 0
    try:
        p.pump(0.3)
        build = fields(p.ask("COM:BUILD?", "BUILD:")); res["build"] = build
        st = fields(p.ask("COM:STATUS", "COM:state")); drv = fields(p.ask("R14:STATUS", "R14:iox=")); lk = fields(p.ask("COM:LINK?", "LINK:"))
        res["before"] = {"status": st, "r14": drv, "link": lk}
        why = identity_fault(build, a.fw_build, a.fw_commit) or (None if a.spare else rest_fault(st, drv, lk))
        if not why:
            mode = fields(p.ask("COM:ENGMODE 1 20", "ENGMODE:", 1.5)); res["engmode_set"] = mode
            em = fields(p.ask("COM:ENGMODE?", "ENGMODE:")); res["engmode"] = em
            if (mode.get("ok"), em.get("mode"), em.get("entry"), em.get("loop_core")) != ("1", "1", "20", "0"):
                why = "COM:ENGMODE 1 20 not in force: %s / %s" % (mode, em)
        if why:
            res["refused"] = why; print("REFUSED (nothing sent that changes the board): " + why, flush=True); rc = 2
        else:
            token = secrets.randbelow(0x7FFFFFFE) + 1
            res.update(session(p, a, token, say=lambda s: print(s, flush=True)))
            if not a.spare:
                cam1 = bench.camera_home(a.view, a.camera_index); res["camera_after"] = cam1
                cw = bench.camera_fault(cam1, a.band)
                if cw: res["failed"].append("camera after: " + cw)
            rc = 1 if res["failed"] else 0
    except Exception as e:  # noqa: BLE001 - any error ends in order
        res["error"] = repr(e); rc = 1
        try:
            p.tx("COM:STOP"); p.pump(0.2); p.tx("R14:FIELD=0"); p.pump(0.3)
            res["end_after_error"] = {"status": p.ask("COM:STATUS", "COM:state"), "r14": p.ask("R14:STATUS", "R14:iox=")}
        except Exception as e2:  # noqa: BLE001
            res["end_error"] = repr(e2)
    finally:
        link.close()
        (out / "events.json").write_text(json.dumps(p.events), encoding="utf-8")
        (out / "result.json").write_text(json.dumps(res, indent=1, default=str), encoding="utf-8")
    tm = res.get("timing", {})
    print("timing: ARM accept %s ms, first arming row %s ms, ARMED %s ms (board %s ms); KEEP %s/%s answered, slowest %s ms, "
          "median %s ms; host reply gap max %s ms; board time_us gap max %s ms, sample_us gap max %s ms; host_lost %s" % (
              tm.get("arm_accept_ms"), tm.get("first_arming_ms"), tm.get("armed_ms_host"), tm.get("armed_ms_board"), tm.get("keeps_answered"),
              tm.get("keeps_sent"), tm.get("keep_ms_max"), tm.get("keep_ms_median"), tm.get("host_reply_gap_max_ms"),
              tm.get("board_time_us_gap_max_ms"), tm.get("board_sample_us_gap_max_ms"), tm.get("host_lost")), flush=True)
    if rc == 1 and not a.spare:
        (out.parent / "STOPPED.txt").write_text("%s arming probe FAILED: %s\nNo retry, no new reference: read %s, report.\n" % (
            time.strftime("%Y-%m-%d %H:%M:%S"), res.get("failed") or res.get("error"), out), encoding="utf-8")
    if a.spare and rc == 1 and not res.get("error"): rc = 0      # the spare refuses without the field: the record is the result
    print(("PASS" if rc == 0 and not a.spare else "RECORDED" if rc == 0 else "FAIL" if rc == 1 else "REFUSED") +
          " %s" % ("; ".join(res.get("failed") or []) if rc != 2 else res.get("refused")), flush=True)
    return rc


if __name__ == "__main__":
    sys.exit(main())
