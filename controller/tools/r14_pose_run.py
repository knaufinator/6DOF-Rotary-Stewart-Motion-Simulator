#!/usr/bin/env python3
"""IK test mode on the R14 commissioning interface (COM:TUNE / COM:POSE / COM:CAP / COM:IK?),
supervised by the bench camera.

The host streams platform poses (heave only); the firmware runs them through its input
filter and the real inverse kinematics and steps only the referenced axis mask. Default is
axis 0 only. The wanted arm angle is turned into a heave with the firmware's own IK table, so
the commanded arm angle is exact. No normal motion, no homing, no automatic retry: any fault,
rejected pose, camera loss or camera/command disagreement sends COM:STOP and ends the run where
the arm is; r14_track_run.py --recover brings a stopped axis back.

COM_CONFIG rev 10 (graceful engagement) adds to that, and rev 9 runs exactly as before: the firmware ramps
in, so the home pose is streamed until it follows with full gain before the profile starts; a clean end is
COM:PARK; a stream gap, a pose jump or a host stall is eased out and rejoined by the firmware and marks the
run not clean; a stop that keeps the reference (state 9, HELD) is recorded with its six booked counts and
the field rail is left on, because field off would drop the reference. --rearm-park and --rearm-resume
re-arm from such a stop and need the owner present. A gap, jump or rejoin that the firmware reports while the
home pose is still streamed (the pre-roll) extends that wait, twice at most, and marks the run not clean.
--inject-stop sends one stop command (COM:STOP, ESTOP:FULL or R14:FIELD=0) at a time in the profile and records
what the firmware made of it; such a run ends INJECTED_STOP_HELD or INJECTED_STOP_FAULT, exit code 3 or 4, or
INJECTED_STOP_NOT_TAKEN (exit code 5) when the firmware did not stop on the command and parked by itself.

COM_CONFIG rev 11 (cue stage) runs every rev 10 flow unchanged. --cue PRESET with --m6p FILE plays the file's
telemetry through the board's own motion cueing: the slice is checked on the PC first (r14_cue: the board's
C++ as r14-cue-replay, gain search, limits), then MCA:preset:<name>, COM:CUE, COM:CUE? and COM:CUEDRY must
agree with that replay before the reference is taken; the frames then go out as COM:RAW (frame 0 while the
firmware ramps in, one frame per 1000 / hz ms, the last frame held), and COM:PARK eases the arms home.
A clean cued run: primes=1 and dups, held, clip, soft, bound, bad zero in COM:CUE? afterwards.

Pulse-rate limits are read from the board: the ceiling from COM_CONFIG pose_rate_max, the working maximum
from COM:RATEMAX? (rev 11 build 3 on). This tool holds no figure of its own.

Every run records precision and time: host stream jitter, the firmware capture (pose in, IK
target, issued target, engine count at the stage rate), the camera angle, and for steps the
delay, rise, settle and overshoot.
"""
import argparse
import csv
import ctypes
import hashlib
import json
import math
import re
import secrets
import time
from pathlib import Path

import numpy as np
from serial.tools.list_ports import comports

import r14_armcam
import r14_cue
import r14_m6p
import r14_pads
from r14_commission_run import fields
from r14_track_run import USB_SERIAL, Camera, Link, fit_sine, sine_profile

# The run's pulses per arm degree: main() sets it from r14_gear.pulses_per_deg(--gear) and hands the same figure to
# the camera guard (Camera(..., ppd)). None until then, so nothing can convert with a figure of its own
# (build 31, FIX_GUARD: the guard of W1 divided by r14_track_run's 694.4445 while this run was at gear 1).
PULSES_PER_DEG = None
import r14_gear   # build 31: pulses per degree at the drive gear (--gear), checked against the board

AMP_MAX_DEG = 10.0            # prescribed travel of arm 0 about the reference
UNATTENDED_MASK = 0b100001    # axes 0 and 5 are in the camera view and may run unattended
PAD_TOLERANCE = 64            # firmware kTrackPadTolerance: pad counter against engine count
WINDOW_MAX = 7000             # firmware clamp of the driven axis, pulses (10.08 deg)
TICK_S = 0.0005               # firmware pose-stage tick
CAP_SIZE = 2048
ENGAGE_REVS = ("10", "11")    # rev 11 = rev 10 plus the cue stage (COM:RAW, COM:CUE); every rev 10 command is unchanged
RATEMAX_REV = 11              # COM_CONFIG rev that may answer COM:RATEMAX? (build 3 on): the working pulse-rate maximum
RATE_FLOOR = 2000             # firmware r14::RateLimit: lowest working maximum, pulses/s
ENGAGE_REV = "10"             # COM_CONFIG rev with firmware ramps, PARKING (8), HELD (9), COM:PARK / COM:REARM / COM:AXES?
ENG_RUN = "2"                 # pose-stage engagement state RUN: following the stream with full gain (g = 1000)
PARKED_KEPT = ("PARKED_REFERENCE_KEPT", "HOST_LOST_PARKED_REFERENCE_KEPT")   # park reasons that keep the reference
PREROLL_MARGIN_S = 1.0        # pre-roll: time allowed on top of the firmware ramp
PREROLL_EXTENSIONS = 2        # pre-roll: firmware gap / jump / rejoin events that may each move the deadline
# --inject-stop KIND: the one console command sent. COM:STOP takes no argument (the firmware compares the whole
# line); ESTOP:FULL is the firmware's virtual full E-stop; R14:FIELD=0 switches the field rail off.
INJECT_COMMANDS = {"stop": "COM:STOP", "estop": "ESTOP:FULL", "field": "R14:FIELD=0"}
INJECT_EXIT = {"INJECTED_STOP_HELD": 3, "INJECTED_STOP_FAULT": 4, "INJECTED_STOP_NOT_TAKEN": 5}     # process exit codes
INJECT_SETTLE_S = (1.5, 1.0, 6.0)   # watch the status at least, until unchanged for, and at most this long
INJECT_END_STATES = ("9", "6", "0")  # held, fault, disarmed: the states in which the firmware moves nothing


def step_profile(amp, dwell, bipolar, lead=0.5, swing=False):
    """0 -> +amp -> 0 (-> -amp -> 0), or with swing 0 -> +amp -> -amp -> +amp -> 0; each level held for `dwell`."""
    levels = [amp, -amp, amp, 0.0] if swing else [amp, 0.0] + ([-amp, 0.0] if bipolar else [])
    edges, previous = [], 0.0
    for i, level in enumerate(levels):
        edges.append((lead + i * dwell, previous, level))
        previous = level
    total = lead + len(levels) * dwell

    def p(t):
        value = 0.0
        for te, _, b in edges:
            if t >= te:
                value = b
        return value if t < total else 0.0
    return p, total, edges


class PoseLink(Link):
    """Link that streams heave poses instead of count targets."""
    stream_s = 0.010
    interval_ms = 20
    heave = None                 # seconds -> heave in um
    pose = None                  # seconds -> six pose values (um, urad): a baked run instead of a heave
    seen = 0
    engage = False               # COM_CONFIG rev 10: states 8 (parking) and 9 (held) are not faults
    preroll = False              # stream the home pose; the profile clock has not started
    prerolled = 0                # home poses sent before the profile
    parking = False              # this host sent COM:PARK
    park_t = None
    parks = 0                    # parks the firmware started by itself (host lost): entries into state 8
    fw_state = None
    held = None                  # status row of a held stop (state 9) seen while streaming
    stall = None                 # (ms, at_s): sleep this thread once at that profile time (bench hook)
    stalling = False
    stalled = None
    cue_stream = None            # r14_cue.RawStream: telemetry frames go out as COM:RAW and the board cues them (rev 11)
    inject = None                # (kind, at_s): send that stop command once at that profile time (bench hook)
    injected = None              # the injected stop as sent: kind, command, profile time, host time

    def __init__(self, port, out):
        self.held_lines = []     # COM:HELD lines: the six booked counts and their uncertainty at a stop
        super().__init__(port, out)

    def _read(self):
        super()._read()
        for _, line in self.lines[self.seen:]:
            if line.startswith("COM:REJECT kind=8"):
                self.rejects += 1
                self.abort("POSE_REJECTED_BY_FIRMWARE")
            elif line.startswith("COM:REJECT kind=11"):
                self.rejects += 1
                self.abort("RAW_REJECTED_BY_FIRMWARE")
            elif line.startswith("COM:state=") and self.mode == "pose" and " state=6 " in line.replace("COM:", " "):
                self.abort("FIRMWARE_FAULT " + fields(line).get("reason", "?"))
            elif line.startswith("COM:state=") and self.engage:
                row = fields(line)
                state = row.get("state")
                if self.mode == "pose":
                    if state == "9":
                        # Held stop: counts and reference kept. Ends the run; the field rail stays on.
                        self.held = row
                        self.abort("FIRMWARE_HELD " + row.get("reason", "?"))
                    elif state == "8" and self.fw_state != "8" and not self.parking:
                        self.parks += 1          # host lost: the firmware eases home by itself; a pose rejoins
                    elif state == "0" and not self.parking:
                        self.abort("FIRMWARE_DISARMED " + row.get("reason", "?"))
                self.fw_state = state
            elif line.startswith("COM:HELD"):
                self.held_lines.append(line)
                if self.engage and self.mode == "pose" and fields(line).get("phase") == "9":
                    # Printed at the stop itself, before the next pose is refused.
                    self.abort("FIRMWARE_HELD " + fields(line).get("reason", "?"))
            elif line.startswith("COM:ACCEPT kind=10 "):
                self.arm_id = int(fields(line)["arm_id"])      # a re-arm issues a new arm_id; the heartbeat needs it
            elif line.startswith("COM:REJECT kind=9 "):
                self.rejects += 1
                self.abort("PARK_REJECTED_BY_FIRMWARE")
            elif line.startswith("COM:REJECT kind=10 "):
                self.rejects += 1
                self.abort("REARM_REJECTED_BY_FIRMWARE")
            elif line.startswith("COM:ERR") and self.mode == "pose":
                self.abort("FIRMWARE_ERROR " + line)
        self.seen = len(self.lines)

    def run(self):
        try:
            while not self.stop_evt.is_set():
                now = time.perf_counter()
                self._read()
                if self.abort_reason and not self.stop_sent:
                    self._send("COM:STOP")
                    self.stop_sent = True
                    self.mode = "idle"
                with self.lock:
                    commands, self.outbox = self.outbox, []
                for command in commands:
                    self._send(command)
                if self.mode == "pose":
                    if self.camera and self.camera.rt and now - self.camera.last_t > 0.3:
                        self.abort("CAMERA_STALE")
                    elif self.stall and not self.preroll and now - self.t0 >= self.stall[1]:
                        # Bench hook: one stall of this whole thread, so no poses and no status polls.
                        ms, self.stall = self.stall[0], None
                        self.stalling = True
                        time.sleep(ms / 1000.0)
                        self.stalling = False
                        self.stalled = {"at_s": now - self.t0, "ms": ms, "slept_ms": 1000 * (time.perf_counter() - now)}
                    elif self.inject and not self.preroll and now - self.t0 >= self.inject[1]:
                        # Bench hook: this one stop command, once. It is the stop of this run: no COM:STOP of the
                        # link follows whatever the firmware answers, and no pose and no heartbeat either.
                        kind, self.inject = self.inject[0], None
                        self.stop_sent = True
                        self.mode = "idle"
                        self._send(INJECT_COMMANDS[kind])
                        sent = time.perf_counter()     # after the write: rows read earlier in this pass are of before
                        self.injected = {"kind": kind, "command": INJECT_COMMANDS[kind], "at_s": sent - self.t0, "host_t": sent}
                    elif now >= self.next_track:
                        t = now - self.t0
                        if self.cue_stream is not None:
                            # Cued playback: frame 0 of the file while the firmware ramps in, then the frame that
                            # is due now, then the last one. The index is the sample clock of the stream.
                            if not self.preroll and self.cue_stream.t_slice is None:
                                self.cue_stream.begin(self.t0)
                            line = self.cue_stream.line(now, self.token, self.arm_id, self.interval_ms)
                            if line:
                                self._send(line)
                                if self.preroll or t < 0:
                                    self.prerolled += 1
                                else:
                                    self.targets.append((now, t, 0))
                        elif self.preroll or (self.engage and t < 0):
                            # rev 10: the home pose until the firmware follows with full gain and the profile starts.
                            self._send(f"COM:POSE {self.token} {self.arm_id} {self.interval_ms} 0 0 0 0 0 0")
                            self.prerolled += 1
                        else:
                            q = self.pose(t) if self.pose else (0, 0, int(round(self.heave(t))), 0, 0, 0)
                            z = q[2]
                            self._send(f"COM:POSE {self.token} {self.arm_id} {self.interval_ms} " + " ".join(str(v) for v in q))
                            self.targets.append((now, t, z))
                        self.next_track = max(self.next_track + self.stream_s, now - self.stream_s)
                elif self.mode == "keep" and self.arm_id and now - self.last_keep >= 0.05:
                    self._send(f"COM:KEEP {self.token} {self.arm_id}")
                    self.last_keep = now
                if now >= self.next_status:
                    self._send("COM:STATUS")
                    self.next_status = max(self.next_status + 0.02, now - 0.02)
                time.sleep(0.0005)
        except Exception as e:  # noqa: BLE001
            self.error = str(e)
            self.abort_reason = self.abort_reason or "LINK_ERROR " + str(e)
            try:
                if not self.injected:              # an injected stop stays the only stop command of its run
                    self._send("COM:STOP")
            except Exception:  # noqa: BLE001
                pass


def keyed(line):
    """key=value fields of a reply in which a value may be a comma list of counts (COM:HELD pos= and unc=)."""
    return dict(re.findall(r"(\w+)=(-?\d+(?:,-?\d+)+|[^,\s]+)", line))


def six(row, key):
    """Six counts from key=a,b,c,d,e,f or from key0= .. key5=; None if the reply does not carry them."""
    text = row.get(key, "")
    if text.count(",") == 5:
        return [int(v) for v in text.split(",")]
    if all(f"{key}{i}" in row for i in range(6)):
        return [int(row[f"{key}{i}"]) for i in range(6)]
    return None


def read_axes(link):
    """COM:AXES? (rev 10, any phase): booked positions, targets, latched stop counts and their uncertainty."""
    line = link.ask("COM:AXES?", ("AXES:", "COM:AXES"))
    row = keyed(line)
    out = {"line": line, "phase": row.get("phase", row.get("state"))}
    out.update({key: six(row, key) for key in ("pos", "tgt", "stop", "unc")})
    out.update({key: row.get(key) for key in ("ref", "away", "exact")})
    return out


def rearm(link, state):
    """COM:REARM from a held stop (state 9): the arm sequence at the held counts; returns the armed status row."""
    link.token = int(state["token"])
    link.mode = "keep"                    # the heartbeat starts with the arm_id of the COM:ACCEPT kind=10 line
    link.post(f"COM:REARM {link.token}")
    armed = link.wait(lambda r: r.get("state") in ("4", "6"), timeout=2.5, what="re-armed at the held counts")
    if armed["state"] != "4":
        raise RuntimeError("re-arm faulted: " + armed.get("reason", "?"))
    link.arm_id = int(armed["arm_id"])
    return armed


def park(link, timeout):
    """COM:PARK: the firmware eases every driven arm home and disarms; returns the status row that ended it."""
    link.parking = True
    link.park_t = time.perf_counter()
    link.post(f"COM:PARK {link.token} {link.arm_id}")
    link.wait(lambda r: r.get("state") in ("8", "0", "6", "9"), timeout=1.0, what="parking")
    link.mode = "keep"                    # the stage eases home by itself; a pose after the disarm would be refused
    done = link.wait(lambda r: r.get("state") in ("0", "6", "9"), timeout=timeout, what="parked at the reference")
    link.mode = "idle"
    if done["state"] != "0":
        raise RuntimeError(f"park ended in state {done['state']}: {done.get('reason', '?')}")
    return done


def rearm_park(link, result, state):
    """--rearm-park: from a held stop, re-arm at the held counts and let the firmware ease all driven arms home."""
    tune = fields(link.ask("COM:TUNE?", "TUNE:"))      # the park runs on the tune already in the firmware
    result["tune_readback"] = tune
    stop = result["held"]["stop"] or result["held"]["pos"]
    if stop is None:
        raise RuntimeError("COM:AXES? does not give the held counts: " + result["held"]["line"])
    if max(abs(v) for v in stop) > int(tune["window"]):
        raise RuntimeError(f"held counts {stop} lie outside the travel window {tune['window']} of the firmware tune")
    board = fields(link.ask("R14:STATUS", "R14:iox="))
    if board.get("field_good_local") != "1" or board.get("field_fault") != "0":
        raise RuntimeError("field rail not good at a held stop: " + str(board))
    print(f"WARNING: re-arming at the held counts {stop}; the firmware then moves every driven arm home. "
          "The owner must be present.", flush=True)
    result["rearmed"] = dict(rearm(link, state))
    time.sleep(0.5)                       # servos enabled and holding at the held counts
    armed = read_axes(link)
    result["rearmed_axes"] = armed
    if armed["pos"] != stop:
        raise RuntimeError(f"counts changed on re-arm: {armed['pos']} against {stop}")
    done = park(link, (int(tune.get("out_ms", 3000)) + int(tune.get("in_ms", 3000)) / 2) / 1000.0 + 3.0)
    result["parked"] = dict(done)
    time.sleep(0.2)
    result["parked_axes"] = read_axes(link)
    if result["parked_axes"]["pos"] is None or any(result["parked_axes"]["pos"]):
        raise RuntimeError("parked, but the booked counts are not zero: " + result["parked_axes"]["line"])
    kept = done.get("reason") in PARKED_KEPT and done.get("ref") == "1"
    # Without exact counts the firmware drops the reference at home (RETURNED_UNVERIFIED_HOME): the owner declares home.
    result["status"] = "PASS_PARKED_REFERENCE_KEPT" if kept else "PARKED_UNVERIFIED_HOME"


def preroll_wait(link, in_ms, out_ms, record):
    """Pre-roll: wait until the firmware follows the streamed home pose with full gain (state 7, eng 2, g 1000).

    The wait is in_ms + 1 s. A stream gap, a pose jump or a rejoin in that time (the gaps, jumps or rejoins counter
    of a tracking status row rose, or the stage left its ramp-in for a ramp-out or a brake) makes the firmware
    start its ramp-in again. Each such event moves the deadline to a full ramp-out, brake and ramp-in after the
    row that showed it (out_ms, a brake of out_ms / 2 at most, in_ms, and 1 s), PREROLL_EXTENSIONS times at most;
    after that the wait ends as it did before. A state other than armed (4) or tracking (7) is no such event: the
    first deadline stands again and nothing extends it. `record` is filled while waiting, so a wait that fails
    still tells what was seen."""
    what = "firmware ramp-in (eng=2, g=1000)"
    begin = time.perf_counter()
    first = until = begin + in_ms / 1000.0 + PREROLL_MARGIN_S
    record.update(s=None, gaps=0, jumps=0, rejoins=0, events=0, extensions=0, timeout_s=until - begin, status=None)
    seen, before, event_t, eased, left = len(link.statuses), None, None, False, False
    while True:
        rows = link.statuses[seen:]
        seen += len(rows)
        for row in rows:
            state = row.get("state")
            if state not in ("4", "7"):
                # Parking, held, fault, disarmed: not a rejoin of the stage. No extension from here on.
                left, until = True, first
                record["timeout_s"] = until - begin
            if state != "7":
                continue                              # before the first pose the engagement fields are of the run before
            rise = False
            for key in ("gaps", "jumps", "rejoins"):
                if before is not None and key in row and key in before and int(row[key]) > int(before[key]):
                    record[key] += int(row[key]) - int(before[key])
                    rise = True
            easing = row.get("eng") in ("3", "4")     # ramp-out or brake
            if event_t is None and (rise or easing):
                # One event from the first sign to the ramp-in after it; the counters of its rejoin are part of it.
                event_t, eased = row["host_t"], easing
                record["events"] += 1
                if not left and record["extensions"] < PREROLL_EXTENSIONS:
                    record["extensions"] += 1
                    until = max(until, row["host_t"] + (1.5 * out_ms + in_ms) / 1000.0 + PREROLL_MARGIN_S)
                    record["timeout_s"] = until - begin
            elif event_t is not None:
                if easing:
                    eased = True
                elif eased or row["host_t"] - event_t > 0.25:
                    event_t = None                    # ramping in again: what comes now is another event
            before = row
            if row.get("eng") == ENG_RUN and row.get("g") == "1000":
                record.update(s=row["host_t"] - begin, status=dict(row))
                return row
        if link.abort_reason:
            record["s"] = time.perf_counter() - begin
            raise RuntimeError("stopped: " + link.abort_reason)
        if time.perf_counter() >= until:
            record["s"] = time.perf_counter() - begin
            raise RuntimeError(f"timeout waiting for {what}: {link.status}")
        time.sleep(0.01)


def injected_outcome(link, settle=INJECT_SETTLE_S, park_s=0.0):
    """--inject-stop: what the firmware made of the one injected command.

    Sends nothing but COM:AXES? (read-only in any phase) on top of the status poll of the link: no stop, no field
    command, no re-arm. Watches the status until the firmware is in a state in which nothing moves (held 9,
    fault 6, disarmed 0) and state and reason have stood for settle[1] s, at least settle[0] s; after a field-off,
    which first holds and then faults when the rail has gone, they have to stand for 3 s. Tracking (7) and
    parking (8) never end the watch: a command that was not taken leaves a stream that has ended, so the firmware
    parks by itself, and `park_s` is the time that park may take. The watch lasts settle[2] s or park_s at most,
    whichever is longer.

    `verdict` is the status of the run: INJECTED_STOP_HELD (state 9) or INJECTED_STOP_FAULT (state 6) when the
    stop went straight there, INJECTED_STOP_NOT_TAKEN when the firmware parked (state 8 after the command), ended
    disarmed, or was in no end state when the watch ran out. Never raises."""
    shot = link.injected
    least, quiet, most = settle
    if shot["kind"] == "field":
        quiet = min(max(quiet, 3.0), most)
    most = max(most, park_s)
    keys = ("state", "reason", "ref", "eng", "g", "away", "exact", "pos", "raw_estop")

    def trail():
        steps, last = [], None
        for row in list(link.statuses):
            if row["host_t"] <= shot["host_t"] or (row.get("state"), row.get("reason")) == last:
                continue
            last = (row.get("state"), row.get("reason"))
            steps.append(dict({key: row.get(key) for key in keys}, t_ms=round(1000 * (row["host_t"] - shot["host_t"]), 1)))
        return steps

    while True:
        waited = time.perf_counter() - shot["host_t"]
        steps = trail()
        ended = bool(steps) and steps[-1]["state"] in INJECT_END_STATES
        if waited >= most or (ended and waited >= least and waited - steps[-1]["t_ms"] / 1000.0 >= quiet):
            break
        time.sleep(0.02)
    last = next((row for row in reversed(list(link.statuses)) if row["host_t"] > shot["host_t"]), None)
    out = dict(shot, waited_s=waited, state=None, trail=steps)
    if last is None:
        out["error"] = "no status row after the injected command"
    else:
        out.update({key: last.get(key) for key in keys}, status=dict(last))
    # Taken: the stop went from tracking straight to held or fault. A park in between was the firmware's own.
    out["settled"] = out["state"] in INJECT_END_STATES
    out["taken"] = out["state"] in ("9", "6") and not any(step["state"] == "8" for step in steps)
    out["verdict"] = ("INJECTED_STOP_NOT_TAKEN" if not out["taken"] else
                      "INJECTED_STOP_HELD" if out["state"] == "9" else "INJECTED_STOP_FAULT")
    # What the console said since: COM:HELD with the six stop counts, the answer to the command, rejected poses.
    out["replies"] = [line for t, line in list(link.lines) if t >= shot["host_t"] and not line.startswith("COM:state=")][:24]
    out["held_line"] = next((line for line in reversed(out["replies"]) if line.startswith("COM:HELD")), None)
    try:
        out["axes"] = read_axes(link)
    except Exception as e:  # noqa: BLE001
        out["axes"] = {"error": str(e)}
    out["link_abort"] = link.abort_reason
    return out


def reference_refusal(state, declare_home):
    """Why this run may not send COM:REF from the status row it starts on; None when it may.

    COM:REF tells the firmware the arms stand on the reference and clears every count uncertainty. After a stop
    that left the counts in doubt (exact=0), and after the park home from such a stop (RETURNED_UNVERIFIED_HOME),
    the booked zero is not where the arms are: only the owner, having set them by hand, can say so."""
    doubt = state.get("reason") == "RETURNED_UNVERIFIED_HOME" or state.get("exact", "1") != "1"
    if not doubt or declare_home:
        return None
    return ("the last stop left the counts in doubt (reason " + str(state.get("reason")) + ", exact="
            + str(state.get("exact")) + "): the booked zero is not a verified home. Set the arms on the reference by "
            "hand, then run again with --declare-home")


def attenuated_spans(statuses, t0, t_end=math.inf):
    """Run-time spans in which the firmware did not follow with full gain (eng != 2 or g < 1000), from the status
    rows up to t_end; a span runs from the last full-gain row before it to the first one after it."""
    spans, begin, good = [], None, None
    for r in statuses:
        if "g" not in r or "eng" not in r or not t0 <= r["host_t"] <= t_end:
            continue
        t = r["host_t"] - t0
        full = r["eng"] == ENG_RUN and int(r["g"]) >= 1000
        if not full and begin is None:
            begin = t if good is None else good
        elif full and begin is not None:
            spans.append((begin, t))
            begin = None
        if full:
            good = t
    if begin is not None:
        spans.append((begin, math.inf))
    return spans


def outside(t, spans):
    """True for the times that lie in none of the spans."""
    keep = np.ones(len(t), dtype=bool)
    for begin, end in spans:
        keep &= ~((t >= begin) & (t <= end))
    return keep


def engagement(link, counters, since):
    """Stream gaps, pose jumps and rejoins the firmware counted in this run, and the parks it started by itself.

    The largest value of the status rows from `since` on and of the COM:POSE? counters; None when the firmware
    reported none, which is not a clean run either.
    """
    out = {}
    for key in ("gaps", "jumps", "rejoins"):
        seen = [int(r[key]) for r in link.statuses if key in r and r["host_t"] >= since]
        if key in counters:
            seen.append(int(counters[key]))
        out[key] = max(seen) if seen else None
    out["host_lost_parks"] = link.parks
    out["clean"] = all(out[key] == 0 for key in ("gaps", "jumps", "rejoins")) and not link.parks
    return out


def ik_table(link):
    """Heave (um) against axis-0 counts from the firmware IK; also the on-chip compute time."""
    z_um, counts, cost = [], [], []
    for z in np.arange(-50000, 50001, 2500):
        row = fields(link.ask(f"COM:IK? 0 0 {int(z)} 0 0 0", "IK:"))
        if row["lim"] != "0":
            raise RuntimeError("IK reports a servo limit inside the table")
        z_um.append(float(z))
        counts.append(float(row["c0"]))
        cost.append(int(row["us"]))
    z_um, counts = np.array(z_um), np.array(counts)
    if not (np.diff(counts) > 0).all() or counts[len(counts) // 2] != 0:
        raise RuntimeError("IK table is not monotonic about zero")
    return z_um, counts, cost


def simulate(profile, total, z_um, counts, a, window, latency=0.004, ease_s=0.0):
    """Host model of the firmware pose stage and of the drive lag: expected axis-0 counts and arm counts.

    ease_s is the rev 10 ramp-in when the profile starts without a pre-roll: the pose is scaled by the
    engagement gain (constant acceleration up, then down) from the first packet on.
    """
    dt = TICK_S * a.div
    n = int((total + 1.5) / dt)
    t = np.arange(n) * dt
    out, arm = np.zeros(n), np.zeros(n)
    stream, interval = a.stream_ms / 1000.0, a.interval_ms / 1000.0
    b0 = b1 = b2 = a1 = a2 = 0.0
    if a.lp_hz > 0:
        w = 2 * math.pi * a.lp_hz * dt
        alpha = math.sin(w) / (2 * a.lp_q)
        a0 = 1 + alpha
        b0, b1, b2 = (1 - math.cos(w)) / 2 / a0, (1 - math.cos(w)) / a0, (1 - math.cos(w)) / 2 / a0
        a1, a2 = -2 * math.cos(w) / a0, (1 - alpha) / a0
    x1 = x2 = y1 = y2 = 0.0
    slewed = last = rate = shaft = eased = 0.0
    lead, lead_a = a.lead_ms / 1000.0, dt / (a.lead_tau_ms / 1000.0 + dt)
    drive_a = dt / (a.drive_tau_ms / 1000.0 + dt)
    slew = a.slew_mm_s * 1000.0 * dt
    cap = a.rate * dt
    k_prev, z_from, z_to, u = -1, 0.0, 0.0, 0.0
    for i in range(n):
        k = int(math.floor((t[i] - latency) / stream))
        if k != k_prev and k >= 0:
            k_prev, z_from = k, u
            z_to = float(np.interp(profile(k * stream), counts, z_um))
        since = t[i] - latency - k_prev * stream
        u = z_to if not a.interp or since >= interval else z_from + (z_to - z_from) * since / interval
        f = u
        if a.lp_hz > 0:
            f = b0 * u + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
            x2, x1, y2, y1 = x1, u, y1, f
        d = f - slewed
        if slew > 0:
            d = max(-slew, min(slew, d))
        slewed += d
        if ease_s > 0:
            x = max(0.0, min(1.0, (t[i] - latency) / ease_s))
            e = slewed * (2 * x * x if x < 0.5 else 1 - 2 * (1 - x) ** 2)
            rate += lead_a * ((e - eased) / dt - rate)
            eased = e
            want = max(-window, min(window, float(np.interp(e + lead * rate, z_um, counts))))
        else:
            rate += lead_a * (d / dt - rate)
            want = max(-window, min(window, float(np.interp(slewed + lead * rate, z_um, counts))))
        last += max(-cap, min(cap, want - last))
        shaft += drive_a * (last - shaft)
        out[i], arm[i] = last, shaft
    return t, out, arm


def read_capture(link):
    """Download the firmware capture: time on the MCU clock, pose input, want, issued, engine count."""
    head = fields(link.ask("COM:CAP? 0", "CAP:i=0 "))
    n, rows = int(head["n"]), []
    for first in range(0, n, 8):
        row = fields(link.ask(f"COM:CAP? {first}", f"CAP:i={first} "))
        text = row.get("x", "")
        if row.get("w") == "32":
            # Build 31: want, last and pos are 32 bits (8 hex digits each), 36 digits a sample.
            for j in range(0, len(text) - 35, 36):
                h = text[j:j + 36]
                vals = [int(h[k:k + 8], 16) for k in (0, 8, 16, 24)]
                signed = [v - (1 << 32) if v >= (1 << 31) else v for v in vals]
                rows.append((*signed, int(h[32:36], 16)))
            continue
        for j in range(0, len(text) - 23, 24):
            h = text[j:j + 24]
            raw = int(h[0:8], 16)
            vals = [int(h[k:k + 4], 16) for k in (8, 12, 16, 20)]
            signed = [v - 65536 if v >= 32768 else v for v in vals[:3]]
            rows.append((raw - (1 << 32) if raw >= (1 << 31) else raw, *signed, vals[3]))
    rows = rows[:n]
    if not rows:
        return None
    arr = np.array(rows, dtype=np.int64)
    return {"t_us": int(head["t0"]) + np.cumsum(arr[:, 4]), "raw": arr[:, 0], "want": arr[:, 1], "last": arr[:, 2],
            "pos": arr[:, 3], "gap_us": arr[:, 4], "decim": int(head["d"])}


def edge_metrics(t, y, te, a, b, dwell):
    """Delay, rise, settle, overshoot and final error of one step edge; y and levels in degrees."""
    sel = (t >= te - 0.05) & (t <= te + dwell - 0.02)
    if sel.sum() < 8 or a == b:
        return None
    tt, yy = t[sel] - te, (y[sel] - a) / (b - a)             # normalised: 0 -> 1
    size = abs(b - a)

    def crossing(level):
        above = np.flatnonzero((yy >= level) & (tt >= 0))
        if not len(above):
            return None
        i = above[0]
        if i == 0 or yy[i] == yy[i - 1]:
            return float(tt[i])
        return float(tt[i - 1] + (level - yy[i - 1]) * (tt[i] - tt[i - 1]) / (yy[i] - yy[i - 1]))
    t10, t50, t90 = crossing(0.1), crossing(0.5), crossing(0.9)
    band = max(0.05, 0.02 * size) / size
    outside = np.flatnonzero((np.abs(yy - 1) > band) & (tt >= 0))
    tail = yy[tt >= 0.8 * dwell]
    speed = np.abs(np.gradient(y[sel], t[sel])) if sel.sum() > 3 else np.array([0.0])
    return {"edge_s": te, "from_deg": a, "to_deg": b, "delay_ms": None if t10 is None else 1000 * t10,
            "t50_ms": None if t50 is None else 1000 * t50,
            "rise_ms": None if t10 is None or t90 is None else 1000 * (t90 - t10),
            "settle_ms": 1000 * float(tt[outside[-1]]) if len(outside) else 0.0,
            "settle_band_deg": band * size, "overshoot_pct": 100 * max(0.0, float(yy[tt >= 0].max()) - 1),
            "final_error_deg": None if not len(tail) else float(np.median(tail) - 1) * (b - a),
            "peak_speed_deg_s": float(speed.max())}


def analyse(out, link, cam, a, profile, expected, t0, baseline, amp_pulses, shape, cap, z_um, counts, spans=()):
    """Write the CSV evidence and return the precision and time metrics.

    spans are the run-time spans in which the rev 10 firmware attenuated the stream (ramp in, ramp out,
    rejoin): their samples are left out of the tracking figures.
    """
    m = {}
    status = [r for r in link.statuses if "sample_us" in r]
    engage = ("eng", "g", "gaps", "jumps", "rejoins") if any("eng" in r for r in status) else ()   # rev 10 columns
    with open(out / "status.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["host_t_s", "fw_sample_us", "state", "pos", "target", "pad", "goal", "span", "perr", "reason", *engage])
        for r in status:
            w.writerow([f"{r['host_t'] - t0:.4f}", r["sample_us"], r["state"], r["pos"], r["target"], r["pad"],
                        r.get("goal"), r.get("span"), r.get("perr"), r.get("reason"), *(r.get(k) for k in engage)])
    with open(out / "poses.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["host_t_s", "profile_t_s", "heave_um", "ideal_pulses"])
        for now, t, z in link.targets:
            w.writerow([f"{now - t0:.5f}", f"{t:.5f}", z, f"{profile(t):.1f}"])
    cam_t = np.array([s[0] - t0 for s in cam.samples])
    cam_a = np.array([a.cam_sign * (s[1] - baseline) for s in cam.samples])
    with open(out / "camera-angle.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["host_t_s", "camera_deg_relative", "ideal_deg", "model_deg", "columns", "rms_px"])
        for (t, _, n, rms), rel in zip(cam.samples, cam_a):
            w.writerow([f"{t - t0:.4f}", f"{rel:.4f}", f"{profile(t - t0) / PULSES_PER_DEG:.4f}",
                        f"{expected(t - t0) / PULSES_PER_DEG:.4f}", n, f"{rms:.2f}"])
    sends = np.array([s[0] for s in link.targets])
    if len(sends) > 5:
        gaps = np.diff(sends) * 1000
        m["host_stream_ms"] = {"mean": float(gaps.mean()), "std": float(gaps.std()), "p99": float(np.percentile(gaps, 99)),
                               "max": float(gaps.max()), "poses": int(len(sends))}
    valid = ~np.isnan(cam_a)
    cam_full = outside(cam_t, spans)               # camera samples taken while the firmware followed with full gain
    if spans:
        m["attenuated"] = {"spans_s": [[b, None if e == math.inf else e] for b, e in spans],
                           "camera_samples_excluded": int((~cam_full).sum())}
    cdt = np.diff(cam_t) * 1000
    if len(cdt) > 5:
        m["camera_sample_ms"] = {"mean": float(cdt.mean()), "p99": float(np.percentile(cdt, 99)), "max": float(cdt.max())}
    moving = valid & (cam_t >= 0)
    if moving.any():
        m.update(camera_max_deg=float(cam_a[moving].max()), camera_min_deg=float(cam_a[moving].min()),
                 camera_detection_ratio=float(valid[cam_t >= 0].mean()))
    run = [r for r in status if r["host_t"] >= t0]
    if run:
        pos = np.array([int(r["pos"]) for r in run])
        pad = np.array([int(r["pad"]) for r in run])
        m.update(fw_max_pos=int(pos.max()), fw_min_pos=int(pos.min()), fw_max_abs_pad_minus_pos=int(np.abs(pad - pos).max()),
                 fw_max_perr=max(int(r.get("perr", 0)) for r in run), status_rows=len(run))
    # MCU clock -> run clock by the smallest observed reply latency.
    offset = min(r["host_t"] - int(r["time_us"]) * 1e-6 for r in status if "time_us" in r) - t0
    fw = None
    if cap is not None:
        ft = cap["t_us"] * 1e-6 + offset
        raw_counts = np.interp(cap["raw"].astype(float), z_um, counts)
        fw = {"t": ft, "raw": raw_counts, "want": cap["want"].astype(float), "last": cap["last"].astype(float),
              "pos": cap["pos"].astype(float)}
        with open(out / "capture.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["run_t_s", "fw_t_us", "gap_us", "heave_in_um", "ideal_pulses", "in_as_pulses", "want", "issued", "engine_pos"])
            for i in range(len(ft)):
                w.writerow([f"{ft[i]:.6f}", int(cap["t_us"][i]), int(cap["gap_us"][i]), int(cap["raw"][i]),
                            f"{profile(ft[i]):.1f}", f"{raw_counts[i]:.1f}", int(cap["want"][i]), int(cap["last"][i]),
                            int(cap["pos"][i])])
        gaps = cap["gap_us"][1:].astype(float) / cap["decim"]
        if len(gaps):
            m["stage_period_us"] = {"mean": float(gaps.mean()), "std": float(gaps.std()), "max_gap_us": int(cap["gap_us"][1:].max()),
                                    "decim": cap["decim"], "samples": int(len(ft)), "span_s": float(ft[-1] - ft[0])}
        ideal = np.array([profile(x) for x in ft])
        fw_full = outside(ft, spans)
        if spans:
            m["attenuated"]["capture_samples_excluded"] = int((~fw_full).sum())
        if fw_full.any():
            m["fw_error_vs_ideal_pulses"] = {"rms": float(np.sqrt(np.mean((fw["pos"][fw_full] - ideal[fw_full]) ** 2))),
                                             "max": float(np.abs(fw["pos"][fw_full] - ideal[fw_full]).max())}
        m["fw_issued_minus_engine_max"] = float(np.abs(fw["last"] - fw["pos"]).max())
        dts = np.diff(ft)
        ok = dts > 0
        if ok.sum() > 10:
            vel = np.diff(fw["last"])[ok] / dts[ok]
            m["fw_issued_rate_pps"] = {"max": float(np.abs(vel).max()), "p99": float(np.percentile(np.abs(vel), 99))}
    if shape["kind"] == "sine":
        ramp, hold, period = shape["ramp"], shape["hold"], shape["period"]
        m.update(command_amp_deg=amp_pulses / PULSES_PER_DEG, command_hz=1 / period,
                 command_peak_rate_deg_s=amp_pulses / PULSES_PER_DEG * 2 * math.pi / period,
                 command_peak_rate_pps=amp_pulses * 2 * math.pi / period,
                 command_peak_accel_deg_s2=amp_pulses / PULSES_PER_DEG * (2 * math.pi / period) ** 2)
        window = valid & cam_full & (cam_t >= ramp) & (cam_t <= ramp + hold)
        if window.sum() > 30:
            amp, lag, off, rms = fit_sine(cam_t[window], cam_a[window], period)
            lag += period if lag < -0.1 * period else 0.0          # a lag, not a lead: unwrap past half a period
            err = cam_a[window] - np.array([profile(x) / PULSES_PER_DEG for x in cam_t[window]])
            m["camera"] = {"amp_deg": amp, "lag_ms": 1000 * lag, "offset_deg": off, "fit_rms_deg": rms,
                           "over_command": amp / (amp_pulses / PULSES_PER_DEG), "peak_rate_deg_s": amp * 2 * math.pi / period,
                           "error_vs_ideal_rms_deg": float(np.sqrt(np.mean(err ** 2))), "error_vs_ideal_max_deg": float(np.abs(err).max())}
        if fw is not None:
            window = fw_full & (fw["t"] >= ramp) & (fw["t"] <= ramp + hold)
            if window.sum() > 30:
                stages = {}
                for key in ("raw", "want", "last", "pos"):
                    amp, lag, off, rms = fit_sine(fw["t"][window], fw[key][window], period)
                    lag += period if lag < -0.1 * period else 0.0
                    stages[key] = {"amp_pulses": amp, "over_command": amp / amp_pulses, "lag_ms": 1000 * lag,
                                   "offset_pulses": off, "fit_rms_pulses": rms}
                m["fw_stages"] = stages
                m["fw_lag_ms"] = {"transport_and_hold": stages["raw"]["lag_ms"],
                                  "filter": stages["want"]["lag_ms"] - stages["raw"]["lag_ms"],
                                  "rate_cap": stages["last"]["lag_ms"] - stages["want"]["lag_ms"],
                                  "engine": stages["pos"]["lag_ms"] - stages["last"]["lag_ms"],
                                  "total": stages["pos"]["lag_ms"]}
                # Smoothness of the issued count: rate about the fitted sine rate.
                tw, lw = fw["t"][window], fw["last"][window]
                dts = np.diff(tw)
                ok = dts > 0
                if spans:
                    ok &= dts < 4 * np.median(dts)         # not across a span that was left out
                w0 = 2 * math.pi / period
                mid = (tw[1:] + tw[:-1])[ok] / 2
                fit_rate = stages["last"]["amp_pulses"] * w0 * np.cos(w0 * (mid - stages["last"]["lag_ms"] / 1000))
                ripple = np.diff(lw)[ok] / dts[ok] - fit_rate
                m["fw_rate_ripple_pps"] = {"rms": float(np.sqrt(np.mean(ripple ** 2))), "max": float(np.abs(ripple).max())}
                if "camera" in m:
                    m["camera"]["lag_after_engine_ms"] = m["camera"]["lag_ms"] - stages["pos"]["lag_ms"]
                    m["camera"]["over_engine"] = m["camera"]["amp_deg"] / (stages["pos"]["amp_pulses"] / PULSES_PER_DEG)
    elif shape["kind"] == "step":
        dwell = shape["dwell"]
        m["command_step_deg"] = amp_pulses / PULSES_PER_DEG
        edges = []
        for te, lo, hi in shape["edges"]:
            row = {"camera": edge_metrics(cam_t[valid], cam_a[valid], te, lo / PULSES_PER_DEG, hi / PULSES_PER_DEG, dwell)}
            if fw is not None:
                for key in ("want", "pos"):
                    row["fw_" + key] = edge_metrics(fw["t"], fw[key] / PULSES_PER_DEG, te, lo / PULSES_PER_DEG,
                                                    hi / PULSES_PER_DEG, dwell)
            if row["camera"] and row.get("fw_pos") and row["camera"]["t50_ms"] is not None and row["fw_pos"]["t50_ms"] is not None:
                row["camera_t50_after_engine_ms"] = row["camera"]["t50_ms"] - row["fw_pos"]["t50_ms"]
            if any(b <= te + dwell and e >= te - 0.05 for b, e in spans):
                row["attenuated"] = True               # the firmware ramped during this edge: not a tracking figure
            edges.append(row)
        m["edges"] = edges
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(12, 7.5), sharex=True)
        end = max(cam_t.max(), 1)
        tt = np.linspace(-0.5, end, 4000)
        ax[0].plot(tt, [profile(x) / PULSES_PER_DEG for x in tt], "k-", lw=1, label="ideal arm angle (host)")
        if fw is not None:
            ax[0].plot(fw["t"], fw["want"] / PULSES_PER_DEG, "-", color="orange", lw=1, label="firmware IK target")
            ax[0].plot(fw["t"], fw["pos"] / PULSES_PER_DEG, "g-", lw=1, label="firmware engine count")
            ax[1].plot(fw["t"], (fw["pos"] - np.array([profile(x) for x in fw["t"]])) / PULSES_PER_DEG, "g-", lw=1,
                       label="engine count minus ideal")
        ax[0].plot(cam_t[valid], cam_a[valid], "b.", ms=2.5, label="camera (uncalibrated)")
        ax[0].set_ylabel("arm angle, deg")
        ax[0].legend(loc="upper right", fontsize=8)
        ax[0].grid(True)
        err = cam_a[valid] - np.array([profile(x) / PULSES_PER_DEG for x in cam_t[valid]])
        ax[1].plot(cam_t[valid], err, "r.", ms=2.5, label="camera minus ideal")
        ax[1].set_ylabel("error, deg")
        ax[1].set_xlabel("seconds from start of the profile (host clock)")
        ax[1].legend(loc="upper right", fontsize=8)
        ax[1].grid(True)
        ax[0].set_title(shape["title"], fontsize=9)
        fig.tight_layout()
        fig.savefig(out / "pose.png", dpi=110)
    except Exception as e:  # noqa: BLE001 - the plot is optional evidence
        m["plot_error"] = str(e)
    return m


def analyse_arms(out, cam, a, expected_arm, t0, duration, bases):
    """Each watched arm against the commanded arm angle: which way and how far its blob moves in the image.

    The view is oblique, so the figures are pixels per commanded degree, not angles. Image rows grow
    downwards: a negative gain is an arm that rises on a positive count. The half of the blob with
    the larger gain is the tip end.
    """
    arms = {}
    with open(out / "camera-arms.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["arm", "host_t_s", "command_deg", "dy_px", "dy_left_px", "dy_right_px", "x_px", "pixels"])
        for name, axis, driven in a.arms:
            rows = np.array(cam.blobs[name], float)
            if not len(rows) or name not in bases:
                continue
            t = rows[:, 0] - t0
            command = np.array([expected_arm(x - a.cam_lag) for x in t]) / PULSES_PER_DEG if driven else np.zeros(len(t))
            dy = rows[:, 1:4] - bases[name]["y"]
            for i in range(len(t)):
                w.writerow([name, f"{t[i]:.4f}", f"{command[i]:.4f}", f"{dy[i, 0]:.2f}", f"{dy[i, 1]:.2f}", f"{dy[i, 2]:.2f}",
                            f"{rows[i, 4]:.2f}", f"{rows[i, 5]:.0f}"])
            span = (t >= 0) & (t <= duration + 0.3)
            run = span & ~np.isnan(dy[:, 0])
            if run.sum() < 30:
                continue
            row = {"axis": axis, "driven": driven, "seen": float((~np.isnan(rows[:, 1]))[span].mean()),
                   "rest_noise_px": bases[name]["noise"], "dy_min_px": float(dy[run, 0].min()), "dy_max_px": float(dy[run, 0].max()),
                   "dy_rms_px": float(np.sqrt(np.mean(dy[run, 0] ** 2)))}
            if driven:
                # The halves of a blob start at different rows: each is taken about its own mean. A patch has no halves.
                for key, col in (("gain_px_per_deg", 0), ("gain_left_px_per_deg", 1), ("gain_right_px_per_deg", 2)):
                    good = run & ~np.isnan(dy[:, col])
                    if good.sum() < 30:
                        continue
                    x, y = command[good] - command[good].mean(), dy[good, col] - dy[good, col].mean()
                    row[key] = float((x * y).sum() / (x ** 2).sum())
                x, y = command[run] - command[run].mean(), dy[run, 0] - dy[run, 0].mean()
                row["correlation"] = float(np.corrcoef(x, y)[0, 1])
                row["residual_rms_px"] = float(np.sqrt(np.mean((y - row["gain_px_per_deg"] * x) ** 2)))
                if "gain_left_px_per_deg" in row and "gain_right_px_per_deg" in row:
                    row["tip_end"] = "left" if abs(row["gain_left_px_per_deg"]) > abs(row["gain_right_px_per_deg"]) else "right"
                row["rises_on_positive_count"] = bool(row["gain_px_per_deg"] < 0)
                row["direction_clear"] = bool(abs(row["correlation"]) >= 0.8)
            arms[name] = row
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(len(arms) + 1, 1, figsize=(12, 3 + 2.6 * len(arms)), sharex=True, squeeze=False)
        tt = np.linspace(-0.5, duration + 0.8, 3000)
        ax[0][0].plot(tt, [expected_arm(x - a.cam_lag) / PULSES_PER_DEG for x in tt], "k-", lw=1)
        ax[0][0].set_ylabel("commanded arm angle, deg")
        ax[0][0].grid(True)
        for i, (name, row) in enumerate(arms.items(), 1):
            rows = np.array(cam.blobs[name], float)
            # Rows grow downwards: upward travel is plotted as positive.
            ax[i][0].plot(rows[:, 0] - t0, -(rows[:, 1] - bases[name]["y"]), ".", ms=2.5, color="tab:blue")
            ax[i][0].set_ylabel(f"{name} up, px")
            ax[i][0].grid(True)
            ax[i][0].set_title(f"{name} (axis {row['axis']}, {'driven' if row['driven'] else 'not driven'})", fontsize=9, loc="left")
        ax[-1][0].set_xlabel("seconds from start of the profile (host clock)")
        fig.tight_layout()
        fig.savefig(out / "arms.png", dpi=110)
    except Exception as e:  # noqa: BLE001 - the plot is optional evidence
        arms["plot_error"] = str(e)
    return arms


def engine_delta(first, last, samples):
    """Latch accounting between two COM:ENG? reads plus the worst ISR timing of the polled windows."""
    # rev 7 on: band_skip (gate writes put off by one tick at the latch) replaces guard_cap.
    counters = ("dneg", "dpos", "dbig", "mpos", "booked", "resync", "band_skip" if "band_skip" in last else "guard_cap")
    out = {k: (int(last[k]) - int(first[k])) & 0xFFFFFFFF for k in counters}
    out.update(period_cycles=int(last["period"]), dir_invert_mask=int(last["dir_invert"]), skip_max=int(last["skip_max"]),
               polls=len(samples))
    if samples:
        out.update(isr_max_cycles=max(int(s["max"]) for _, s in samples), gap_min_cycles=min(int(s["gap_min"]) for _, s in samples),
                   isr_mean_cycles=float(np.mean([int(s["cyc"]) / max(1, int(s["isr"])) for _, s in samples])),
                   isr_per_s=float(np.mean([int(s["isr"]) / max(1e-3, s["window_s"]) for _, s in samples])))
    return out


def rate_limits(config, ask):
    """Pulse-rate limits as the board states them; this tool holds no figure of its own.

    hard: the compile-time ceiling (COM_CONFIG pose_rate_max). working: the maximum COM:TUNE takes now
    (COM:RATEMAX?, rev 11 build 3 on; set with COM:RATEMAX <pps>, kept in NVS with COM:RATEMAX SAVE).
    A build that does not answer COM:RATEMAX? has no working maximum of its own: the ceiling is both."""
    try:
        hard = int(config.get("pose_rate_max", ""))
    except ValueError:
        hard = 0
    if hard < RATE_FLOOR:
        raise RuntimeError("COM_CONFIG states no pulse-rate ceiling: pose_rate_max=" + str(config.get("pose_rate_max")))
    limits = {"hard": hard, "working": hard, "source": "COM_CONFIG"}
    if str(config.get("rev", "")).isdigit() and int(config["rev"]) >= RATEMAX_REV:
        try:
            row = fields(ask("COM:RATEMAX?", "RATEMAX:"))
        except RuntimeError:
            return limits                             # rev 11 before build 3: no reply
        try:
            cur, top = int(row["cur"]), int(row["hard"])
        except (KeyError, ValueError):
            raise RuntimeError("COM:RATEMAX? not understood: " + str(row)) from None
        if top != hard or not RATE_FLOOR <= cur <= hard:
            raise RuntimeError(f"COM:RATEMAX? (cur {cur}, hard {top}) does not fit COM_CONFIG pose_rate_max {hard}")
        limits.update(working=cur, source="COM:RATEMAX?", board=row)
    return limits


def rate_refusal(limits, tune_rate, peak_rate=0.0):
    """None, or why this run does not fit the pulse-rate limits read from the board."""
    if peak_rate > limits["hard"]:
        return f"peak rate {peak_rate:.0f} pulses/s above the board's {limits['hard']} pulses/s ceiling"
    if tune_rate > limits["working"]:
        return (f"--rate {tune_rate} above the board's working maximum of {limits['working']} pulses/s "
                f"(COM:RATEMAX <pps> sets it, up to the ceiling of {limits['hard']})")
    return None


def cue_arguments(a):
    """--cue against the other options: None, or the refusal. Looked at before the port is opened."""
    if not a.m6p:
        return "--cue needs --m6p FILE: the telemetry that the board cues"
    if a.m6p_cue:
        return "--cue (the board cues) or --m6p-cue (host preview of the cue engine), not both"
    if a.no_preroll or a.rearm_park or a.rearm_resume or a.inject_stall or a.inject_stop:
        return "--cue: not with --no-preroll, a re-arm or an injected stall or stop"
    if a.cue_hz not in (50, 100, 125, 200):
        return "--cue-hz: 50, 100, 125 or 200 (a whole number of ms per frame)"
    if a.interval_ms != 1000 // a.cue_hz or abs(a.stream_ms - 1000.0 / a.cue_hz) > 1e-9:
        return (f"--cue at {a.cue_hz} Hz: the firmware refuses COM:RAW whose interval is not 1000 / hz; "
                f"--interval-ms and --stream-ms have to be {1000 // a.cue_hz} (or not given)")
    if a.cue_gain is not None and not 0 < a.cue_gain <= r14_cue.GAIN_MAX:
        return f"--cue-gain: above 0, up to {r14_cue.GAIN_MAX:g}"
    if not 10 <= a.cue_limit_pct <= 100 or not (a.cue_in_lp_hz == 0 or 0.5 <= a.cue_in_lp_hz <= 0.4 * a.cue_hz):
        return "--cue-limit-pct 10..100; --cue-in-lp-hz 0 (off) or 0.5 Hz up to 0.4 * the frame rate"
    if a.cue_skips < 0:
        return "--cue-skips: 0 or more"
    return None


def cue_plan(a, config, limits, amp_pulses, window, duration, source=None, say=print):
    """Pre-check gate of a cued run, on the PC, before anything is sent that moves: the board has the cue
    stage (COM_CONFIG rev 11, cue=1) and the slice fits the arm limit, the rate (the tune rate, at most the
    board's working maximum), the jump limits and the cue limit on r14-cue-replay with this run's tune.
    -> r14_cue.build_cue(); raises r14_cue.Blocked."""
    r14_cue.config_ok(config)
    tune = {"rate": a.rate, "window": window, "in_ms": a.in_ms, "out_ms": a.out_ms, "gap_ms": a.gap_ms,
            "jump_um": int(round(a.jump_mm * 1000)), "jump_urad": int(round(a.jump_rad * 1e6)), "interp": int(a.interp),
            "div": a.div, "pose_lp_hz": a.lp_hz, "pose_lp_q": a.lp_q}
    return r14_cue.build_cue(a.m6p, a.m6p_start, duration, a.axis_mask, amp_pulses, min(a.rate, limits["working"]), a.cue,
                             gain=a.cue_gain, lim_pct=a.cue_limit_pct, in_lp_hz=a.cue_in_lp_hz, hz=a.cue_hz, tune=tune,
                             say=say, source=source)


def cue_expected(built, drive_tau_ms):
    """Axis 0 of a cued slice as the replay predicts it: frame times, counts, and the arm after the drive lag.
    The arm starts settled on frame 0: the pre-roll has brought it there."""
    t, c = built["t"], np.asarray(built["counts"], dtype=float)[:, 0]
    dt = float(t[1] - t[0])
    k = dt / (drive_tau_ms / 1000.0 + dt)
    arm, shaft = np.empty(len(c)), c[0]
    for i, want in enumerate(c):
        shaft += k * (want - shaft)
        arm[i] = shaft
    return t, c, arm


def cue_begin(link, built):
    """Before COM:REF / COM:ARM: MCA:preset:<name>, COM:CUE, the COM:CUE? readback and the first frames through
    COM:CUEDRY against the replay (r14_cue.setup; raises r14_cue.Blocked). From then on the link sends the
    frames as COM:RAW in place of COM:POSE. -> record for the result file."""
    record = r14_cue.setup(link.ask, link.post, built, sleep=time.sleep)
    link.cue_stream = r14_cue.RawStream(built["milli"], built["cue"]["hz"])
    return record


def cue_end(link, before, tolerate_skips=0):
    """After COM:PARK: COM:CUE? -> (record, dirty). Clean (dirty empty): primes=1, no dups, held, clip, soft,
    bound or bad, and no more skipped indices than tolerated."""
    record, dirty = r14_cue.after_run(before["cue_before"], link.ask("COM:CUE?", "CUE:"), tolerate_skips)
    stream = link.cue_stream
    record.update(raw_sent=stream.sent, raw_prerolled=stream.prerolled, raw_skipped_by_host=stream.skipped, raw_last_n=stream.last_n)
    if stream.slice_at() is not None:
        # The slice starts on a whole index of the stream: this far from the time the host set for it.
        record["raw_slice_offset_ms"] = 1000.0 * (stream.slice_at() - stream.t_slice)
    return record, dirty


class ParkOnly(Exception):
    """--rearm-park is complete: nothing is streamed, the final record follows."""


class InjectedStop(Exception):
    """--inject-stop has sent its command: the stream has ended, the outcome is recorded at the end of the run."""


def main():
    global PULSES_PER_DEG
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True)
    ap.add_argument("--gear", type=int, choices=(1, 2), default=2,
                    help="build 31: the drive gear every degree of this run is converted at (2: 694.4445 pulses/deg, as "
                         "before; 1: 1388.889). Checked against the board (COM:BUILD? / COM:GEAR?) before anything moves")
    ap.add_argument("--manual-reference", action="store_true", help="operator states the arms are at the reference now")
    ap.add_argument("--amp-deg", type=float, default=None, help="arm-0 amplitude (sine) or step size; required except "
                                                                "with --rearm-park")
    ap.add_argument("--hz", type=float, default=0.2, help="sine frequency")
    ap.add_argument("--ramp-cycles", type=float, default=2.0)
    ap.add_argument("--hold", type=float, default=6.0, help="seconds at full amplitude")
    ap.add_argument("--step", action="store_true", help="step profile instead of a sine")
    ap.add_argument("--dwell", type=float, default=1.2, help="seconds on each step level")
    ap.add_argument("--bipolar", action="store_true", help="steps to +amp and -amp")
    ap.add_argument("--swing", action="store_true", help="steps +amp -> -amp -> +amp: edges of twice the amplitude")
    ap.add_argument("--m6p", help="baked run (M6P2) played through the IK on all six pose axes; --amp-deg is then the "
                                  "largest arm angle allowed on a driven motor")
    ap.add_argument("--m6p-start", type=float, default=-1.0, help="slice start, s; negative = the most active slice")
    ap.add_argument("--m6p-duration", type=float, default=30.0)
    ap.add_argument("--m6p-cue", choices=r14_m6p.CUE_PRESETS, default=None,
                    help="HOST PREVIEW of the firmware cue engine: run the lap through stewart-core MotionCueing on the PC "
                         "(controller/tools/m6p_cue) with this preset before the poses are built; not given = no cueing")
    ap.add_argument("--m6p-cue-intensity", type=float, default=1.0,
                    help="cue output intensity; the track is scaled to the arm limit afterwards, so this only matters for "
                         "the +-100 %% clamp of the cue program (0.5 keeps race_pro heave unclamped)")
    ap.add_argument("--m6p-cue-exe", default=None, help="m6p_cue program; default build-m6p-cue/Release/m6p_cue.exe")
    ap.add_argument("--cue", choices=r14_cue.PRESETS, default=None,
                    help="rev 11: the BOARD cues. The slice of --m6p FILE goes out as telemetry frames (COM:RAW) and the "
                         "firmware cue stage with this preset turns them into poses; --amp-deg is the largest arm angle "
                         "allowed. Pre-checked on the PC and against COM:CUE? / COM:CUEDRY before the reference is taken")
    ap.add_argument("--cue-gain", type=float, default=None,
                    help="cue gain, above 0 up to 2: checked, never changed; not given = the largest gain that fits, "
                         "searched on the PC, 1 at most")
    ap.add_argument("--cue-limit-pct", type=float, default=100.0, help="cue output limit, 10..100 percent")
    ap.add_argument("--cue-in-lp-hz", type=float, default=0.0, help="low-pass on the telemetry before cueing; 0 = off")
    ap.add_argument("--cue-hz", type=int, default=100, help="frame rate of the cued stream: 50, 100, 125 or 200")
    ap.add_argument("--cue-skips", type=int, default=0,
                    help="skipped frame indices (a late host pass; the firmware interpolates them) a cued run may show "
                         "and still count as clean")
    ap.add_argument("--track-cache", help="folder that keeps scaled tracks between runs")
    ap.add_argument("--rate", type=int, default=20000, help="firmware count-rate cap, pulses/s")
    ap.add_argument("--lp-hz", type=float, default=0.0, help="pose low-pass cutoff; 0 = off")
    ap.add_argument("--lp-q", type=float, default=0.707)
    ap.add_argument("--interp", action="store_true", help="firmware interpolates each pose over the interval")
    ap.add_argument("--div", type=int, default=2, help="pose stage period in 500 us ticks")
    ap.add_argument("--slew-mm-s", type=float, default=0.0, help="pose slew on heave; 0 = off")
    ap.add_argument("--lead-ms", type=float, default=0.0, help="drive-lag lead on the pose; 0 = off")
    ap.add_argument("--lead-tau-ms", type=float, default=4.0, help="smoothing of the pose rate used by the lead")
    ap.add_argument("--drive-tau-ms", type=float, default=24.0, help="drive lag assumed by the camera supervision")
    ap.add_argument("--stream-ms", type=float, default=None, help="host pose period (default 10; with --cue 1000 / --cue-hz)")
    ap.add_argument("--interval-ms", type=int, default=None,
                    help="interval sent with each pose (default 20; with --cue 1000 / --cue-hz, which the firmware demands)")
    ap.add_argument("--axis-mask", type=int, default=1)
    ap.add_argument("--isr-delay", type=int, nargs="+", metavar="CYC",
                    help="diagnostic (rev 6 on): ALL STEP [FALL] extra step-engine ISR cycles on every tick, on stepping "
                         "ticks and (rev 7 on) on ticks that end a pulse, so that one motor carries the ISR load of six; "
                         "cleared again at the end of the run")
    ap.add_argument("--latch-cal", type=int, nargs=4, metavar=("BOUNDARY", "BEFORE", "AFTER", "METHOD"),
                    help="diagnostic (rev 7 on): latch boundary and uncertain band of the step engine in CPU cycles and "
                         "the register update method (1 or 2); sent while the engine is stopped, the previous values "
                         "are put back at the end of the run")
    ap.add_argument("--engcal", type=int, nargs=5, metavar=("FRESH", "TOL", "SRC", "TVOFF", "SKIPMAX"),
                    help="diagnostic (rev 8 on): phase frame settings of the step engine (COM:ENGCAL: fresh gap and lock "
                         "tolerance in CPU cycles, frame source 0 entries / 1 timer count / 2 entries + count read, "
                         "offset of the timer count, band skips in a row); sent while the engine is stopped, the "
                         "previous values are put back at the end of the run")
    ap.add_argument("--owner-present", action="store_true", help="required for any mask that drives axes 1 to 4")
    ap.add_argument("--view", help="JSON camera view: band, sign, scale and rest angle of the measured arm 0 and the "
                                   "bands of the arms recorded by blob position")
    ap.add_argument("--camera-index", type=int, default=1)
    ap.add_argument("--cam-every", type=int, default=2, help="measure the arm on every n-th frame")
    ap.add_argument("--cam-sign", type=float, default=1.0, help="image angle sign for positive pulses")
    ap.add_argument("--cam-scale", type=float, default=1.0, help="image degrees per commanded degree")
    ap.add_argument("--cam-lag", type=float, default=0.033, help="pure delay after the drive lag, seconds")
    ap.add_argument("--cam-tol", type=float, default=1.5)
    ap.add_argument("--window-deg", type=float, default=0.0, help="travel window of the driven axis; 0 = just above the led amplitude")
    ap.add_argument("--home-raw-deg", type=float, default=None, help="image angle of the arm at the reference; refuse to enable if it rests elsewhere")
    ap.add_argument("--in-ms", type=int, default=None, help="rev 10: firmware ramp-in time, 500..20000 (default 3000)")
    ap.add_argument("--out-ms", type=int, default=None, help="rev 10: firmware ramp-out and brake time, 500..20000 (default 3000)")
    ap.add_argument("--gap-ms", type=int, default=None, help="rev 10: stream silence that starts the ramp-out, 30..200 (default 100)")
    ap.add_argument("--jump-mm", type=float, default=None, help="rev 10: largest change of x, y, z in one pose, up to 50 "
                                                                "(default 2); a larger one is not applied and counts as a jump")
    ap.add_argument("--jump-rad", type=float, default=None, help="rev 10: largest change of roll, pitch, yaw in one pose, "
                                                                 "up to 0.5 (default 0.02)")
    ap.add_argument("--no-preroll", action="store_true",
                    help="rev 10 diagnostic: start the profile at once, so its first --in-ms is attenuated by the firmware "
                         "ramp-in (to see the ramp itself)")
    ap.add_argument("--rearm-park", action="store_true",
                    help="rev 10, from a held stop (state 9): COM:REARM at the held counts, then COM:PARK eases every driven "
                         "arm home on the tune already in the firmware; nothing is streamed and no camera is used. "
                         "Needs the owner present")
    ap.add_argument("--rearm-resume", action="store_true",
                    help="rev 10, from a held stop (state 9) with exact counts: COM:REARM at the held counts, then the "
                         "stream; the firmware cross-fades from where the arms are to home and the profile follows. "
                         "Needs the owner present")
    ap.add_argument("--declare-home", action="store_true",
                    help="with --manual-reference, after a stop that left the counts in doubt (status exact=0 or "
                         "RETURNED_UNVERIFIED_HOME): the owner has set every driven arm on the reference by hand since")
    ap.add_argument("--inject-stall", type=float, nargs=2, metavar=("MS", "AT_S"),
                    help="rev 10 bench hook: stall the link thread once for MS milliseconds at AT_S seconds into the profile")
    ap.add_argument("--inject-stop", nargs=2, metavar=("KIND", "AT_S"),
                    help="rev 10 bench hook: at AT_S seconds into the profile send one stop command and end the stream: "
                         "KIND stop = COM:STOP, estop = ESTOP:FULL (virtual full E-stop), field = R14:FIELD=0. Nothing "
                         "else is sent to stop or recover; the status is watched and the run ends INJECTED_STOP_HELD "
                         "(state 9, exit code 3) or INJECTED_STOP_FAULT (exit code 4); INJECTED_STOP_NOT_TAKEN (exit "
                         "code 5) when the firmware did not stop on the command and parked by itself")
    ap.add_argument("--pads-set", type=int, choices=(0, 1, 2),
                    help="rev 11 build 13: which STEP pins beside axis 0 the firmware counts in this run, sent as "
                         "COM:PADSEL after the reference: 1 = axes 1 2 3, 2 = axes 4 5, 0 = none. The chip counts four "
                         "pins at a time. Not given: the selection of the board is left as it is")
    a = ap.parse_args()
    PULSES_PER_DEG = r14_gear.pulses_per_deg(a.gear)   # build 31: the one source (r14_gear); the board must agree
    try:  # a host stall above 250 ms drops the firmware heartbeat; keep this process ahead of background work
        import ctypes
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x80)
    except Exception:  # noqa: BLE001
        pass
    if a.stream_ms is None:
        a.stream_ms = 1000.0 / a.cue_hz if a.cue and a.cue_hz > 0 else 10.0
    if a.interval_ms is None:
        a.interval_ms = 1000 // a.cue_hz if a.cue and a.cue_hz > 0 else 20
    rearming = a.rearm_park or a.rearm_resume
    if a.rearm_park and a.rearm_resume:
        ap.error("--rearm-park or --rearm-resume, not both")
    if rearming and (a.manual_reference or not a.owner_present):
        ap.error("a re-arm keeps the held reference and moves the arms from where they stopped: no --manual-reference, "
                 "and the owner present (--owner-present)")
    if not rearming and not a.manual_reference:
        ap.error("explicit --manual-reference required")
    if rearming and a.declare_home:
        ap.error("--declare-home belongs to a new reference, not to a re-arm")
    if a.amp_deg is None:
        if not a.rearm_park:
            ap.error("--amp-deg required")
        a.amp_deg = 1.0                               # not used: a park streams nothing
    # Ramp settings exist from COM_CONFIG rev 10 on; given on the command line they are refused on rev 9.
    ramp_given = any(v is not None for v in (a.in_ms, a.out_ms, a.gap_ms, a.jump_mm, a.jump_rad))
    a.in_ms, a.out_ms, a.gap_ms = (3000 if a.in_ms is None else a.in_ms, 3000 if a.out_ms is None else a.out_ms,
                                   100 if a.gap_ms is None else a.gap_ms)
    a.jump_mm, a.jump_rad = 2.0 if a.jump_mm is None else a.jump_mm, 0.02 if a.jump_rad is None else a.jump_rad
    if not 500 <= a.in_ms <= 20000 or not 500 <= a.out_ms <= 20000 or not 30 <= a.gap_ms <= 200:
        ap.error("ramp in and out 500..20000 ms, gap 30..200 ms")
    if not 0 < a.jump_mm <= 50 or not 0 < a.jump_rad <= 0.5:
        ap.error("jump limits above 0, up to 50 mm and 0.5 rad")
    if a.inject_stall and (not 1 <= a.inject_stall[0] <= 5000 or a.inject_stall[1] < 0 or a.rearm_park):
        ap.error("--inject-stall: 1..5000 ms at a time in the profile; not with --rearm-park")
    if a.inject_stop:
        try:
            a.inject_stop = (a.inject_stop[0], float(a.inject_stop[1]))
        except ValueError:
            ap.error("--inject-stop: AT_S is a time in seconds")
        if a.inject_stop[0] not in INJECT_COMMANDS or not a.inject_stop[1] >= 0 or a.rearm_park or a.inject_stall:
            ap.error("--inject-stop: KIND " + ", ".join(INJECT_COMMANDS) + " at a time in the profile; not with "
                     "--rearm-park or --inject-stall")
    if not 0 < a.amp_deg <= AMP_MAX_DEG:
        ap.error(f"amplitude is capped at {AMP_MAX_DEG} degrees")
    if not 1 <= a.axis_mask <= 63 or not a.axis_mask & 1:
        ap.error("bad axis mask: 1..63 with axis 0 included (status, capture and camera supervision are axis 0)")
    if a.axis_mask & ~UNATTENDED_MASK and not a.owner_present:
        ap.error("axes 1 to 4 need the owner present (--owner-present)")
    a.arms, a.arm_limits, a.arm_still = [], {}, 0.0   # (name, axis, driven) of the arms recorded by blob position
    if a.view:
        view = json.loads(Path(a.view).read_text())
        Camera.band = tuple(view["band"])
        a.cam_sign, a.cam_scale = float(view.get("sign", a.cam_sign)), float(view.get("scale", a.cam_scale))
        a.home_raw_deg = view.get("home_raw_deg", a.home_raw_deg)
        Camera.extra = tuple((arm["name"], tuple(arm["band"]), arm.get("kind", "blob")) for arm in view.get("arms", []))
        # An arm with "axis": null is one whose motor is not known; it is recorded and has to stay put.
        a.arms = [(arm["name"], arm["axis"], arm["axis"] is not None and bool(a.axis_mask >> arm["axis"] & 1))
                  for arm in view.get("arms", [])]
        a.arm_limits = {arm["name"]: (arm.get("gain_px_per_deg"), float(arm.get("tol_px", 8)), float(arm.get("tol_rel", 0.1)))
                        for arm in view.get("arms", [])}
        a.arm_still = float(view.get("still_px", 0))
        for arm in view.get("arms", []):
            if arm.get("template"):                # rest image from a run at the reference: pins this arm's home
                import cv2
                Camera.preset[arm["name"]] = cv2.imread(str(Path(a.view).parent / arm["template"]), cv2.IMREAD_GRAYSCALE)
                if Camera.preset[arm["name"]] is None:
                    ap.error("template of " + arm["name"] + " not readable")
    watched = {0} | {axis for name, axis, driven in a.arms if driven and a.arm_limits[name][0] is not None}
    if not a.owner_present and any(a.axis_mask >> i & 1 and i not in watched for i in range(6)):
        ap.error("without the owner every driven axis needs camera supervision: a --view with its gain_px_per_deg")
    if not 8 <= a.stream_ms <= 100 or not 5 <= a.interval_ms <= 100:
        ap.error("stream period 8..100 ms, interval 5..100 ms")
    if not 0 <= a.lead_ms <= 100 or not 0 <= a.lead_tau_ms <= 50:
        ap.error("lead 0..100 ms, lead smoothing 0..50 ms")
    amp_pulses = int(round(a.amp_deg * PULSES_PER_DEG))
    peak_rate = 0.0               # of a sine, pulses/s: held against the board's ceiling once COM_CONFIG is read
    # On a sine the led target swings wider than the pose; the window has to hold it.
    swing = 1.0 if a.step else math.hypot(1.0, 2 * math.pi * a.hz * (a.lead_ms + a.lead_tau_ms) / 1000.0)
    window = int(amp_pulses * swing * (1.05 if a.lead_ms > 0 else 1.0)) + 56
    if a.window_deg > 0:
        if int(round(a.window_deg * PULSES_PER_DEG)) < window:
            ap.error("window below the led amplitude")
        window = int(round(a.window_deg * PULSES_PER_DEG))
    if window > WINDOW_MAX:
        ap.error(f"led target of {window} pulses leaves the {WINDOW_MAX} pulse window")
    tune = (f"COM:TUNE {a.rate} {window} {int(round(a.lp_hz * 1000))} {int(round(a.lp_q * 1000))} {int(a.interp)} {a.div} "
            f"{int(round(a.slew_mm_s * 1000))} 0 {int(round(a.lead_ms * 1000))} {int(round(a.lead_tau_ms * 1000))}")
    label = (f"rate {a.rate} window {window} lp {a.lp_hz:g} Hz Q {a.lp_q:g} {'interp' if a.interp else 'hold'} "
             f"div {a.div} slew {a.slew_mm_s:g} mm/s lead {a.lead_ms:g}/{a.lead_tau_ms:g} ms "
             f"stream {a.stream_ms:g} ms interval {a.interval_ms} ms")
    if a.m6p_cue and not a.m6p:
        ap.error("--m6p-cue needs --m6p")
    if a.cue and cue_arguments(a):
        ap.error(cue_arguments(a))
    if a.m6p:
        if a.step or a.lead_ms or a.slew_mm_s or not 3 <= a.m6p_duration <= 600 or not 0 < a.amp_deg <= 9.4:
            ap.error("--m6p: no --step, lead or slew; duration 3..600 s; --amp-deg (arm angle limit) up to 9.4")
        profile, duration = None, a.m6p_duration          # the track is built with the firmware IK once the link is up
        shape = {"kind": "track", "title": f"{Path(a.m6p).name} limit {a.amp_deg:g} deg, {label}"}
        if a.m6p_cue:
            if not 0 < a.m6p_cue_intensity <= 4:
                ap.error("--m6p-cue-intensity: above 0, at most 4")
            try:
                r14_m6p.cue_program(a.m6p_cue_exe)          # refuse before the port is opened
            except ValueError as e:
                ap.error(str(e))
            shape["title"] = f"{Path(a.m6p).name} cue {a.m6p_cue} ({r14_m6p.CUE_LABEL}) limit {a.amp_deg:g} deg, {label}"
        if a.cue:
            try:
                r14_cue.replay_program()                    # refuse before the port is opened
            except ValueError as e:
                ap.error(str(e))
            shape["title"] = (f"{Path(a.m6p).name} cued by the board ({a.cue}, {a.cue_hz} Hz) limit {a.amp_deg:g} deg, "
                              f"{label}")
    elif a.step:
        profile, duration, edges = step_profile(amp_pulses, a.dwell, a.bipolar, swing=a.swing)
        shape = {"kind": "step", "dwell": a.dwell, "edges": edges, "title": f"{'swing' if a.swing else 'step'} {a.amp_deg:g} deg, {label}"}
    else:
        period = 1.0 / a.hz
        ramp = a.ramp_cycles * period
        peak_rate = amp_pulses * 2 * math.pi * a.hz
        profile, duration, _ = sine_profile(amp_pulses, period, ramp, a.hold)
        shape = {"kind": "sine", "ramp": ramp, "hold": a.hold, "period": period,
                 "title": f"sine {a.amp_deg:g} deg {a.hz:g} Hz, {label}"}
    if a.inject_stop and a.inject_stop[1] >= duration:
        ap.error(f"--inject-stop: the profile lasts {duration:g} s")
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=False)
    result = {"status": "BLOCKED", "mode": "IK_POSE", "profile": shape["kind"], "amp_deg": a.amp_deg, "amp_pulses": amp_pulses,
              "hz": None if a.step else a.hz, "swing": bool(a.step and a.swing), "hold_s": a.hold, "dwell_s": a.dwell, "axis_mask": a.axis_mask, "tune_command": tune,
              "tune": {"rate": a.rate, "window": window, "lp_hz": a.lp_hz, "lp_q": a.lp_q, "interp": a.interp, "div": a.div,
                       "slew_mm_s": a.slew_mm_s, "lead_ms": a.lead_ms, "lead_tau_ms": a.lead_tau_ms},
              "stream_ms": a.stream_ms, "interval_ms": a.interval_ms, "normal_motion": False, "homing": False,
              "owner_present": a.owner_present, "view": json.loads(Path(a.view).read_text()) if a.view else None,
              "utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
    link = cam = None
    t0 = baseline = cap = None
    expected = expected_arm = z_um = counts = None
    bases, eng_first, eng_rows, has_eng, has_frame, latch_before, engcal_before = {}, None, [], False, False, None, None
    engage, relaxed = False, False                     # COM_CONFIG rev 10; camera judging the travel limits only
    limits = built = None                              # pulse-rate limits read from the board; the cued slice
    Camera.every = a.cam_every
    ctypes.windll.winmm.timeBeginPeriod(1)
    try:
        ports = [p for p in comports() if p.vid == 0x303a and p.pid == 0x1001 and p.serial_number == USB_SERIAL]
        if len(ports) != 1:
            raise RuntimeError("USB serial identity not uniquely matched")
        link = PoseLink(ports[0].device, out)
        link.stream_s, link.interval_ms = a.stream_ms / 1000.0, a.interval_ms
        time.sleep(0.3)
        result["fingerprint"] = link.ask("FINGERPRINT?", "FINGERPRINT:")
        if not result["fingerprint"].startswith("FINGERPRINT:" + USB_SERIAL.replace(":", "").upper() + ","):
            raise RuntimeError("wrong MCU")
        result["version"] = link.ask("VERSION?", "VERSION:")
        fixture = fields(link.ask("FIXTURE?", "FIXTURE:"))
        if fixture.get("hall_mask") != "0" or fixture.get("motion_locked") != "1" or fixture.get("estop_present") != "1":
            raise RuntimeError("wrong fixture build")
        config = fields(link.ask("FIXTURE?", "COM_CONFIG:"))
        if config.get("rev") not in ("4", "5", "6", "7", "8", "9") + ENGAGE_REVS or config.get("track_window") != "10500":
            raise RuntimeError("firmware lacks the IK test mode")
        if config.get("rev") == "11":
            # Build 31: the board's gear must be the gear of this run (a board before build 30 is gear 2).
            result["pulses_per_deg"] = r14_gear.agree(link.ask, PULSES_PER_DEG)
            result["gear"] = a.gear
        engage = config["rev"] in ENGAGE_REVS          # firmware ramps, PARKING and HELD, COM:PARK / COM:REARM / COM:AXES?
        limits = rate_limits(config, link.ask)         # the ceiling and the working maximum, as the board states them
        result["rate_limits"] = limits
        over_rate = rate_refusal(limits, a.rate, peak_rate)
        if over_rate:
            raise RuntimeError(over_rate)
        if a.cue:
            r14_cue.config_ok(config)                  # rev 11 with cue=1, before anything else is asked of the board
        if not engage and (ramp_given or a.no_preroll or rearming or a.inject_stall):
            raise RuntimeError("ramp, pre-roll, re-arm and stall options need COM_CONFIG rev " + ENGAGE_REV)
        if not engage and a.inject_stop:
            raise RuntimeError("--inject-stop needs COM_CONFIG rev " + ENGAGE_REV)
        if engage:
            link.engage = True
            result["config_rev"] = config["rev"]
            tune += f" {a.in_ms} {a.out_ms} {a.gap_ms} {int(round(a.jump_mm * 1000))} {int(round(a.jump_rad * 1e6))}"
            result["tune_command"] = tune
            result["tune"].update(in_ms=a.in_ms, out_ms=a.out_ms, gap_ms=a.gap_ms, jump_mm=a.jump_mm, jump_rad=a.jump_rad)
        has_eng = config["rev"] != "4"                 # COM:ENG? step-engine figures
        has_frame = int(config["rev"]) >= 7            # COM:ENGF? phase frame figures, COM:LATCHCAL
        if a.axis_mask != 1 and not has_eng:
            raise RuntimeError("rev 4 steps motors 1, 3 and 5 against the IK sign: more than axis 0 needs rev 5")
        state = link.wait(lambda r: True, what="status")
        result["initial"] = dict(state)
        if state.get("ready") != "1" or state.get("raw_estop") != "0":
            raise RuntimeError("engine not ready or E-stop input open")
        if rearming:
            if state.get("state") != "9" or state.get("ref") != "1":
                raise RuntimeError("a re-arm needs a held stop (state 9) with the reference kept: " + str(state))
            result["held"] = read_axes(link)
            if a.rearm_park:
                rearm_park(link, result, state)
                raise ParkOnly()
            # The cross-fade starts at the held counts: they have to be exact, inside the new window and of this mask.
            stop = result["held"]["stop"] or result["held"]["pos"]
            if stop is None or result["held"]["exact"] != "1":
                raise RuntimeError("held counts are not known exactly: use --rearm-park, then reference by hand: "
                                   + result["held"]["line"])
            if state.get("mask") != str(a.axis_mask) or max(abs(v) for v in stop) > window:
                raise RuntimeError(f"held counts {stop} of mask {state.get('mask')} do not fit mask {a.axis_mask} "
                                   f"and the window {window}")
        elif state.get("state") not in ("0", "6"):
            if engage and state.get("state") == "9":
                raise RuntimeError("held stop (state 9), reference kept: --rearm-park or --rearm-resume with the owner "
                                   "present, or reference again by hand")
            raise RuntimeError("commissioning already active")
        displaced = int(state["pos"])
        if not rearming and (abs(displaced) > 2 or abs(int(state["target"])) > 2 or abs(int(state["pad"])) > PAD_TOLERANCE):
            raise RuntimeError(f"axis 0 count is {displaced}, not at the reference; use r14_track_run.py --recover {displaced}")
        if not rearming:
            # No COM:REF of this tool's own after an unverified return: zero counts are not a verified home.
            refusal = reference_refusal(state, a.declare_home)
            if refusal:
                raise RuntimeError(refusal)
            result["declared_home"] = bool(a.declare_home)
        result["start_residual_counts"] = displaced
        result["start_pad_counts"] = int(state["pad"])     # pulses the pad saw beyond the engine count in the run before
        board = fields(link.ask("R14:STATUS", "R14:iox="))
        result["board_before"] = board
        if board.get("alarms") != "0x00" or board.get("pulse_enable") != "0":
            raise RuntimeError("drive alarm or pulses not inhibited at start")

        z_um, counts, cost = ik_table(link)
        result["ik_table"] = {"heave_um": z_um.tolist(), "axis0_counts": counts.tolist(),
                              "query_us": {"min": min(cost), "max": max(cost), "mean": sum(cost) / len(cost)}}
        if abs(np.interp(amp_pulses, counts, z_um)) > 45000:
            raise RuntimeError("amplitude outside the IK table")
        result["ik_heave_10mm"] = fields(link.ask("COM:IK? 0 0 10000 0 0 0", "IK:"))
        if len({result["ik_heave_10mm"][f"c{i}"] for i in range(6)}) != 1:
            raise RuntimeError("IK does not give the same count on all six axes for a heave: " + str(result["ik_heave_10mm"]))
        if has_eng:
            eng = fields(link.ask("COM:ENG?", "ENG:"))
            if eng["dir_invert"] != "42":
                raise RuntimeError("step engine does not invert motors 1, 3 and 5: dir_invert=" + eng["dir_invert"])
        if a.cue:
            # Pre-check gate: the slice through the board's cue code on the PC. Nothing has moved; a slice that
            # does not fit ends the run here.
            try:
                built = cue_plan(a, config, limits, amp_pulses, window, duration)
            except r14_cue.Blocked as e:
                result["cue"] = {"preset": a.cue, "blocked": e.reasons,
                                 "prediction": {k: v for k, v in (e.prediction or {}).items() if k not in ("poses", "counts")}}
                raise
            result["cue"] = {"preset": a.cue, "name": built["name"], "start_s": built["start_s"], "frames": len(built["milli"]),
                             "settings": built["cue"], "tune": built["tune"], "passes": built["passes"],
                             "prediction": built["prediction"], "figures": built["figures"],
                             "note": "cued by the board: COM:RAW telemetry frames, firmware cue stage"}
            np.savez_compressed(out / "track.npz", t=built["t"], pose=built["pose"], counts=built["counts"], milli=built["milli"])
            profile = lambda t: float(np.interp(t, built["t"], built["counts"][:, 0]))  # noqa: E731 - first and last frame held
        elif a.m6p:
            def ik(q):
                row = fields(link.ask("COM:IK? " + " ".join(str(v) for v in q), "IK:"))
                return [int(row[f"c{i}"]) for i in range(6)], int(row["lim"])
            track = r14_m6p.build(ik, a.m6p, a.m6p_start, duration, a.axis_mask, amp_pulses, min(a.rate, limits["working"]), a.track_cache,
                                  cue_preset=a.m6p_cue, cue_exe=a.m6p_cue_exe, cue_intensity=a.m6p_cue_intensity)
            result["track"] = {k: v for k, v in track.items() if k not in ("t", "pose", "counts")}
            if track.get("cue"):
                # The lap was cued on the PC by the firmware's cue code; the board applied no cueing of its own.
                result["m6p_cue"] = dict(track["cue"], note="HOST PREVIEW of the firmware cue engine: cued on the PC by m6p_cue "
                                                             "(stewart-core MotionCueing.cpp) before the poses were built")
            np.savez_compressed(out / "track.npz", t=track["t"], pose=track["pose"], counts=track["counts"])
            profile = lambda t: float(np.interp(t, track["t"], track["counts"][:, 0], left=0, right=0))  # noqa: E731
            link.pose = lambda t: r14_m6p.pose_at(track, t)
        link.heave = lambda t: float(np.interp(profile(t), counts, z_um))
        if engage and not a.cue:                       # a cued slice: r14_cue.check has held every frame to the limits
            # The firmware does not apply a pose that differs from the one before by more than the jump limits.
            # The stream starts from the home pose and runs on a little after the profile.
            sent = np.array([(0,) * 6] + [link.pose(k * link.stream_s) if link.pose else (0, 0, int(round(link.heave(k * link.stream_s))), 0, 0, 0)
                                          for k in range(int((duration + 0.4) / link.stream_s) + 2)], dtype=float)
            change = np.abs(np.diff(sent, axis=0)).max(axis=0)
            result["jump_check"] = {"max_mm_per_pose": float(change[:3].max()) / 1000, "max_rad_per_pose": float(change[3:].max()) / 1e6,
                                    "limit_mm": a.jump_mm, "limit_rad": a.jump_rad}
            if result["jump_check"]["max_mm_per_pose"] > a.jump_mm or result["jump_check"]["max_rad_per_pose"] > a.jump_rad:
                raise RuntimeError("the profile changes by more than the jump limit between two poses (--jump-mm, --jump-rad): "
                                   + str(result["jump_check"]))
        if a.cue:
            sim_t, sim_c, sim_arm = cue_expected(built, a.drive_tau_ms)      # the replay is the model of the stage
        else:
            sim_t, sim_c, sim_arm = simulate(profile, duration, z_um, counts, a, window,
                                             ease_s=a.in_ms / 1000.0 if engage and a.no_preroll else 0.0)
        expected = lambda t: float(np.interp(t, sim_t, sim_c))  # noqa: E731
        expected_arm = lambda t: float(np.interp(t, sim_t, sim_arm))  # noqa: E731

        link.post(tune)
        link.ask("COM:TUNE?", "TUNE:")
        time.sleep(0.05)
        result["tune_readback"] = fields(link.ask("COM:TUNE?", "TUNE:"))
        want = {"rate": a.rate, "window": window, "lp_mhz": int(round(a.lp_hz * 1000)), "interp": int(a.interp), "div": a.div,
                "lead_us": int(round(a.lead_ms * 1000)), "lead_tau_us": int(round(a.lead_tau_ms * 1000))}
        if engage:
            want.update(in_ms=a.in_ms, out_ms=a.out_ms, gap_ms=a.gap_ms, jump_um=int(round(a.jump_mm * 1000)),
                        jump_urad=int(round(a.jump_rad * 1e6)))
            if any(k not in result["tune_readback"] for k in want):
                raise RuntimeError("tune readback lacks the ramp settings: " + str(result["tune_readback"]))
        if any(int(result["tune_readback"][k]) != v for k, v in want.items()):
            raise RuntimeError("tune not accepted: " + str(result["tune_readback"]))
        if a.cue:
            # Preset and cue settings to the board; COM:CUE? and COM:CUEDRY have to be the replay. Still no motion.
            result["cue"]["setup"] = cue_begin(link, built)

        cam = Camera(out, a.camera_index, link.abort, PULSES_PER_DEG)
        link.camera = cam
        if not cam.started.wait(timeout=8) or cam.error:
            raise RuntimeError("camera unavailable: " + str(cam.error))
        time.sleep(1.5)
        before, noise, ratio = cam.median(1.0)
        if before is None or ratio < 0.9 or noise > 0.15:
            raise RuntimeError(f"camera cannot see the arm steadily (ratio {ratio}, noise {noise})")
        result["camera_before_enable"] = {"raw_deg": before, "noise_deg": noise, "detection_ratio": ratio}
        # At a held stop the arms rest away from the reference; home is checked after the cross-fade.
        if not a.rearm_resume and a.home_raw_deg is not None and abs(before - a.home_raw_deg) > 0.3:
            raise RuntimeError(f"arm rests at {before:.2f} deg in the image, expected {a.home_raw_deg:.2f}: not at the reference")
        rest = {}
        for name, axis, driven in a.arms:
            y, spread, seen = cam.blob_median(name, 1.0)
            if y is None or seen < 0.9 or spread > 2.0:
                raise RuntimeError(f"camera cannot see {name} steadily (ratio {seen}, noise {spread} px)")
            rest[name] = y
            band = dict((n, b) for n, b, _ in Camera.extra)[name]
            if not a.rearm_resume and name in Camera.preset and abs(y - (band[2] + band[3]) / 2) > 4:
                raise RuntimeError(f"{name} rests {y - (band[2] + band[3]) / 2:+.1f} px from its reference image: not at the reference")

        link.post("R14:FIELD=1")
        until = time.perf_counter() + 3
        while True:
            board = fields(link.ask("R14:STATUS", "R14:iox="))
            if board.get("field_good_local") == "1" and board.get("field_fault") == "0":
                break
            if time.perf_counter() > until:
                raise RuntimeError("field rail did not qualify: " + str(board))
            time.sleep(0.05)
        if a.latch_cal:
            if not has_frame:
                raise RuntimeError("COM:LATCHCAL needs COM_CONFIG rev 7")
            latch_before = fields(link.ask("COM:ENGF?", "ENGF:"))
            result["latch_cal"] = fields(link.ask("COM:LATCHCAL " + " ".join(str(v) for v in a.latch_cal), "LATCHCAL:"))
            if result["latch_cal"]["ok"] != "1":
                raise RuntimeError("COM:LATCHCAL refused (engine running or value out of range): " + str(result["latch_cal"]))
        if a.engcal:
            if int(config["rev"]) < 8:
                raise RuntimeError("COM:ENGCAL needs COM_CONFIG rev 8")
            engcal_before = fields(link.ask("COM:ENGCAL?", "ENGCAL:"))
            result["engcal"] = fields(link.ask("COM:ENGCAL " + " ".join(str(v) for v in a.engcal), "ENGCAL:"))
            if result["engcal"]["ok"] != "1":
                raise RuntimeError("COM:ENGCAL refused (engine running or value out of range): " + str(result["engcal"]))
        if a.rearm_resume:
            print(f"WARNING: re-arming at the held counts {result['held']['stop']}; the firmware then cross-fades the "
                  "driven arms to home and the profile follows. The owner must be present.", flush=True)
            armed = rearm(link, state)
        else:
            link.token = secrets.randbelow(0x7FFFFFFE) + 1
            link.post(f"COM:REF {link.token} {a.axis_mask}")
            link.wait(lambda r: r.get("ref") == "1" and int(r.get("token", "0")) == link.token and r.get("mask") == str(a.axis_mask)
                      and r.get("pos") == "0" and r.get("pad") == "0", what="reference")
            if a.pads_set is not None:
                # Disarmed at the reference, every count 0: the only place the firmware takes a selection.
                result["pads_selected"] = r14_pads.select(link.ask, a.pads_set)
            link.mode = "keep"
            link.post(f"COM:ARM {link.token}")
            armed = link.wait(lambda r: r.get("state") == "4", timeout=2.5, what="armed")
        link.arm_id = int(armed["arm_id"])
        result["board_armed"] = fields(link.ask("R14:STATUS", "R14:iox="))
        time.sleep(1.2)                       # servos enabled and holding; no poses yet
        baseline, noise, ratio = cam.median(0.8)
        if baseline is None or ratio < 0.9 or noise > 0.15:
            raise RuntimeError("camera lost the arm after enable")
        result["camera_enabled"] = {"raw_deg": baseline, "noise_deg": noise, "enable_shift_deg": baseline - before}
        if abs(baseline - before) > 0.5:
            raise RuntimeError(f"arm moved {baseline - before:+.2f} deg on servo enable")
        for name, axis, driven in a.arms:
            y, spread, seen = cam.blob_median(name, 0.8)
            if y is None or seen < 0.9:
                raise RuntimeError(f"camera lost {name} after enable")
            bases[name] = {"axis": axis, "driven": driven, "y": y, "noise": spread, "enable_shift_px": y - rest[name]}
            if abs(y - rest[name]) > 8:
                raise RuntimeError(f"{name} moved {y - rest[name]:+.1f} px on servo enable")
        result["camera_arms_enabled"] = bases
        held = link.wait(lambda r: True, what="status")
        if held.get("state") != "4" or (not a.rearm_resume and (held.get("pos") != "0" or held.get("pad") != "0")):
            raise RuntimeError("not armed at the reference: " + str(held))

        stage_hz = 1.0 / (TICK_S * a.div)
        decim = max(1, min(60, math.ceil((duration + 0.4) * stage_hz / CAP_SIZE)))
        result["capture_armed"] = link.ask(f"COM:CAP {decim} 2", "CAP:armed")
        result["capture_span_s"] = decim * CAP_SIZE / stage_hz
        result["capture_truncated"] = result["capture_span_s"] < duration
        def watch_arms():
            cam.baseline = baseline
            for name, axis, driven in a.arms:
                # A driven arm follows the command by its calibrated image gain; an arm outside the mask has to stay put.
                gain, tol, rel = a.arm_limits[name]
                if driven and gain is not None:
                    cam.blob_sup[name] = (bases[name]["y"], abs(gain) * a.amp_deg * (1 + rel) + 2 * tol, gain, tol, rel)
                elif not driven and a.arm_still:
                    cam.blob_sup[name] = (bases[name]["y"], a.arm_still, None, 0.0, 0.0)
        watch_arms()
        if a.isr_delay:
            if config["rev"] in ("4", "5"):
                raise RuntimeError("COM:ISRDELAY needs COM_CONFIG rev 6")
            if len(a.isr_delay) not in (2, 3) or (len(a.isr_delay) == 3 and not has_frame):
                raise RuntimeError("--isr-delay takes ALL STEP, and FALL from COM_CONFIG rev 7 on")
            result["isr_delay"] = fields(link.ask("COM:ISRDELAY " + " ".join(str(v) for v in a.isr_delay), "ISRDELAY:"))
        if has_eng:
            eng_first = fields(link.ask("COM:ENG? RESET", "ENG:"))
        if has_frame:
            result["engine_frame_start"] = fields(link.ask("COM:ENGF?", "ENGF:"))
            if result["engine_frame_start"]["locked"] != "1":
                raise RuntimeError("step engine phase frame is not locked: " + str(result["engine_frame_start"]))
        if a.inject_stall:
            link.stall = tuple(a.inject_stall)
            result["inject_stall"] = {"ms": a.inject_stall[0], "at_s": a.inject_stall[1]}
        if a.inject_stop:
            link.inject = a.inject_stop
            result["inject_stop"] = {"kind": a.inject_stop[0], "command": INJECT_COMMANDS[a.inject_stop[0]], "at_s": a.inject_stop[1]}
        if engage and not a.no_preroll:
            # The firmware ramps in over in_ms from the first pose. The home pose is streamed until it follows with
            # full gain, or the first in_ms of the profile would be attenuated. After a re-arm this is the
            # cross-fade from the held counts to home.
            preroll_t = time.perf_counter()
            if not a.rearm_resume:
                # The arm has to stay at home while the firmware ramps in.
                cam.sup = {"t0": preroll_t, "profile": lambda t: 0.0, "lag": a.cam_lag, "scale": a.cam_scale, "sign": a.cam_sign,
                           "tol": a.cam_tol, "limit": a.amp_deg * a.cam_scale + 2.0}
                if a.cue:
                    # The firmware ramps the arms from home to the pose of frame 0: travel limits only until t0.
                    cam.sup["tol"] = 2 * cam.sup["limit"]
                    cam.blob_sup = {name: (w[0], w[1], None, 0.0, 0.0) for name, w in cam.blob_sup.items()}
            link.preroll = True
            link.next_track = preroll_t
            link.mode = "pose"
            # A gap or rejoin in this time restarts the firmware ramp-in; the wait then covers that too.
            result["preroll"] = {}
            row = preroll_wait(link, a.in_ms, a.out_ms, result["preroll"])
            if a.rearm_resume:
                link.wait(lambda r: r.get("pos") == "0" and r.get("target") == "0" and r.get("goal") == "0"
                          and abs(int(r.get("pad", "999"))) <= PAD_TOLERANCE, timeout=2.0, what="home after the cross-fade")
                time.sleep(1.2)
                baseline, noise, ratio = cam.median(0.8)       # the camera zero is the arm at home, seen only now
                if baseline is None or ratio < 0.9 or noise > 0.15:
                    raise RuntimeError("camera lost the arm after the cross-fade home")
                if a.home_raw_deg is not None and abs(baseline - a.home_raw_deg) > 0.3:
                    raise RuntimeError(f"arm rests at {baseline:.2f} deg in the image after the cross-fade, expected "
                                       f"{a.home_raw_deg:.2f}: not at the reference")
                result["camera_home_after_crossfade"] = {"raw_deg": baseline, "noise_deg": noise}
                for name, axis, driven in a.arms:
                    y, spread, seen = cam.blob_median(name, 0.8)
                    if y is None or seen < 0.9:
                        raise RuntimeError(f"camera lost {name} after the cross-fade home")
                    bases[name].update(y=y, noise=spread)
                watch_arms()
            result["capture_armed"] = link.ask(f"COM:CAP {decim} 2", "CAP:armed")   # restarted: the capture is of the profile
        if a.cue:
            watch_arms()                                   # back from the travel limits of the pre-roll
        eng_t = time.perf_counter()
        t0 = time.perf_counter() + 0.1
        cam.sup = {"t0": t0, "profile": expected_arm, "lag": a.cam_lag, "scale": a.cam_scale, "sign": a.cam_sign,
                   "tol": a.cam_tol, "limit": a.amp_deg * a.cam_scale + 2.0}
        link.t0 = t0
        if link.preroll:
            link.preroll = False                           # home poses go on without a break until t0
        else:
            link.next_track = t0
            link.mode = "pose"
        # While the firmware reports a ramp, or this host stalls, the arm lies between home and the command: the
        # camera then judges the travel limits only, not the deviation from the command.
        tight = (cam.sup, dict(cam.blob_sup))
        loose = (dict(cam.sup, tol=2 * cam.sup["limit"]), {name: (w[0], w[1], None, 0.0, 0.0) for name, w in cam.blob_sup.items()})
        last_print = 0.0
        while time.perf_counter() - t0 < duration + 0.3:
            if link.injected:
                raise InjectedStop()
            if link.abort_reason:
                raise RuntimeError("stopped: " + link.abort_reason)
            now = time.perf_counter() - t0
            if engage and link.status:
                ramping = (link.stalling or time.perf_counter() - link.status["host_t"] > 0.12
                           or link.status.get("eng") != ENG_RUN or link.status.get("g") != "1000")
                if ramping != relaxed:
                    relaxed = ramping
                    cam.sup, cam.blob_sup = loose if ramping else tight
                    result["supervision_relaxed"] = result.get("supervision_relaxed", 0) + int(ramping)
            if now - last_print >= 1.0 and link.status and cam.latest:
                last_print = now
                r = cam.latest[1]
                seen = f"{a.cam_sign * (r[0] - baseline):+7.2f}" if r else "   none"
                others = "".join(f" {name}={cam.blobs[name][-1][1] - bases[name]['y']:+.1f}px" for name, _, _ in a.arms if cam.blobs[name])
                print(f"t={now:5.1f}s ideal={profile(now) / PULSES_PER_DEG:+7.2f} deg count={int(link.status['pos']):+6d} "
                      f"pad={int(link.status['pad']):+6d} goal={int(link.status['goal']):+6d} camera={seen} deg{others}"
                      + (f" eng={link.status.get('eng')} g={link.status.get('g')}" if engage else ""), flush=True)
            if has_eng and time.perf_counter() - eng_t >= 2.0:
                # Read and restart the ISR timing figures before the summed cycle count can wrap (28 s at 250 kHz).
                row = fields(link.ask("COM:ENG? RESET", "ENG:"))
                row["window_s"], eng_t = time.perf_counter() - eng_t, time.perf_counter()
                eng_rows.append((now, row))
            time.sleep(0.02)
        if a.cue:
            # A cued slice ends on the pose of its last frame, which the stream holds: COM:PARK below eases home.
            end = link.wait(lambda r: True, what="status")
        else:
            # Zero poses keep streaming until the filtered IK target and the engine are back on the reference.
            end = link.wait(lambda r: r.get("pos") == "0" and r.get("target") == "0" and r.get("goal") == "0"
                            and abs(int(r.get("pad", "999"))) <= PAD_TOLERANCE,
                            timeout=6.0 + ((a.in_ms + a.out_ms / 2) / 1000.0 if engage else 0.0),   # a rejoin may still be running
                            what="return to the reference")
            time.sleep(0.15)
            end = link.wait(lambda r: True, what="status")
        result["end_of_motion"] = dict(end)
        result["return_after_profile_s"] = end["host_t"] - t0 - duration
        result["pad_residual_counts"] = int(end["pad"]) - int(end["pos"])
        if has_eng:
            result["engine"] = engine_delta(eng_first, fields(link.ask("COM:ENG?", "ENG:")), eng_rows)
        if has_frame:
            result["engine_frame"] = fields(link.ask("COM:ENGF?", "ENGF:"))
        time.sleep(0.8)
        after, noise, _ = cam.median(0.6)
        result["camera_after"] = {"raw_deg": after, "relative_deg": None if after is None else a.cam_sign * (after - baseline),
                                  "noise_deg": noise}
        result["camera_realtime"] = {"judged": cam.rt, "skipped": cam.rt_skipped, "frame_gaps": getattr(cam, "gaps", 0)}
        result["camera_arms_after_px"] = {}
        for name, _, _ in a.arms:
            y = cam.blob_median(name, 0.6)[0]
            result["camera_arms_after_px"][name] = None if y is None else y - bases[name]["y"]
        if a.cue:
            # A cued slice ends away from home and COM:PARK moves the arms back there: the camera keeps
            # judging the travel limits through the park (not the deviation: the park is the firmware's ramp).
            cam.sup, cam.blob_sup = loose
        else:
            cam.sup = None
        result["pose_counters"] = fields(link.ask("COM:POSE?", "POSE:"))
        if engage:
            # Clean end on rev 10: the firmware ramps its gain out at home and disarms with the reference kept.
            done = park(link, (a.out_ms + a.in_ms / 2) / 1000.0 + 3.0)
            cam.sup = None
            result["parked"] = dict(done)
            if done.get("reason") not in PARKED_KEPT or done.get("ref") != "1":
                raise RuntimeError("park did not keep the reference: " + str(done.get("reason")))
            if a.cue:
                # The frame counters of the run, and the pad against the engine count at home (the status at the
                # end of the slice was taken with the arms away from home and the cue still acting).
                record, cue_dirty = cue_end(link, result["cue"]["setup"], a.cue_skips)
                result["cue"].update(record, dirty=cue_dirty, clean=not cue_dirty)
                result["pad_residual_counts"] = int(done["pad"]) - int(done["pos"])
        else:
            link.mode = "keep"
            time.sleep(0.03)
            link.post(f"COM:DISARM {link.token} {link.arm_id}")
            done = link.wait(lambda r: r.get("state") == "0" and r.get("reason") == "DISARMED_REFERENCE_KEPT", what="disarm")
            result["disarmed"] = dict(done)
            link.mode = "idle"
            link.post("COM:STOP")
            time.sleep(0.3)
        # A residual is pulses the pad counter saw and the engine did not book: the motion ran, the arm is off by that many counts.
        result["status"] = "PASS_MOTION_COMPLETE" if result["pad_residual_counts"] == 0 else "MOTION_COMPLETE_PAD_RESIDUAL"
        # The firmware reshaped the motion: window clamp, IK limit, or (for a baked track, which is scaled to fit) the rate cap.
        pc = result["pose_counters"]
        dirty = {k: int(pc.get(k, 0)) for k in (("clamp", "lim", "sat") if a.m6p else ("clamp", "lim")) if int(pc.get(k, 0))}
        result["firmware_reshaped"] = dirty
        if dirty and result["status"] == "PASS_MOTION_COMPLETE":
            result["status"] = "MOTION_COMPLETE_NOT_CLEAN"
        if a.cue and result["cue"]["dirty"] and result["status"] == "PASS_MOTION_COMPLETE":
            result["status"] = "MOTION_COMPLETE_NOT_CLEAN"     # primes other than 1, or dups, held, clip, soft, bound, bad, skips
        if engage:
            # A gap, jump or rejoin means the firmware eased out and back in: part of the profile was attenuated.
            result["engagement"] = engagement(link, pc, t0 + 0.05)
            if not result["engagement"]["clean"] and result["status"] == "PASS_MOTION_COMPLETE":
                result["status"] = "MOTION_COMPLETE_NOT_CLEAN"
            if result.get("preroll", {}).get("events"):
                # A gap or rejoin while the home pose was streamed: the profile ran, the run is still not a clean one.
                result["engagement"]["preroll"] = {k: result["preroll"][k] for k in ("gaps", "jumps", "rejoins", "events")}
                result["engagement"]["clean"] = False
                if result["status"] == "PASS_MOTION_COMPLETE":
                    result["status"] = "MOTION_COMPLETE_NOT_CLEAN"
        if a.m6p:
            result["arm_reference_note"] = "camera arm figures are judged against the axis 0 track; only the home readings are valid for other arms"
    except (ParkOnly, InjectedStop):
        pass
    except Exception as e:  # noqa: BLE001
        result["error"] = str(e)
        if a.m6p and t0 is not None and "track" in dir():
            ts = time.perf_counter() - t0
            result["stop_time_s"] = ts
            result["stop_counts_host_estimate"] = [int(round(float(np.interp(ts, track["t"], track["counts"][:, i], left=0, right=0)))) for i in range(6)]
        if link:
            link.abort(str(e))
            time.sleep(0.6)
    finally:
        if cam:
            cam.sup = None
        if link:
            try:
                link.mode = "idle"
                unsettled = False
                if link.injected:
                    # The injected command was the stop of this run, also when an error overtook it: no COM:STOP
                    # below, no recovery. The field goes off below as after any stop, unless the firmware holds.
                    # The watch outlasts a park the firmware runs by itself when the command was not taken, so
                    # the field does not go off under moving arms. Only a firmware that is in no end state even
                    # then (still tracking or parking, or silent) is stopped below as any other run is.
                    result["status"] = "INJECTED_STOP_NOT_TAKEN"
                    outcome = injected_outcome(link, park_s=(a.out_ms + a.in_ms / 2) / 1000.0 + 3.0)
                    result["inject_stop"]["outcome"] = outcome
                    result["status"] = outcome["verdict"]
                    unsettled = outcome["fallback_stop"] = not outcome["settled"]
                if not engage or result["status"] == "BLOCKED" or unsettled:
                    link.post("COM:STOP")          # not after a clean rev 10 end: the park has disarmed and inhibited
                time.sleep(0.2)
                if a.isr_delay:
                    link.post("COM:ISRDELAY 0 0")
                    time.sleep(0.05)
                if latch_before:
                    link.post("COM:LATCHCAL {boundary} {band_before} {band_after} {upmethod}".format(**latch_before))
                    time.sleep(0.05)
                if engcal_before:
                    link.post("COM:ENGCAL {fresh} {tol} {src} {tvoff} {skipmax}".format(**engcal_before))
                    time.sleep(0.05)
                held_stop = False
                if engage:
                    try:
                        held_stop = link.wait(lambda r: True, what="status", even_if_stopped=True).get("state") == "9"
                    except Exception:  # noqa: BLE001 - no status: the field goes off as before
                        pass
                if not held_stop:
                    link.post("R14:FIELD=0")       # not at a held stop: field off turns HELD into FAULT and drops the reference
                time.sleep(0.5)
                result["final"] = dict(link.wait(lambda r: True, what="status", even_if_stopped=True))
                if link.injected and result["status"] != "INJECTED_STOP_NOT_TAKEN":
                    # The last word on held or fault is the last status of the run.
                    result["status"] = "INJECTED_STOP_HELD" if result["final"].get("state") == "9" else "INJECTED_STOP_FAULT"
                result["final_board"] = fields(link.ask("R14:STATUS", "R14:iox="))
                if limits and limits["source"] == "COM:RATEMAX?":
                    # rev 11 build 3: the largest |pad - engine count| the firmware saw in this run and when.
                    try:
                        result["pad_error_peak"] = fields(link.ask("COM:PERR?", "PERR:"))
                    except Exception:  # noqa: BLE001 - a record only
                        pass
                # rev 11 build 13: the pin count of every counted axis beside its booked count, and the record
                # of a stop on a pin count (nothing is asked of an older board).
                r14_pads.record_end(link.ask, result)
                result["recover_counts"] = int(result["final"]["pos"])
                if "pose_counters" not in result:
                    result["pose_counters"] = fields(link.ask("COM:POSE?", "POSE:"))
                if engage:
                    if "engagement" not in result and t0 is not None:
                        result["engagement"] = engagement(link, result["pose_counters"], t0 + 0.05)
                    if link.stalled:
                        result["inject_stall"]["done"] = link.stalled
                    try:
                        axes = read_axes(link)
                    except Exception as e:  # noqa: BLE001
                        axes = {"error": str(e)}
                    result["axes_final"] = axes
                    if held_stop:
                        result["held_stop"] = {"status": dict(result["final"]),
                                               "held": keyed(link.held_lines[-1]) if link.held_lines else None,
                                               "held_line": link.held_lines[-1] if link.held_lines else None}
                    if result["status"] == "BLOCKED" and (t0 is not None or rearming):
                        # The booked counts latched at the stop and how far each may be off, in place of want0..want5.
                        result["stop_counts_booked"], result["stop_uncertainty_counts"] = axes.get("stop"), axes.get("unc")
                        if held_stop:
                            result["recovery"] = ("HELD_REFERENCE_KEPT: field left on; --rearm-park eases every driven arm home, "
                                                  "--rearm-resume ramps back into a profile; both need the owner")
                        elif a.m6p:
                            result["recovery"] = "PER_AXIS_NEEDED: do not use the common-count --recover; needs the owner"
                elif a.m6p and result["status"] == "BLOCKED" and t0 is not None:
                    # Six arms stopped at six different counts; r14_track_run.py --recover moves all by one count and must not be used.
                    result["stop_counts_firmware_target"] = [int(result["pose_counters"].get(f"want{i}", 0)) for i in range(6)]
                    result["recovery"] = "PER_AXIS_NEEDED: do not use the common-count --recover; needs the owner"
                if t0 is not None:
                    cap = read_capture(link)
            except Exception as e:  # noqa: BLE001
                result["final_error"] = str(e)
            result["abort_reason"] = link.abort_reason if result["status"] == "BLOCKED" else None
            result["motion_started"] = t0 is not None
            result["pose_rejects"] = link.rejects
        if cam:
            import cv2
            for key, (angle, r, frame) in cam.extremes.items():
                cv2.imwrite(str(out / f"camera-{key}.jpg"), r14_armcam.annotate(frame, r, f"relative {angle:+.2f}", Camera.band))
            if cam.latest:
                cv2.imwrite(str(out / "camera-final.jpg"), r14_armcam.annotate(cam.latest[2], cam.latest[1], "final", Camera.band))
            for name, template in cam.templates.items():
                cv2.imwrite(str(out / f"template-{name}.png"), template)
            cam.close()
        if link:
            link.close()
        ctypes.windll.winmm.timeEndPeriod(1)
        if link and cam and t0 is not None and baseline is not None:
            try:
                result["measured"] = analyse(out, link, cam, a, profile, expected, t0, baseline, amp_pulses, shape, cap, z_um, counts,
                                             attenuated_spans(link.statuses, t0, link.park_t or math.inf) if engage else ())
            except Exception as e:  # noqa: BLE001
                import traceback
                result["analysis_error"] = traceback.format_exc()
            if a.arms and bases and expected_arm:
                try:
                    result["camera_arms"] = analyse_arms(out, cam, a, expected_arm, t0, duration, bases)
                except Exception:  # noqa: BLE001
                    import traceback
                    result["arms_analysis_error"] = traceback.format_exc()
            if eng_rows:
                with open(out / "engine.csv", "w", newline="") as f:
                    w = csv.writer(f)
                    keys = [k for k in eng_rows[0][1] if k != "window_s"]
                    w.writerow(["run_t_s", "window_s"] + keys)
                    for t, row in eng_rows:
                        w.writerow([f"{t:.2f}", f"{row['window_s']:.3f}"] + [row[k] for k in keys])
        result["files"] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in out.iterdir() if p.is_file()}
        (out / "result.json").write_text(json.dumps(result, indent=2))
        skip = ("files", "ik_table", "fingerprint", "version", "initial", "board_before", "board_armed", "final_board")
        print(json.dumps({k: v for k, v in result.items() if k not in skip}, indent=1))
    if result["status"] in ("PASS_MOTION_COMPLETE", "PASS_PARKED_REFERENCE_KEPT"):
        return 0
    if result["status"] in INJECT_EXIT:
        return INJECT_EXIT[result["status"]]
    return 2 if result["status"].startswith("MOTION_COMPLETE") or result["status"] == "PARKED_UNVERIFIED_HOME" else 1


if __name__ == "__main__":
    raise SystemExit(main())
