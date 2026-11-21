"""r14_stream_m0_bench.py: one UNATTENDED bench session of the stream of MOTOR 0 (rev 11 build 23), from field
on to field off, in the one order that keeps home home. It does what the safety gate of build 22 asked for in
writing: the field rail on and good BEFORE the reference, the reference declared ONCE and only at a home the
camera has just confirmed, the field kept on over all the runs (R14:FIELD=0 drops the reference, reason
REFERENCE_LOST_POWER, and COM:ARM needs the field: R14Commission.cpp power_ok / healthy), and at the end, or
at any stop, at least --settle seconds of rest and a read of R14:STATUS and COM:STATUS before R14:FIELD=0.

  camera     arm 0 against the view file: prints the distance from home. No board is opened.
  engine0    step 0 of a session: ONE small move by ENGINE 0 with the existing bench tool r14_pose_run.py (the
             pose sine of the build 13 entry: 5 degrees, 0.5 Hz, 8 s hold, mask 1, pin counter set 1). It first
             checks the camera and the board at rest and sends COM:ENGMODE 1 20 (poll mode; a reset loses it).
             That tool checks the camera, switches the field, declares its own reference and switches the field
             off again. Passed = PASS_MOTION_COMPLETE, drive residual 0, pin counters without a mismatch, camera
             home in the band. Its result.json is what `run --engine0-result` asks for.
  run        the session:
             1  the PC is quiet (no ninja, cmake, ctest, cl, link, msbuild, xtensa compiler)
             2  the board is the bench board, build 23 or later, poll mode (COM:ENGMODE 1 20), disarmed, every
                count 0, no doubt about the counts, no alarm, no pulse permission
             3  the engine-0 move of THIS boot of this build has passed (--engine0-result), not older than 30 min
             4  the camera sees arm 0 at home (--band, 0.15 degrees)
             5  R14:FIELD=1, wait for field_good_local=1 field_fault=0 (3 s)
             6  COM:REF <token> 1: the only reference of the session
             7  the steps of --steps, one r14_stream_m0.py run each. Before each: PC quiet. After each: exit 0,
                state=0 ref=1 pos=0 pad=0, alarms=0x00, field good, torque_q_all=1, camera home in the band.
             8  the end: --settle seconds of rest, R14:STATUS and COM:STATUS read and written, the camera, THEN
                R14:FIELD=0, and both read again.
             Anything that is not as written ends the session at once through 8, with COM:STOP first (inhibit),
             and leaves STOPPED.txt in --out. A session does not start while that file is there: no retry. It
             never declares a second reference, never runs a deliberate hard stop, never passes --limit.

The steps file: one run a line, "<label> <arguments of r14_stream_m0.py>", # for comments. Only --rate --n
--cycles --seconds --centred --ramp --pads-set --stop stream --stop-after are taken, and only inside the
bounds of an unattended run (UNATTENDED below); the whole file is judged before the board is opened.

Exit code 0: every step passed and the field is off. 1: stopped (STOPPED.txt) - STOP THE TESTING, read the
logs, report. 2: not started (nothing but queries was sent, or the field did not come up). 3: ended in order
before the last step because the PC was busy (no fault; the remaining steps are named in session.json).
"""
import argparse, json, re, secrets, shlex, subprocess, sys, time
from pathlib import Path

import r14_stream_m0 as m0

BENCH_SERIAL = "10:BD:A3:53:8C:0C"      # the bench board (COM10); the spare is 10:BD:A3:53:74:F0
MIN_BUILD = (11, 23)
OFF, FAULT, HELD = 0, 6, 9
BAND_DEG = 0.15                         # run8.sh of the build 13 runs; the owner's tolerance for home is 0.2
FIELD_WAIT_S, SETTLE_MIN_S, ENGINE0_MAX_AGE_S = 3.0, 1.0, 1800.0
BUSY = re.compile(r"ninja|cl\.exe|ctest|cmake|xtensa|msbuild|link\.exe", re.I)
# The bounds of a run nobody watches (bench plan of build 22/23). Tighter than the firmware, never wider.
UNATTENDED = {"n_max": 13888, "fast_rate": 250000, "fast_n": 2000, "fast_n_centred": 4000, "seconds_max": 20.0}
STEP_OPTIONS = ("--rate", "--n", "--cycles", "--seconds", "--centred", "--ramp", "--pads-set", "--stop", "--stop-after")
STOPS = (None, "stream")                # the ordered stop only: no hard stop, no heartbeat loss, in a run nobody watches
ENGINE0_ARGS = ["--manual-reference", "--axis-mask", "1", "--amp-deg", "5", "--hz", "0.5", "--hold", "8", "--rate", "200000",
                "--interp", "--interval-ms", "15", "--stream-ms", "10", "--lp-hz", "40", "--lead-ms", "0", "--cam-every", "1",
                "--pads-set", "1"]


SIX_LATCH = ("COM:ARM clocks the one torque latch of ALL SIX drives (R14Hardware.cpp r14_hardware_torque_clock, model reason "
             "ARMING_ALL_SIX_TORQUE): motors 1-5 are enabled, without a pulse, while motor 0 runs. The board has no way to enable "
             "drive 0 alone. That needs the word of the owner: --owner-accepts-six-torque-latch")


class Refused(Exception):
    """Not started: nothing that changes the board was sent."""


class Stop(Exception):
    """The session ends here, through the end sequence, with STOPPED.txt."""


def parse_steps(text):
    """[(label, argv)] of a steps file, every line inside the bounds of an unattended run; Refused otherwise."""
    steps, seen = [], set()
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"): continue
        words = shlex.split(line)
        label, argv = words[0], words[1:]
        if not re.fullmatch(r"[A-Za-z0-9._-]+", label) or label in seen: raise Refused("label not usable or used twice: " + label)
        seen.add(label)
        for w in argv:
            if w.startswith("--") and w not in STEP_OPTIONS: raise Refused("%s: %s is not for an unattended session" % (label, w))
        try:
            a = m0.parser().parse_args(["--port", "X", "--out", "X"] + argv)
        except SystemExit:
            raise Refused("%s: arguments not understood: %s" % (label, " ".join(argv)))
        if a.stop not in STOPS: raise Refused("%s: --stop %s is not for an unattended session (a hard stop drops the reference)" % (label, a.stop))
        if a.cycles is None:
            if a.seconds is None: raise Refused(label + ": --cycles or --seconds")
            a.cycles = max(1, int(a.seconds * a.rate / (2 * abs(a.n))))
        why = m0.refusal(a.rate, a.n, a.cycles, bool(a.centred), a.ramp, m0.LIMIT_DEFAULT)
        if why: raise Refused("%s: the firmware would refuse it (%s)" % (label, why))
        if abs(a.n) > UNATTENDED["n_max"]: raise Refused(label + ": n above 13888")
        if a.rate > UNATTENDED["fast_rate"] and abs(a.n) > (UNATTENDED["fast_n_centred"] if a.centred else UNATTENDED["fast_n"]):
            raise Refused("%s: above 250000 pulses/s the motor does not follow: n at most 2000, centred 4000" % label)
        seconds = m0.expected_seconds(a.rate, a.n, a.cycles, a.ramp)
        if seconds > UNATTENDED["seconds_max"]: raise Refused("%s: %.1f s, a run is at most 20 s" % (label, seconds))
        steps.append((label, argv))
    if not steps: raise Refused("no steps")
    return steps


def pc_busy():
    """The name of a build or test process running on this PC, None when quiet."""
    try:
        out = subprocess.run(["tasklist"], capture_output=True, text=True, timeout=20).stdout
    except Exception as e:  # noqa: BLE001 - not knowing is busy
        return "tasklist failed: %s" % e
    hit = BUSY.search(out)
    return hit.group(0) if hit else None


def camera_home(view_path, index=1, frames=60):
    """Arm 0 against the view: {deg, noise_deg, seen}; deg is None when the arm is not seen."""
    import cv2, numpy as np
    import r14_armcam
    view = json.loads(Path(view_path).read_text())
    c = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    try:
        c.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")); c.set(cv2.CAP_PROP_FRAME_WIDTH, 1280); c.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        for _ in range(40): c.read()
        got = [c.read() for _ in range(frames)]
    finally:
        c.release()
    ang = [r14_armcam.arm_angle(f, tuple(view["band"])) if ok else None for ok, f in got]
    a = np.array([x[0] for x in ang if x])
    if not len(a): return {"deg": None, "noise_deg": None, "seen": 0.0}
    return {"deg": float((np.median(a) - view["home_raw_deg"]) / view["scale"]), "noise_deg": float(a.std() / view["scale"]),
            "seen": len(a) / float(frames), "raw_deg": float(np.median(a))}


def camera_fault(c, band):
    """Why this camera reading is not 'arm 0 at home', None when it is."""
    if not c or c.get("deg") is None: return "the camera does not see arm 0"
    if c.get("seen", 0) < 0.9: return "the camera sees arm 0 in %.0f %% of the frames only" % (100 * c.get("seen", 0))
    if (c.get("noise_deg") or 0) > 0.15: return "the camera reading is not steady (%.3f deg)" % c["noise_deg"]
    if abs(c["deg"]) > band: return "arm 0 is %+.3f deg from home, the band is %.2f" % (c["deg"], band)
    return None


def engine0_fault(result, now_utc, band=BAND_DEG, max_age=ENGINE0_MAX_AGE_S, boot_time_us=None, build=None):
    """Why this result.json of r14_pose_run.py is not a passed engine-0 move of this boot, None when it is."""
    import calendar
    if not isinstance(result, dict): return "no result of the engine-0 move"
    if result.get("status") != "PASS_MOTION_COMPLETE": return "engine-0 move: status %s" % result.get("status")
    if result.get("error") or result.get("abort_reason"): return "engine-0 move: %s" % (result.get("error") or result.get("abort_reason"))
    if result.get("axis_mask") != 1: return "engine-0 move: mask %s, not motor 0 alone" % result.get("axis_mask")
    if not result.get("motion_started"): return "engine-0 move: nothing moved"
    if result.get("pad_residual_counts") != 0: return "engine-0 move: drive residual %s, not 0" % result.get("pad_residual_counts")
    pads = result.get("pads") or {}
    if any(v not in (0, None) for v in pads.get("diff", [1])): return "engine-0 move: DISAGREEMENT between booked count and pin pulse counter %s" % pads.get("diff")
    if any(v not in (0, None) for v in (pads.get("pin") or [1])[1:]): return "engine-0 move: a pin counter of axes 1-5 is not 0: %s" % pads.get("pin")
    if int((result.get("pad_error_peak") or {}).get("bad", 1)) != 0: return "engine-0 move: pin counter stop recorded"
    if pads.get("record") or pads.get("mismatch_axes") or pads.get("unread") or result.get("pad_mismatch_stop") or result.get("pad_mismatch_unstopped"):
        return "engine-0 move: DISAGREEMENT between booked count and pin pulse counter on record: %s" % (pads.get("record") or pads.get("mismatch_axes") or pads.get("unread"))
    made = tuple(pads.get("build") or ())
    if made < MIN_BUILD: return "engine-0 move: made on build %s, not on build 23" % (list(made),)
    if build is not None and made != tuple(build): return "engine-0 move: made on build %s, the board is %s" % (list(made), list(build))
    rel = (result.get("camera_after") or {}).get("relative_deg")
    if rel is None or abs(rel) > band: return "engine-0 move: camera home after it %s deg" % rel
    try:
        t = calendar.timegm(time.strptime(result["utc"], "%Y-%m-%dT%H:%M:%SZ"))
    except Exception:  # noqa: BLE001
        return "engine-0 move: no time in the result"
    age = now_utc - t
    if age < 0 or age > max_age: return "engine-0 move: %.0f s old, at most %.0f" % (age, max_age)
    # The move must be of this boot: the board has been up longer than the result is old.
    if boot_time_us is not None and boot_time_us / 1e6 < age: return "engine-0 move: made before the last reset of the board"
    return None


def board_rest_fault(st, drv, build):
    """Why the board is not at rest for a new reference, None when it is. st, drv: rows of COM:STATUS, R14:STATUS."""
    if (int(build.get("rev", 0)), int(build.get("build", 0))) < MIN_BUILD: return "rev %s build %s: this session needs build 23" % (build.get("rev"), build.get("build"))
    if "dirty" in build.get("commit", ""): return "the firmware was built from a changed tree: " + build.get("commit", "")
    state = int(st["state"])
    if state == FAULT: return "the board stands in a fault (%s): after a hard stop the owner sets home by hand" % st.get("reason")
    if state != OFF: return "state %s (%s), not disarmed" % (st["state"], st.get("reason"))
    if any(int(st[k]) for k in ("pos", "target", "pad", "goal", "span")): return "a count is not 0: " + str({k: st[k] for k in ("pos", "target", "pad", "goal", "span")})
    if st.get("exact", "1") != "1" or st.get("away", "0") != "0" or st.get("reason") == "RETURNED_UNVERIFIED_HOME":
        return "the last stop left the counts in doubt (%s): the owner sets home by hand" % st.get("reason")
    if st.get("raw_estop") != "0": return "the E-stop input is in"
    if st.get("ready") != "1": return "board not ready"
    if drv.get("alarms") != "0x00": return "drive alarm " + str(drv.get("alarms"))
    if drv.get("pulse_enable") != "0": return "pulse permission on at rest"
    if drv.get("iox") != "1" or drv.get("adc") != "1" or drv.get("fresh") != "1": return "board inputs not good: " + str(drv)
    return None


def field_good(drv):
    return drv.get("field_good_local") == "1" and drv.get("field_fault") == "0"


def after_step_fault(st, drv):
    """Why the board is not as a passed run leaves it, None when it is."""
    if int(st["state"]) != OFF or st.get("ref") != "1": return "state %s ref %s (%s) after the run" % (st["state"], st.get("ref"), st.get("reason"))
    if int(st["pos"]) or int(st["pad"]) or int(st["target"]): return "not home after the run: pos %s pad %s target %s" % (st["pos"], st["pad"], st["target"])
    if st.get("exact", "1") != "1" or st.get("away", "0") != "0": return "counts in doubt after the run"
    if st.get("mask") != "1": return "mask %s" % st.get("mask")
    if drv.get("alarms") != "0x00": return "drive alarm " + str(drv.get("alarms"))
    if not field_good(drv): return "field not good: " + str(drv)
    if drv.get("torque_q_all") != "1": return "torque lost"
    if drv.get("pulse_enable") != "0": return "pulse permission on after the run"
    return None


def find_port(port):
    from serial.tools.list_ports import comports
    ports = [p for p in comports() if p.vid == 0x303a and p.pid == 0x1001 and p.serial_number == BENCH_SERIAL]
    if len(ports) != 1: raise Refused("the bench board %s is not there exactly once: %s" % (BENCH_SERIAL, [p.device for p in ports]))
    if port and port.upper() != ports[0].device.upper(): raise Refused("%s is not the bench board (that is %s)" % (port, ports[0].device))
    return ports[0].device


def run_step(port, out, label, argv):
    """One r14_stream_m0.py run in a process of its own -> (exit code, its record, its console text)."""
    cmd = [sys.executable, str(Path(m0.__file__).resolve()), "--port", port, "--out", str(out), "--label", label] + list(argv)
    p = subprocess.run(cmd, capture_output=True, text=True)
    rec = {}
    try: rec = json.loads((Path(out) / (label + ".json")).read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        pass
    return p.returncode, rec, (p.stdout + p.stderr).strip()


class Deps:
    """What a session touches; the tests give their own."""
    def __init__(self, a):
        self.a = a
    def open(self, port, log): return m0.Board(port, log)
    def camera(self): return camera_home(self.a.view, self.a.camera_index)
    def busy(self): return pc_busy()
    def step(self, port, out, label, argv): return run_step(port, out, label, argv)
    def sleep(self, s): time.sleep(s)
    def utc(self): return time.time()


def session(a, d):
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    rec = {"started": time.strftime("%Y-%m-%d %H:%M:%S"), "steps": [], "band_deg": a.band, "settle_s": a.settle}
    marker = out / "STOPPED.txt"
    log = open(out / "session.log", "a", encoding="utf-8")
    def note(text):
        line = "%s %s" % (time.strftime("%H:%M:%S"), text); log.write(line + "\n"); log.flush(); print(line, flush=True)
    def save():
        with open(out / "session.json", "w", encoding="utf-8") as f: json.dump(rec, f, indent=1)
    board = None; field_on = False; code = 0
    def ask_both(b, key):
        drv = m0.row(b.ask("R14:STATUS", "R14:iox=")); st = m0.row(b.ask("COM:STATUS", "COM:state"))
        rec[key] = {"drive": drv, "status": st}
        return st, drv
    try:
        try:
            # 0: what needs no board
            if marker.exists(): raise Refused("STOPPED.txt stands in %s: the last session stopped. Read it; no retry" % out)
            if not a.owner_accepts_six_torque_latch: raise Refused(SIX_LATCH)
            if a.settle < SETTLE_MIN_S: raise Refused("--settle below 1 s")
            if a.band > 0.2: raise Refused("--band above the owner's 0.2 degrees")
            steps = parse_steps(Path(a.steps).read_text(encoding="utf-8"))
            rec["plan"] = [[l, v] for l, v in steps]
            try: e0 = json.loads(Path(a.engine0_result).read_text(encoding="utf-8"))
            except Exception as e:  # noqa: BLE001
                raise Refused("no result of the engine-0 move (--engine0-result): %s" % e)
            busy = d.busy()
            if busy: raise Refused("the PC is busy (%s): no bench motion" % busy)
            # 2: the board at rest (queries only)
            board = d.open(a.port, log)
            board.pump(0.3)
            build = m0.row(board.ask("COM:BUILD?", "BUILD:")); rec["build"] = build
            st, drv = ask_both(board, "before")
            why = board_rest_fault(st, drv, build)
            if why: raise Refused(why)
            mode = m0.row(board.ask("COM:ENGMODE?", "ENGMODE:")); rec["engmode"] = mode
            if (mode.get("mode"), mode.get("entry")) != ("1", "20"): raise Refused("engine 0 is not in poll mode (COM:ENGMODE 1 20): " + str(mode))
            # 3: engine 0 of this boot has moved the motor and come back exact
            why = engine0_fault(e0, d.utc(), a.band, boot_time_us=int(st.get("time_us", 0)), build=(int(build["rev"]), int(build["build"])))
            if why: raise Refused(why)
            # 4: the camera, before anything is switched
            cam = d.camera(); rec["camera_before"] = cam
            why = camera_fault(cam, a.band)
            if why: raise Refused(why + ": no reference")
        except Refused as e:
            rec["refused"] = str(e); note("NOT STARTED: " + str(e)); code = 2
            return code
        # 5: field on and good
        note("camera home %+.3f deg; R14:FIELD=1" % cam["deg"])
        board.post("R14:FIELD=1"); field_on = True
        waited = 0.0
        while True:
            board.pump(0.05)
            drv = m0.row(board.ask("R14:STATUS", "R14:iox="))
            if field_good(drv): break
            if waited >= FIELD_WAIT_S:
                rec["field"] = drv; code = 2
                raise Stop("the field rail did not come up in %.0f s: %s" % (FIELD_WAIT_S, drv))
            d.sleep(0.1); waited += 0.1
        rec["field"] = drv
        if drv.get("alarms") != "0x00": raise Stop("drive alarm with the field on: " + str(drv.get("alarms")))
        # 6: the one reference of the session, at the home the camera has just confirmed
        token = secrets.randbelow(0x7FFFFFFE) + 1
        line = board.ask("COM:REF %d 1" % token, "COM:", 1.0)
        if "ACCEPT" not in line: raise Stop("COM:REF: " + line)
        d.sleep(0.2)
        st, drv = ask_both(board, "referenced")
        if not (st.get("ref") == "1" and st.get("token") == str(token) and st.get("mask") == "1" and int(st["state"]) == OFF
                and not int(st["pos"]) and not int(st["pad"]) and field_good(drv)):
            raise Stop("not referenced at 0 with the field good: %s %s" % (st, drv))
        note("referenced at camera home, token %d" % token)
        # 7: the runs; the field stays on, the reference is never declared again
        for i, (label, argv) in enumerate(steps):
            busy = d.busy()
            waited = 0.0
            while busy and waited < a.quiet_wait:
                d.sleep(5.0); waited += 5.0; busy = d.busy()
            if busy:
                rec["not_run"] = [l for l, _ in steps[i:]]; code = 3
                note("PC busy (%s): ending in order before %s" % (busy, label)); break
            board.close(); board = None
            note("step %s: %s" % (label, " ".join(argv)))
            rc, srec, text = d.step(a.port, out, label, argv)
            note("  " + (text.splitlines()[-1] if text else "(no output)"))
            row = {"label": label, "argv": list(argv), "rc": rc, "ok": bool(srec.get("ok")), "why": srec.get("why"), "summary": srec.get("summary")}
            rec["steps"].append(row); save()
            board = d.open(a.port, log); board.pump(0.2)
            if rc != 0: raise Stop("step %s ended with exit %d: %s" % (label, rc, srec.get("why")))
            st, drv = ask_both(board, "after_" + label); row["status"] = st; row["drive"] = drv
            why = after_step_fault(st, drv)
            if why: raise Stop("after step %s: %s" % (label, why))
            if st.get("token") != str(token): raise Stop("after step %s: the reference is not the one of this session" % label)
            cam = d.camera(); row["camera"] = cam
            why = camera_fault(cam, a.band)
            if why: raise Stop("after step %s: %s" % (label, why))
            note("  home %+.3f deg, alarms %s, torque %s" % (cam["deg"], drv.get("alarms"), drv.get("torque_q_all")))
        if code == 0: note("all %d steps passed" % len(steps))
    except Stop as e:
        code = code or 1; rec["stopped"] = str(e); note("STOP: " + str(e))
    except Exception as e:  # noqa: BLE001 - anything unforeseen is a stop
        code = 1; rec["stopped"] = "error: %r" % (e,); note("STOP: error: %r" % (e,))
    finally:
        # 8: the end. Inhibit first when stopped; rest; read; only then the field off.
        if field_on:
            try:
                if board is None: board = d.open(a.port, log); board.pump(0.2)
                if code == 1:
                    board.post("COM:STOP"); board.pump(0.3)
                d.sleep(a.settle)
                st, drv = ask_both(board, "before_field_off")
                note("before field off: state=%s ref=%s pos=%s pad=%s reason=%s alarms=%s torque=%s field_good=%s" % (
                    st.get("state"), st.get("ref"), st.get("pos"), st.get("pad"), st.get("reason"), drv.get("alarms"), drv.get("torque_q_all"), drv.get("field_good_local")))
                if code in (0, 3) and rec["steps"] and after_step_fault(st, drv):
                    code = 1; rec["stopped"] = "before field off: " + str(after_step_fault(st, drv)); note("STOP: " + rec["stopped"])
                    board.post("COM:STOP"); board.pump(0.3)
                try: rec["camera_end"] = d.camera()
                except Exception as e:  # noqa: BLE001
                    rec["camera_end"] = {"error": str(e)}
                board.post("R14:FIELD=0"); board.pump(0.3); d.sleep(0.5)
                st, drv = ask_both(board, "after_field_off")
                note("field off: state=%s ref=%s reason=%s field_good=%s" % (st.get("state"), st.get("ref"), st.get("reason"), drv.get("field_good_local")))
            except Exception as e:  # noqa: BLE001
                code = 1; rec["end_error"] = repr(e); note("STOP: the end sequence failed: %r - the field may still be ON" % (e,))
        if board is not None:
            try: board.close()
            except Exception:  # noqa: BLE001
                pass
        if code == 1 or (code == 2 and field_on):
            marker.write_text("%s\n%s\nThe session stopped. Inhibit is asserted, the motor is where it stood. No retry, no new reference: "
                              "read session.log and the logs of the last step, report.\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), rec.get("stopped") or rec.get("end_error")), encoding="utf-8")
        rec["exit"] = code; rec["ended"] = time.strftime("%Y-%m-%d %H:%M:%S"); save(); log.close()
    return code


def engine0(a):
    """Step 0: the engine-0 move with r14_pose_run.py, as on build 13. -> exit code; the result is <out>/<label>/result.json."""
    out = Path(a.out) / a.label
    if out.exists(): raise SystemExit("%s exists: one engine-0 move, one folder" % out)
    if (Path(a.out) / "STOPPED.txt").exists(): raise SystemExit("STOPPED.txt stands in %s: no retry" % a.out)
    if not a.owner_accepts_six_torque_latch: raise SystemExit(SIX_LATCH)
    busy = pc_busy()
    if busy: raise SystemExit("the PC is busy (%s): no bench motion" % busy)
    try: port = find_port(a.port)
    except Refused as e: raise SystemExit(str(e))
    cam = camera_home(a.view, a.camera_index)
    why = camera_fault(cam, a.band)
    print("camera before: %s" % cam, flush=True)
    if why: raise SystemExit(why + ": no engine-0 move")
    Path(a.out).mkdir(parents=True, exist_ok=True)
    # The board at rest, build 23, and engine 0 in poll mode (a reset returns it to interrupt mode).
    with open(Path(a.out) / (a.label + ".board.log"), "w", encoding="utf-8") as log:
        b = m0.Board(port, log)
        try:
            b.pump(0.3)
            build = m0.row(b.ask("COM:BUILD?", "BUILD:"))
            drv = m0.row(b.ask("R14:STATUS", "R14:iox=")); st = m0.row(b.ask("COM:STATUS", "COM:state"))
            why = board_rest_fault(st, drv, build)
            if why: raise SystemExit(why + ": no engine-0 move")
            mode = m0.row(b.ask("COM:ENGMODE 1 20", "ENGMODE:", 1.5))
            if (mode.get("ok"), mode.get("mode"), mode.get("entry")) != ("1", "1", "20"): raise SystemExit("COM:ENGMODE 1 20 not taken: %s" % mode)
            print("board: rev %s build %s commit %s, poll mode entry 20" % (build.get("rev"), build.get("build"), build.get("commit")), flush=True)
        finally:
            b.close()
    tool = Path(__file__).resolve().parent / "r14_pose_run.py"
    cmd = [sys.executable, str(tool), "--out", str(out), "--view", a.view, "--camera-index", str(a.camera_index)] + ENGINE0_ARGS
    with open(Path(a.out) / (a.label + ".console.log"), "w", encoding="utf-8") as f:
        rc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, cwd=str(tool.parent)).returncode
    try: result = json.loads((out / "result.json").read_text(encoding="utf-8"))
    except Exception as e:  # noqa: BLE001
        result = None; print("no result.json: %s" % e)
    why = engine0_fault(result, time.time(), a.band) or (None if rc == 0 else "r14_pose_run.py exit %d" % rc)
    if not why:
        # The pose tool judges the camera against its own reading before the move; home is judged here against the view.
        cam = camera_home(a.view, a.camera_index); print("camera after: %s" % cam, flush=True)
        why = camera_fault(cam, a.band)
    print("engine-0 move: %s" % ("PASS residual 0, home %+.3f deg" % result["camera_after"]["relative_deg"] if not why else "FAIL " + why), flush=True)
    if why:
        (Path(a.out) / "STOPPED.txt").write_text("%s\nengine-0 move: %s\nNo retry, no new reference: read %s, report.\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), why, out), encoding="utf-8")
    return 0 if not why else 1


def parser():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="what", required=True)
    def common(q):
        q.add_argument("--view", required=True, help="camera view file (views/view-m05.json of the bench notes)")
        q.add_argument("--camera-index", type=int, default=1)
        q.add_argument("--band", type=float, default=BAND_DEG, help="home band of arm 0 in degrees (at most 0.2)")
    c = sub.add_parser("camera"); common(c)
    e = sub.add_parser("engine0"); common(e)
    e.add_argument("--out", required=True); e.add_argument("--label", default="engine0"); e.add_argument("--port", default=None)
    r = sub.add_parser("run"); common(r)
    r.add_argument("--out", required=True); r.add_argument("--port", default=None)
    r.add_argument("--steps", required=True)
    r.add_argument("--engine0-result", required=True, help="result.json of the engine-0 move of this boot (engine0)")
    r.add_argument("--settle", type=float, default=2.0, help="seconds of rest before R14:FIELD=0 (at least 1)")
    r.add_argument("--quiet-wait", type=float, default=300.0, help="seconds to wait for a busy PC before a step")
    for q in (e, r):
        q.add_argument("--owner-accepts-six-torque-latch", action="store_true",
                       help="the owner has said that torque on all six drives, with pulses on motor 0 alone, is accepted for this session")
    return p


def main(argv=None):
    a = parser().parse_args(argv)
    if a.band > 0.2: raise SystemExit("--band above the owner's 0.2 degrees")
    if a.what == "camera":
        c = camera_home(a.view, a.camera_index); why = camera_fault(c, a.band)
        print("arm 0: %s -> %s" % (c, "HOME" if not why else why)); return 0 if not why else 1
    if a.what == "engine0":
        return engine0(a)
    try:
        a.port = find_port(a.port)
    except Refused as e:
        print("NOT STARTED: %s" % e); return 2
    return session(a, Deps(a))


if __name__ == "__main__":
    sys.exit(main())
