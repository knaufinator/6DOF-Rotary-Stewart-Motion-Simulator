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

Build 24, the proof of what the DRIVE does (r14_stream_m0_driveproof.steps); all of it off unless a step or
the command asks for it, so the ladder of build 23 runs as it did:
  --rate-back R, --hold-ms T   in a step: the legs back at R, T ms without a pulse at the end of every leg.
                    The board must be build 24. Above 250 000 pulses/s (either rate) n stays at most 2000;
                    a step with holds of 500 ms or more may go to n 3900 (MODEL: the command the drive filter
                    passes on stays under 80 % of the motor ceiling up to there; logs-b24/model/drive_model.txt).
  --camera          in a step: the camera reads arm 0 while the step runs (the view and index of the session).
  --drive-status    in a step: R14:STATUS while armed before the open, at every poll of the stream, at its end.
  --plateau-ref L   in a step with holds: its far end is judged against the far end the camera read in the
                    earlier step L (same n, same hold, at most 250 000 pulses/s, with --camera).
  --quiet-python    on the command: a python process on this PC that is not this session, one of its children
                    or one of its parents counts as "the PC is busy" too.
Build 27, the slow full swing of motor 0 (bench notes, not in the repository); off unless asked for:
  --swing           on the command: steps may carry --limit, and every step must be a swing step: one cycle,
                    not centred, no ramp, no other rate back, --rate at most 20000, --hold-ms 1000 or more,
                    --limit equal to |n|. |n| at most 28472 (41 degrees) on build 24..26 (the firmware's pin
                    counter bound is 29000 there) and at most 40972 (59 degrees, 694 pulses inside the owner's 60
                    degrees = 41666) on build 27 or later. --camera only up to |n| 10417 (15 degrees): further out
                    the arm leaves what the camera fit can read (view band), and a hold not read is a FINDING.
  --allow-python P  with --quiet-python (repeatable): a python process whose command line runs exactly the
                    script P (an absolute path) is not counted as busy: the camera hub and the overlay stream of
                    the full swing. The pids and command lines allowed are written in session.json.
  R14_CAMHUB=<ring> in the environment: every camera read of the session and its steps goes through the camera
                    hub (r14_camsrc.py), which owns the camera; a stale hub raises and stops the step.
  R14_STATUS_JSON=<file> in the environment: the session and its steps write their state there (atomic replace)
                    for the overlay stream; a failed write is ignored.
Bench gear 1 (branch bench-gear1, 2026-11-22: all six drives Pn98 = 1, electronic gear 1:1, 1388.889 pulses per arm
degree; the firmware still assumes 694.444 and is NOT told: DRIVE:gear=1 would make R14 refuse every run on 26c):
  --pulses-per-deg P   on engine0 and run: 694.444 (default, as before) or 1388.889. run hands it to every step
                    (r14_stream_m0.py --pulses-per-deg), so the camera's expected far end, the guard envelope and
                    the drift in pulses use it; a step line may not carry it. App steps are refused unless P is
                    694.444 (the app knows gear 2/1 only). engine0 (build 31): r14_pose_run.py --gear G of P, which
                    converts at that gear and refuses a board at another (r14_gear.agree); the view is used as it
                    is (bench-gear1 handed it a copy scaled by 694.4445 / P instead). Build 30+: every step's
                    r14_stream_m0.py takes the board's gear (r14_gear.board) and refuses a P of another gear.
                    Swing bounds (build 31): 60 degrees (41666 / 83333 pulses at gear 2 / 1), camera 15 degrees.
  --amp-deg A       on engine0: the amplitude of the engine-0 sine in degrees at the gear (pulses / P), 0 < A <= 5,
                    default 5 (as before). A 2 (1389 pulses) is the gear-neutral entry move: the camera supervision
                    of r14_pose_run.py (deviation 1.5 image deg, angle limit A x scale + 2) passes a drive at
                    either gear, and its camera fit (measured.camera.over_command, image deg per command deg)
                    tells the gear: about 1.21 at gear 2/1 (MEASURED 2026-11-22 05:37), about 0.6 at gear 1/1.
  --scale-check, --poll-s   in a step (r14_stream_m0.py): see there.
  --max-poll-hz H   on run: every step's status polls per second, (1 + drive-status) / poll-s, must be H or less
                    (build 26c: 4). Off by default.
  --cpu-max PCT     on engine0 and run: the PC is busy too when the whole CPU load, averaged over 2 s, is above PCT
                    per cent (psutil). Asked wherever the PC is asked (before the engine-0 move, before the session,
                    before every step). Off by default. Not knowing the load is busy.
  --allow-python P  (as before) also matches a python process started with a RELATIVE script path whose working
                    directory makes it P (psutil cwd; the camhub of --mode 60 runs as "camhub.py"); a process
                    whose working directory cannot be read is not allowed.
A step that ends with exit 3 has its counts right and a camera reading beyond the band (r14_stream_m0.CAMERA):
a FINDING. The session stops there as at any stop (inhibit, rest, field off, STOPPED.txt): no new reference.

Exit code 0: every step passed and the field is off. 1: stopped (STOPPED.txt) - STOP THE TESTING, read the
logs, report. 2: not started (nothing but queries was sent, or the field did not come up). 3: ended in order
before the last step because the PC was busy (no fault; the remaining steps are named in session.json).
"""
import argparse, json, os, re, secrets, shlex, subprocess, sys, time
from pathlib import Path

import r14_stream_m0 as m0
import r14_gear   # build 31: the one source of pulses per degree and of the travel limit

BENCH_SERIAL = os.environ.get("STEWART_BOARD_SERIAL", "")   # the bench board's USB serial (local setting, never committed)
MIN_BUILD = (11, 23)
OFF, FAULT, HELD = 0, 6, 9
BAND_DEG = 0.15                         # run8.sh of the build 13 runs; the owner's tolerance for home is 0.2
FIELD_WAIT_S, SETTLE_MIN_S, ENGINE0_MAX_AGE_S = 3.0, 1.0, 1800.0
BUSY = re.compile(r"ninja|cl\.exe|ctest|cmake|xtensa|msbuild|link\.exe", re.I)
# The bounds of a run nobody watches (bench plan of build 22/23). Tighter than the firmware, never wider.
UNATTENDED = {"n_max": 13888, "fast_rate": 250000, "fast_n": 2000, "fast_n_centred": 4000, "seconds_max": 20.0}
# Build 24, a step with holds: the bursts are apart, so above 250000 pulses/s n may go to 3900 (MODEL, see the head).
PLATEAU = {"hold_ms": 500, "fast_n": 3900}
STEP_OPTIONS = ("--rate", "--n", "--cycles", "--seconds", "--centred", "--ramp", "--pads-set", "--stop", "--stop-after",
                "--rate-back", "--hold-ms", "--camera", "--drive-status", "--plateau-ref", "--scale-check", "--poll-s")
PYTHON = re.compile(r"^(python[\d.]*w?|py)\.exe$", re.I)
# Build 27 swing (--swing): the slow full swing of motor 0. Never wider than the firmware or the owner's 60 degrees.
SWING = {"n_max_counter": 28472, "n_max_wide": 40972, "wide_build": (11, 27), "rate_max": 20000, "hold_min_ms": 1000,
         "camera_n_max": 10417, "owner_bound": 41666}
SWING_OPTIONS = STEP_OPTIONS + ("--limit",)
SWING_CAMERA_DEG = 15.0                 # build 31: the camera's 15 degrees (10417 at gear 2) at the gear of the session
STOPS = (None, "stream")                # the ordered stop only: no hard stop, no heartbeat loss, in a run nobody watches
ENGINE0_AMP_MAX = 5.0                   # bench-gear1 --amp-deg: never above the entry move of before
ENGINE0_ARGS = ["--manual-reference", "--axis-mask", "1", "--amp-deg", "5", "--hz", "0.5", "--hold", "8", "--rate", "200000",
                "--interp", "--interval-ms", "15", "--stream-ms", "10", "--lp-hz", "40", "--lead-ms", "0", "--cam-every", "1",
                "--pads-set", "1"]


SIX_LATCH = ("COM:ARM clocks the one torque latch of ALL SIX drives (R14Hardware.cpp r14_hardware_torque_clock, model reason "
             "ARMING_ALL_SIX_TORQUE): motors 1-5 are enabled, without a pulse, while motor 0 runs. The board has no way to enable "
             "drive 0 alone. That needs the word of the owner: --owner-accepts-six-torque-latch")


# Build 25: a step of the app as the game-to-motor-0 bridge ("<label> app ..."): the session closes its handle,
# <bench dir>\game-ai-500k\bench\bench_app_run.py starts the app (its R14 output opens COM10 by name, arms,
# streams COM:RAW into COM:STREAM LIVE src 1, ends in order, closes COM10), then the session reopens COM10 and
# makes the checks of every step plus pin_other. The session's own token is handed to the app (it never declares
# a reference). --padsel 1|2 is sent by the session before the hand-over.
# pps-game-live: the live runner (<bench dir>\game-ai-500k\live\bench_app_live.py): the same app step plus
# the LIVE arming gate (plugin LIVE and >= 50 samples/s reaching the app's R14 link for 3 s before r14_arm), LFS with
# the in-car driver camera, the camhub camera watchdog (R14_CAMHUB) and --rec (raw camera + game recorder).
# pps-game-live26 (build 26b, BUILD-LIVE26.md): the runner of live26\ (app build-app-26, expect_build exactly {26}).
# The firmware an app step may meet is named on the command line (--fw-build N --fw-commit C): the session refuses a
# board that answers anything else and hands the same pair to the runner, which checks the app's BUILD line again.
# Around every step COM:LINK? (rx, rxdrop of build 26) is read before the hand-over and after the reopen.
# The bench runners live outside the repository, under STEWART_BENCH_DIR (default: ./bench-local).
BENCH_DIR = Path(os.environ.get("STEWART_BENCH_DIR", "bench-local"))
BENCH_APP = BENCH_DIR / "game-ai-500k" / "live26" / "bench_app_live.py"
# bench-g31 FIX5: the motor-0 game runner of build 31 at drive gear 1/1 (app-g31, expect_build 31, expect_gear 1, the
# board's scale and limit, camera guard through camhub). A session at gear 1 (--pulses-per-deg 1388.889) runs its app
# steps with it, and only on a board named --fw-build 31 or later; gear 2 sessions keep BENCH_APP as before.
BENCH_APP_G1 = BENCH_DIR / "bench-g31" / "game-g31" / "bench_app_g31.py"
# Build 33: the gear-1 game runner of build 33 (app-g33, COM:LIVECFG), made by
# six-motor\g33\rig\make_rig_runner_g33.py from bench_app_g31.py; a session named --fw-build 33 or later runs its app steps with it.
BENCH_APP_G33 = BENCH_DIR / "six-motor" / "g33" / "rig" / "bench_app_g33.py"
LIVECFG_HARD = (10000, 10000, 50000)    # build 33 r14m0::kLiveW20Hard / kLiveAccHard / kLiveW100Hard
# Build 33, RIG33 (--sustain33, owner present): the sustained legs of motor 0 at gear 1. Never wider than the firmware.
SUSTAIN33 = {"n_max": 41666, "seconds_max": 30.0, "early_cycles_n_max": 76000}
APP_RUNNER = {"gear": 2}                # set by session(): the drive gear of the session's app steps
APP_LIMIT_MAX = 13888                   # the first gate's window for a LIVE run (FW_PATH R3)
LINK_BUILD = (11, 26)                   # COM:LINK? carries rxdrop from build 26 on
STOP_REPLY_MAX_MS = 20.0                # the idle COM:STOP check (--stop-check-after): reply within 20 ms


def app_parser():
    p = argparse.ArgumentParser(prog="app step", add_help=False)
    p.add_argument("--relay"); p.add_argument("--live", action="store_true")
    p.add_argument("--secs", type=float, default=0.0); p.add_argument("--gain", type=int, default=450)
    p.add_argument("--preset", default="moderate", choices=["off", "gentle", "moderate", "aggressive", "race_pro"])
    p.add_argument("--limit", type=int, default=10500); p.add_argument("--w100", type=int, default=0)
    p.add_argument("--w20", type=int, default=3800); p.add_argument("--acc", type=int, default=3800)   # build 33
    p.add_argument("--livecfg", default="")      # build 33: "W20,ACC,W100", COM:LIVECFG before the arm (g33 runner)
    p.add_argument("--max-s", type=int, default=120); p.add_argument("--padsel", type=int, choices=[0, 1, 2], default=0)
    p.add_argument("--rec", action="store_true")       # pps-game-live: raw recorder during the step (needs R14_CAMHUB)
    # pps-game-live26: set by the session from --fw-build / --fw-commit, never by a steps file
    p.add_argument("--expect-build", type=int, default=None); p.add_argument("--expect-commit", default=None)
    p.add_argument("--expect-gear", type=int, choices=[1, 2], default=None)   # FIX5: from the session (gear 1 runner)
    return p


def fw_identity_fault(build, fw_build, fw_commit, has_app):
    """Why the board's COM:BUILD? row is not the firmware named for this session, None when it is.
    App steps need the pair named; without app steps an unnamed pair checks nothing (as before)."""
    if fw_build is None and fw_commit is None:
        return "app steps need --fw-build and --fw-commit (the firmware the app is pinned to)" if has_app else None
    if fw_build is None or not fw_commit: return "--fw-build and --fw-commit go together"
    if not re.fullmatch(r"[0-9a-f]{7,40}", fw_commit): return "--fw-commit %s is not a commit" % fw_commit
    got = (str(build.get("rev")), str(build.get("build")), build.get("commit", ""))
    if got[0] != "11" or got[1] != str(fw_build) or len(got[2]) < 7 or "dirty" in got[2] or not fw_commit.startswith(got[2]):
        return "the board answers rev %s build %s commit %s; this session is for rev 11 build %d commit %s" % (got + (fw_build, fw_commit))
    return None


def link_row(board):
    """COM:LINK? -> its row (rx, rxbad, rxovf, tx, ..., rxdrop), read-only in any phase."""
    return m0.row(board.ask("COM:LINK?", "LINK:", 1.0))


def link_fault(before, after, build, app_tx, check_rx=True):
    """Why the link counters around one step are not clean, None when they are. Build 26 on: rxdrop 0 before and
    after, and rx grew by exactly the frames the app wrote (app_tx, from its r14.log) plus the COM:LINK? after."""
    if (int(build.get("rev", 0)), int(build.get("build", 0))) < LINK_BUILD: return None
    for k, r in (("before", before), ("after", after)):
        if r is None or "rxdrop" not in r or "rx" not in r: return "COM:LINK? %s the step gave no rx/rxdrop: %s" % (k, r)
    if after["rxdrop"] != before["rxdrop"] or after["rxdrop"] != "0":
        return "rxdrop %s before, %s after: the board dropped received frames" % (before["rxdrop"], after["rxdrop"])
    if not check_rx: return None
    if app_tx is None: return "the app's count of written frames is missing (run.json app_tx)"
    grew = int(after["rx"]) - int(before["rx"])
    if grew != int(app_tx) + 1: return "rx grew by %d, the app wrote %d frames (+1 for COM:LINK?)" % (grew, int(app_tx))
    return None


def app_step_args(label, argv):
    """The parsed arguments of an app step; Refused when not usable unattended."""
    try: a = app_parser().parse_args(argv)
    except SystemExit: raise Refused("%s: app step arguments not understood: %s" % (label, " ".join(argv)))
    if bool(a.relay) == bool(a.live): raise Refused(label + ": an app step takes --relay FILE or --live")
    if not (1 <= a.limit <= APP_LIMIT_MAX): raise Refused(label + ": --limit above %d" % APP_LIMIT_MAX)
    if not (0 <= a.gain <= 2000): raise Refused(label + ": --gain out of 0..2000")
    if not (1 <= a.max_s <= 240) or (a.secs and a.secs > a.max_s): raise Refused(label + ": --max-s / --secs")
    cap = (3800, 3800, 3800)
    if a.livecfg:
        try: cap = tuple(int(x) for x in a.livecfg.split(","))
        except ValueError: raise Refused(label + ": --livecfg W20,ACC,W100")
        if len(cap) != 3 or not all(1 <= c <= h for c, h in zip(cap, LIVECFG_HARD)): raise Refused(label + ": --livecfg outside 1..10000 / 1..10000 / 1..50000")
    if a.w100 < 0 or a.w100 > cap[2]: raise Refused(label + ": --w100")
    if a.w20 < 1 or a.w20 > cap[0]: raise Refused(label + ": --w20")
    if a.acc < 1 or a.acc > cap[1]: raise Refused(label + ": --acc")
    if a.rec and not os.environ.get("R14_CAMHUB"): raise Refused(label + ": --rec reads the camera through camhub: set R14_CAMHUB")
    return a


def app_step_file_args(label, argv):
    """An app step as a steps file may write it: the firmware pair comes from the session, never from the file."""
    if "--expect-build" in argv or "--expect-commit" in argv or "--expect-gear" in argv:
        raise Refused(label + ": --expect-build / --expect-commit / --expect-gear come from the session (--fw-build / --fw-commit / --pulses-per-deg)")
    return app_step_args(label, argv)


class Refused(Exception):
    """Not started: nothing that changes the board was sent."""


class Stop(Exception):
    """The session ends here, through the end sequence, with STOPPED.txt."""


def swing_bounds(gear=2):
    """Build 31: the swing bounds in pulses at the drive gear, from degrees (the owner's 60, the camera's 15). At gear 2
    the far bound is the owner's 60 degrees (41666; before build 31: 40972 = 59 degrees, the 59.04 ceiling)."""
    ppd = r14_gear.pulses_per_deg(gear)
    return {"n_max_wide": r14_gear.limit_counts(r14_gear.LIMIT_MILLI_MAX, gear), "camera_n_max": int(SWING_CAMERA_DEG * ppd),
            "owner_bound": r14_gear.limit_counts(r14_gear.LIMIT_MILLI_MAX, gear)}


def swing_fault(label, a, gear=2):
    """Why a step of a --swing session is not a slow swing step, None when it is (the build is judged later).
    gear: the drive gear of the session (build 31: the bounds are degrees at that gear)."""
    n = abs(a.n)
    sb = swing_bounds(gear)
    if a.cycles != 1: return "%s: a swing step is one cycle" % label
    if a.centred or a.ramp: return "%s: a swing step is not centred and has no ramp" % label
    if a.rate_back and a.rate_back != a.rate: return "%s: a swing step comes back at its own rate" % label
    if a.rate > SWING["rate_max"]: return "%s: a swing step runs at most %d pulses/s" % (label, SWING["rate_max"])
    if a.hold_ms < SWING["hold_min_ms"]: return "%s: a swing step holds %d ms or more at each end" % (label, SWING["hold_min_ms"])
    if a.limit != n: return "%s: --limit %d must equal |n| %d" % (label, a.limit, n)
    if n > sb["n_max_wide"] or n > sb["owner_bound"]: return "%s: |n| %d over %d (60 degrees at gear %d)" % (label, n, sb["n_max_wide"], gear)
    if a.camera and n > sb["camera_n_max"]: return "%s: --camera only up to |n| %d (15 degrees at gear %d)" % (label, sb["camera_n_max"], gear)
    if a.stop is not None: return "%s: no stop in a swing step" % label
    return None


def swing_build_fault(needs, build):
    """Why the board's build cannot play these swing steps, None when it can."""
    made = (int(build.get("rev", 0)), int(build.get("build", 0)))
    if made >= SWING["wide_build"]: return None
    far = [l for l, n in needs.items() if abs(n.n) > SWING["n_max_counter"]]
    if far: return "steps %s go past |n| %d: they need build 27 (the pin counter of axis 0 past 30000); the board is rev %s build %s" % (
        far, SWING["n_max_counter"], made[0], made[1])
    return None


def parse_steps(text, swing=False, max_poll_hz=None, gear=2, sustain=False):
    """[(label, argv)] of a steps file, every line inside the bounds of an unattended run; Refused otherwise.
    swing: the steps of a --swing session (swing_fault). max_poll_hz: the status polls a second of every step."""
    steps, seen, shape = [], set(), {}
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"): continue
        words = shlex.split(line)
        label, argv = words[0], words[1:]
        if not re.fullmatch(r"[A-Za-z0-9._-]+", label) or label in seen: raise Refused("label not usable or used twice: " + label)
        seen.add(label)
        if argv and argv[0] == "app":
            if swing: raise Refused("%s: a --swing session takes swing steps only, not app steps" % label)
            app_step_file_args(label, argv[1:]); steps.append((label, argv)); continue
        for w in argv:
            if w.startswith("--") and w not in (SWING_OPTIONS if (swing or sustain) else STEP_OPTIONS): raise Refused("%s: %s is not for an unattended session" % (label, w))
        try:
            a = m0.parser().parse_args(["--port", "X", "--out", "X"] + argv)
        except SystemExit:
            raise Refused("%s: arguments not understood: %s" % (label, " ".join(argv)))
        if a.stop not in STOPS: raise Refused("%s: --stop %s is not for an unattended session (a hard stop drops the reference)" % (label, a.stop))
        why = m0.gear_args_fault(a)
        if why: raise Refused("%s: %s" % (label, why))
        if max_poll_hz is not None and (1 + bool(a.drive_status)) / a.poll_s > max_poll_hz + 1e-9:
            raise Refused("%s: %.1f status polls a second (--poll-s %s%s), above %s" % (label, (1 + bool(a.drive_status)) / a.poll_s, a.poll_s, " with --drive-status" if a.drive_status else "", max_poll_hz))
        if a.cycles is None:
            if a.seconds is None: raise Refused(label + ": --cycles or --seconds")
            a.cycles = m0.cycles_for(a.seconds, a.rate, a.n, a.rate_back, a.hold_ms)
        # Build 31: against the largest ceiling a build-31 board takes at this gear (60 degrees); the board refuses past its own.
        why = m0.refusal(a.rate, a.n, a.cycles, bool(a.centred), a.ramp, a.limit if (swing or sustain) else m0.LIMIT_DEFAULT, a.rate_back, a.hold_ms,
                         ceiling=r14_gear.limit_counts(r14_gear.LIMIT_MILLI_MAX, gear) if (swing or sustain) else None)
        if why: raise Refused("%s: the firmware would refuse it (%s)" % (label, why))
        if swing:
            why = swing_fault(label, a, gear)
            if why: raise Refused(why)
        elif sustain:
            # build 33 RIG33 (owner present, gear 1): sustained legs above 250k
            if gear != 1: raise Refused(label + ": --sustain33 is for drive gear 1/1 only")
            if abs(a.n) > SUSTAIN33["n_max"]: raise Refused("%s: n above %d (--sustain33)" % (label, SUSTAIN33["n_max"]))
            if a.ramp: raise Refused(label + ": --sustain33 steps have no ramp")
            if not a.hold_ms and max(a.rate, a.rate_back) > UNATTENDED["fast_rate"] and a.cycles * abs(a.n) > SUSTAIN33["early_cycles_n_max"]:
                raise Refused("%s: an early-reversal step above 250k keeps cycles x n <= %d (+-60 deg even if a direction were lost)" % (label, SUSTAIN33["early_cycles_n_max"]))
        elif abs(a.n) > UNATTENDED["n_max"]: raise Refused(label + ": n above 13888")
        fast_n = UNATTENDED["fast_n_centred"] if a.centred else UNATTENDED["fast_n"]
        if a.hold_ms >= PLATEAU["hold_ms"]: fast_n = PLATEAU["fast_n"]
        if sustain and not swing: fast_n = SUSTAIN33["n_max"]
        if max(a.rate, a.rate_back) > UNATTENDED["fast_rate"] and abs(a.n) > fast_n:
            raise Refused("%s: above 250000 pulses/s the motor does not follow: n at most 2000, centred 4000, with holds of 500 ms or more 3900" % label)
        seconds = m0.expected_seconds(a.rate, a.n, a.cycles, a.ramp, a.rate_back, a.hold_ms)
        smax = SUSTAIN33["seconds_max"] if (sustain and not swing) else UNATTENDED["seconds_max"]
        if seconds > smax: raise Refused("%s: %.1f s, a run is at most %d s" % (label, seconds, smax))
        if a.plateau_ref is not None:
            ref = shape.get(a.plateau_ref)
            if not a.camera or a.hold_ms < m0.CAMERA["min_hold_ms"]: raise Refused("%s: --plateau-ref needs --camera and --hold-ms of %d or more" % (label, m0.CAMERA["min_hold_ms"]))
            if not ref: raise Refused("%s: --plateau-ref %s is not an earlier step" % (label, a.plateau_ref))
            if not ref["camera"] or (ref["n"], ref["hold_ms"]) != (a.n, a.hold_ms) or ref["fast"] > UNATTENDED["fast_rate"]:
                raise Refused("%s: the calibration step %s must have --camera, the same n and hold, and no rate above 250000" % (label, a.plateau_ref))
        shape[label] = {"camera": a.camera, "n": a.n, "hold_ms": a.hold_ms, "fast": max(a.rate, a.rate_back)}
        steps.append((label, argv))
    if not steps: raise Refused("no steps")
    return steps


def step_needs(argv):
    """What a step of a judged steps file asks of the session: the parsed arguments of r14_stream_m0.py
    (an app step: its own, with what the session loop looks at set off)."""
    if argv and argv[0] == "app":
        a = app_step_args("app", list(argv[1:]))
        a.app = True; a.camera = False; a.plateau_ref = None; a.drive_status = False; a.rate_back = 0; a.hold_ms = 0
        a.n = 0                         # FIX2: no pattern, so no fixed target (the loop and swing_build_fault read n)
        return a
    a = m0.parser().parse_args(["--port", "X", "--out", "X"] + list(argv)); a.app = False
    return a


def note_target(need):
    """target_pulses, target_deg of a step for the status note: None, None for an app step (the game sets the target)."""
    if need.app: return None, None
    return need.n, round(need.n / m0.PULSES_PER_DEG, 2)


def app_runner():
    """The runner of the session's app steps: BENCH_APP at gear 2 (as before), BENCH_APP_G1 at gear 1 (FIX5);
    build 33: BENCH_APP_G33 at gear 1 when the session names --fw-build 33 or later."""
    if APP_RUNNER.get("gear") == 1 and APP_RUNNER.get("fw_build", 0) >= 33: return BENCH_APP_G33
    return BENCH_APP_G1 if APP_RUNNER.get("gear") == 1 else BENCH_APP


def run_app_step(out, label, argv, token):
    """One app step in a process of its own -> (exit code, its record, its console text)."""
    a = app_step_args(label, list(argv[1:]))
    rest = [w for w in argv[1:]]
    if "--padsel" in rest: k = rest.index("--padsel"); del rest[k:k + 2]
    if APP_RUNNER.get("gear") == 1 and a.expect_gear != 1: raise Refused(label + ": a gear-1 app step without --expect-gear 1")
    cmd = [sys.executable, str(app_runner()), label, "--token", str(token), "--out", str(Path(out) / "app")] + rest
    p = subprocess.run(cmd, capture_output=True, text=True)
    rec = {}
    try: rec = json.loads((Path(out) / "app" / label / "run.json").read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        pass
    fin = rec.get("r14_final") or {}
    srec = {"ok": p.returncode == 0, "why": fin.get("why") or rec.get("error"), "summary": {k: fin.get(k) for k in (
        "state", "booked", "pin", "diff", "mismatch", "sent_raw", "decimated", "holds", "raw_rejected", "queue_full", "board_feeds",
        "board_n500", "run_s")}, "app_tx": (rec.get("app_tx") or {}).get("frames"), "polls": rec.get("polls")}
    if "scale" in rec or "camera_guard" in rec:     # FIX5 gear-1 runner: the board's scale and the camera guard of the step
        srec["scale"] = rec.get("scale"); srec["camera_guard"] = rec.get("camera_guard"); srec["trips"] = rec.get("trips")
    return p.returncode, srec, (p.stdout + p.stderr).strip()


def process_table():
    """[(pid, parent pid, name, command line)] of every process of this PC."""
    cmd = "Get-CimInstance Win32_Process | Select-Object ProcessId,ParentProcessId,Name,CommandLine | ConvertTo-Json -Compress"
    out = subprocess.run(["powershell", "-NoProfile", "-NonInteractive", "-Command", cmd], capture_output=True, text=True, timeout=60).stdout
    rows = json.loads(out)
    if isinstance(rows, dict): rows = [rows]
    return [(int(r["ProcessId"]), int(r["ParentProcessId"] or 0), r.get("Name") or "", r.get("CommandLine") or "") for r in rows]


def allowed_python(line, allow, cwd=None):
    """True when this command line runs exactly one of the allowed scripts (absolute paths, case and slashes free):
    the script is the first word after the interpreter. bench-gear1: a relative script counts with cwd (the working
    directory of the process) in front of it; without cwd it never matches an absolute path."""
    if not allow: return False
    try: words = shlex.split(line or "", posix=False)
    except ValueError: return False
    norm = lambda p: str(p).strip('"').replace("/", "\\").lower()
    want = {norm(p) for p in allow}
    if len(words) < 2: return False
    script = words[1].strip('"')
    if norm(script) in want: return True
    if cwd and not os.path.isabs(script) and not script.startswith("-"):
        return norm(os.path.normpath(os.path.join(cwd, script))) in want
    return False


def process_cwd(pid):
    """The working directory of a process (psutil), None when it cannot be read."""
    try:
        import psutil
        return psutil.Process(pid).cwd()
    except Exception:  # noqa: BLE001 - not known: not allowed
        return None


def other_python(table, me, allow=(), seen=None, cwd_of=None):
    """A python process that is not `me`, one of its children (and theirs) or one of its parents (and theirs);
    None when there is none. A venv python.exe starts the real one as its child: both are family.
    allow: absolute script paths whose python processes (and their python children) do not count; seen gets
    {pid: command line} of every process allowed so. cwd_of(pid): its working directory (process_cwd)."""
    cwd_of = cwd_of or process_cwd
    parent = {pid: ppid for pid, ppid, _, _ in table}
    if me not in parent: return "this process (%d) is not in the process list" % me
    family = {me}; p = me
    while parent.get(p) and parent[p] not in family: p = parent[p]; family.add(p)
    kin = {me}; grew = True
    while grew:
        grew = False
        for pid, ppid, _, _ in table:
            if ppid in kin and pid not in kin and pid not in family: kin.add(pid); grew = True
    family |= kin
    ok = {pid for pid, _, name, line in table if PYTHON.match(name) and (allowed_python(line, allow)
          or (allow and allowed_python(line, allow, cwd_of(pid))))}
    grew = True
    while grew:                                  # a venv launcher's real python is its child: allowed with it
        grew = False
        for pid, ppid, name, _ in table:
            if ppid in ok and pid not in ok and PYTHON.match(name): ok.add(pid); grew = True
    for pid, _, name, line in table:
        if PYTHON.match(name) and pid not in family:
            if pid in ok:
                if seen is not None: seen[pid] = " ".join(line.split())[:200]
                continue
            return "python process %d: %s" % (pid, " ".join(line.split())[:120])
    return None


def cpu_busy(cpu_max):
    """'CPU x % over y %' when the whole CPU load over 2 s is above cpu_max, None when not (or cpu_max is None)."""
    if cpu_max is None: return None
    try:
        import psutil
        load = psutil.cpu_percent(interval=2.0)
    except Exception as e:  # noqa: BLE001 - not knowing is busy
        return "the CPU load could not be read: %r" % (e,)
    return "CPU %.0f %% over %.0f %%" % (load, cpu_max) if load > cpu_max else None


def pc_busy(python=False, allow=(), seen=None):
    """The name of a build or test process running on this PC, None when quiet. python: other python processes too
    (except the allowed scripts, see other_python)."""
    try:
        out = subprocess.run(["tasklist"], capture_output=True, text=True, timeout=20).stdout
    except Exception as e:  # noqa: BLE001 - not knowing is busy
        return "tasklist failed: %s" % e
    hit = BUSY.search(out)
    if hit: return hit.group(0)
    if python:
        import os
        try: return other_python(process_table(), os.getpid(), allow, seen)
        except Exception as e:  # noqa: BLE001 - not knowing is busy
            return "the process list failed: %r" % (e,)
    return None


def camera_home(view_path, index=1, frames=60):
    """Arm 0 against the view: {deg, noise_deg, seen}; deg is None when the arm is not seen."""
    import numpy as np
    import r14_armcam, r14_camsrc
    view = json.loads(Path(view_path).read_text())
    c = r14_camsrc.open_camera(index)          # camhub's ring when R14_CAMHUB is set, else the camera itself as before
    try:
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
    def busy(self):
        allow = getattr(self.a, "allow_python", None) or ()
        if not allow: return pc_busy(getattr(self.a, "quiet_python", False)) or cpu_busy(getattr(self.a, "cpu_max", None))     # without --allow-python: as before
        seen = {}
        why = pc_busy(getattr(self.a, "quiet_python", False), allow, seen)
        self.allowed_seen = seen
        return why or cpu_busy(getattr(self.a, "cpu_max", None))
    def step(self, port, out, label, argv): return run_step(port, out, label, argv)
    def app_step(self, out, label, argv, token): return run_app_step(out, label, argv, token)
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
            swing = bool(getattr(a, "swing", False)); rec["swing"] = swing
            ppd0 = float(getattr(a, "pulses_per_deg", None) or m0.PPD_DEFAULT)
            if m0.gear_of(ppd0) is None: raise Refused("--pulses-per-deg %s is neither gear" % ppd0)
            sustain = bool(getattr(a, "sustain33", False)); rec["sustain33"] = sustain
            if sustain and swing: raise Refused("--sustain33 and --swing are separate sessions")
            steps = parse_steps(Path(a.steps).read_text(encoding="utf-8"), swing, getattr(a, "max_poll_hz", None), m0.gear_of(ppd0), sustain)
            rec["plan"] = [[l, v] for l, v in steps]
            needs = {l: step_needs(v) for l, v in steps}
            ppd = float(getattr(a, "pulses_per_deg", None) or m0.PPD_DEFAULT)
            if m0.gear_of(ppd) is None: raise Refused("--pulses-per-deg %s is neither gear" % ppd)
            rec["pulses_per_deg"] = ppd; rec["gear"] = m0.gear_of(ppd); rec["max_poll_hz"] = getattr(a, "max_poll_hz", None); rec["cpu_max"] = getattr(a, "cpu_max", None)
            has_app = any(n.app for n in needs.values())
            APP_RUNNER["gear"] = m0.gear_of(ppd)
            if m0.gear_of(ppd) != 2 and has_app:
                # FIX5: gear 1 app steps run bench_app_g31.py (build 31: the board's gear and limit bound the run)
                fwb = getattr(a, "fw_build", None)
                if m0.gear_of(ppd) != 1 or fwb is None or fwb < 31:
                    raise Refused("app steps at drive gear %s need build 31 or later named with --fw-build (the gear-1 runner): not --fw-build %s" % (m0.gear_of(ppd), fwb))
                APP_RUNNER["fw_build"] = fwb
                if not app_runner().exists(): raise Refused("app steps at gear 1: the runner %s is not there" % app_runner())
                rec["app_runner"] = str(app_runner())
            if has_app and any(getattr(n, "livecfg", "") for n in needs.values() if n.app) and (getattr(a, "fw_build", None) or 0) < 33:
                raise Refused("app steps with --livecfg need build 33 or later named with --fw-build (COM:LIVECFG)")
            m0.PULSES_PER_DEG = ppd               # FIX_GUARD: the run's figure for every conversion here, given or not
            rec["quiet_python"] = bool(getattr(a, "quiet_python", False)); far_ends = {}
            try: e0 = json.loads(Path(a.engine0_result).read_text(encoding="utf-8"))
            except Exception as e:  # noqa: BLE001
                raise Refused("no result of the engine-0 move (--engine0-result): %s" % e)
            busy = d.busy()
            rec["allow_python"] = list(getattr(a, "allow_python", None) or []); rec["allowed_python_seen"] = getattr(d, "allowed_seen", {})
            if busy: raise Refused("the PC is busy (%s): no bench motion" % busy)
            # 2: the board at rest (queries only)
            board = d.open(a.port, log)
            board.pump(0.3)
            build = m0.row(board.ask("COM:BUILD?", "BUILD:")); rec["build"] = build
            st, drv = ask_both(board, "before")
            why = board_rest_fault(st, drv, build)
            if why: raise Refused(why)
            fw_build, fw_commit = getattr(a, "fw_build", None), getattr(a, "fw_commit", None)
            why = fw_identity_fault(build, fw_build, fw_commit, any(n.app for n in needs.values()))
            if why: raise Refused(why)
            rec["fw"] = {"build": fw_build, "commit": fw_commit}
            stop_check = getattr(a, "stop_check_after", None)
            if stop_check is not None and stop_check not in needs: raise Refused("--stop-check-after %s is not a step of this session" % stop_check)
            late = [l for l, n in needs.items() if n.rate_back or n.hold_ms]
            if late and (int(build["rev"]), int(build["build"])) < m0.EXT_BUILD:
                raise Refused("steps %s need build 24 (--rate-back, --hold-ms): the board is rev %s build %s" % (late, build["rev"], build["build"]))
            if swing:
                why = swing_build_fault(needs, build)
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
            need = needs[label]; argv = list(argv)
            rec.setdefault("allowed_python_by_step", {})[label] = getattr(d, "allowed_seen", {})
            tgt, tgt_deg = note_target(need)
            m0.status_note({"step": label, "phase": "run", "target_pulses": tgt, "target_deg": tgt_deg, "verdict": "RUNNING"})
            if need.camera: argv += ["--camera-view", str(a.view), "--camera-index", str(a.camera_index)]
            if not need.app and getattr(a, "pulses_per_deg", None) is not None: argv += ["--pulses-per-deg", "%.3f" % ppd]
            if need.plateau_ref is not None:
                if far_ends.get(need.plateau_ref) is None: raise Stop("step %s: the calibration step %s left no far end" % (label, need.plateau_ref))
                argv += ["--plateau-ref-deg", "%.5f" % far_ends[need.plateau_ref]]
            if need.app and need.padsel:
                ps = board.ask("COM:PADSEL %d" % need.padsel, "PADSEL:", 1.0); note("  " + ps)
                if "set=%d" % need.padsel not in ps: raise Stop("step %s: COM:PADSEL %d not taken: %s" % (label, need.padsel, ps))
            if need.app and fw_build is not None: argv += ["--expect-build", str(fw_build), "--expect-commit", fw_commit]
            if need.app and APP_RUNNER.get("gear") == 1: argv += ["--expect-gear", "1"]
            linked = (int(build["rev"]), int(build["build"])) >= LINK_BUILD
            link_before = link_row(board) if linked else None
            if linked: note("  link before %s: rx=%s rxdrop=%s rxbad=%s rxovf=%s" % (label, link_before.get("rx"), link_before.get("rxdrop"), link_before.get("rxbad"), link_before.get("rxovf")))
            board.close(); board = None
            note("step %s: %s" % (label, " ".join(argv)))
            if need.app: rc, srec, text = d.app_step(out, label, argv, token)
            else: rc, srec, text = d.step(a.port, out, label, argv)
            for line in ((text.splitlines()[-2:] if need.camera else text.splitlines()[-1:]) if text else ["(no output)"]): note("  " + line.strip())
            row = {"label": label, "argv": list(argv), "rc": rc, "ok": bool(srec.get("ok")), "why": srec.get("why"), "summary": srec.get("summary")}
            if not need.app:
                # FIX5: the gap monitor of the step (r14_stream_m0.py Keeper): the host heartbeat, the loop, the log
                kp = srec.get("keep") or {}; row["keep"] = kp
                note("  keep %s: sends %s, max send gap %s ms (stream %s ms at %s s), max loop gap %s ms, max log write %s ms, late %s, abort %s" % (
                    label, kp.get("sends"), kp.get("send_gap_max_ms"), kp.get("stream_send_gap_max_ms"), kp.get("stream_send_gap_at_s"),
                    kp.get("main_gap_max_ms"), kp.get("log_write_max_ms"), kp.get("late"), kp.get("abort")))
            if need.camera:
                c = srec.get("camera") or {}; p = c.get("plateau") or {}
                row["camera_step"] = {k: c.get(k) for k in ("min_deg", "max_deg", "home_before_deg", "home_after_deg", "drift_deg", "drift_pulses", "drift_pulses_per_cycle", "findings")}
                row["plateau"] = {k: p.get(k) for k in ("expected_deg", "far_deg", "far_diff_deg", "far_diff_pulses", "ref_deg", "far_vs_ref_deg", "far_vs_ref_pulses", "home_deg", "home_pulses", "far_read", "home_read", "judged", "scale_check")} if p else None
                far_ends[label] = p.get("far_deg")
            if need.drive_status: row["drive_stream"] = srec.get("drive_stream"); row["drive_armed"] = srec.get("drive_armed")
            rec["steps"].append(row); save()
            board = d.open(a.port, log); board.pump(0.2)
            if linked:
                # read-only, first thing after the reopen (also when the step failed: the record wants it)
                try: link_after = link_row(board)
                except Exception as e: link_after = None; note("  COM:LINK? after %s: %r" % (label, e))  # noqa: BLE001
                row["link"] = {"before": link_before, "after": link_after, "app_tx": srec.get("app_tx")}
                if link_after: note("  link after %s: rx=%s rxdrop=%s rxbad=%s rxovf=%s; app wrote %s frames" % (label, link_after.get("rx"), link_after.get("rxdrop"),
                                    link_after.get("rxbad"), link_after.get("rxovf"), srec.get("app_tx")))
                save()
            if rc == 3 and not need.app: raise Stop("FINDING in step %s: the counts are right and the camera disagrees: %s" % (label, srec.get("camera_finding")))
            if rc != 0: raise Stop("step %s ended with exit %d: %s" % (label, rc, srec.get("why")))
            if linked:
                why = link_fault(link_before, row["link"]["after"], build, srec.get("app_tx"), check_rx=bool(need.app))
                if why: raise Stop("after step %s: %s" % (label, why))
            st, drv = ask_both(board, "after_" + label); row["status"] = st; row["drive"] = drv
            why = after_step_fault(st, drv)
            if why: raise Stop("after step %s: %s" % (label, why))
            if st.get("token") != str(token): raise Stop("after step %s: the reference is not the one of this session" % label)
            if need.app:
                tl = m0.row(board.ask("COM:STREAM?", "STREAM:TIMING", 1.0)); row["timing"] = tl
                if tl.get("pin_other") != "0,0,0,0,0": raise Stop("after step %s: pin_other %s" % (label, tl.get("pin_other")))
                if linked:
                    # the final feeds of the step (the app's last COM:LIVE? may be up to 250 ms before its end): recorded
                    lv = m0.row(board.ask("COM:LIVE?", "LIVE:", 1.0)); row["live_final"] = lv
                    sm = srec.get("summary") or {}
                    note("  final COM:LIVE? feeds=%s; app sent_raw=%s raw_rejected=%s board_feeds(last poll)=%s" % (lv.get("feeds"), sm.get("sent_raw"), sm.get("raw_rejected"), sm.get("board_feeds")))
            cam = d.camera(); row["camera"] = cam
            why = camera_fault(cam, a.band)
            if why: raise Stop("after step %s: %s" % (label, why))
            note("  home %+.3f deg, alarms %s, torque %s" % (cam["deg"], drv.get("alarms"), drv.get("torque_q_all")))
            if label == stop_check:
                # One COM:STOP with the board AT REST at home (state 0, referenced, disarmed): the model takes an idle
                # abort as the pulse inhibit only (R14CommissionModel.h abort(): OFF -> NONE; R14Commission.cpp aborted() ->
                # inhibit()), so the reference stands. A COM:STOP in a running stream would FAULT and drop the reference
                # away from home (hold(): phase STREAM -> fault), which the standing limits forbid unattended.
                t_s = time.perf_counter(); line = board.ask("COM:STOP", "COM:STOP requested", 1.0); ms = (time.perf_counter() - t_s) * 1000.0
                board.pump(0.3)
                st2, drv2 = ask_both(board, "after_stop_check_" + label)
                row["stop_check"] = {"reply_ms": round(ms, 2), "line": line, "status": st2, "drive": drv2}; save()
                note("  idle COM:STOP check: reply in %.1f ms (%s); after: state=%s ref=%s token=%s pos=%s pad=%s pulse_enable=%s" % (
                    ms, line, st2.get("state"), st2.get("ref"), st2.get("token"), st2.get("pos"), st2.get("pad"), drv2.get("pulse_enable")))
                if ms > STOP_REPLY_MAX_MS: raise Stop("idle COM:STOP check after %s: reply in %.1f ms, over %.0f ms" % (label, ms, STOP_REPLY_MAX_MS))
                why = after_step_fault(st2, drv2)
                if why or st2.get("token") != str(token): raise Stop("idle COM:STOP check after %s: the board is not as before: %s" % (label, why or "token changed"))
            m0.status_note({"step": label, "phase": "check", "target_pulses": tgt, "home_deg": round(cam["deg"], 3), "state": st.get("state"), "ref": st.get("ref"),
                            "booked": (srec.get("summary") or {}).get("booked"), "pin0": (srec.get("summary") or {}).get("pin"),
                            "pin_other": (srec.get("summary") or {}).get("pin_other") or (row.get("timing") or {}).get("pin_other"), "verdict": "PASS"})
        if code == 0: note("all %d steps passed" % len(steps))
    except Stop as e:
        code = code or 1; rec["stopped"] = str(e); note("STOP: " + str(e))
        m0.status_note({"phase": "stopped", "verdict": "STOPPED", "why": str(e)[:160]})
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
    busy = pc_busy(getattr(a, "quiet_python", False), getattr(a, "allow_python", None) or ()) if getattr(a, "allow_python", None) else pc_busy(getattr(a, "quiet_python", False))
    busy = busy or cpu_busy(getattr(a, "cpu_max", None))
    if busy: raise SystemExit("the PC is busy (%s): no bench motion" % busy)
    amp = getattr(a, "amp_deg", None); amp = float(ENGINE0_AMP_MAX if amp is None else amp)
    if not 0 < amp <= ENGINE0_AMP_MAX: raise SystemExit("--amp-deg %s: 0 < A <= %.0f" % (amp, ENGINE0_AMP_MAX))
    ppd = float(getattr(a, "pulses_per_deg", None) or m0.PPD_DEFAULT)
    if m0.gear_of(ppd) is None: raise SystemExit("--pulses-per-deg %s is neither gear" % ppd)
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
    view = a.view
    gear_args = [] if m0.gear_of(ppd) == 2 else ["--gear", str(m0.gear_of(ppd))]
    if gear_args:
        # Build 31: r14_pose_run.py converts at the drive gear itself (--gear, checked against the board), so the
        # view is used as it is (build 31 replaces the rescaled view copy of bench-gear1).
        print("engine-0 at gear %d: r14_pose_run.py %s, view %s as it is" % (m0.gear_of(ppd), " ".join(gear_args), a.view), flush=True)
    args = list(ENGINE0_ARGS); args[args.index("--amp-deg") + 1] = ("%g" % amp)
    cmd = [sys.executable, str(tool), "--out", str(out), "--view", view, "--camera-index", str(a.camera_index)] + args + gear_args
    with open(Path(a.out) / (a.label + ".console.log"), "w", encoding="utf-8") as f:
        rc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, cwd=str(tool.parent)).returncode
    try: result = json.loads((out / "result.json").read_text(encoding="utf-8"))
    except Exception as e:  # noqa: BLE001
        result = None; print("no result.json: %s" % e)
    why = engine0_fault(result, time.time(), a.band) or (None if rc == 0 else "r14_pose_run.py exit %d" % rc)
    try:
        camfit = (result or {}).get("measured", {}).get("camera") or {}
        print("engine-0 camera fit: amp %s, over_command %s (image deg per command deg)" % (camfit.get("amp_deg"), camfit.get("over_command")), flush=True)
    except Exception as e:  # noqa: BLE001 - a print only
        print("engine-0 camera fit not read: %r" % (e,), flush=True)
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
    e.add_argument("--amp-deg", type=float, default=ENGINE0_AMP_MAX, help="bench-gear1: amplitude of the engine-0 sine in command degrees (0 < A <= 5)")
    r = sub.add_parser("run"); common(r)
    r.add_argument("--out", required=True); r.add_argument("--port", default=None)
    r.add_argument("--steps", required=True)
    r.add_argument("--engine0-result", required=True, help="result.json of the engine-0 move of this boot (engine0)")
    r.add_argument("--settle", type=float, default=2.0, help="seconds of rest before R14:FIELD=0 (at least 1)")
    r.add_argument("--quiet-wait", type=float, default=300.0, help="seconds to wait for a busy PC before a step")
    r.add_argument("--swing", action="store_true", help="build 27 slow full swing: steps carry --limit = |n| (see the head)")
    r.add_argument("--sustain33", action="store_true", help="build 33 RIG33 (owner present, gear 1): sustained legs above 250k up to n 41666, 30 s")
    r.add_argument("--fw-build", type=int, default=None, help="pps-game-live26: the build the board must answer (app steps need it)")
    r.add_argument("--fw-commit", default=None, help="pps-game-live26: the commit the board must answer, e.g. c3a2a98 (build 26b)")
    r.add_argument("--stop-check-after", default=None, help="pps-game-live26: after this step's checks, one COM:STOP at rest (reply <= 20 ms, reference kept)")
    r.add_argument("--max-poll-hz", type=float, default=None, help="bench-gear1: every step's status polls a second at most (26c: 4)")
    for q in (e, r):
        q.add_argument("--pulses-per-deg", type=float, default=None, help="bench-gear1: 694.444 (gear 2/1, as before) or 1388.889 (gear 1/1)")
        q.add_argument("--cpu-max", type=float, default=None, help="bench-gear1: the PC is busy above this CPU load in per cent (2 s average)")
        q.add_argument("--quiet-python", action="store_true",
                       help="a python process that is not this one, its children or its parents counts as a busy PC")
        q.add_argument("--allow-python", action="append", default=[],
                       help="with --quiet-python: a python process running exactly this script (absolute path) is not counted (repeatable)")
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
