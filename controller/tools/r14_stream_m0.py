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

Build 24, for the proof of what the DRIVE does with the pulses (all off unless asked for; without them the
command, the run and the record are those of build 23):
  --rate-back R    the legs back (every second leg) at R pulses/s, the legs out at --rate.
  --hold-ms T      T ms without a pulse at the end of every leg (the far end, and home); the stream stays open.
                   Neither goes with --centred or --ramp; such a pattern plays 60 s at most (the firmware
                   refuses it otherwise: RATE_BACK, HOLD, CENTRED_WITH_BACK_OR_HOLD, RAMP_WITH_BACK_OR_HOLD,
                   TOO_LONG). They need rev 11 build 24.
  --drive-status   R14:STATUS (pulse_enable, alarms, torque_q_all, field) is read and written while ARMED just
                   before the stream opens, at every poll (0.2 s) while the stream runs, and after its end.
                   The command only copies the readings the board task took (R14Hardware.cpp, every 5 ms; no
                   bus transaction of its own), as COM:STREAM? copies its own: it cannot delay the engine.
                   The firmware disarms by itself at the end of a stream, so "after the end, before the
                   disarm" is the last poll that still shows phase 11: it is in the record with its stage.
                   Motor: a reading taken while the engine ran that shows no pulse permission, an alarm or
                   no torque latch fails the run.
  --camera         arm 0 is read by the camera in a thread of its own while the step runs (--camera-view,
                   --camera-index): time and degrees from the home of the view, in the record with min and
                   max. With --hold-ms 700 or more: the plateau of every far end and of every home hold (the
                   median of the settled part), against n/694.44 degrees and against the home read while armed
                   before the open. Without holds: home before and after, the drift in degrees and pulses,
                   and per cycle. While the stream plays, three camera frames in a row outside the envelope of
                   the pattern (home to the far end, and 0.15 degrees + 8 % of the far end beyond both) end
                   it in order with COM:STREAM STOP (engine 0 walks the booked count home): a drive that
                   loses pulses at one of two rates cannot walk the arm away under a pattern that books home.
                   The camera bands are in the record (CAMERA below). A reading beyond them is
                   a FINDING: exit code 3 (the counts were right), the session stops that line of test.
  --plateau-ref-deg D   the far end of the calibration step (same n, 100 000 pulses/s): the far end of this
                   step is judged against it, which takes the scale error of the view out.

Bench gear 1 (branch bench-gear1, 2026-11-22: the owner set all six drives to Pn98 = 1, electronic gear 1:1):
  --pulses-per-deg P   command pulses per degree of arm 0 that every camera figure of the run uses (the expected
                   far end n/P, the envelope of the camera guard, drift and home holds in pulses). 694.444 (drive
                   gear 2/1, the default: the run is that of before) or 1388.889 (gear 1/1); nothing else is taken.
                   The firmware is not told: it counts pulses, never degrees, in a stream.
  --scale-check    with --camera and --hold-ms of 700 or more, and no --plateau-ref-deg: the far end the camera
                   reads is judged against BOTH gears, n/1388.889 and n/694.444, each with the band of a far end
                   without a calibration step (0.15 deg + 8 % of the angle). The record names the gear whose band
                   holds it (scale_check.verdict_gear, 1 or 2, None when neither or both). |n| must be large enough
                   that the two bands do not touch. While the stream plays the camera guard takes the WIDER
                   envelope of the two (that of gear 2/1), so a drive at either gear plays the pattern to its end.
                   A FINDING (exit 3) when the verdict is not the gear of --pulses-per-deg.
  --poll-s S       seconds between the status polls of a running stream (COM:STREAM?, and R14:STATUS with
                   --drive-status): 0.2 (the default, as before) to 1.0. Build 26c: the status polls stay at 4 Hz
                   or less in all (S 0.25 without --drive-status, 0.5 with it).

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
3: the counts are right and the CAMERA disagrees beyond its band (--camera): a FINDING. Stop that line of test,
record, do not declare a new reference.
"""
import argparse, json, re, statistics, sys, time
from pathlib import Path
import r14_gear   # build 30: the drive gear of the board

OFF, ARMED, FAULT, HELD, STREAM = 0, 4, 6, 9, 11
MIN_BUILD = (11, 23)
LIMIT_DEFAULT, LIMIT_CEILING, COUNTER_MAX = 13888, 41000, 41000   # build 29 (as 27; 24 to 28: 34722, 29000)
RATE_MIN, RATE_MAX, BLOCK_RATE, N_MIN, RAMP_MAX, CYCLES_MAX = 2000, 500000, 2000, 200, 250, 20000000
EXT_BUILD = (11, 24)                    # --rate-back and --hold-ms
HOLD_MAX_MS, LONG_MAX_US = 5000, 60000000
PPD_DEFAULT = r14_gear.PULSES_PER_DEG_GEAR2   # gear 2/1 when the operator names none (FIX_GUARD: from r14_gear, no figure of its own)
PULSES_PER_DEG = PPD_DEFAULT            # what this run uses: run() sets it from --pulses-per-deg
GEAR_PPD = {g: r14_gear.pulses_per_deg(g) for g in (1, 2)}   # pulses per arm degree at drive gear 1/1 and 2/1 (r14_gear)
PPD_TOLERANCE = 0.005                   # --pulses-per-deg must be one of GEAR_PPD within 0.5 %
POLL_S_DEFAULT, POLL_S_MAX = 0.2, 1.0   # --poll-s
ARM_POLL_S = 0.25                       # build 31: COM:STATUS in the arming wait, at most 4 a second
# The bands of the camera, stated before any run and never changed to make one pass.
#   noise_deg       what the view file's camera resolves at rest (0.02 degrees = 14 pulses): inside it, "agrees"
#   stop_deg        beyond it a reading is a FINDING (the home band of the bench, 0.15 degrees = 104 pulses)
#   scale_allow     a far end judged against n/694.44 without a calibration step: the scale of the view is not
#                   exact (measured on build 12, the + side read 3 to 6 % low), so the allowance grows with the
#                   angle. A far end judged against its calibration step (--plateau-ref-deg) has stop_deg alone.
#   skip_s, guard_s the part of a hold that counts as settled: from skip_s after its start to guard_s before its end
CAMERA_LOST_S = 0.5                     # the camera watchdog: no frame for this long while the stream runs ends it
CAMERA = {"noise_deg": 0.02, "stop_deg": 0.15, "scale_allow": 0.08, "skip_s": 0.4, "guard_s": 0.1, "min_hold_ms": 700, "min_frames": 5}


def status_note(fields):
    """The state for the overlay stream (R14_STATUS_JSON=<file>), replaced atomically; never raises."""
    import os
    path = os.environ.get("R14_STATUS_JSON")
    if not path: return
    try:
        d = dict(fields); d["wall"] = time.time()
        tmp = path + ".%d.tmp" % os.getpid()
        with open(tmp, "w", encoding="utf-8") as f: json.dump(d, f)
        os.replace(tmp, path)
    except Exception:  # noqa: BLE001 - the stream is a view, never a reason to stop
        pass


def back_rate(rate, rate_back=0):
    return rate_back or rate


def extended(rate, rate_back=0, hold_ms=0):
    """The pattern of build 24 (another rate back, or a hold); False: the pattern of build 23."""
    return bool((rate_back and rate_back != rate) or hold_ms)


def long_us(rate, n, cycles, rate_back=0, hold_ms=0):
    """r14m0::long_us: the most an extended pattern plays, us."""
    return cycles * (abs(n) * 1000000 // rate + abs(n) * 1000000 // back_rate(rate, rate_back) + 2 * hold_ms * 1000 + 2000)


def refusal(rate, n, cycles, centred=False, ramp=0, limit=LIMIT_DEFAULT, rate_back=0, hold_ms=0, ceiling=None):
    """The refusal the firmware would give (r14m0::refusal, R14StreamM0Model.h), None when allowed. ceiling: the
    board's ceiling in pulses (build 31: the travel limit at the gear, r14_gear.board()['ceiling']); None: build 29's
    41000 (gear 2, 59.04 degrees)."""
    ceiling = LIMIT_CEILING if ceiling is None else int(ceiling)
    counter = COUNTER_MAX if ceiling == LIMIT_CEILING else ceiling
    if rate < RATE_MIN or rate > RATE_MAX or rate % BLOCK_RATE: return "RATE"
    if limit < 1 or limit > ceiling: return "LIMIT_OVER_CEILING"
    if limit > counter: return "LIMIT_OVER_PIN_COUNTER"
    if abs(n) < N_MIN: return "N_TOO_SMALL"
    if centred and (n & 1): return "N_ODD_CENTRED"
    if (abs(n) // 2 if centred else abs(n)) > limit: return "N_OVER_LIMIT"
    if cycles < 1 or cycles > CYCLES_MAX: return "CYCLES"
    if ramp < 0 or ramp > RAMP_MAX: return "RAMP"
    if rate_back and (rate_back < RATE_MIN or rate_back > RATE_MAX or rate_back % BLOCK_RATE): return "RATE_BACK"
    if hold_ms < 0 or hold_ms > HOLD_MAX_MS: return "HOLD"
    if extended(rate, rate_back, hold_ms):
        if centred: return "CENTRED_WITH_BACK_OR_HOLD"
        if ramp: return "RAMP_WITH_BACK_OR_HOLD"
        if long_us(rate, n, cycles, rate_back, hold_ms) > LONG_MAX_US: return "TOO_LONG"
    return None


def total_pulses(n, cycles):
    return 2 * abs(n) * cycles


def cycle_seconds(rate, n, rate_back=0, hold_ms=0):
    """One cycle of a pattern without ramp as the board plays it: the two legs, the two holds, a block a turn."""
    return abs(n) / rate + abs(n) / back_rate(rate, rate_back) + 2 * hold_ms / 1000.0 + 0.001


def expected_seconds(rate, n, cycles, ramp=0, rate_back=0, hold_ms=0):
    """About how long the pattern plays: its pulses at the rate and one block of DIR hold and setup a reversal."""
    if extended(rate, rate_back, hold_ms):
        return cycles * cycle_seconds(rate, n, rate_back, hold_ms) + 0.3
    run = total_pulses(n, cycles) / rate
    return (run * 2.5 if ramp else run) + 2 * cycles * 0.0005 + 0.3


def row(line):
    return dict(re.findall(r"(\w+)=(\S+)", line))


def num(text):
    try:
        return int(text)
    except (TypeError, ValueError):
        return text


def window_median(samples, t0, t1):
    """(median, count, spread) of the camera samples (t, deg) with t0 <= t < t1; (None, count, None) under min_frames."""
    v = [d for t, d in samples if t0 <= t < t1]
    if len(v) < CAMERA["min_frames"]: return None, len(v), None
    return statistics.median(v), len(v), max(v) - min(v)


def camera_report(samples, t_armed, t_cmd, t_open, t_exit, rate, n, cycles, rate_back=0, hold_ms=0, ref_deg=None, frames=0, scale_check=False):
    """What the camera saw of one step. samples: (seconds on the clock of the host, degrees of arm 0 from the home
    of the view). t_armed..t_cmd: armed and at rest before the stream command (home before); t_open: the accept
    of the stream; t_exit: the poll that saw the board disarmed again. -> the record, with its findings."""
    c = CAMERA; out = {"bands": dict(c), "frames": frames, "seen": len(samples), "findings": [], "pulses_per_deg": PULSES_PER_DEG}
    find = out["findings"].append
    run = [d for t, d in samples if t_open <= t < t_exit]
    out["min_deg"] = min(run) if run else None; out["max_deg"] = max(run) if run else None
    out["mean_deg"] = sum(run) / len(run) if run else None
    out["series"] = [[round(t - t_open, 4), round(d, 4)] for t, d in samples]
    home, k, _ = window_median(samples, max(t_armed, t_cmd - 0.5), t_cmd)
    after, k2, _ = window_median(samples, t_exit + 0.5, t_exit + 1.5)
    out["home_before_deg"] = home; out["home_before_frames"] = k; out["home_after_deg"] = after; out["home_after_frames"] = k2
    if home is None or after is None:
        find("the camera did not see arm 0 at rest before or after the run (%d and %d frames)" % (k, k2))
        return out
    if abs(home) > c["stop_deg"]: find("armed before the stream, arm 0 is %+.3f deg from the home of the view" % home)
    drift = after - home
    out["drift_deg"] = drift; out["drift_pulses"] = drift * PULSES_PER_DEG
    out["drift_pulses_per_cycle"] = drift * PULSES_PER_DEG / cycles
    out["drift_inside_noise"] = abs(drift) <= c["noise_deg"]
    if abs(drift) > c["stop_deg"]: find("home after the run is %+.3f deg (%+.0f pulses) from home before it" % (drift, drift * PULSES_PER_DEG))
    if not hold_ms:
        return out
    # The plateaus. The time table of the pattern from the accept of the stream.
    p = {"expected_deg": n / PULSES_PER_DEG, "cycles": [], "ref_deg": ref_deg}; out["plateau"] = p
    if hold_ms < c["min_hold_ms"]:
        p["not_read"] = "holds under %d ms are not read as plateaus" % c["min_hold_ms"]; return out
    cyc = cycle_seconds(rate, n, rate_back, hold_ms); hold = hold_ms / 1000.0
    out_s = abs(n) / rate; back_s = abs(n) / back_rate(rate, rate_back)
    far, homes = [], []
    for i in range(cycles):
        t = t_open + i * cyc
        f, fk, fs = window_median(samples, t + out_s + c["skip_s"], t + out_s + hold - c["guard_s"])
        h, hk, hs = window_median(samples, t + out_s + hold + back_s + c["skip_s"], t + cyc - c["guard_s"])
        row_ = {"cycle": i + 1, "far_frames": fk, "home_frames": hk}
        if f is not None:
            f -= home; far.append(f)
            row_.update(far_deg=f, far_spread_deg=fs, far_diff_deg=f - p["expected_deg"], far_diff_pulses=(f - p["expected_deg"]) * PULSES_PER_DEG)
            if ref_deg is not None: row_.update(far_vs_ref_deg=f - ref_deg, far_vs_ref_pulses=(f - ref_deg) * PULSES_PER_DEG)
        if h is not None:
            h -= home; homes.append(h)
            row_.update(home_deg=h, home_spread_deg=hs, home_pulses=h * PULSES_PER_DEG)
            if abs(h) > c["stop_deg"]: find("cycle %d: the home hold is %+.3f deg (%+.0f pulses) from home" % (i + 1, h, h * PULSES_PER_DEG))
        p["cycles"].append(row_)
    p["far_read"] = len(far); p["home_read"] = len(homes)
    if not far or not homes:
        find("the camera read no plateau (%d far ends, %d home holds of %d)" % (len(far), len(homes), cycles)); return out
    fo = statistics.median(far); ho = statistics.median(homes)
    p.update(far_deg=fo, far_min_deg=min(far), far_max_deg=max(far), far_diff_deg=fo - p["expected_deg"],
             far_diff_pulses=(fo - p["expected_deg"]) * PULSES_PER_DEG, home_deg=ho, home_min_deg=min(homes), home_max_deg=max(homes),
             home_pulses=ho * PULSES_PER_DEG, home_inside_noise=max(abs(x) for x in homes) <= c["noise_deg"],
             far_repeat_inside_noise=max(far) - min(far) <= 2 * c["noise_deg"])
    if max(far) - min(far) > c["stop_deg"]: find("the far ends of the cycles differ by %.3f deg" % (max(far) - min(far)))
    if scale_check:
        sc = scale_check_report(fo, n, PULSES_PER_DEG); p["scale_check"] = sc
        p.update(judged="scale check: against n/1388.889 (gear 1) and n/694.444 (gear 2), verdict gear %s" % sc["verdict_gear"])
        if sc["verdict_gear"] is None:
            find("scale check: the far end %+.3f deg is inside the band of neither gear (gear 1 %+.3f, gear 2 %+.3f)" % (fo, sc["gears"]["1"]["expected_deg"], sc["gears"]["2"]["expected_deg"]))
        elif sc["verdict_gear"] != sc["expected_gear"]:
            find("scale check: the far end %+.3f deg says drive gear %d, the run assumed gear %s (%.3f pulses/deg)" % (fo, sc["verdict_gear"], sc["expected_gear"], PULSES_PER_DEG))
    elif ref_deg is not None:
        d = fo - ref_deg
        p.update(far_vs_ref_deg=d, far_vs_ref_pulses=d * PULSES_PER_DEG, far_vs_ref_inside_noise=abs(d) <= 2 * c["noise_deg"], judged="against the calibration step, band %.2f deg" % c["stop_deg"])
        if abs(d) > c["stop_deg"]: find("the far end is %+.3f deg (%+.0f pulses) from the far end of the calibration step" % (d, d * PULSES_PER_DEG))
    else:
        band = c["stop_deg"] + c["scale_allow"] * abs(p["expected_deg"])
        p.update(judged="against n/%.3f, band %.3f deg (%.2f and %.0f %% of the angle for the scale of the view)" % (PULSES_PER_DEG, band, c["stop_deg"], 100 * c["scale_allow"]), far_band_deg=band)
        if abs(fo - p["expected_deg"]) > band: find("the far end is %+.3f deg, n/%.3f is %+.3f: %+.3f beyond the band of %.3f" % (fo, PULSES_PER_DEG, p["expected_deg"], fo - p["expected_deg"], band))
    return out


def camera_envelope(n, ppd=None, centred=False):
    """(low, high) degrees from home the arm may be read at while a pattern of legs of n plays: from home to the
    far end, and the stop band with the scale allowance beyond both. ppd: pulses per degree (PULSES_PER_DEG).
    bench-gear1, centred: legs of n about the start reach n/2 on both sides of home."""
    far = n / (ppd or PULSES_PER_DEG)
    g = CAMERA["stop_deg"] + CAMERA["scale_allow"] * abs(far)
    if centred: return -abs(far) / 2 - g, abs(far) / 2 + g
    return min(0.0, far) - g, max(0.0, far) + g


def gear_of(ppd):
    """The drive gear (1 or 2) of a pulses-per-degree figure, None when it is neither (within PPD_TOLERANCE)."""
    for g, v in GEAR_PPD.items():
        if abs(ppd - v) <= PPD_TOLERANCE * v: return g
    return None


def scale_bands(n):
    """{gear: (expected far end deg, band deg)} of a far end of n pulses without a calibration step."""
    return {g: (n / v, CAMERA["stop_deg"] + CAMERA["scale_allow"] * abs(n / v)) for g, v in GEAR_PPD.items()}


def scale_check_refusal(n):
    """Why legs of n cannot tell the two gears apart (their bands touch), None when they can."""
    b = scale_bands(n)
    (e1, b1), (e2, b2) = b[1], b[2]
    if abs(e2 - e1) <= b1 + b2: return "|n| %d: the bands of gear 1 (%.3f +- %.3f) and gear 2 (%.3f +- %.3f) touch" % (abs(n), e1, b1, e2, b2)
    return None


def scale_check_report(fo, n, ppd):
    """The gear verdict of a far end fo (deg from home) of legs of n pulses, judged against both gears."""
    out = {"far_deg": fo, "n": n, "expected_gear": gear_of(ppd), "gears": {}}
    hits = []
    for g, (e, band) in scale_bands(n).items():
        inside = abs(fo - e) <= band
        out["gears"][str(g)] = {"pulses_per_deg": GEAR_PPD[g], "expected_deg": e, "band_deg": band, "diff_deg": fo - e, "inside": inside}
        if inside: hits.append(g)
    out["verdict_gear"] = hits[0] if len(hits) == 1 else None
    out["measured_pulses_per_deg"] = (n / fo) if fo else None
    out["far_over_gear1"] = fo / (n / GEAR_PPD[1]) if n else None
    return out


def camera_outside(last, home, n, ppd=None, centred=False):
    """The reading (degrees from the home read before the stream) when the last three camera samples are ALL
    outside the envelope of the pattern, None otherwise (one odd frame stops nothing). At 60.6 camera frames a
    second (camhub --mode 60) three frames are about 50 ms (30 ms at 101 fps): FLICKER60.md section 6."""
    if home is None or len(last) < 3: return None
    lo, hi = camera_envelope(n, ppd, centred)
    v = [d - home for _, d in last[-3:]]
    if all(x < lo for x in v) or all(x > hi for x in v): return v[-1]
    return None


class CameraSampler:
    """Arm 0 against the view while a step runs: a thread that reads the camera and notes (time, degrees from the
    home of the view) of every frame the arm is found in. The time is that of the host when the frame arrived."""
    def __init__(self, view_path, index):
        import threading
        self.view = json.loads(Path(view_path).read_text()); self.index = index
        self.samples = []; self.frames = 0; self.error = None; self.last_frame_t = None
        self.ready = threading.Event(); self.quit = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True); self.thread.start()

    def _run(self):
        try:
            import r14_armcam, r14_camsrc
            c = r14_camsrc.open_camera(self.index)    # camhub's ring when R14_CAMHUB is set (it raises, never returns False)
            try:
                for _ in range(40): c.read()
                band = tuple(self.view["band"]); home = self.view["home_raw_deg"]; scale = self.view["scale"]
                self.ready.set()
                while not self.quit.is_set():
                    ok, frame = c.read(); t = time.monotonic()
                    if not ok: time.sleep(0.005); continue
                    self.frames += 1; self.last_frame_t = t
                    got = r14_armcam.arm_angle(frame, band)
                    if got: self.samples.append((t, float((got[0] - home) / scale)))
            finally:
                c.release()
        except Exception as e:  # noqa: BLE001 - the run goes on and is judged without the camera: a finding
            self.error = repr(e); self.ready.set()

    def stop(self):
        self.quit.set(); self.thread.join(5.0)
        return list(self.samples)


DRIVE_KEYS = ("pulse_enable", "alarms", "torque_q_all", "field_good_local", "field_fault", "fresh")


def armed_fault(line):
    """Why the R14:STATUS read while armed, just before the stream opens, is not as it must be (None when it is)."""
    d = row(line or "")
    if not d: return "no R14:STATUS reading while armed before the stream"
    if d.get("pulse_enable") != "1": return "armed before the stream: no pulse permission (pulse_enable=%s)" % d.get("pulse_enable")
    if d.get("alarms") != "0x00": return "armed before the stream: drive alarm (alarms=%s)" % d.get("alarms")
    if d.get("torque_q_all") != "1": return "armed before the stream: the torque latch not set (torque_q_all=%s)" % d.get("torque_q_all")
    return None


def drive_faults(polls, dry=False):
    """(why, readings): why the drive-side readings taken while the engine ran are not as they must be ([] when
    they are), and how many there were. A reading counts as taken while the engine ran when the COM:STREAM?
    asked AFTER it still shows the engine running (and, on the motor, phase 11)."""
    why = []; n = 0
    for p in polls:
        d = p.get("drive")
        if not d or not p.get("state") or (not dry and p.get("phase") != STREAM): continue
        n += 1
        if d.get("pulse_enable") != "1": why.append("t=%.2f s: no pulse permission while the stream ran (pulse_enable=%s)" % (p["t"], d.get("pulse_enable")))
        if d.get("alarms") != "0x00": why.append("t=%.2f s: drive alarm while the stream ran (alarms=%s)" % (p["t"], d.get("alarms")))
        if d.get("torque_q_all") != "1": why.append("t=%.2f s: the torque latch not set while the stream ran (torque_q_all=%s)" % (p["t"], d.get("torque_q_all")))
    return why[:6], n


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

    def peek(self, cmd, prefix, t=0.06):
        """A query in a running stream: the answer, or None when none came in t (nothing is raised, the heartbeat goes on)."""
        self.post(cmd, quiet=True)
        got = [l for l in self.pump(t, prefix) if l.startswith(prefix)]
        return got[-1] if got else None

    def ask(self, cmd, prefix, t=1.0):
        self.post(cmd)
        got = [l for l in self.pump(t, prefix) if l.startswith(prefix)]
        if not got: raise RuntimeError("no answer to " + cmd)
        return got[-1]


def run(a):
    global PULSES_PER_DEG
    a.pulses_per_deg_given = getattr(a, "pulses_per_deg_given", a.pulses_per_deg is not None)
    if a.pulses_per_deg is None: a.pulses_per_deg = PPD_DEFAULT
    why = gear_args_fault(a)
    if why: raise SystemExit(why)
    PULSES_PER_DEG = a.pulses_per_deg       # bench-gear1: every camera figure of this run (694.44 unless asked); build 30+: the board's
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    log = open(out / (a.label + ".log"), "w", encoding="utf-8")
    rec = {"label": a.label, "started": time.strftime("%Y-%m-%d %H:%M:%S"), "dry": a.dry, "rate": a.rate, "n": a.n, "cycles": a.cycles,
           "centred": a.centred, "ramp": a.ramp, "limit": a.limit, "stop": a.stop, "stop_after": a.stop_after,
           "pattern_pulses": total_pulses(a.n, a.cycles), "pulses_per_deg": PULSES_PER_DEG, "scale_check": bool(a.scale_check),
           "poll_s": a.poll_s}
    guard_ppd = GEAR_PPD[2] if a.scale_check else PULSES_PER_DEG   # scale check: the wider envelope (gear 2/1)
    ext = bool(a.rate_back or a.hold_ms)            # the two values of build 24 go on the wire only when asked for
    if ext: rec.update(rate_back=a.rate_back, hold_ms=a.hold_ms)
    track = ext or a.drive_status or a.camera       # the polls of the run are kept in the record
    polls = []; cam = None; marks = {}
    if a.camera:
        # The camera first: when it does not come up nothing is sent to the board.
        cam = CameraSampler(a.camera_view, a.camera_index)
        if not cam.ready.wait(20.0) or cam.error:
            rec["error"] = "camera: %s" % (cam.error or "not ready in 20 s"); rec["ok"] = False; rec["why"] = [rec["error"]]
            cam.quit.set()
            json.dump(rec, open(out / (a.label + ".json"), "w", encoding="utf-8"), indent=1)
            print("FAIL %s %s (nothing was sent to the board)" % (a.label, rec["error"]), flush=True)
            log.close(); return 1
    b = Board(a.port, log)
    refused = None; res = tim = None; pads_after = None; after = {}
    try:
        b.pump(0.3)
        build = row(b.ask("COM:BUILD?", "BUILD:"))
        rec["build"] = build
        # Build 31: pulses per degree from the board, the one source (r14_gear.board: BUILD? gear=, COM:GEAR? ppd_milli
        # and, build 31, COM:LIMIT? cross-checked). --pulses-per-deg, when given, must name the board's gear: a run
        # whose operator and board disagree is refused before anything is sent. A board before build 30 cannot say
        # its gear: --pulses-per-deg (694.44 when not given), as bench-gear1 ran on build 26c.
        scale = r14_gear.board(lambda c, p: b.ask(c, p))
        rec["board_scale"] = scale
        if scale["build"] >= 30:
            if a.pulses_per_deg_given and gear_of(a.pulses_per_deg) != scale["gear"]:
                raise RuntimeError("--pulses-per-deg %s is gear %s; the board is at gear %d (%.3f pulses/deg): refused" % (
                    a.pulses_per_deg, gear_of(a.pulses_per_deg), scale["gear"], scale["ppd"]))
            PULSES_PER_DEG = scale["ppd"]          # the board's figure (r14_gear.board), at either gear
        gear = gear_of(PULSES_PER_DEG)
        rec["gear"] = gear; rec["pulses_per_deg"] = PULSES_PER_DEG
        guard_ppd = GEAR_PPD[2] if a.scale_check else PULSES_PER_DEG   # scale check: the wider envelope (gear 2/1)
        if scale.get("ceiling") is not None:
            why_host = refusal(a.rate, a.n, a.cycles, bool(a.centred), a.ramp, a.limit, a.rate_back, a.hold_ms, ceiling=scale["ceiling"])
            rec["host_refusal_at_board_ceiling"] = why_host
        if (int(build["rev"]), int(build["build"])) < MIN_BUILD:
            raise RuntimeError("the board is rev %s build %s; this script needs build 23" % (build["rev"], build["build"]))
        if ext and (int(build["rev"]), int(build["build"])) < EXT_BUILD:
            raise RuntimeError("the board is rev %s build %s; --rate-back and --hold-ms need build 24" % (build["rev"], build["build"]))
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
        if ext: tail += " %d %d" % (a.rate_back, a.hold_ms)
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
            # The arming wait: COM:KEEP about every 70 ms (the lease is 250 ms), COM:STATUS at most every ARM_POLL_S
            # (build 31 spare step: the <= 4 Hz status-poll rule holds in the arming wait too; it was 15-20 Hz).
            end = time.monotonic() + 3.0; last_q = -1.0
            while True:
                b.post("COM:KEEP %d %d" % (token, arm_id), quiet=True)
                if time.monotonic() - last_q >= ARM_POLL_S:
                    last_q = time.monotonic()
                    st = row(b.ask("COM:STATUS", "COM:state", 0.5))
                    if int(st["state"]) == ARMED: break
                    if int(st["state"]) in (FAULT, OFF) or time.monotonic() > end: raise RuntimeError("did not arm: " + str(st))
                b.pump(0.07)
            cmd = "COM:STREAM %d %d %s" % (token, arm_id, tail)
            marks["armed"] = time.monotonic()
            if a.camera:
                # Armed and at rest for half a second: the home the camera reads before the stream. The heartbeat goes on.
                rest = time.monotonic() + 0.6
                while time.monotonic() < rest:
                    b.post("COM:KEEP %d %d" % (token, arm_id), quiet=True); b.pump(0.07)
                marks["home"] = window_median(list(cam.samples), marks["armed"], time.monotonic())[0]
        if a.drive_status:
            # Armed, immediately before the stream opens.
            if arm_id is not None: b.post("COM:KEEP %d %d" % (token, arm_id), quiet=True)
            rec["drive_armed"] = b.peek("R14:STATUS", "R14:iox=", 0.5)
            rec["status_armed"] = row(b.peek("COM:STATUS", "COM:state", 0.5) or "")
            if arm_id is not None: b.post("COM:KEEP %d %d" % (token, arm_id), quiet=True)
        marks["cmd"] = time.monotonic()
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
            marks["open"] = t0
            limit = t0 + expected_seconds(a.rate, a.n, a.cycles, a.ramp, a.rate_back, a.hold_ms) * 1.5 + 40 + abs(a.n) / 20000.0
            while True:
                now = time.monotonic()
                if not silent and now - last_keep >= 0.08:
                    b.post("COM:KEEP %d %d" % (token, arm_id), quiet=True); last_keep = now
                if a.stop and not stopped and now - t0 >= a.stop_after:
                    stopped = True; rec["stop_sent_s"] = round(now - t0, 4)
                    if a.stop == "stream": b.post("COM:STREAM STOP %d %d" % (token, arm_id))
                    elif a.stop == "estop": b.post("COM:STOP")
                    else: silent = True; b.out("# heartbeat stopped")
                lost_t = getattr(cam, "last_frame_t", None) if cam else None
                if cam and not stopped and (getattr(cam, "error", None) or (lost_t is not None and now - lost_t > CAMERA_LOST_S)):
                    # The camera watchdog: a guard that gets no frame is blind. End the stream in order (as the
                    # guard does) and fail the run: the camera was lost while the motor ran.
                    stopped = True
                    rec["camera_lost"] = {"t": round(now - t0, 3), "error": getattr(cam, "error", None),
                                          "frame_age_s": None if lost_t is None else round(now - lost_t, 3)}
                    b.out("# camera lost (%s): COM:STREAM STOP" % rec["camera_lost"])
                    b.post("COM:STREAM STOP %d %d" % (token, arm_id))
                if cam and not stopped:
                    # The camera guard: the arm read outside the envelope of the pattern ends the stream in
                    # order (COM:STREAM STOP: what is linked plays out, engine 0 walks the booked count home).
                    off = camera_outside(cam.samples[-3:], marks.get("home"), a.n, guard_ppd, bool(a.centred))
                    if off is not None:
                        stopped = True; rec["camera_guard"] = {"t": round(now - t0, 3), "deg": off, "envelope_deg": list(camera_envelope(a.n, guard_ppd, bool(a.centred)))}
                        b.out("# camera guard: arm 0 at %+.3f deg, outside the envelope: COM:STREAM STOP" % off)
                        b.post("COM:STREAM STOP %d %d" % (token, arm_id))
                b.pump(0.01)
                if now - last_poll >= a.poll_s:
                    last_poll = now
                    drv = b.peek("R14:STATUS", "R14:iox=") if a.drive_status else None
                    s = row(b.ask("COM:STREAM?", "STREAM:state", 0.5))
                    status_note({"step": a.label, "phase": "run", "t": round(now - t0, 2), "target_pulses": a.n, "target_deg": round(a.n / PULSES_PER_DEG, 2),
                                 "booked": num(s.get("pos")), "pin0": num(s.get("pad")), "state": num(s.get("phase")), "verdict": "RUNNING"})
                    if track:
                        p = {"t": round(now - t0, 3), "state": num(s.get("state")), "phase": num(s.get("phase")), "stage": num(s.get("stage")),
                             "pos": num(s.get("pos")), "pad": num(s.get("pad"))}
                        if a.drive_status:
                            d = row(drv or ""); p["drive"] = {k: d.get(k) for k in DRIVE_KEYS} if drv else None
                        polls.append(p)
                    if int(s["state"]) == 0 and int(s["phase"]) in (OFF, FAULT, HELD):
                        break
                if now > limit: raise RuntimeError("the run did not end in time")
            rec["seconds"] = round(time.monotonic() - t0, 3)
            marks["exit"] = time.monotonic()
            if a.drive_status: rec["drive_end"] = b.peek("R14:STATUS", "R14:iox=", 0.5)
            if cam: b.pump(1.6)                 # the arm at rest after the run, for the camera
        if cam:
            samples = cam.stop()
            if "open" in marks:
                rec["camera"] = camera_report(samples, marks.get("armed", marks["cmd"] - 0.5), marks["cmd"], marks["open"], marks["exit"], a.rate, a.n, a.cycles,
                                              a.rate_back, a.hold_ms, a.plateau_ref_deg, cam.frames, bool(a.scale_check))
                rec["camera"]["view"] = str(a.camera_view); rec["camera"]["plateau_ref"] = a.plateau_ref
                if cam.error: rec["camera"]["findings"].append("camera: " + cam.error)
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
    if cam: cam.quit.set()
    if track:
        rec["polls"] = polls
        if a.hold_ms and not a.stop:
            # The pin counter in the holds: the polls that found the booked count at the far end.
            at = [p for p in polls if p["state"] and p["pos"] == a.n]
            rec["hold_polls"] = {"far_end": len(at), "pin_at_far_end": sorted(set(p["pad"] for p in at)),
                                 "pin_flat": bool(at) and all(p["pad"] == a.n for p in at)}
    rec["result"] = res; rec["timing"] = tim; rec["refused"] = refused
    rec["stream_end"] = [l for l in b.lines if l.startswith("STREAM:END")]
    rec["held"] = [l for l in b.lines if l.startswith("COM:HELD")]
    if "error" in rec: ok, why = False, [rec["error"]]
    else:
        if rec.get("camera_guard") or rec.get("camera_lost"): a.stop = "stream"        # judged as the ordered stop it was
        ok, why = verdict(a, res, tim, rec.get("status_before", {}), after, pads_after, refused, rec.get("drive_after"))
        if rec.get("camera_lost"): ok = False; why = ["the camera was lost while the stream ran: %s" % rec["camera_lost"]] + list(why)
    if a.drive_status and not refused and "error" not in rec:
        bad, taken = drive_faults(polls, a.dry)
        if not a.dry and armed_fault(rec.get("drive_armed")): bad = [armed_fault(rec.get("drive_armed"))] + bad
        rec["drive_stream"] = {"readings_while_running": taken, "faults": bad,
                               "last_in_phase_11": next((p for p in reversed(polls) if p.get("phase") == STREAM and p.get("drive")), None),
                               "unanswered": len([p for p in polls if "drive" in p and not p["drive"]])}
        if not a.dry and bad: ok = False; why = why + bad
    finding = (rec.get("camera") or {}).get("findings") or []
    if a.camera and "camera" not in rec and not refused and "error" not in rec: finding = ["the camera gave no record"]
    if rec.get("camera_guard"):
        g = rec["camera_guard"]
        finding = ["%.2f s into the stream the camera read arm 0 at %+.3f deg, outside %+.3f..%+.3f: the stream was ended in order" % (
            g["t"], g["deg"], g["envelope_deg"][0], g["envelope_deg"][1])] + list(finding)
    rec["camera_finding"] = finding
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
    if a.camera:
        c = rec.get("camera") or {}; p = c.get("plateau") or {}
        f3 = lambda v: "None" if v is None else "%+.3f" % v
        print("  camera %s: min %s max %s home before %s after %s drift %s deg%s%s" % (
            a.label, f3(c.get("min_deg")), f3(c.get("max_deg")), f3(c.get("home_before_deg")), f3(c.get("home_after_deg")), f3(c.get("drift_deg")),
            " | far end %s (n/%.3f %s, ref %s) home holds %s deg, %s of %s cycles read%s" % (f3(p.get("far_deg")), PULSES_PER_DEG, f3(p.get("expected_deg")), f3(p.get("ref_deg")), f3(p.get("home_deg")), p.get("far_read"), a.cycles,
                " | scale check: gear %s (measured %s pulses/deg)" % (p["scale_check"]["verdict_gear"], "%.1f" % p["scale_check"]["measured_pulses_per_deg"] if p["scale_check"].get("measured_pulses_per_deg") else "None") if p.get("scale_check") else "") if p else "",
            " | FINDING: " + "; ".join(finding) if finding else ""), flush=True)
    log.close(); b.s.close()
    if not ok: return 2 if refused else 1
    return 3 if finding else 0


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
    p.add_argument("--rate-back", type=int, default=0, help="build 24: pulses/s of the legs back (0: as --rate)")
    p.add_argument("--hold-ms", type=int, default=0, help="build 24: ms without a pulse at the end of every leg (0..5000)")
    p.add_argument("--drive-status", action="store_true", help="R14:STATUS armed before the open, at every poll of the stream, and at its end")
    p.add_argument("--camera", action="store_true", help="arm 0 read by the camera while the step runs (needs --camera-view)")
    p.add_argument("--camera-view", default=None, help="the view file of the camera (views/view-m05.json of the bench notes)")
    p.add_argument("--camera-index", type=int, default=1)
    p.add_argument("--plateau-ref", default=None, help="the label of the calibration step this far end is judged against (set by the bench session)")
    p.add_argument("--plateau-ref-deg", type=float, default=None, help="the far end of that calibration step, degrees")
    p.add_argument("--pulses-per-deg", type=float, default=None, help="bench-gear1: command pulses per arm degree, 694.444 (gear 2/1, default) or 1388.889 (gear 1/1); build 30+: must be the board's gear")
    p.add_argument("--scale-check", action="store_true", help="bench-gear1: judge the far end against both gears (needs --camera and --hold-ms >= 700)")
    p.add_argument("--poll-s", type=float, default=POLL_S_DEFAULT, help="bench-gear1: seconds between status polls of a running stream (0.2..1.0)")
    return p


def gear_args_fault(a):
    """Why the bench-gear1 options of a run are not usable, None when they are."""
    if a.pulses_per_deg is None: a.pulses_per_deg = PPD_DEFAULT   # build 31: not given (the board's gear decides on build 30+)
    if gear_of(a.pulses_per_deg) is None: return "--pulses-per-deg %s is neither %s" % (a.pulses_per_deg, " nor ".join("%.3f" % v for v in GEAR_PPD.values()))
    if not POLL_S_DEFAULT <= a.poll_s <= POLL_S_MAX: return "--poll-s %s outside %.1f..%.1f" % (a.poll_s, POLL_S_DEFAULT, POLL_S_MAX)
    if a.scale_check:
        if not a.camera: return "--scale-check needs --camera"
        if a.hold_ms < CAMERA["min_hold_ms"]: return "--scale-check needs --hold-ms of %d or more" % CAMERA["min_hold_ms"]
        if a.plateau_ref_deg is not None or a.plateau_ref is not None: return "--scale-check judges against n, not against a calibration step"
        why = scale_check_refusal(a.n)
        if why: return "--scale-check: " + why
    return None


def cycles_for(seconds, rate, n, rate_back=0, hold_ms=0):
    """--seconds: whole cycles for about this long."""
    if extended(rate, rate_back, hold_ms): return max(1, int(seconds / cycle_seconds(rate, n, rate_back, hold_ms)))
    return max(1, int(seconds * rate / (2 * abs(n))))


def main(argv=None):
    a = parser().parse_args(argv)
    if a.stop == "estop" and not a.dry and not a.home_lost_accepted:
        raise SystemExit("--stop estop on the motor ends with the reference dropped and the motor away from home: "
                         "not for an unattended run (--home-lost-accepted, with the owner at the bench)")
    if a.cycles is None:
        if a.seconds is None: raise SystemExit("--cycles or --seconds")
        a.cycles = cycles_for(a.seconds, a.rate, a.n, a.rate_back, a.hold_ms)
    if a.camera and (a.dry or not a.camera_view):
        raise SystemExit("--camera needs --camera-view, and a motor: not with --dry")
    a.pulses_per_deg_given = a.pulses_per_deg is not None
    if a.pulses_per_deg is None: a.pulses_per_deg = PPD_DEFAULT
    why = gear_args_fault(a)
    if why: raise SystemExit(why)
    if a.label is None:
        a.label = "m0-%s-r%d-n%d-c%d%s%s%s%s%s-%s" % ("dry" if a.dry else "motor", a.rate, a.n, a.cycles, "-centred" if a.centred else "",
                                               "-ramp%d" % a.ramp if a.ramp else "", "-back%d" % a.rate_back if a.rate_back else "",
                                               "-hold%d" % a.hold_ms if a.hold_ms else "", "-" + a.stop if a.stop else "", time.strftime("%H%M%S"))
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
