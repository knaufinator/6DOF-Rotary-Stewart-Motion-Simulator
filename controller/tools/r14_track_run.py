#!/usr/bin/env python3
"""Host-generated motion on the R14 commissioning interface (COM:REF / COM:ARM / COM:TRACK /
COM:DISARM), supervised by the bench camera.

The firmware only follows bounded, rate-limited targets streamed by this tool; the waveform
lives here. Default is axis 0 only. No normal motion, no homing, no automatic retry: any
fault, rejected target, camera loss or camera/command disagreement sends COM:STOP and ends
the run where the arm is. A stopped run reports the counts needed for --recover.
"""
import os
import argparse
import csv
import ctypes
import hashlib
import json
import math
import secrets
import threading
import time
from pathlib import Path

import numpy as np
import serial
from serial.tools.list_ports import comports

import r14_armcam
import r14_gear
import r14_pads
from r14_commission_run import fields
from r14_preflight import decode, encode

# No pulses-per-degree figure of this module's own (build 31, FIX_GUARD): every conversion takes the run's value.
# Camera is given it by its caller (r14_gear.pulses_per_deg(gear) of that run); this tool's own runs take
# TRACK_GEAR, because it accepts COM_CONFIG rev 2..10 only (no gear setting before rev 11 build 30: gear 2).
TRACK_GEAR = 2
AMP_MAX_DEG = 15.0            # prescribed test amplitude; the firmware window is 10500 pulses
PAD_SETTLE = 16               # counted pulses may differ this much from the count at the end of a move (six axes)
UNATTENDED_MASK = 0b100001    # axes 0 and 5 are in the camera view (2026-11-18)
STREAM_S = 0.020              # one target every 20 ms
INTERVAL_MS = 40              # each target is approached over 40 ms, so one late packet does not stall
STEP_MAX = 330                # host-side cap per target (16.5 kHz); firmware rejects above 800
USB_SERIAL = __import__("os").environ.get("STEWART_BOARD_SERIAL", "")   # the board's USB serial (local setting, never committed)


def sine_profile(amp, period, ramp, hold):
    """Raised-cosine in, constant amplitude for `hold`, raised-cosine out. Pulses versus seconds."""
    total = 2 * ramp + hold

    def p(t):
        if t <= 0 or t >= total:
            return 0.0
        env = 1.0
        if t < ramp:
            env = 0.5 * (1 - math.cos(math.pi * t / ramp))
        elif t > ramp + hold:
            env = 0.5 * (1 + math.cos(math.pi * (t - ramp - hold) / ramp))
        return amp * env * math.sin(2 * math.pi * t / period)
    return p, total, 0


def shift_profile(counts, seconds):
    """Smooth one-way move by `counts` (recovery after a stopped run)."""
    def p(t):
        if t <= 0:
            return 0.0
        if t >= seconds:
            return float(counts)
        return counts * 0.5 * (1 - math.cos(math.pi * t / seconds))
    return p, seconds, counts


class Camera(threading.Thread):
    """Reads every frame, measures the arm angle on every `every`-th one, records every fourth."""
    every = 2
    band = None                # image band of the measured arm; None = the axis-0 side view
    extra = ()                 # (name, band, "blob" | "patch") of arms whose image position is recorded as well
    preset = {}                # name -> rest image of a patch arm from an earlier run at the reference

    def __init__(self, out, index, on_abort, ppd):
        super().__init__(daemon=True)
        # The run's pulses per arm degree (r14_gear.pulses_per_deg(gear)): the guard compares the camera with
        # profile(t) / ppd. Required, no default (build 31: a module constant of 694.4445 judged gear-1 runs at twice
        # the real angle and stopped W1 of bench-g31 with a false CAMERA_COMMAND_DEVIATION).
        r14_gear.check_ppd(ppd)
        self.ppd = float(ppd)
        self.out, self.index, self.on_abort = out, index, on_abort
        # R14_CAM_RT=0: the camera records and still enforces the travel limits, but tracking is not judged in real
        # time (a stalled feed gives false stops); the caller checks the arms at home after the run instead.
        self.rt, self.rt_skipped = os.environ.get("R14_CAM_RT", "1") != "0", {}
        if not self.rt:
            def soft(reason):
                if "LIMIT" in reason or "ERROR" in reason:
                    return on_abort(reason)
                key = " ".join(reason.split()[:1])
                self.rt_skipped[key] = self.rt_skipped.get(key, 0) + 1
            self.on_abort = soft
        self.stop_evt, self.started = threading.Event(), threading.Event()
        self.error = None
        self.last_t = 0.0
        self.samples = []          # (host_t, raw angle or nan, columns, rms)
        self.baseline = None
        self.sup = None            # supervision parameters while targets are streamed
        self.missing = self.bad = self.over = 0
        self.extremes = {}
        self.latest = None
        self.blobs = {name: [] for name, _, _ in self.extra}   # (host_t, y, y_left, y_right, x, pixels or score), nan when not seen
        self.blob_sup = {}         # name -> (y at rest, allowed excursion px, px per commanded degree or None,
                                   #          tolerance px, tolerance as a share of the commanded travel)
        self.blob_over, self.blob_bad, self.blob_missing = {}, {}, {}
        self.templates = dict(self.preset)   # patch arms: their image at rest; without a preset, the first measured frame
        self.start()

    def run(self):
        import cv2
        import r14_camsrc
        c = r14_camsrc.open_camera(self.index)   # camhub's ring when R14_CAMHUB is set (raises -> CAMERA_ERROR)
        writer = None
        n = 0
        try:
            if not c.isOpened():
                raise RuntimeError("camera not open")
            while not self.stop_evt.is_set():
                ok, frame = c.read()
                t = time.perf_counter()
                if not ok:
                    raise RuntimeError("camera read failed")
                n += 1
                self.last_t = t
                if n % self.every == 0:
                    r = r14_armcam.arm_angle(frame, self.band)
                    self.samples.append((t, r[0] if r else float("nan"), r[1] if r else 0, r[2] if r else 0.0))
                    self.latest = (t, r, frame)
                    self.supervise(t, r, frame)
                    for name, band, kind in self.extra:
                        if kind == "patch":
                            if name not in self.templates:
                                self.templates[name] = r14_armcam.patch_template(frame, band)
                            b = r14_armcam.arm_patch(frame, band, self.templates[name])
                        else:
                            b = r14_armcam.arm_blob(frame, band)
                        self.blobs[name].append((t,) + (b or (float("nan"),) * 5))
                        self.supervise_blob(name, t, b)
                if n % 4 == 0:
                    if writer is None:
                        writer = cv2.VideoWriter(str(self.out / "camera.avi"), cv2.VideoWriter_fourcc(*"MJPG"), 25,
                                                 (frame.shape[1], frame.shape[0]))
                        cv2.imwrite(str(self.out / "camera-first.jpg"), frame)
                    writer.write(frame)
                self.started.set()
        except Exception as e:  # noqa: BLE001 - reported to the supervisor
            self.error = str(e)
            self.started.set()
            self.on_abort("CAMERA_ERROR " + str(e))
        finally:
            c.release()
            if writer:
                writer.release()

    def relative(self, raw):
        return self.sup["sign"] * (raw - self.baseline)

    def supervise(self, t, r, frame):
        sup = self.sup
        if sup is None or self.baseline is None:
            return
        if r is None:
            self.missing += 1
            if self.missing >= 20:
                self.on_abort("ARM_NOT_SEEN_BY_CAMERA")
            return
        self.missing = 0
        angle = self.relative(r[0])
        tt = t - sup["t0"] - sup["lag"]
        command = sup["profile"](tt) / self.ppd * sup["scale"]
        rate = (sup["profile"](tt + 0.01) - sup["profile"](tt - 0.01)) / 0.02 / self.ppd
        self.over = self.over + 1 if abs(angle) > sup["limit"] else 0
        # A stalled camera feed delivers its frames late: after a gap of more than 50 ms the next 6 frames do not
        # count towards the deviation (the angle limit above still does).
        last = getattr(self, "sup_t", None)   # not last_t: the capture loop has already set that to t
        self.sup_t = t
        if last is not None and t - last > 0.05:
            self.gap_hold = 6 + int((t - last) / 0.01)   # the late frames come at the frame interval
            self.gaps = getattr(self, "gaps", 0) + 1
        hold = getattr(self, "gap_hold", 0)
        self.gap_hold = max(0, hold - 1)
        self.bad = self.bad + 1 if not hold and abs(angle - command) > sup["tol"] + 0.12 * abs(rate) else 0
        if self.over >= 2:
            self.on_abort(f"CAMERA_ANGLE_LIMIT {angle:+.2f} deg")
        if self.bad >= 4:
            self.on_abort(f"CAMERA_COMMAND_DEVIATION camera {angle:+.2f} command {command:+.2f} deg")
        for key, better in (("max", lambda a, b: a > b), ("min", lambda a, b: a < b)):
            if key not in self.extremes or better(angle, self.extremes[key][0]):
                self.extremes[key] = (angle, r, frame.copy())

    def supervise_blob(self, name, t, b):
        """An extra arm against its travel limit and, when its image gain is known, against the command."""
        watch, sup = self.blob_sup.get(name), self.sup
        if watch is None or sup is None:
            return
        if b is None:
            self.blob_missing[name] = self.blob_missing.get(name, 0) + 1
            if self.blob_missing[name] >= int(os.environ.get("R14_BLOB_MISSING", "20")):
                self.on_abort(f"ARM_NOT_SEEN_BY_CAMERA {name}")
            return
        self.blob_missing[name] = 0
        base, limit, gain, tol, rel = watch
        dy = b[0] - base
        self.blob_over[name] = self.blob_over.get(name, 0) + 1 if abs(dy) > limit else 0
        if self.blob_over[name] >= 3:
            self.on_abort(f"CAMERA_IMAGE_LIMIT {name} {dy:+.1f} px")
        if gain is None:
            return
        tt = t - sup["t0"] - sup["lag"]
        command = sup["profile"](tt) / self.ppd
        rate = (sup["profile"](tt + 0.01) - sup["profile"](tt - 0.01)) / 0.02 / self.ppd
        allowed = tol + rel * abs(gain * command) + 0.12 * abs(gain * rate)
        self.blob_bad[name] = self.blob_bad.get(name, 0) + 1 if abs(dy - gain * command) > allowed else 0
        if self.blob_bad[name] >= 4:
            self.on_abort(f"CAMERA_COMMAND_DEVIATION {name} camera {dy:+.1f} px command {gain * command:+.1f} px")

    def blob_median(self, name, seconds):
        """Median blob row, spread and detection ratio of one extra arm over the last `seconds`."""
        now = time.perf_counter()
        recent = [s[1] for s in self.blobs[name] if s[0] >= now - seconds]
        good = np.array([y for y in recent if not math.isnan(y)])
        if not len(recent) or len(good) < 5:
            return None, None, 0.0
        return float(np.median(good)), float(np.std(good)), len(good) / len(recent)

    def median(self, seconds):
        """Median raw angle, spread and detection ratio over the last `seconds`."""
        now = time.perf_counter()
        recent = [s[1] for s in self.samples if s[0] >= now - seconds]
        good = np.array([a for a in recent if not math.isnan(a)])
        if not len(recent) or len(good) < 5:
            return None, None, 0.0
        return float(np.median(good)), float(np.std(good)), len(good) / len(recent)

    def close(self):
        self.stop_evt.set()
        self.join(timeout=5)


class Link(threading.Thread):
    """Owns the USB console: status polling, heartbeat, target stream and the stop command."""

    def __init__(self, port, out):
        super().__init__(daemon=True)
        self.out = out
        self.s = serial.Serial(port=None, baudrate=115200, timeout=0, write_timeout=0.5)
        self.s.port = port
        self.s.dtr = True
        self.s.rts = False
        self.s.open()
        self.lock = threading.Lock()
        self.outbox, self.lines, self.events, self.statuses, self.targets = [], [], [], [], []
        self.raw, self.pending = bytearray(), bytearray()
        self.status = None
        self.token = self.arm_id = 0
        self.mode = "idle"            # idle | keep | track
        self.profile = None
        self.t0 = 0.0
        self.duration = 0.0
        self.final = 0
        self.sent = 0
        self.abort_reason = None
        self.stop_sent = False
        self.rejects = 0
        self.camera = None
        self.stop_evt = threading.Event()
        self.last_keep = self.next_track = self.next_status = 0.0
        self.error = None
        self.start()

    def abort(self, reason):
        if not self.abort_reason:
            self.abort_reason = reason

    def post(self, command):
        with self.lock:
            self.outbox.append(command)

    def _send(self, command):
        self.events.append({"t": time.perf_counter(), "tx": command})
        self.s.write(encode(bytes([2]) + command.encode()) + b"\0")

    def _read(self):
        chunk = self.s.read(4096)
        if not chunk:
            return
        self.raw.extend(chunk)
        self.pending.extend(chunk)
        now = time.perf_counter()
        while 0 in self.pending:
            i = self.pending.index(0)
            wire = bytes(self.pending[:i])
            del self.pending[:i + 1]
            if not wire:
                continue
            try:
                data = decode(wire)
            except ValueError:
                continue
            if not data or data[0] not in (4, 5):
                continue
            for line in data[1:].decode(errors="replace").splitlines():
                self.events.append({"t": now, "rx": line, "channel": data[0]})
                if data[0] != 5:
                    continue
                self.lines.append((now, line))
                if line.startswith("COM:state="):
                    row = fields(line)
                    row["host_t"] = now
                    self.status = row
                    self.statuses.append(row)
                    if self.mode == "track" and row.get("state") == "6":
                        self.abort("FIRMWARE_FAULT " + row.get("reason", "?"))
                elif line.startswith("COM:ACCEPT kind=2 "):
                    self.arm_id = int(fields(line)["arm_id"])
                elif line.startswith("COM:REJECT kind=5"):
                    self.rejects += 1
                    self.abort("TARGET_REJECTED_BY_FIRMWARE")
                elif line.startswith("COM:ERR") and self.mode == "track":
                    self.abort("FIRMWARE_ERROR " + line)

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
                if self.mode == "track":
                    if self.camera and self.camera.rt and now - self.camera.last_t > 0.3:
                        self.abort("CAMERA_STALE")
                    elif now - self.t0 > self.duration and self.sent == self.final:
                        # Every target restarts the firmware segment, so a stream of identical
                        # targets never lets it finish; hold the lease and let it complete.
                        if now - self.last_keep >= 0.05:
                            self._send(f"COM:KEEP {self.token} {self.arm_id}")
                            self.last_keep = now
                    elif now >= self.next_track:
                        t = now - self.t0
                        want = int(round(self.profile(t + INTERVAL_MS / 1000.0)))
                        self.sent += max(-STEP_MAX, min(STEP_MAX, want - self.sent))
                        self._send(f"COM:TRACK {self.token} {self.arm_id} {INTERVAL_MS} {self.sent}")
                        self.targets.append((now, t, self.sent))
                        self.next_track = max(self.next_track + STREAM_S, now - STREAM_S)
                elif self.mode == "keep" and self.arm_id and now - self.last_keep >= 0.05:
                    self._send(f"COM:KEEP {self.token} {self.arm_id}")
                    self.last_keep = now
                if now >= self.next_status:
                    self._send("COM:STATUS")
                    self.next_status = max(self.next_status + 0.04, now - 0.04)
                time.sleep(0.001)
        except Exception as e:  # noqa: BLE001
            self.error = str(e)
            self.abort_reason = self.abort_reason or "LINK_ERROR " + str(e)
            try:
                self._send("COM:STOP")
            except Exception:  # noqa: BLE001
                pass

    def ask(self, command, prefix, timeout=1.0):
        start = len(self.lines)
        self.post(command)
        until = time.perf_counter() + timeout
        while time.perf_counter() < until:
            for _, line in self.lines[start:]:
                if line.startswith(prefix):
                    return line
            time.sleep(0.01)
        raise RuntimeError("no reply to " + command)

    def wait(self, predicate, timeout=2.0, what="state", even_if_stopped=False):
        until = time.perf_counter() + timeout
        fresh = time.perf_counter()
        while time.perf_counter() < until:
            row = self.status
            if row and row["host_t"] > fresh and predicate(row):
                return row
            if self.abort_reason and not even_if_stopped:
                raise RuntimeError("stopped: " + self.abort_reason)
            time.sleep(0.01)
        raise RuntimeError(f"timeout waiting for {what}: {self.status}")

    def close(self):
        self.stop_evt.set()
        self.join(timeout=2)
        try:
            self.s.close()
        finally:
            (self.out / "usb-rx.bin").write_bytes(self.raw)
            (self.out / "events.json").write_text(json.dumps(self.events))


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


def field_off(link):
    """End of a run: field rail off, except at a held stop (rev 10, state 9), whose status row is returned.

    There the firmware keeps the counts and the reference only while the drives keep their supply: field off turns
    the held stop into a fault and drops both."""
    try:
        row = link.wait(lambda r: True, what="status", even_if_stopped=True)
    except Exception:  # noqa: BLE001 - no status: the field goes off as before
        row = None
    if row and row.get("state") == "9":
        return dict(row)
    link.post("R14:FIELD=0")
    return None


def fit_sine(t, y, period):
    """Least-squares a*sin + b*cos + c at a fixed period: amplitude, lag in seconds, offset, rms."""
    w = 2 * math.pi / period
    design = np.column_stack([np.sin(w * t), np.cos(w * t), np.ones_like(t)])
    coef, *_ = np.linalg.lstsq(design, y, rcond=None)
    rms = float(np.sqrt(np.mean((design @ coef - y) ** 2)))
    return float(math.hypot(coef[0], coef[1])), float(-math.atan2(coef[1], coef[0]) / w), float(coef[2]), rms


def best_period(t, y, period):
    candidates = period * np.linspace(0.9, 1.1, 201)
    return float(min(candidates, key=lambda p: fit_sine(t, y, p)[3]))


def analyse(out, link, cam, a, profile, t0, baseline, amp_pulses, ramp, hold):
    PULSES_PER_DEG = cam.ppd                 # the run's figure (the one the guard used)
    """Write the CSV evidence and return measured amplitude, period, lag and rate."""
    summary = {}
    status = [r for r in link.statuses if "sample_us" in r]
    with open(out / "status.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["host_t_s", "fw_sample_us", "state", "pos", "target", "pad", "goal", "span", "perr", "reason"])
        for r in status:
            w.writerow([f"{r['host_t'] - t0:.4f}", r["sample_us"], r["state"], r["pos"], r["target"], r["pad"],
                        r.get("goal"), r.get("span"), r.get("perr"), r.get("reason")])
    with open(out / "targets.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["host_t_s", "profile_t_s", "target_pulses"])
        for now, t, sent in link.targets:
            w.writerow([f"{now - t0:.4f}", f"{t:.4f}", sent])
    cam_t = np.array([s[0] - t0 for s in cam.samples])
    cam_a = np.array([a.cam_sign * (s[1] - baseline) for s in cam.samples])
    with open(out / "camera-angle.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["host_t_s", "camera_deg_relative", "command_deg", "columns", "rms_px"])
        for (t, _, n, rms), rel in zip(cam.samples, cam_a):
            w.writerow([f"{t - t0:.4f}", f"{rel:.4f}", f"{profile(t - t0) / PULSES_PER_DEG:.4f}", n, f"{rms:.2f}"])
    run = [r for r in status if 0 <= r["host_t"] - t0]
    if run:
        pos = np.array([int(r["pos"]) for r in run])
        pad = np.array([int(r["pad"]) for r in run])
        summary.update(fw_max_pos=int(pos.max()), fw_min_pos=int(pos.min()),
                       fw_max_abs_pad_minus_pos=int(np.abs(pad - pos).max()),
                       fw_max_perr=max(int(r.get("perr", 0)) for r in run), status_rows=len(run))
    valid = ~np.isnan(cam_a)
    moving = valid & (cam_t >= 0)
    if moving.any():
        summary.update(camera_max_deg=float(cam_a[moving].max()), camera_min_deg=float(cam_a[moving].min()),
                       camera_detection_ratio=float(valid[cam_t >= 0].mean()))
    if hold > 0 and run:
        window = valid & (cam_t >= ramp) & (cam_t <= ramp + hold)
        if window.sum() > 50:
            period = best_period(cam_t[window], cam_a[window], a.period)
            amp, lag, offset, rms = fit_sine(cam_t[window], cam_a[window], a.period)
            summary.update(camera_amp_deg=amp, camera_lag_s=lag, camera_offset_deg=offset, camera_fit_rms_deg=rms,
                           camera_period_s=period, camera_peak_rate_deg_s=amp * 2 * math.pi / period,
                           command_amp_deg=amp_pulses / PULSES_PER_DEG,
                           command_peak_rate_deg_s=amp_pulses / PULSES_PER_DEG * 2 * math.pi / a.period,
                           camera_over_command=amp / (amp_pulses / PULSES_PER_DEG))
        # Firmware counts on the MCU clock, mapped to host time by the smallest observed latency.
        fw_us = np.array([int(r["sample_us"]) for r in run], dtype=np.int64)
        host = np.array([r["host_t"] - t0 for r in run])
        offset_s = float(np.min(host - fw_us * 1e-6))
        fw_t = fw_us * 1e-6 + offset_s
        window = (fw_t >= ramp) & (fw_t <= ramp + hold)
        if window.sum() > 30:
            amp, lag, _, rms = fit_sine(fw_t[window], pos[window].astype(float), a.period)
            summary.update(fw_amp_pulses=amp, fw_lag_s=lag, fw_fit_rms_pulses=rms,
                           fw_period_s=best_period(fw_t[window], pos[window].astype(float), a.period),
                           fw_peak_rate_pulses_s=amp * 2 * math.pi / a.period)
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
        tt = np.linspace(-1, max(cam_t.max(), 1), 2000)
        ax[0].plot(tt, [profile(x) / PULSES_PER_DEG for x in tt], "k-", lw=1, label="command")
        if run:
            ax[0].plot([r["host_t"] - t0 for r in run], pos / PULSES_PER_DEG, "g.", ms=3, label="firmware count")
        ax[0].plot(cam_t[valid], cam_a[valid], "b.", ms=2, label="camera (uncalibrated)")
        ax[0].set_ylabel("arm angle, deg")
        ax[0].legend(loc="upper right")
        ax[0].grid(True)
        err = cam_a[valid] - np.array([profile(x) / PULSES_PER_DEG for x in cam_t[valid]])
        ax[1].plot(cam_t[valid], err, "r.", ms=2)
        ax[1].set_ylabel("camera minus command, deg")
        ax[1].set_xlabel("seconds from start of motion (host clock)")
        ax[1].grid(True)
        fig.tight_layout()
        fig.savefig(out / "track.png", dpi=110)
    except Exception as e:  # noqa: BLE001 - the plot is optional evidence
        summary["plot_error"] = str(e)
    return summary


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True)
    ap.add_argument("--manual-reference", action="store_true", help="operator states the arms are at the reference now")
    ap.add_argument("--declare-home", action="store_true",
                    help="after a stop that left the counts in doubt (status exact=0 or RETURNED_UNVERIFIED_HOME): "
                         "the owner has set every driven arm on the reference by hand since")
    ap.add_argument("--amp-deg", type=float, default=0.0)
    ap.add_argument("--period", type=float, default=5.0)
    ap.add_argument("--ramp", type=float, default=2.5)
    ap.add_argument("--hold", type=float, default=10.0, help="seconds at full amplitude")
    ap.add_argument("--recover", type=int, help="counts the stopped axis is displaced by; moves by the negative")
    ap.add_argument("--by-camera", action="store_true",
                    help="with --recover on axis 0 alone: the board count was redeclared, the displacement is the one the "
                         "camera measures against the rest angle of the view (the camera is the home reference)")
    ap.add_argument("--axis-mask", type=int, default=1)
    ap.add_argument("--owner-present", action="store_true", help="required for any mask other than axis 0")
    ap.add_argument("--view", help="JSON camera view as for r14_pose_run.py; with the rest image of arm 5 in it, "
                                   "--recover may bring axes 0 and 5 back together (mask 33)")
    ap.add_argument("--camera-index", type=int, default=1)
    ap.add_argument("--cam-sign", type=float, default=1.0, help="image angle sign for positive pulses")
    ap.add_argument("--cam-scale", type=float, default=1.0, help="image degrees per commanded degree")
    ap.add_argument("--cam-lag", type=float, default=0.08)
    ap.add_argument("--cam-tol", type=float, default=1.5)
    ap.add_argument("--pads-set", type=int, choices=(0, 1, 2),
                    help="rev 11 build 13: which STEP pins beside axis 0 the firmware counts in this run, sent as "
                         "COM:PADSEL after the reference: 1 = axes 1 2 3, 2 = axes 4 5, 0 = none. The chip counts four "
                         "pins at a time. Not given: the selection of the board is left as it is")
    a = ap.parse_args()
    PULSES_PER_DEG = r14_gear.pulses_per_deg(TRACK_GEAR)   # the run's figure; COM_CONFIG rev <= 10 is gear 2
    if not a.manual_reference:
        ap.error("explicit --manual-reference required")
    if not 0 <= a.amp_deg <= AMP_MAX_DEG:
        ap.error(f"amplitude is capped at {AMP_MAX_DEG} degrees")
    a.arms, a.home_raw_deg, a.arm_still = [], None, 0.0   # (name, axis, driven, gain, tol px, tol share, band)
    if a.view:
        view = json.loads(Path(a.view).read_text())
        Camera.band = tuple(view["band"])
        a.cam_sign, a.cam_scale = float(view.get("sign", a.cam_sign)), float(view.get("scale", a.cam_scale))
        a.home_raw_deg, a.arm_still = view.get("home_raw_deg"), float(view.get("still_px", 0))
        Camera.extra = tuple((arm["name"], tuple(arm["band"]), arm.get("kind", "blob")) for arm in view.get("arms", []))
        for arm in view.get("arms", []):
            if arm.get("template"):
                import cv2
                Camera.preset[arm["name"]] = cv2.imread(str(Path(a.view).parent / arm["template"]), cv2.IMREAD_GRAYSCALE)
                if Camera.preset[arm["name"]] is None:
                    ap.error("template of " + arm["name"] + " not readable")
            a.arms.append((arm["name"], arm["axis"], arm["axis"] is not None and bool(a.axis_mask >> arm["axis"] & 1),
                           arm.get("gain_px_per_deg"), float(arm.get("tol_px", 8)), float(arm.get("tol_rel", 0.1)),
                           tuple(arm["band"])))
    # Bringing a stopped pair back is the one move of axis 5 without the owner: the view has to hold the rest
    # image of its arm, so that the camera can find it at the reference afterwards.
    homed = {0} | {arm[1] for arm in a.arms if arm[2] and arm[3] is not None and arm[0] in Camera.preset}
    paired = (a.recover is not None and a.home_raw_deg is not None and not a.axis_mask & ~UNATTENDED_MASK
              and all(i in homed for i in range(6) if a.axis_mask >> i & 1))
    if a.axis_mask != 1 and not (a.owner_present or paired):
        ap.error("axes other than 0 need the owner present (--owner-present)")
    if not 1 <= a.axis_mask <= 63 or (a.axis_mask != 1 and a.recover is not None and not (paired or a.owner_present)):
        ap.error("bad axis mask")
    if (a.recover is None) == (a.amp_deg == 0):
        ap.error("give either --amp-deg or --recover")
    amp_pulses = int(round(a.amp_deg * PULSES_PER_DEG))
    if a.recover is not None:
        if not 0 < abs(a.recover) <= 10500:
            ap.error("recover count out of range")
        profile, duration, final = shift_profile(-a.recover, max(4.0, abs(a.recover) / 2500.0))
        ramp = hold = 0.0
    else:
        if amp_pulses * 2 * math.pi / a.period > 14000:
            ap.error("peak rate above 14000 pulses/s")
        ramp, hold = a.ramp, a.hold
        profile, duration, final = sine_profile(amp_pulses, a.period, ramp, hold)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=False)
    result = {"status": "BLOCKED", "amp_deg": a.amp_deg, "amp_pulses": amp_pulses, "period_s": a.period, "ramp_s": ramp,
              "hold_s": hold, "recover": a.recover, "axis_mask": a.axis_mask, "stream_s": STREAM_S,
              "interval_ms": INTERVAL_MS, "normal_motion": False, "homing": False,
              "utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
    link = cam = None
    t0 = None
    baseline = None
    ctypes.windll.winmm.timeBeginPeriod(1)
    try:
        ports = [p for p in comports() if p.vid == 0x303a and p.pid == 0x1001 and p.serial_number == USB_SERIAL]
        if len(ports) != 1:
            raise RuntimeError("USB serial identity not uniquely matched")
        link = Link(ports[0].device, out)
        time.sleep(0.3)
        result["fingerprint"] = link.ask("FINGERPRINT?", "FINGERPRINT:")
        if not result["fingerprint"].startswith("FINGERPRINT:" + USB_SERIAL.replace(":", "").upper() + ","):
            raise RuntimeError("wrong MCU")
        result["version"] = link.ask("VERSION?", "VERSION:")
        fixture = fields(link.ask("FIXTURE?", "FIXTURE:"))
        if fixture.get("hall_mask") != "0" or fixture.get("motion_locked") != "1" or fixture.get("estop_present") != "1":
            raise RuntimeError("wrong fixture build")
        config = fields(link.ask("FIXTURE?", "COM_CONFIG:"))
        result["commission_config"] = config
        if config.get("rev") not in ("2", "3", "4", "5", "6", "7", "8", "9", "10") or config.get("track_window") != "10500" or config.get("track_rate_max") != "20000":
            raise RuntimeError("firmware lacks the bounded streamed-target interface")
        state = link.wait(lambda r: True, what="status")
        result["initial"] = dict(state)
        if state.get("ready") != "1" or state.get("raw_estop") != "0":
            raise RuntimeError("engine not ready or E-stop input open")
        if state.get("state") == "9":
            raise RuntimeError("held stop (state 9): the firmware keeps the counts and the reference where the arms "
                               "stopped. r14_pose_run.py --rearm-park or --rearm-resume with the owner present, or "
                               "reference again by hand; this tool does not start from there")
        if state.get("state") not in ("0", "6"):
            raise RuntimeError("commissioning already active")
        # --recover is the way back from such a stop; any other run would declare an unverified zero the reference.
        refusal = None if a.recover is not None else reference_refusal(state, a.declare_home)
        if refusal:
            raise RuntimeError(refusal)
        displaced = int(state["pos"])
        if a.recover is None and (abs(displaced) > 2 or abs(int(state["target"])) > 2 or abs(int(state["pad"])) > 2):
            raise RuntimeError(f"axis 0 count is {displaced}, not at the reference; use --recover {displaced}")
        result["start_residual_counts"] = displaced      # up to 2 counts (0.003 deg) is taken as the reference
        by_camera = a.by_camera and a.recover is not None and a.axis_mask == 1 and a.home_raw_deg is not None and abs(displaced) <= 2
        # Partial recovery (a recovery that was itself stopped): the owner names the reported count, and the
        # arm 0 camera angle must agree with the remaining distance before anything moves.
        partial = (a.recover is not None and a.home_raw_deg is not None and abs(a.recover) <= 1500
                   and os.environ.get("R14_RECOVER_FROM") == str(displaced))
        if a.recover is not None and displaced != a.recover and not by_camera and not partial:
            raise RuntimeError(f"--recover {a.recover} does not match the reported count {displaced}")
        board = fields(link.ask("R14:STATUS", "R14:iox="))
        result["board_before"] = board
        if board.get("alarms") != "0x00" or board.get("pulse_enable") != "0":
            raise RuntimeError("drive alarm or pulses not inhibited at start")

        cam = Camera(out, a.camera_index, link.abort, PULSES_PER_DEG)
        link.camera = cam
        if not cam.started.wait(timeout=8) or cam.error:
            raise RuntimeError("camera unavailable: " + str(cam.error))
        time.sleep(1.5)
        before, noise, ratio = cam.median(1.0)
        if before is None or ratio < 0.9 or noise > 0.15:
            raise RuntimeError(f"camera cannot see the arm steadily (ratio {ratio}, noise {noise})")
        result["camera_before_enable"] = {"raw_deg": before, "noise_deg": noise, "detection_ratio": ratio}
        if by_camera:
            seen = a.cam_sign * (before - a.home_raw_deg) / a.cam_scale * PULSES_PER_DEG
            result["camera_displaced_counts"] = seen
            if abs(seen - a.recover) > 0.1 / a.cam_scale * PULSES_PER_DEG or abs(a.recover) > 1500:
                raise RuntimeError(f"--recover {a.recover} --by-camera: the camera sees the arm {seen:+.0f} counts from its rest angle")

        if partial:
            seen = a.cam_sign * (before - a.home_raw_deg) / a.cam_scale * PULSES_PER_DEG
            result["camera_displaced_counts"] = seen
            if abs(seen - a.recover) > 0.1 / a.cam_scale * PULSES_PER_DEG:
                raise RuntimeError(f"partial --recover {a.recover}: the camera sees arm 0 {seen:+.0f} counts from its rest angle")
        link.post("R14:FIELD=1")
        until = time.perf_counter() + 3
        while True:
            board = fields(link.ask("R14:STATUS", "R14:iox="))
            if board.get("field_good_local") == "1" and board.get("field_fault") == "0":
                break
            if time.perf_counter() > until:
                raise RuntimeError("field rail did not qualify: " + str(board))
            time.sleep(0.05)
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
        time.sleep(1.2)                       # servos enabled and holding; no targets yet
        baseline, noise, ratio = cam.median(0.8)
        if baseline is None or ratio < 0.9 or noise > 0.15:
            raise RuntimeError("camera lost the arm after enable")
        result["camera_enabled"] = {"raw_deg": baseline, "noise_deg": noise, "enable_shift_deg": baseline - before}
        if abs(baseline - before) > 0.5:
            raise RuntimeError(f"arm moved {baseline - before:+.2f} deg on servo enable")
        held = link.wait(lambda r: True, what="status")
        if held.get("state") != "4" or held.get("pos") != "0" or held.get("pad") != "0":
            raise RuntimeError("not armed at the reference: " + str(held))

        cam.baseline = baseline
        travel = abs(final) / PULSES_PER_DEG if final else a.amp_deg
        result["camera_arms_enabled"] = {}
        for name, axis, driven, gain, tol, rel, band in a.arms:
            y, spread, seen = cam.blob_median(name, 0.8)
            if y is None or seen < 0.9:
                raise RuntimeError(f"camera cannot see {name} (ratio {seen})")
            result["camera_arms_enabled"][name] = {"y": y, "noise": spread, "driven": driven}
            if driven and gain is not None:
                cam.blob_sup[name] = (y, abs(gain) * travel * (1 + rel) + 2 * tol, gain, tol, rel)
            elif not driven and a.arm_still:
                cam.blob_sup[name] = (y, a.arm_still, None, 0.0, 0.0)
        limit = (abs(final) / PULSES_PER_DEG if final else a.amp_deg) * a.cam_scale + 2.0
        t0 = time.perf_counter() + 0.1
        cam.sup = {"t0": t0, "profile": profile, "lag": a.cam_lag, "scale": a.cam_scale, "sign": a.cam_sign,
                   "tol": a.cam_tol, "limit": limit}
        link.profile, link.t0, link.sent = profile, t0, 0
        link.duration, link.final = duration, final
        link.next_track = t0
        link.mode = "track"
        last_print = 0.0
        while time.perf_counter() - t0 < duration + 0.3:
            if link.abort_reason:
                raise RuntimeError("stopped: " + link.abort_reason)
            now = time.perf_counter() - t0
            if now - last_print >= 1.0 and link.status and cam.latest:
                last_print = now
                r = cam.latest[1]
                seen = f"{a.cam_sign * (r[0] - baseline):+7.2f}" if r else "   none"
                print(f"t={now:5.1f}s command={profile(now) / PULSES_PER_DEG:+7.2f} deg count={int(link.status['pos']):+6d} "
                      f"pad={int(link.status['pad']):+6d} camera={seen} deg", flush=True)
            time.sleep(0.02)
        end = link.wait(lambda r: r.get("pos") == str(final) and r.get("target") == str(final) and abs(int(r.get("pad", "99999")) - final) <= PAD_SETTLE
                        and r.get("goal") == str(final), timeout=2.0, what="final count")
        result["end_of_motion"] = dict(end)
        time.sleep(0.8)
        after, noise, _ = cam.median(0.6)
        result["camera_after"] = {"raw_deg": after, "relative_deg": None if after is None else a.cam_sign * (after - baseline),
                                  "noise_deg": noise}
        cam.sup = None
        if final == 0:
            link.post(f"COM:DISARM {link.token} {link.arm_id}")
            done = link.wait(lambda r: r.get("state") == "0" and r.get("reason") == "DISARMED_REFERENCE_KEPT", what="disarm")
            result["disarmed"] = dict(done)
        link.mode = "idle"
        link.post("COM:STOP")
        time.sleep(0.3)
        if final and a.home_raw_deg is not None:
            # The counts now read the recovered distance. They are declared the reference again only when
            # the camera finds every driven arm where the view says it rests.
            home = {"arm0_deg": None if after is None else a.cam_sign * (after - a.home_raw_deg)}
            found = after is not None and abs(after - a.home_raw_deg) <= 0.25
            for name, axis, driven, gain, tol, rel, band in a.arms:
                y, spread, seen = cam.blob_median(name, 0.6)
                if driven and name in Camera.preset:
                    home[name + "_px"] = None if y is None else y - (band[2] + band[3]) / 2
                    found = found and y is not None and seen >= 0.9 and abs(home[name + "_px"]) <= 4
            result["home_check"] = home
            if not found:
                raise RuntimeError("camera does not find the arms at the reference after the recovery: " + str(home))
            # rev 11 build 13: the pin counts are read before the reference zeroes them and clears the record.
            # A stop on a pin count, or a count of axes 1-5 off its booked count, is not declared away.
            r14_pads.record_end(link.ask, result)
            pads = result.get("pads")
            if pads and (pads["record"] or [i for i in pads["mismatch_axes"] if i]):
                raise RuntimeError("pin counts differ from the booked counts: no reference at the recovered home, "
                                   f"axes {pads['mismatch_axes']} diff {pads['diff']} record {pads['record']}")
            token = secrets.randbelow(0x7FFFFFFE) + 1
            link.post(f"COM:REF {token} {a.axis_mask}")
            result["reference_redeclared"] = dict(link.wait(
                lambda r: r.get("ref") == "1" and int(r.get("token", "0")) == token and r.get("pos") == "0"
                and r.get("pad") == "0", what="reference at the recovered home"))
            link.post("COM:STOP")
            time.sleep(0.3)
        result["status"] = "PASS_MOTION_COMPLETE"
    except Exception as e:  # noqa: BLE001
        result["error"] = str(e)
        if link:
            link.abort(str(e))
            time.sleep(0.6)
    finally:
        if cam:
            cam.sup = None
        if link:
            try:
                link.mode = "idle"
                link.post("COM:STOP")
                time.sleep(0.2)
                result["held_stop"] = field_off(link)
                if result["held_stop"]:
                    print("held stop (state 9), reason " + str(result["held_stop"].get("reason")) + ": field left on, "
                          "counts and reference kept. r14_pose_run.py --rearm-park brings the arms home.", flush=True)
                time.sleep(0.5)
                result["final"] = dict(link.wait(lambda r: True, what="status", even_if_stopped=True))
                result["final_board"] = fields(link.ask("R14:STATUS", "R14:iox="))
                # rev 11 build 13: the pin count of every counted axis beside its booked count, and the record
                # of a stop on a pin count (nothing is asked of an older board).
                r14_pads.record_end(link.ask, result)
                result["recover_counts"] = int(result["final"]["pos"])
            except Exception as e:  # noqa: BLE001
                result["final_error"] = str(e)
            result["abort_reason"] = link.abort_reason if result["status"] != "PASS_MOTION_COMPLETE" else None
            result["target_rejects"] = link.rejects
        if cam:
            import cv2
            for key, (angle, r, frame) in cam.extremes.items():
                cv2.imwrite(str(out / f"camera-{key}.jpg"), r14_armcam.annotate(frame, r, f"relative {angle:+.2f}"))
            if cam.latest:
                cv2.imwrite(str(out / "camera-final.jpg"), r14_armcam.annotate(cam.latest[2], cam.latest[1], "final"))
            cam.close()
        if link:
            link.close()
        ctypes.windll.winmm.timeEndPeriod(1)
        if link and cam and t0 is not None and baseline is not None:
            try:
                result["measured"] = analyse(out, link, cam, a, profile, t0, baseline, amp_pulses, ramp, hold)
            except Exception as e:  # noqa: BLE001
                result["analysis_error"] = str(e)
        result["files"] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in out.iterdir() if p.is_file()}
        (out / "result.json").write_text(json.dumps(result, indent=2))
        print(json.dumps({k: v for k, v in result.items() if k not in ("files", "commission_config")}, indent=2))
    return 0 if result["status"] == "PASS_MOTION_COMPLETE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
