#!/usr/bin/env python3
"""APP36 (DESIGN36 section 6.2): an example closed-loop live tuning policy, the overall cue gain only (KISS).

It reads the board's live metrics window (COM:LIVEM?, through the app's control API r14_metrics) and asks for a new overall
gain through r14_live_tune (src "policy"; the ESP glides to it and refuses anything outside its stored envelope). Every
decision is logged with its inputs and the board's values before and after. It never arms, opens, writes the envelope,
saves, or touches LIMIT / window / divergence / LIVECFG: the app's live verbs cannot reach them.

    every period_s: the windows of the last window_s seconds
    event = div_pct > div_event_pct or lag_max_deg > lag_event_deg or the run's clip count rose or stale > 0 or held > 0
    good  = lag p95 < lag_good_deg and div_pct max < div_good_pct and soft == 0
    event:                               gain *= down (not below the envelope's min); hold hold_s       (back off at once)
    good, hold_s since a change, settled: gain = min(gain * up, envelope max)
    else: keep

Back-ends: ControlBackend (the app's TCP control API, the runner's or an MCP host's call function). The same class runs
against the simulated build-36 board in a capture run (SIMULATION: the board's own cue / pose / IK / LiveGen6 code on the
frames sent) and against the real board (the main session, after the spare-board proofs).
"""
from __future__ import annotations

import json
import math
import time


DEFAULTS = {
    "period_s": 1.0, "window_s": 5.0, "hold_s": 5.0,
    "lag_good_deg": 3.0, "div_good_pct": 30.0,
    "lag_event_deg": 10.0, "div_event_pct": 60.0,
    "up": 1.05, "down": 0.80, "min_step_milli": 5,
}


class ControlBackend:
    """The app's control API through a call(cmd, args) -> response dict function (the runner's call, or a socket helper)."""

    def __init__(self, call):
        self.call = call

    def _ok(self, r):
        if not r.get("ok"):
            raise RuntimeError(r.get("error", "control call failed"))
        return r["result"]

    def metrics(self, since_seq):
        return self._ok(self.call("r14_metrics", {"since_seq": since_seq, "max_n": 600}))

    def live_get(self):
        return self._ok(self.call("r14_live_get", {"n": 0}))

    def set_gain(self, gain_milli, note):
        r = self.call("r14_live_tune", {"gain_milli": int(gain_milli), "src": "policy", "note": note})
        return r


def p95(v):
    if not v:
        return 0.0
    s = sorted(v)
    return s[min(len(s) - 1, int(math.ceil(0.95 * len(s))) - 1)]


class GainClimb:
    def __init__(self, backend, log_path=None, clock=time.monotonic, **opts):
        self.b = backend
        self.o = dict(DEFAULTS)
        for k, v in opts.items():
            if k not in DEFAULTS:
                raise ValueError("unknown policy option %s" % k)
            self.o[k] = type(DEFAULTS[k])(v)
        self.clock = clock
        self.log_path = log_path
        self.win = []              # (t, sample)
        self.seq = 0
        self.t_change = None
        self.clip0 = None
        self.decisions = []
        self.last_gain = None

    def _log(self, d):
        self.decisions.append(d)
        if self.log_path:
            with open(self.log_path, "a", encoding="utf-8") as f:
                f.write(json.dumps(d) + "\n")

    def step(self):
        """One decision. Returns the decision record."""
        now = self.clock()
        m = self.b.metrics(self.seq)
        for s in m.get("samples", []):
            self.seq = max(self.seq, int(s["seq"]))
            if s.get("run"):
                self.win.append((now, s))
        self.win = [(t, s) for t, s in self.win if now - t <= self.o["window_s"]]
        live = self.b.live_get()
        lv = live.get("live") or {}
        env = live.get("envelope") or {}
        d = {"t": round(now, 3), "state": live.get("state"), "n": len(self.win), "decision": "wait"}
        if not lv.get("run") or not env.get("set") or not self.win:
            d["why"] = "not streaming" if not lv.get("run") else ("no envelope on the board" if not env.get("set") else "no metrics yet")
            self._log(d)
            return d
        g = lv["gain_milli"]
        lags = [s["lag_max_deg"] for _, s in self.win if s.get("lag_max_deg", -1) >= 0]
        divs = [s["div_pct"] for _, s in self.win if s.get("div_pct", -1) >= 0]
        clip = max(s.get("clip", 0) for _, s in self.win)
        if self.clip0 is None:
            self.clip0 = clip
        soft = sum(s.get("soft", 0) for _, s in self.win)
        stale = sum(s.get("stale", 0) for _, s in self.win)
        held = sum(s.get("held", 0) for _, s in self.win)
        d.update(gain_now=g["now"], gain_target=g["target"], gain_arm=g["arm"], lag_p95=round(p95(lags), 3), lag_max=round(max(lags or [0]), 3),
                 div_max_pct=round(max(divs or [0]), 2), clip=clip, soft=soft, stale=stale, held=held, slewing=bool(lv.get("slewing")),
                 env_gain=env.get("gain"))
        lo, hi = env["gain"]
        event = (d["div_max_pct"] > self.o["div_event_pct"] or d["lag_max"] > self.o["lag_event_deg"] or clip > self.clip0 or stale > 0 or held > 0)
        good = d["lag_p95"] < self.o["lag_good_deg"] and d["div_max_pct"] < self.o["div_good_pct"] and soft == 0
        since = None if self.t_change is None else now - self.t_change
        want = None
        if event:
            want = max(lo, int(round(g["target"] * self.o["down"])))
            d["decision"] = "back_off"
        elif good and (since is None or since >= self.o["hold_s"]) and not lv.get("slewing"):
            want = min(hi, int(round(g["target"] * self.o["up"])))
            if want - g["target"] < self.o["min_step_milli"]:
                want = min(hi, g["target"] + int(self.o["min_step_milli"]))
            d["decision"] = "raise"
        else:
            d["decision"] = "hold"
            d["why"] = "settling" if lv.get("slewing") else ("held after a change" if since is not None and since < self.o["hold_s"] else "inside the band")
        if want is not None and want != g["target"]:
            note = "%s: lag p95 %.2f deg max %.2f, div %.1f %%, clip %s soft %s stale %s held %s -> gain %d" % (
                d["decision"], d["lag_p95"], d["lag_max"], d["div_max_pct"], clip, soft, stale, held, want)
            r = self.b.set_gain(want, note)
            d.update(want=want, reply=(r.get("result") if r.get("ok") else {"error": r.get("error")}), before=g)
            if r.get("ok"):
                self.t_change = now
                self.clip0 = clip
            if d["decision"] == "back_off":
                self.win = []          # judge the new gain on fresh windows
        elif want is not None:
            d["why"] = "%s asked, already at the envelope's %s" % (d["decision"], "max" if d["decision"] == "raise" else "min")
            d["decision"] = "at_limit"
        self._log(d)
        return d

    def run(self, stop, duration_s=None):
        """Decisions every period_s until stop() is true or duration_s passes."""
        t0 = self.clock()
        while not stop() and (duration_s is None or self.clock() - t0 < duration_s):
            try:
                self.step()
            except Exception as e:  # noqa: BLE001  the policy never takes the session down; logged
                self._log({"t": round(self.clock(), 3), "decision": "error", "error": repr(e)})
            time.sleep(self.o["period_s"])
        return self.decisions


if __name__ == "__main__":
    import argparse
    import socket

    ap = argparse.ArgumentParser(description="APP36 example gain policy against a running app (control API)")
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--secs", type=float, default=60.0)
    ap.add_argument("--log", default="policy.jsonl")
    ap.add_argument("--opts", default="{}", help="JSON of options (%s)" % ", ".join(DEFAULTS))
    a = ap.parse_args()

    def call(cmd, args=None):
        with socket.create_connection(("127.0.0.1", a.port), timeout=5) as s:
            s.sendall((json.dumps({"id": 1, "cmd": cmd, "args": args or {}}) + "\n").encode())
            buf = b""
            while not buf.endswith(b"\n"):
                d_ = s.recv(65536)
                if not d_:
                    break
                buf += d_
        return json.loads(buf.decode())

    pol = GainClimb(ControlBackend(call), log_path=a.log, **json.loads(a.opts))
    pol.run(lambda: False, a.secs)
