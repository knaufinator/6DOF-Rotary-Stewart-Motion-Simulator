"""APP36 offline tests of the AI live tuning tools: the MCP live tools of stewart_mcp.py and the example policy live_policy.py.
Never launches the app, opens a socket or touches hardware: the control API is a fake in this file.

Run: python -m unittest app/tools/test_live_tools.py   (the mcp package is stubbed when it is not installed)
"""
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent


def _stub_mcp():
    """A minimal stand-in for the mcp package (FastMCP.tool() registers and returns the function)."""
    if "mcp" in sys.modules or importlib.util.find_spec("mcp") is not None:
        return False
    m = types.ModuleType("mcp"); srv = types.ModuleType("mcp.server"); fm = types.ModuleType("mcp.server.fastmcp"); ty = types.ModuleType("mcp.types")

    class FastMCP:
        def __init__(self, name):
            self.name = name; self.tools = {}

        def tool(self):
            def deco(f):
                self.tools[f.__name__] = f
                return f
            return deco

        def run(self):
            raise RuntimeError("stub")

    fm.FastMCP = FastMCP; fm.Image = object
    ty.ImageContent = object; ty.TextContent = object
    sys.modules.update({"mcp": m, "mcp.server": srv, "mcp.server.fastmcp": fm, "mcp.types": ty})
    return True


STUBBED = _stub_mcp()


def load_bridge(no_raw, log):
    env = {"STEWART_MCP_LIVE_LOG": log}
    if no_raw:
        env["STEWART_MCP_NO_RAW"] = "1"
    with patch.dict(os.environ, env):
        spec = importlib.util.spec_from_file_location("stewart_mcp_t%d" % no_raw, HERE / "stewart_mcp.py")
        mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


ENV = {"set": True, "gain": [0, 656], "lim": [60000, 100000], "ax_gain_max": [1200] * 6, "ax_lp_min": [3000, 3000, 1500, 3000, 3000, 3000],
       "ax_lp_max": [6000, 6000, 4000, 6000, 6000, 6000], "tilt_k_max": 70, "stored": "ok", "saved_equal": True}


class FakeApp:
    """The app's control API for the live verbs, with a board that glides the gain 250 milli/s (one 0.1 s step per call)."""

    def __init__(self, env=ENV, refuse=None):
        self.env = env; self.gain = 86; self.target = 86; self.calls = []; self.refuse = refuse; self.id = 0; self.op = ("", 0, "")
        self.log = []; self.seq = 0; self.lag = 0.5; self.div = 5.0; self.clip = 0

    def __call__(self, cmd, args=None):
        self.calls.append((cmd, args))
        if cmd == "r14_live_get":
            if self.gain != self.target:
                step = 25 if self.target > self.gain else -25
                self.gain = self.target if abs(self.target - self.gain) <= 25 else self.gain + step
            r = {"state": "STREAMING", "live": {"run": True, "live_run": 1, "slewing": self.gain != self.target,
                                                  "gain_milli": {"now": self.gain, "target": self.target, "arm": 86}},
                 "axes": {"follow": [True] * 6}, "envelope": self.env, "cuelive_op": self.op[0], "cuelive_op_id": self.op[1], "cuelive_op_msg": self.op[2],
                 "cuelive_board": "CUELIVE:run=1 gain_milli=%d/%d/86" % (self.gain, self.target), "log": self.log[-(args or {}).get("n", 20):] if (args or {}).get("n") else []}
            return r
        if cmd == "r14_live_tune":
            self.id += 1
            if self.refuse:
                self.op = ("refused " + self.refuse, self.id, self.refuse)
            else:
                if "gain_milli" in args:
                    self.target = args["gain_milli"]
                self.op = ("ok", self.id, "taken; read back")
            self.log.append({"id": self.id, "replies": ["CUELIVE:ok seq=%d" % self.id], "src": args.get("src"), "note": args.get("note")})
            return {"id": self.id, "lines": ["COM:CUELIVE GAIN %d" % args.get("gain_milli", 0)]}
        if cmd == "r14_metrics":
            self.seq += 1
            return {"samples": [{"seq": self.seq, "run": True, "lag_max_deg": self.lag, "div_pct": self.div, "clip": self.clip, "soft": 0, "stale": 0, "held": 0}]}
        if cmd == "r14_stop":
            return {"requested": True}
        raise AssertionError("unexpected verb %s" % cmd)


class McpLiveTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="live-mcp-")
        self.log = os.path.join(self.tmp, "live_tune_mcp.jsonl")

    def test_no_raw_removes_the_raw_tool(self):
        b = load_bridge(True, self.log)
        if STUBBED:
            self.assertNotIn("stewart_raw", b.mcp.tools)
            for t in ("stewart_r14_metrics", "stewart_r14_live_get", "stewart_r14_live_set", "stewart_r14_stop"):
                self.assertIn(t, b.mcp.tools)
            b2 = load_bridge(False, self.log)
            self.assertIn("stewart_raw", b2.mcp.tools)
        for name in ("stewart_r14_open", "stewart_r14_arm", "stewart_r14_env"):
            self.assertFalse(hasattr(b, name), "no tool may arm, open or write the envelope")

    def test_live_set_needs_a_reason(self):
        b = load_bridge(True, self.log)
        with patch.object(b, "_call", FakeApp()):
            with self.assertRaises(ValueError):
                b.stewart_r14_live_set(reason=" ", gain_milli=300)
            with self.assertRaises(ValueError):
                b.stewart_r14_live_set(reason="x")

    def test_inside_the_envelope_before_and_after(self):
        b = load_bridge(True, self.log)
        app = FakeApp()
        with patch.object(b, "_call", app), patch.object(b.time, "sleep", lambda s: None):
            r = b.stewart_r14_live_set(reason="lag 0.5 deg, raise", gain_milli=300, settle_s=5.0)
        self.assertEqual(r["outcome"], "ok")
        self.assertEqual(r["before"]["gain_milli"]["now"], 86)
        self.assertEqual(r["after"]["gain_milli"]["now"], 300)   # read back after the glide settled
        sent = [a for c, a in app.calls if c == "r14_live_tune"]
        self.assertEqual(sent, [{"gain_milli": 300, "src": "mcp", "note": "lag 0.5 deg, raise"}])
        rows = [json.loads(x) for x in Path(self.log).read_text(encoding="utf-8").splitlines()]
        self.assertEqual(rows[-1]["outcome"], "ok"); self.assertEqual(rows[-1]["reason"], "lag 0.5 deg, raise")
        self.assertEqual(rows[-1]["before"]["gain_milli"]["now"], 86); self.assertEqual(rows[-1]["after"]["gain_milli"]["now"], 300)

    def test_outside_the_envelope_sends_nothing(self):
        b = load_bridge(True, self.log)
        app = FakeApp()
        with patch.object(b, "_call", app), patch.object(b.time, "sleep", lambda s: None):
            for kw, why in ((dict(gain_milli=700), "ENV_GAIN"), (dict(axis="heave", axis_gain_milli=1000, axis_lp_mhz=1000), "ENV_AX_LP"),
                            (dict(axis="roll", axis_gain_milli=1300), "ENV_AX_GAIN"), (dict(lim_mpct=50000), "ENV_LIM"), (dict(in_lp_mhz=7000), "ENV_AX_LP")):
                r = b.stewart_r14_live_set(reason="test", **kw)
                self.assertEqual((r["outcome"], r["why"], r["sent"]), ("refused_mcp", why, False))
        self.assertFalse([c for c, _ in app.calls if c == "r14_live_tune"], "nothing sent")
        self.assertEqual(len(Path(self.log).read_text(encoding="utf-8").splitlines()), 5)

    def test_no_envelope_only_revert(self):
        b = load_bridge(True, self.log)
        app = FakeApp(env={"set": False})
        with patch.object(b, "_call", app), patch.object(b.time, "sleep", lambda s: None):
            self.assertEqual(b.stewart_r14_live_set(reason="t", gain_milli=100)["why"], "NO_ENVELOPE")
            self.assertEqual(b.stewart_r14_live_set(reason="back", revert=True)["outcome"], "ok")

    def test_board_refusal_reported(self):
        b = load_bridge(True, self.log)
        with patch.object(b, "_call", FakeApp(refuse="ENV_GAIN")), patch.object(b.time, "sleep", lambda s: None):
            r = b.stewart_r14_live_set(reason="t", gain_milli=300)
        self.assertEqual(r["outcome"], "refused ENV_GAIN")

    def test_stop_always(self):
        b = load_bridge(True, self.log)
        app = FakeApp()
        with patch.object(b, "_call", app):
            self.assertEqual(b.stewart_r14_stop(), {"requested": True})


sys.path.insert(0, str(HERE))
import live_policy  # noqa: E402


class Clock:
    def __init__(self): self.t = 0.0

    def __call__(self): return self.t


class PolicyTests(unittest.TestCase):
    def run_policy(self, app, steps, **opts):
        clk = Clock()
        pol = live_policy.GainClimb(live_policy.ControlBackend(lambda c, a=None: {"ok": True, "result": app(c, a)} if c != "r14_live_tune" else {"ok": True, "result": app(c, a)}),
                                    clock=clk, **opts)
        out = []
        for k in range(steps):
            clk.t = float(k)
            out.append(pol.step())
            for _ in range(4):
                app("r14_live_get", {"n": 0})   # the board glides between decisions
        return pol, out

    def test_climbs_to_the_envelope_and_stays(self):
        app = FakeApp()
        pol, out = self.run_policy(app, 200, hold_s=2.0)
        self.assertEqual(app.target, 656)
        self.assertTrue(all(a["gain_milli"] <= 656 for c, a in app.calls if c == "r14_live_tune"), "never past the envelope")
        self.assertIn("at_limit", [d["decision"] for d in out])
        ups = [a["gain_milli"] for c, a in app.calls if c == "r14_live_tune"]
        self.assertTrue(all(b > a for a, b in zip(ups, ups[1:])), "climbs only")
        self.assertTrue(all(x <= max(round(y * 1.05), y + 5) for y, x in zip([86] + ups, ups)), "5 % steps (rounded; at least 5 milli)")

    def test_backs_off_on_an_event_and_holds(self):
        app = FakeApp()
        pol, _ = self.run_policy(app, 40, hold_s=2.0)
        g0 = app.target
        app.lag = 12.0   # an event: lag past 10 deg
        clk = pol.clock
        clk.t = 100.0
        d = pol.step()
        self.assertEqual(d["decision"], "back_off")
        self.assertEqual(app.target, max(0, round(g0 * 0.8)))
        app.lag = 0.5
        clk.t = 101.0
        d2 = pol.step()
        self.assertNotEqual(d2["decision"], "raise", "held after a back-off")

    def test_divergence_event(self):
        app = FakeApp(); app.div = 70.0
        _, out = self.run_policy(app, 3)
        self.assertEqual(out[0]["decision"], "back_off")

    def test_no_envelope_waits(self):
        app = FakeApp(env={"set": False})
        _, out = self.run_policy(app, 3)
        self.assertTrue(all(d["decision"] == "wait" for d in out))
        self.assertFalse([c for c, _ in app.calls if c == "r14_live_tune"])

    def test_log_has_inputs_and_before(self):
        tmp = tempfile.mkdtemp(prefix="pol-")
        app = FakeApp(); clk = Clock()
        pol = live_policy.GainClimb(live_policy.ControlBackend(lambda c, a=None: {"ok": True, "result": app(c, a)}), clock=clk,
                                    log_path=os.path.join(tmp, "policy.jsonl"))
        pol.step()
        rows = [json.loads(x) for x in Path(tmp, "policy.jsonl").read_text(encoding="utf-8").splitlines()]
        self.assertEqual(rows[0]["decision"], "raise")
        for k in ("lag_p95", "div_max_pct", "gain_now", "want", "before", "reply"):
            self.assertIn(k, rows[0])

    def test_unknown_option(self):
        with self.assertRaises(ValueError):
            live_policy.GainClimb(None, foo=1)


if __name__ == "__main__":
    unittest.main()
