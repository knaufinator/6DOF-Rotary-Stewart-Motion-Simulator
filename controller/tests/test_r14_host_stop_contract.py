"""Host run tools against the rev 10 stop states: no reference of their own after an unverified return,
and no field-off at a held stop. The functions are taken out of the tool sources; no port is opened."""

import ast
import math
from pathlib import Path
import re
import threading
import types
import unittest


TOOLS = Path(__file__).resolve().parents[1] / "tools"
POSE = (TOOLS / "r14_pose_run.py").read_text(encoding="utf-8")
TRACK = (TOOLS / "r14_track_run.py").read_text(encoding="utf-8")
COMMISSION = (TOOLS / "r14_commission_run.py").read_text(encoding="utf-8")


def functions(source, *names):
    """The named top-level functions of a tool, compiled alone (the tools import serial and the camera)."""
    tree = ast.parse(source)
    found = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name in names]
    if len(found) != len(names):
        raise AssertionError(f"missing in the tool source: {set(names) - {node.name for node in found}}")
    scope = {}
    exec(compile(ast.Module(body=found, type_ignores=[]), "<tool>", "exec"), scope)
    return [scope[name] for name in names]


class Link:
    """What field_off uses of the tool link: the latest status row and the command queue."""

    def __init__(self, row):
        self.row, self.posted = row, []

    def post(self, command):
        self.posted.append(command)

    def wait(self, predicate, timeout=2.0, what="state", even_if_stopped=False):
        if self.row is None:
            raise RuntimeError("timeout waiting for " + what)
        assert even_if_stopped, "the end of a run reads the status also after an abort"
        return self.row


HOME = {"state": "0", "ref": "0", "pos": "0", "target": "0", "pad": "0"}


class ReferenceAfterUnverifiedReturn(unittest.TestCase):
    def check(self, source):
        (refusal,) = functions(source, "reference_refusal")
        clean = dict(HOME, reason="PARKED_REFERENCE_KEPT", exact="1")
        self.assertIsNone(refusal(clean, False))
        self.assertIsNone(refusal(dict(HOME, reason="BOOT"), False), "firmware before rev 10 has no exact field")
        returned = dict(HOME, reason="RETURNED_UNVERIFIED_HOME", exact="0")
        self.assertIn("--declare-home", refusal(returned, False))
        self.assertIsNotNone(refusal(dict(returned, exact="1"), False))
        self.assertIsNotNone(refusal(dict(HOME, state="6", reason="STOP_OR_EXTERNAL_FAULT", exact="0"), False))
        self.assertIsNone(refusal(returned, True), "the owner declared home")

    def test_pose_run_refuses_its_own_reference(self):
        self.check(POSE)
        main = POSE.split("def main():", 1)[1]
        self.assertIn("reference_refusal(state, a.declare_home)", main)
        self.assertLess(main.index("reference_refusal(state, a.declare_home)"), main.index('link.post(f"COM:REF '),
                        "COM:REF is sent before the stop state was looked at")
        self.assertEqual(main.count('link.post(f"COM:REF '), 1)

    def test_track_run_refuses_its_own_reference(self):
        self.check(TRACK)
        main = TRACK.split("def main():", 1)[1]
        self.assertLess(main.index("reference_refusal(state, a.declare_home)"), main.index('link.post(f"COM:REF '))


class FieldAtHeldStop(unittest.TestCase):
    def test_field_stays_on_at_a_held_stop(self):
        (field_off,) = functions(TRACK, "field_off")
        link = Link({"state": "9", "ref": "1", "reason": "STOP_OR_EXTERNAL_HELD", "host_t": 1.0})
        held = field_off(link)
        self.assertEqual(link.posted, [], "field off at a held stop turns it into a fault and drops the reference")
        self.assertEqual(held["reason"], "STOP_OR_EXTERNAL_HELD")

    def test_field_goes_off_everywhere_else(self):
        (field_off,) = functions(TRACK, "field_off")
        for row in ({"state": "0"}, {"state": "6", "reason": "HARDWARE_PERMISSION_LOST"}, {"state": "4"}, None):
            link = Link(row)
            self.assertIsNone(field_off(link))
            self.assertEqual(link.posted, ["R14:FIELD=0"], str(row))

    def test_track_run_ends_through_field_off(self):
        main = TRACK.split("def main():", 1)[1]
        self.assertNotIn("R14:FIELD=0", main, "the run end must not switch the field off without looking at the state")
        self.assertIn('result["held_stop"] = field_off(link)', main.split("finally:", 1)[1])

    def test_track_run_names_the_held_stop_at_start(self):
        main = TRACK.split("def main():", 1)[1]
        held = main.index('if state.get("state") == "9":')
        self.assertLess(held, main.index('raise RuntimeError("commissioning already active")'))
        self.assertIn("--rearm-park", main[held:held + 400])



# -- Scenario matrix, host rows --------------------------------------------------------------------------------
# The link class of the pose tool and its start, park and re-arm functions run here as they are in the tool
# source, on a wire that is a byte buffer and a clock that is a number: no serial module, no port, no thread.
# One test per matrix row; each prints  SCENARIO <row id> <name> PASS|FAIL <figures>.

MAIN = POSE.split("def main():", 1)[1]


def pieces(source, *names):
    """Top-level functions, classes and constants of a tool by name, as syntax nodes in source order."""
    def name(node):
        if isinstance(node, (ast.FunctionDef, ast.ClassDef)):
            return node.name
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            return node.targets[0].id
        return None
    found = [node for node in ast.parse(source).body if name(node) in names]
    if {name(node) for node in found} != set(names):
        raise AssertionError(f"missing in the tool source: {set(names) - {name(node) for node in found}}")
    return found


def main_wait(what, **names):
    """The link.wait(...) of the pose tool's main() with this `what`: its predicate and its timeout, evaluated."""
    main = next(node for node in ast.parse(POSE).body if isinstance(node, ast.FunctionDef) and node.name == "main")
    for node in ast.walk(main):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "wait":
            given = {k.arg: k.value for k in node.keywords}
            if isinstance(given.get("what"), ast.Constant) and given["what"].value == what:
                predicate = eval(compile(ast.Expression(node.args[0]), "<main>", "eval"), dict(names))
                timeout = eval(compile(ast.Expression(given["timeout"]), "<main>", "eval"), dict(names)) if "timeout" in given else 2.0
                return predicate, timeout
    raise AssertionError("main() has no link.wait for " + what)


class Clock:
    """time.perf_counter and time.sleep of the tools. A sleep of the test thread runs the link loop for that long;
    a sleep inside the loop moves the clock and lets the firmware side act."""

    def __init__(self):
        self.now, self.link, self.until = 100.0, None, None

    def perf_counter(self):
        return self.now

    def sleep(self, seconds):
        link = self.link
        if link is None or self.until is not None:
            self.now += seconds
            if link is not None:
                link.fw.tick(self.now)
                if self.now >= self.until:
                    link.stop_evt.set()
            return
        self.until = self.now + seconds
        link.stop_evt.clear()
        try:
            link.run()
        finally:
            self.until = None
        if link.error:
            raise AssertionError("the link loop failed: " + link.error)


class Wire:
    """Stands where serial.Serial stands in the link: frames are channel byte, text, zero byte."""

    def __init__(self):
        self.rx = bytearray()

    def read(self, size):
        chunk = bytes(self.rx[:size])
        del self.rx[:size]
        return chunk


class Firmware:
    """The console as the host sees it: a status row on COM:STATUS, replies per command word, timed actions."""

    def __init__(self, clock, wire, **row):
        self.clock, self.wire = clock, wire
        self.row = dict(state="0", ready="1", ref="1", token="77", arm_id="5", pos="0", target="0", pad="0", mask="33",
                        goal="0", raw_estop="0", reason="BOOT", eng="0", g="0", parked="1", gaps="0", jumps="0",
                        rejoins="0", away="0", exact="1")
        self.set(**row)
        self.got, self.reply, self.due, self.step = [], {}, [], None
        self.commanded_park, self.axes = False, None

    def say(self, line):
        self.wire.rx += bytes([5]) + line.encode() + b"\0"

    def set(self, **row):
        self.row.update({key: str(value) for key, value in row.items()})

    def after(self, seconds, action):
        self.due.append((self.clock.now + seconds, action))

    def command(self, text):
        self.got.append((self.clock.now, text))
        word = text.split()[0]
        if word == "COM:STATUS":
            self.say("COM:" + " ".join(f"{key}={value}" for key, value in self.row.items()))
        elif word in self.reply:
            self.reply[word](text)

    def tick(self, now):
        due = [item for item in self.due if item[0] <= now]
        self.due = [item for item in self.due if item[0] > now]
        for _, action in due:
            action()
        if self.step:
            self.step(now)

    def sent(self, *words):
        return [(t, text) for t, text in self.got if text.split()[0] in words]


class Bench:
    """PoseLink of the tool on the wire above. `tool` holds the tool's own functions and constants."""

    def __init__(self, **row):
        self.clock, self.wire, self.printed = Clock(), Wire(), []
        self.fw = Firmware(self.clock, self.wire, **row)
        base = pieces(TRACK, "Link", "INTERVAL_MS", "STREAM_S", "STEP_MAX")
        link_class = next(node for node in base if isinstance(node, ast.ClassDef))
        link_class.bases = []                               # not a thread: the test steps the loop
        link_class.body = [node for node in link_class.body
                           if not (isinstance(node, ast.FunctionDef) and node.name in ("__init__", "_send", "close"))]
        nodes = pieces(COMMISSION, "fields") + base + pieces(
            POSE, "PoseLink", "ENGAGE_REV", "ENG_RUN", "PARKED_KEPT", "PAD_TOLERANCE", "keyed", "six", "read_axes", "rearm",
            "park", "rearm_park", "reference_refusal", "attenuated_spans", "engagement",
            "PREROLL_MARGIN_S", "PREROLL_EXTENSIONS", "INJECT_COMMANDS", "INJECT_EXIT", "INJECT_SETTLE_S", "INJECT_END_STATES",
            "preroll_wait", "injected_outcome")
        # No `serial` in this scope: a tool path that opened a port would fail on the name.
        scope = {"time": self.clock, "decode": bytes, "re": re, "math": math, "threading": threading,
                 "print": lambda *a, **k: self.printed.append(" ".join(str(v) for v in a))}
        exec(compile(ast.Module(body=nodes, type_ignores=[]), "<tools>", "exec"), scope)
        bench = self

        def init(link, port, out):
            assert port is None and out is None
            link.s, link.fw, link.lock = bench.wire, bench.fw, threading.Lock()
            link.outbox, link.lines, link.events, link.statuses, link.targets = [], [], [], [], []
            link.raw, link.pending = bytearray(), bytearray()
            link.status = None
            link.token = link.arm_id = 0
            link.mode, link.profile = "idle", None
            link.t0 = link.duration = 0.0
            link.final = link.sent = link.rejects = 0
            link.abort_reason, link.stop_sent, link.camera, link.error = None, False, None, None
            link.stop_evt = threading.Event()
            link.last_keep = link.next_track = link.next_status = 0.0

        def send(link, command):
            link.events.append({"t": bench.clock.now, "tx": command})
            bench.fw.command(command)

        scope["Link"].__init__, scope["Link"]._send = init, send
        self.tool = scope
        self.link = scope["PoseLink"](None, None)
        self.clock.link = self.link

    def run(self, seconds):
        self.clock.sleep(seconds)

    def beat_gap(self, since, until=None):
        """Longest silence of the heartbeat (COM:KEEP and COM:POSE both feed the 250 ms lease), in seconds."""
        until = self.clock.now if until is None else until
        at = [since] + [t for t, _ in self.fw.sent("COM:KEEP", "COM:POSE", "COM:PARK") if since <= t <= until] + [until]
        return max(b - a for a, b in zip(at, at[1:]))


def heave(t):
    """Profile of the streamed runs here: 2 mm at 0.5 Hz, so 6.3 um/ms at most."""
    return 2000.0 * math.sin(2 * math.pi * 0.5 * t)


HEAVE_UM_PER_MS = 2000.0 * 2 * math.pi * 0.5 / 1000.0


def streaming(**row):
    """A rev 10 run in the middle of its profile: armed, tracking, full gain."""
    bench = Bench(**dict(dict(state="7", reason="TRACKING", eng="2", g="1000", parked="0"), **row))
    link = bench.link
    link.engage = True
    link.token, link.arm_id = 77, 5
    link.heave = heave
    link.t0 = link.next_track = bench.clock.now
    link.mode = "pose"
    return bench


def stage(fw, in_ms=3000, out_ms=3000, lease_ms=250, full=False):
    """The rev 10 engagement as the host can observe it. The first pose after the arm starts a ramp-in of in_ms
    that carries the booked count home; a pose stream silent for the lease starts a park of out_ms by the firmware
    (state 8) that three poses turn into a rejoin, and that otherwise ends disarmed with the reference kept.
    A pose with another token or arm_id, or in a state that takes none, is rejected (kind 8)."""
    s = {"first": fw.clock.now - (in_ms / 1000.0 if full else 0.0), "last": fw.clock.now, "from": 0, "good": 0, "park": None}
    fw.model = s

    def ramp(now):
        s.update({"first": now, "from": int(fw.row["pos"]), "good": 0})
        fw.set(state=7, eng=1, g=0, reason="TRACKING", parked=0)

    def pose(text):
        now, part = fw.clock.now, text.split()
        if part[1] != fw.row["token"] or part[2] != fw.row["arm_id"] or fw.row["state"] not in ("4", "7", "8"):
            fw.say(f"COM:REJECT kind=8 token={part[1]} arm_id={part[2]}")
            return
        s["last"] = now
        if fw.row["state"] == "4":
            ramp(now)
        elif fw.row["state"] == "8" and not fw.commanded_park:
            s["good"] += 1
            if s["good"] >= 3:
                fw.set(rejoins=int(fw.row["rejoins"]) + 1)
                ramp(now)

    def step(now):
        if fw.row["state"] == "7":
            if now - s["last"] > lease_ms / 1000.0:
                s.update({"park": s["last"] + lease_ms / 1000.0, "good": 0})
                fw.set(state=8, eng=3, reason="HOST_LOST_PARKING", gaps=int(fw.row["gaps"]) + 1)
            else:
                x = min(1.0, (now - s["first"]) * 1000.0 / in_ms)
                fw.set(g=int(1000 * x), eng=2 if x >= 1.0 else 1, pos=int(round(s["from"] * (1.0 - x))))
        if fw.row["state"] == "8" and not fw.commanded_park and now - s["park"] >= out_ms / 1000.0:
            fw.set(state=0, eng=0, g=0, pos=0, parked=1, reason="HOST_LOST_PARKED_REFERENCE_KEPT")

    fw.reply["COM:POSE"], fw.step = pose, step


def gapped(fw, in_ms=3000, out_ms=3000, gap_ms=100, lease_ms=250):
    """The rev 10 stage inside state 7, as the status rows show it: a pose stream silent for gap_ms (and shorter
    than the lease) counts a gap and ramps out (eng 3); three poses in a row turn that into a brake (eng 4) of
    out_ms / 2, the longest there is; then a rejoin is counted and the ramp-in of in_ms starts again from zero.
    The state stays 7 throughout. A silence of the lease is the park of stage()."""
    s = {"first": fw.clock.now, "last": fw.clock.now, "good": 0, "out": None, "brake": None}
    fw.model = s

    def pose(text):
        part = text.split()
        if part[1] != fw.row["token"] or part[2] != fw.row["arm_id"] or fw.row["state"] not in ("4", "7"):
            fw.say(f"COM:REJECT kind=8 token={part[1]} arm_id={part[2]}")
            return
        now = fw.clock.now
        if fw.row["state"] == "4":
            s.update({"first": now, "good": 0})
            fw.set(state=7, eng=1, g=0, reason="TRACKING", parked=0)
        s["good"] = s["good"] + 1 if now - s["last"] <= gap_ms / 1000.0 else 1
        s["last"] = now

    def step(now):
        if fw.row["state"] != "7":
            return
        eng, silent = fw.row["eng"], now - s["last"]
        if silent > lease_ms / 1000.0:
            fw.set(state=8, eng=3, reason="HOST_LOST_PARKING")
        elif eng in ("1", "2"):
            if silent > gap_ms / 1000.0:
                s.update({"out": (now, int(fw.row["g"])), "good": 0})
                fw.set(eng=3, gaps=int(fw.row["gaps"]) + 1)
            else:
                x = min(1.0, (now - s["first"]) * 1000.0 / in_ms)
                fw.set(g=int(1000 * x), eng=2 if x >= 1.0 else 1)
        elif eng == "3":
            fw.set(g=max(0, int(s["out"][1] - 1000.0 * (now - s["out"][0]) * 1000.0 / out_ms)))
            if silent > gap_ms / 1000.0:
                s["good"] = 0
            elif s["good"] >= 3:
                s["brake"] = now
                fw.set(eng=4)
        elif eng == "4" and now - s["brake"] >= out_ms / 2000.0:
            s["first"] = now
            fw.set(eng=1, g=0, rejoins=int(fw.row["rejoins"]) + 1)

    fw.reply["COM:POSE"], fw.step = pose, step


def host_stall(bench, at_s, ms):
    """The whole host is away for ms, at_s from now: no pose, no status poll, the firmware side goes on."""
    def away():
        back = bench.clock.now + ms / 1000.0
        while bench.clock.now < back:
            bench.clock.now = min(back, bench.clock.now + 0.001)
            if bench.fw.step:
                bench.fw.step(bench.clock.now)
    bench.fw.after(at_s, away)


STOP_REPLY = {"COM:STOP": "COM:STOP requested; pulse inhibit asserted",
              "ESTOP:FULL": "ESTOP:FULL - motor engine stopped, all motors killed. Send ESTOP:RESET to recover.",
              "R14:FIELD=0": "R14:FIELD request queued; verify R14:STATUS and remote voltage"}


def stops(fw, counts=(1200, -800, 0, 0, 0, 640), moving=False, healthy=True):
    """The three stop commands as the firmware source takes them: each is the same abort. A referenced, healthy
    axis is held 5 ms later (state 9, reference kept; counts exact only when the arm was at rest); otherwise it is
    a fault (state 6, reference dropped). With the field rail off the hold lasts until the rail has gone, then it
    is the fault HELD_REFERENCE_LOST. A pose after the stop is rejected (kind 8)."""
    unc = [40 if moving else 0] * 6
    fw.axes = {"pos": list(counts), "tgt": list(counts), "stop": list(counts), "unc": unc}

    def line(phase, reason):
        return "COM:HELD phase={} ref={} reason={} pos={} unc={}".format(
            phase, 1 if phase == 9 else 0, reason, ",".join(str(v) for v in counts), ",".join(str(v) for v in unc))

    def hold():
        if healthy:
            fw.say(line(9, "STOP_OR_EXTERNAL_HELD"))
            fw.set(state=9, reason="STOP_OR_EXTERNAL_HELD", ref=1, away=1, exact=0 if moving else 1, pos=counts[0])
        else:
            fw.say(line(6, "STOP_OR_EXTERNAL_FAULT"))
            fw.set(state=6, reason="STOP_OR_EXTERNAL_FAULT", ref=0, away=1, exact=0, pos=counts[0])

    def lost():
        if fw.row["state"] == "9":
            fw.say(line(6, "HELD_REFERENCE_LOST"))
            fw.set(state=6, reason="HELD_REFERENCE_LOST", ref=0, exact=0)

    def stop(text):
        fw.say(STOP_REPLY[text])
        if fw.row["state"] == "7":
            fw.after(0.005, hold)
        if text == "R14:FIELD=0":
            fw.after(0.060, lost)

    def pose(text):
        part = text.split()
        if fw.row["state"] != "7":
            fw.say(f"COM:REJECT kind=8 token={part[1]} arm_id={part[2]}")

    def axes(text):
        fw.say("AXES:phase={} ref={} away={} exact={} ".format(fw.row["state"], fw.row["ref"], fw.row["away"], fw.row["exact"])
               + " ".join(key + "=" + ",".join(str(v) for v in fw.axes[key]) for key in ("pos", "tgt", "stop", "unc")))

    fw.reply.update({"COM:STOP": stop, "ESTOP:FULL": stop, "R14:FIELD=0": stop, "COM:POSE": pose, "COM:AXES?": axes})


def parks(fw, park_ms=3000, reason="PARKED_REFERENCE_KEPT", ref=1, exact=1, accept=True, end_state=0):
    """COM:PARK as the host can observe it: accepted with the token and arm_id of the arm, state 8, then the end."""
    def park(text):
        _, token, arm = text.split()
        if not accept or token != fw.row["token"] or arm != fw.row["arm_id"] or fw.row["state"] not in ("4", "7", "8"):
            fw.say(f"COM:REJECT kind=9 token={token} arm_id={arm}")
            return
        fw.say(f"COM:ACCEPT kind=9 token={token} arm_id={arm}")
        fw.commanded_park = True
        fw.set(state=8, eng=3, reason="PARKING_ON_COMMAND")

        def done():
            fw.set(state=end_state, eng=0, g=0, parked=1, reason=reason, ref=ref, exact=exact)
            if end_state == 0:
                fw.set(pos=0, target=0, goal=0)
                if fw.axes:
                    fw.axes = dict(fw.axes, pos=[0] * 6, tgt=[0] * 6)
        fw.after(park_ms / 1000.0, done)
    fw.reply["COM:PARK"] = park


def held(counts=(1200, -800, 0, 0, 0, 640), exact=1, **row):
    """A tool start on a held stop (state 9): the arm of the run before, its counts, the reference kept."""
    bench = Bench(**dict(dict(state="9", reason="STOP_OR_EXTERNAL_HELD", ref="1", exact=exact, pos=counts[0],
                              eng="2", g="1000", parked="0"), **row))
    fw = bench.fw
    fw.axes = {"pos": list(counts), "tgt": list(counts), "stop": list(counts), "unc": [0 if exact else 40] * 6}

    def axes(text):
        fw.say("AXES:phase={} ref={} away={} exact={} ".format(fw.row["state"], fw.row["ref"], fw.row["away"], fw.row["exact"])
               + " ".join(key + "=" + ",".join(str(v) for v in fw.axes[key]) for key in ("pos", "tgt", "stop", "unc")))

    def rearm(text):
        token = text.split()[1]
        if fw.row["state"] != "9" or token != fw.row["token"]:
            fw.say(f"COM:REJECT kind=10 token={token} arm_id=0")
            return
        fw.say(f"COM:ACCEPT kind=10 token={token} arm_id=6")
        fw.set(state=1, arm_id=6, reason="ARMING")
        fw.after(0.6, lambda: fw.set(state=4, reason="ARMED"))

    fw.reply.update({
        "COM:AXES?": axes, "COM:REARM": rearm,
        "COM:TUNE?": lambda text: fw.say("TUNE:rate=200000 window=7000 lp_mhz=0 q_milli=707 interp=1 div=1 tick_us=500"
                                         " in_ms=3000 out_ms=3000 gap_ms=100 jump_um=2000 jump_urad=20000"),
        "R14:STATUS": lambda text: fw.say("R14:iox=0x00 field_good_local={} field_fault=0".format(fw.field_good))})
    fw.field_good = 1
    bench.link.engage, bench.link.heave = True, heave
    return bench


def scenario(row):
    """Names the matrix row of a test and prints its line; self.figures are the measured values on it."""
    def wrap(test):
        def run(self):
            self.figures = {}
            try:
                test(self)
            except BaseException:
                print(f"SCENARIO {row} {test.__name__} FAIL " + " ".join(f"{k}={v}" for k, v in self.figures.items()), flush=True)
                raise
            print(f"SCENARIO {row} {test.__name__} PASS " + " ".join(f"{k}={v}" for k, v in self.figures.items()), flush=True)
        run.__name__, run.__doc__ = test.__name__, test.__doc__
        return run
    return wrap


PREROLL_CALL = 'row = preroll_wait(link, a.in_ms, a.out_ms, result["preroll"])'      # the pre-roll wait of main()


def pose_values(text):
    return [int(v) for v in text.split()[4:]]


class HostScenarios(unittest.TestCase):
    SILENT = ("COM:REF", "COM:ARM", "COM:REARM", "R14:FIELD=0", "R14:FIELD=1", "COM:DISARM")

    def quiet(self, bench, *more):
        """The host sent none of the commands that would take a decision of its own."""
        for word in self.SILENT + more:
            self.assertEqual(bench.fw.sent(word), [], word + " was sent")

    def stopped_once(self, bench, reason):
        """The link ended the stream: one COM:STOP, no pose and no heartbeat after it."""
        link, fw = bench.link, bench.fw
        self.assertEqual(link.abort_reason, reason)
        stops = fw.sent("COM:STOP")
        self.assertEqual(len(stops), 1, "one COM:STOP, not " + str(len(stops)))
        self.assertEqual([c for t, c in fw.sent("COM:POSE", "COM:KEEP") if t > stops[0][0]], [], "stream went on after the stop")
        self.assertEqual(link.mode, "idle")
        return stops[0][0]

    def host_step(self, bench, since=0.0):
        """Largest change of the streamed heave between two poses, um per ms of their spacing."""
        poses = [(t, pose_values(c)[2]) for t, c in bench.fw.sent("COM:POSE") if t >= since]
        return max((abs(b[1] - a[1]) / (1000.0 * (b[0] - a[0])) for a, b in zip(poses, poses[1:])), default=0.0)

    def resume(self, bench, a):
        """The --rearm-resume start of main(), with its own functions and its own wait conditions."""
        link, tool = bench.link, bench.tool
        bench.run(0.05)
        state = link.wait(lambda r: True, what="status")
        axes = tool["read_axes"](link)
        armed = tool["rearm"](link, state)
        link.arm_id = int(armed["arm_id"])
        preroll_t = bench.clock.now
        link.preroll = True
        link.next_track = preroll_t
        link.mode = "pose"
        row = tool["preroll_wait"](link, a.in_ms, a.out_ms, {})
        home, timeout = main_wait("home after the cross-fade", PAD_TOLERANCE=tool["PAD_TOLERANCE"])
        link.wait(home, timeout=timeout, what="home after the cross-fade")
        return state, axes, armed, row, preroll_t

    def profile(self, bench):
        """main() after the pre-roll: the profile clock starts 0.1 s from now, home poses go on until then."""
        link = bench.link
        link.t0 = bench.clock.now + 0.1
        if link.preroll:
            link.preroll = False
        else:
            link.next_track = link.t0
            link.mode = "pose"
        return link.t0

    # -- start ------------------------------------------------------------------------------------------------

    @scenario("start-19")
    def test_start_19_rearm_resume_crossfades_home_before_the_profile(self):
        """--rearm-resume from a held stop with exact counts: COM:REARM, the new arm_id, then home poses only until
        the firmware has cross-faded the held counts home with full gain; production ramp of 3000 ms."""
        a = types.SimpleNamespace(in_ms=3000, out_ms=3000)
        bench = held()
        link, fw = bench.link, bench.fw
        stage(fw, in_ms=a.in_ms)
        begin = bench.clock.now
        state, axes, armed, row, preroll_t = self.resume(bench, a)
        self.assertEqual((state["state"], state["ref"], axes["exact"], axes["stop"]), ("9", "1", "1", [1200, -800, 0, 0, 0, 640]))
        self.assertEqual([c for _, c in fw.sent("COM:REARM")], ["COM:REARM 77"], "re-arm with the token of the held arm")
        self.assertEqual((link.token, link.arm_id, armed["state"]), (77, 6, "4"))
        for word in ("COM:REF", "COM:ARM", "COM:STOP", "COM:PARK", "R14:FIELD=0"):
            self.assertEqual(fw.sent(word), [], word + " in a re-arm")
        keeps = {c for _, c in fw.sent("COM:KEEP")}
        self.assertEqual(keeps, {"COM:KEEP 77 6"}, "heartbeat before the new arm_id, or with the old one")
        accepted = fw.sent("COM:REARM")[0][0]
        poses = fw.sent("COM:POSE")
        self.assertEqual({c for _, c in poses}, {"COM:POSE 77 6 20 0 0 0 0 0 0"}, "only the home pose before full gain")
        self.assertEqual(link.targets, [], "the profile clock ran during the cross-fade")
        self.assertEqual((row["state"], row["eng"], row["g"]), ("7", "2", "1000"))
        crossfade = row["host_t"] - preroll_t
        self.assertTrue(a.in_ms / 1000.0 <= crossfade <= a.in_ms / 1000.0 + 0.05, crossfade)
        self.assertEqual((link.status["pos"], link.status["target"], link.status["goal"]), ("0", "0", "0"))
        # Counts on the way: from the held count home, never away from it and never past it.
        track = [int(r["pos"]) for r in link.statuses if r["host_t"] >= preroll_t]
        self.assertTrue(all(0 <= y <= x for x, y in zip(track, track[1:])) and 1150 < track[0] <= 1200 and track[-1] == 0, "not a fade home")
        t0 = self.profile(bench)
        bench.run(1.1)
        self.assertIsNone(link.abort_reason)
        first = link.targets[0]
        self.assertTrue(0.0 <= first[1] < link.stream_s + 1e-6, "profile did not start at its beginning: t=" + str(first[1]))
        self.assertLessEqual(abs(first[2]), HEAVE_UM_PER_MS * 1000 * link.stream_s + 1)
        step = self.host_step(bench, preroll_t)
        self.assertLessEqual(step, HEAVE_UM_PER_MS * 1.05, "the host jumped in the pose it streams")
        gap = bench.beat_gap(accepted + 0.06)
        self.assertLess(gap, 0.25, "heartbeat lease of 250 ms")
        poses = fw.sent("COM:POSE")
        self.assertLessEqual(max(b[0] - a_[0] for a_, b in zip(poses, poses[1:])), 0.0111, "pose stream gap")
        self.figures.update(in_ms=a.in_ms, crossfade_ms=round(1000 * crossfade), home_poses=link.prerolled,
                            host_max_step_um_per_ms=round(step, 2), heartbeat_gap_ms=round(1000 * gap),
                            total_ms=round(1000 * (t0 - begin)))
        # What main() asks for before it re-arms, in this order.
        need = MAIN.index('if state.get("state") != "9" or state.get("ref") != "1":')
        exact = MAIN.index('if stop is None or result["held"]["exact"] != "1":')
        fits = MAIN.index('if state.get("mask") != str(a.axis_mask) or max(abs(v) for v in stop) > window:')
        go = MAIN.index("armed = rearm(link, state)")
        order = [need, exact, fits, go, MAIN.index("link.preroll = True"), MAIN.index(PREROLL_CALL),
                 MAIN.index('what="home after the cross-fade"'), MAIN.index("link.t0 = t0")]
        self.assertEqual(order, sorted(order), "order of the re-arm start in main()")
        self.assertIn("use --rearm-park", MAIN[exact:exact + 260])
        self.assertIn("a re-arm needs a held stop (state 9) with the reference kept", MAIN[need:need + 220])

    @scenario("start-19")
    def test_start_19_rearm_resume_gives_up_when_the_crossfade_does_not_end(self):
        """The gain never reaches 1000: the wait ends after in_ms + 1 s, the run stops with one COM:STOP and the
        profile never starts. A refused COM:REARM ends the same way."""
        a = types.SimpleNamespace(in_ms=1500, out_ms=1500)
        bench = held()
        link, fw = bench.link, bench.fw
        stage(fw, in_ms=10 * a.in_ms)
        with self.assertRaises(RuntimeError) as failed:
            self.resume(bench, a)
        self.assertIn("timeout waiting for firmware ramp-in", str(failed.exception))
        waited = bench.clock.now - fw.sent("COM:POSE")[0][0]
        self.assertTrue(a.in_ms / 1000.0 + 1.0 <= waited <= a.in_ms / 1000.0 + 1.05, waited)
        link.abort(str(failed.exception))                     # main(): except -> link.abort
        bench.run(0.6)
        self.stopped_once(bench, str(failed.exception))
        self.assertEqual(link.targets, [])
        self.assertEqual({pose_values(c)[2] for _, c in fw.sent("COM:POSE")}, {0})
        self.figures.update(in_ms=a.in_ms, gave_up_after_ms=round(1000 * waited))

        bench = held(token="78")                              # the status row of another token is what the tool reads
        bench.fw.set(state=9)
        bench.fw.reply["COM:REARM"] = lambda text: bench.fw.say("COM:REJECT kind=10 token=78 arm_id=0")
        bench.run(0.05)
        with self.assertRaises(RuntimeError) as failed:
            bench.tool["rearm"](bench.link, bench.link.wait(lambda r: True, what="status"))
        self.assertEqual(str(failed.exception), "stopped: REARM_REJECTED_BY_FIRMWARE")
        self.assertEqual(len(bench.fw.sent("COM:STOP")), 1)
        self.assertEqual(bench.fw.sent("COM:POSE", "COM:KEEP", "COM:REF", "COM:ARM"), [])

    @scenario("start-24")
    def test_start_24_rearm_park_eases_home_and_streams_nothing(self):
        """--rearm-park: COM:AXES?, COM:REARM, COM:PARK with the new arm_id, no pose, no reference of its own."""
        for exact, reason, ref, status in ((1, "PARKED_REFERENCE_KEPT", 1, "PASS_PARKED_REFERENCE_KEPT"),
                                           (0, "RETURNED_UNVERIFIED_HOME", 0, "PARKED_UNVERIFIED_HOME")):
            bench = held(exact=exact)
            link, fw = bench.link, bench.fw
            parks(fw, park_ms=4500, reason=reason, ref=ref, exact=exact)          # out + in/2: the longest designed park
            bench.run(0.05)
            state = link.wait(lambda r: True, what="status")
            result = {"held": bench.tool["read_axes"](link)}
            begin = bench.clock.now
            bench.tool["rearm_park"](link, result, state)
            self.assertEqual(result["status"], status)
            self.assertEqual(fw.sent("COM:POSE"), [], "a park streams nothing")
            for word in ("COM:REF", "COM:ARM", "COM:STOP", "R14:FIELD=0", "R14:FIELD=1"):
                self.assertEqual(fw.sent(word), [], word + " in a re-arm park")
            order = [c for _, c in fw.sent("COM:REARM", "COM:PARK")]
            self.assertEqual(order, ["COM:REARM 77", "COM:PARK 77 6"])
            self.assertEqual({c for _, c in fw.sent("COM:KEEP")}, {"COM:KEEP 77 6"})
            parked = next(t for t, r in ((r["host_t"], r) for r in link.statuses) if r["state"] == "0")
            gap = bench.beat_gap(fw.sent("COM:REARM")[0][0] + 0.06, parked)
            self.assertLess(gap, 0.25, "heartbeat lease of 250 ms while arming and parking")
            self.assertEqual((link.parks, link.abort_reason, link.mode), (0, None, "idle"))
            self.assertEqual(result["parked_axes"]["pos"], [0] * 6)
            self.assertIn("The owner must be present", bench.printed[0])
            self.figures["park_ms_" + ("exact" if exact else "inexact")] = round(1000 * (parked - fw.sent("COM:PARK")[0][0]))
            self.figures["heartbeat_gap_ms"] = round(1000 * gap)
            self.figures["total_ms"] = round(1000 * (bench.clock.now - begin))
        # Refused before anything moves: counts outside the window, field rail not good, counts changed on the re-arm.
        for what, change, sent in (("outside the travel window", lambda b: b.fw.axes.update(stop=[7001, 0, 0, 0, 0, 0]), []),
                                   ("field rail not good", lambda b: setattr(b.fw, "field_good", 0), []),
                                   ("counts changed on re-arm", lambda b: b.fw.after(0.3, lambda: b.fw.axes.update(pos=[1190, -800, 0, 0, 0, 640])), ["COM:REARM 77"])):
            bench = held()
            parks(bench.fw)
            bench.run(0.05)
            state = bench.link.wait(lambda r: True, what="status")
            change(bench)
            result = {"held": bench.tool["read_axes"](bench.link)}
            with self.assertRaises(RuntimeError) as failed:
                bench.tool["rearm_park"](bench.link, result, state)
            self.assertIn(what, str(failed.exception))
            self.assertEqual([c for _, c in bench.fw.sent("COM:REARM", "COM:PARK", "COM:POSE")], sent, what)
        # main(): nothing after the park but the end of the run; the timeout covers a park that first brakes a ramp-in.
        call = MAIN.index("rearm_park(link, result, state)")
        self.assertEqual(MAIN[call:].split("\n")[1].strip(), "raise ParkOnly()")
        self.assertLess(call, MAIN.index('link.post(f"COM:REF '))
        self.assertIn('done = park(link, (int(tune.get("out_ms", 3000)) + int(tune.get("in_ms", 3000)) / 2) / 1000.0 + 3.0)', POSE)

    @scenario("start-43")
    def test_start_43_preroll_streams_home_until_full_gain(self):
        """Pre-roll with the production ramp of 3000 ms: the home pose every 10 ms until state 7, eng 2, g 1000;
        then the profile from its beginning without a break in the stream."""
        a = types.SimpleNamespace(in_ms=3000, out_ms=3000)
        bench = Bench(state="4", reason="ARMED")
        link, fw = bench.link, bench.fw
        stage(fw, in_ms=a.in_ms)
        link.engage, link.token, link.arm_id, link.heave, link.mode = True, 77, 5, heave, "keep"
        bench.run(0.2)
        preroll_t = bench.clock.now
        link.preroll, link.next_track, link.mode = True, preroll_t, "pose"
        record = {}
        row = bench.tool["preroll_wait"](link, a.in_ms, a.out_ms, record)
        self.assertEqual(MAIN.count(PREROLL_CALL), 1)
        self.assertEqual((record["timeout_s"], record["events"], record["extensions"], record["rejoins"]), (4.0, 0, 0, 0))
        self.assertEqual((record["status"], record["s"]), (row, row["host_t"] - preroll_t))
        ramp = row["host_t"] - preroll_t
        self.assertTrue(a.in_ms / 1000.0 <= ramp <= a.in_ms / 1000.0 + 0.05, ramp)
        poses = fw.sent("COM:POSE")
        self.assertEqual({c for _, c in poses}, {"COM:POSE 77 5 20 0 0 0 0 0 0"})
        self.assertEqual((link.prerolled, link.targets), (len(poses), []))
        self.assertGreaterEqual(len(poses), 295)
        t0 = self.profile(bench)
        bench.run(1.1)
        poses = fw.sent("COM:POSE")
        spacing = max(b[0] - a_[0] for a_, b in zip(poses, poses[1:]))
        self.assertLessEqual(spacing, 0.0111, "a break in the stream between pre-roll and profile")
        self.assertEqual({pose_values(c)[2] for t, c in poses if t < t0}, {0}, "a profile pose before the profile clock")
        self.assertTrue(0.0 <= link.targets[0][1] < link.stream_s + 1e-6)
        step = self.host_step(bench, preroll_t)
        self.assertLessEqual(step, HEAVE_UM_PER_MS * 1.05)
        self.assertLess(bench.beat_gap(preroll_t - 0.2), 0.25)
        self.assertEqual(fw.row["gaps"], "0")
        self.assertIsNone(link.abort_reason)
        self.quiet(bench, "COM:STOP", "COM:PARK")
        self.figures.update(in_ms=a.in_ms, ramp_ms=round(1000 * ramp), home_poses=link.prerolled,
                            max_pose_spacing_ms=round(1000 * spacing, 1), host_max_step_um_per_ms=round(step, 2))

        # A firmware that does not reach full gain: the wait ends at in_ms + 1 s.
        bench = Bench(state="4", reason="ARMED")
        stage(bench.fw, in_ms=10 * a.in_ms)
        link = bench.link
        link.engage, link.token, link.arm_id, link.heave = True, 77, 5, heave
        link.preroll, link.next_track, link.mode = True, bench.clock.now, "pose"
        record, begin = {}, bench.clock.now
        with self.assertRaises(RuntimeError) as failed:
            bench.tool["preroll_wait"](link, a.in_ms, a.out_ms, record)
        self.assertIn("timeout waiting for firmware ramp-in (eng=2, g=1000): ", str(failed.exception))
        self.assertTrue(4.0 <= bench.clock.now - begin <= 4.02, bench.clock.now - begin)
        self.assertEqual((record["timeout_s"], record["extensions"], record["status"]), (4.0, 0, None))
        self.assertEqual(link.targets, [])
        # Only state 7 with eng 2 and g 1000 ends the wait; the wait is in_ms + 1 s.
        for near in (dict(state=7, eng=1, g=1000), dict(state=7, eng=2, g=999), dict(state=8, eng=2, g=1000)):
            bench = Bench(**near)
            bench.link.engage, bench.link.token, bench.link.arm_id = True, 77, 5
            bench.link.preroll, bench.link.next_track, bench.link.mode = True, bench.clock.now, "pose"
            record, begin = {}, bench.clock.now
            with self.assertRaises(RuntimeError):
                bench.tool["preroll_wait"](bench.link, 200, 20000, record)
            self.assertTrue(1.2 <= bench.clock.now - begin <= 1.22, str(near))
        self.assertAlmostEqual(record["timeout_s"], 1.2, places=9)

        # --no-preroll: the profile is the first pose; the comparison then carries the ramp of in_ms.
        bench = Bench(state="4", reason="ARMED")
        stage(bench.fw, in_ms=a.in_ms)
        link = bench.link
        link.engage, link.token, link.arm_id, link.heave, link.mode = True, 77, 5, heave, "keep"
        bench.run(0.2)
        self.profile(bench)
        bench.run(0.5)
        self.assertEqual(link.prerolled, 0)
        self.assertTrue(0.0 <= link.targets[0][1] < link.stream_s + 1e-6)
        self.assertEqual(len(bench.fw.sent("COM:POSE")), len(link.targets))
        self.assertLess(bench.beat_gap(bench.clock.now - 0.7), 0.25)
        self.assertIn("ease_s=a.in_ms / 1000.0 if engage and a.no_preroll else 0.0", MAIN)
        self.assertIn("if engage and not a.no_preroll:", MAIN)
        # Options of the rev 10 engagement on older firmware; production defaults.
        guard = MAIN.index("if not engage and (ramp_given or a.no_preroll or rearming or a.inject_stall):")
        self.assertIn('raise RuntimeError("ramp, pre-roll, re-arm and stall options need COM_CONFIG rev " + ENGAGE_REV)', MAIN[guard:guard + 240])
        self.assertLess(guard, MAIN.index('link.post(f"COM:REF '))
        self.assertEqual(bench.tool["ENGAGE_REV"], "10")
        self.assertIn("a.in_ms, a.out_ms, a.gap_ms = (3000 if a.in_ms is None else a.in_ms, 3000 if a.out_ms is None else a.out_ms,", MAIN)
        self.assertIn("100 if a.gap_ms is None else a.gap_ms)", MAIN)

    @scenario("start-45")
    def test_start_45_preroll_waits_for_a_rejoin_the_firmware_reports(self):
        """Pre-roll, production ramps of 3000 ms, the host away for 210 ms in it (the stall of this PC): the
        firmware counts a gap, ramps out, brakes and ramps in again, state 7 throughout. The wait moves its
        deadline by one ramp-out, brake and ramp-in, the home pose goes on, nothing is stopped; the record names
        the rejoin, and the run is then not a clean one."""
        a = types.SimpleNamespace(in_ms=3000, out_ms=3000)
        bench = Bench(state="4", reason="ARMED")
        link, fw = bench.link, bench.fw
        gapped(fw, in_ms=a.in_ms, out_ms=a.out_ms)
        link.engage, link.token, link.arm_id, link.heave, link.mode = True, 77, 5, heave, "keep"
        bench.run(0.2)
        preroll_t = bench.clock.now
        link.preroll, link.next_track, link.mode = True, preroll_t, "pose"
        host_stall(bench, 1.5, 210)
        record = {}
        row = bench.tool["preroll_wait"](link, a.in_ms, a.out_ms, record)
        took = row["host_t"] - preroll_t
        self.assertEqual((row["state"], row["eng"], row["g"], row["gaps"], row["rejoins"]), ("7", "2", "1000", "1", "1"))
        self.assertGreater(took, a.in_ms / 1000.0 + 1.0, "the rejoin ended inside the old wait: this row shows nothing")
        self.assertTrue(6.1 <= took <= 6.4, took)                 # 1.5 + 0.21 + three poses + brake 1.5 + ramp-in 3.0
        self.assertEqual({k: record[k] for k in ("gaps", "jumps", "rejoins", "events", "extensions")},
                         {"gaps": 1, "jumps": 0, "rejoins": 1, "events": 1, "extensions": 1})
        self.assertEqual((record["s"], record["status"]), (took, row))
        # The deadline: the row that showed the gap, plus out + out/2 + in + 1 s.
        shown = next(r["host_t"] for r in link.statuses if r["gaps"] == "1")
        self.assertAlmostEqual(record["timeout_s"], shown - preroll_t + 8.5, places=6)
        self.assertEqual({r["state"] for r in link.statuses if r["host_t"] >= preroll_t + 0.02}, {"7"})
        self.assertEqual({r["eng"] for r in link.statuses if r["host_t"] > shown}, {"3", "4", "1", "2"})
        self.assertIsNone(link.abort_reason)
        self.quiet(bench, "COM:STOP", "COM:PARK")
        poses = fw.sent("COM:POSE")
        self.assertEqual({c for _, c in poses}, {"COM:POSE 77 5 20 0 0 0 0 0 0"}, "only the home pose in the pre-roll")
        self.assertEqual((link.targets, link.parks), ([], 0))
        self.assertLess(bench.beat_gap(preroll_t), 0.25)
        # The profile then runs as after any pre-roll; the engagement summary of the run is not clean.
        t0 = self.profile(bench)
        bench.run(1.1)
        self.assertIsNone(link.abort_reason)
        self.assertTrue(0.0 <= link.targets[0][1] < link.stream_s + 1e-6)
        counters = {"gaps": fw.row["gaps"], "jumps": fw.row["jumps"], "rejoins": fw.row["rejoins"]}
        report = bench.tool["engagement"](link, counters, t0 + 0.05)
        self.assertEqual(report, {"gaps": 1, "jumps": 0, "rejoins": 1, "host_lost_parks": 0, "clean": False})
        self.figures.update(in_ms=a.in_ms, out_ms=a.out_ms, stall_ms=210, preroll_ms=round(1000 * took),
                            old_wait_ms=4000, new_wait_ms=round(1000 * record["timeout_s"]), rejoins=record["rejoins"])
        # main(): the record is result["preroll"], filled also when the wait fails; such a run is complete, not
        # clean (exit code 2), and nothing in it sets BLOCKED.
        call = MAIN.index(PREROLL_CALL)
        self.assertIn('result["preroll"] = {}\n', MAIN[call - 60:call])
        dirty = MAIN.index('if result.get("preroll", {}).get("events"):')
        self.assertLess(MAIN.index('result["engagement"] = engagement(link, pc, t0 + 0.05)'), dirty)
        block = MAIN[dirty:dirty + 620]
        self.assertIn('result["engagement"]["clean"] = False', block)
        self.assertIn('if result["status"] == "PASS_MOTION_COMPLETE":\n                    result["status"] = "MOTION_COMPLETE_NOT_CLEAN"', block)
        self.assertNotIn("BLOCKED", block)
        self.assertNotIn("raise", block)
        self.assertEqual(MAIN.count('"status": "BLOCKED"'), 1, "BLOCKED is the start value of a run only")
        self.assertNotIn('result["status"] = "BLOCKED"', POSE)

        # A rejoin that ends inside the old wait changes nothing but the record.
        bench = Bench(state="4", reason="ARMED")
        gapped(bench.fw, in_ms=600, out_ms=200)
        link = bench.link
        link.engage, link.token, link.arm_id = True, 77, 5
        link.preroll, link.next_track, link.mode = True, bench.clock.now, "pose"
        host_stall(bench, 0.1, 150)
        record, begin = {}, bench.clock.now
        row = bench.tool["preroll_wait"](link, 600, 200, record)
        self.assertLess(row["host_t"] - begin, 1.6)
        self.assertEqual((record["events"], record["rejoins"], record["gaps"]), (1, 1, 1))

    @scenario("start-45")
    def test_start_45_preroll_extends_twice_and_then_gives_up_as_before(self):
        """A host that stalls every 2 s never gets through a 3000 ms ramp-in. Two rejoins move the deadline, the
        third does not: the wait ends with the timeout error of before, main() stops with one COM:STOP and the
        profile never starts. A park by the firmware (state 8) in the pre-roll extends nothing."""
        a = types.SimpleNamespace(in_ms=3000, out_ms=1500)
        bench = Bench(state="4", reason="ARMED")
        link, fw = bench.link, bench.fw
        gapped(fw, in_ms=a.in_ms, out_ms=a.out_ms)
        link.engage, link.token, link.arm_id, link.heave = True, 77, 5, heave
        preroll_t = bench.clock.now
        link.preroll, link.next_track, link.mode = True, preroll_t, "pose"
        for k in range(8):
            host_stall(bench, 0.5 + 2.0 * k, 210)
        record = {}
        with self.assertRaises(RuntimeError) as failed:
            bench.tool["preroll_wait"](link, a.in_ms, a.out_ms, record)
        self.assertIn("timeout waiting for firmware ramp-in (eng=2, g=1000): ", str(failed.exception))
        waited = bench.clock.now - preroll_t
        self.assertEqual(bench.tool["PREROLL_EXTENSIONS"], 2)
        self.assertEqual(record["extensions"], 2)
        self.assertGreaterEqual(record["events"], 4)
        self.assertGreaterEqual(record["rejoins"], 3)
        self.assertIsNone(record["status"])
        # The second gap showed at about 2.9 s; from there out + out/2 + in + 1 s = 6.25 s, and not a moment longer.
        second = [r["host_t"] for r in link.statuses if r["gaps"] == "2"][0] - preroll_t
        self.assertAlmostEqual(record["timeout_s"], second + 6.25, places=6)
        self.assertTrue(record["timeout_s"] <= waited <= record["timeout_s"] + 0.25, (waited, record["timeout_s"]))
        self.assertTrue(abs(record["s"] - waited) < 1e-9)
        self.assertEqual(fw.sent("COM:STOP"), [], "the wait itself stops nothing")
        link.abort(str(failed.exception))                     # main(): except -> link.abort
        bench.run(0.6)
        self.stopped_once(bench, str(failed.exception))
        self.assertEqual(link.targets, [])
        self.assertEqual({pose_values(c)[2] for _, c in fw.sent("COM:POSE")}, {0})
        self.figures.update(in_ms=a.in_ms, out_ms=a.out_ms, events=record["events"], extensions=record["extensions"],
                            gave_up_after_ms=round(1000 * waited))

        # State 8 in the pre-roll (the host away for longer than the lease): the wait of before, in_ms + 1 s.
        bench = Bench(state="4", reason="ARMED")
        link, fw = bench.link, bench.fw
        stage(fw, in_ms=3000, out_ms=3000)
        link.engage, link.token, link.arm_id = True, 77, 5
        preroll_t = bench.clock.now
        link.preroll, link.next_track, link.mode = True, preroll_t, "pose"
        host_stall(bench, 1.5, 400)
        record = {}
        with self.assertRaises(RuntimeError) as failed:
            bench.tool["preroll_wait"](link, 3000, 3000, record)
        self.assertIn("timeout waiting for firmware ramp-in", str(failed.exception))
        self.assertEqual((link.parks, record["extensions"], record["timeout_s"]), (1, 0, 4.0))
        self.assertTrue(4.0 <= bench.clock.now - preroll_t <= 4.02, bench.clock.now - preroll_t)
        self.assertEqual(fw.row["state"], "7", "the firmware was on its way back; the tool still gives up as before")
        self.figures["state8_gave_up_after_ms"] = round(1000 * (bench.clock.now - preroll_t))

        # A firmware stop in the pre-roll (held, fault, disarmed) ends the wait at once, as before.
        for state, reason, why in ((9, "STOP_OR_EXTERNAL_HELD", "FIRMWARE_HELD STOP_OR_EXTERNAL_HELD"),
                                   (6, "HARDWARE_PERMISSION_LOST", "FIRMWARE_FAULT HARDWARE_PERMISSION_LOST"),
                                   (0, "DISARMED_REFERENCE_KEPT", "FIRMWARE_DISARMED DISARMED_REFERENCE_KEPT")):
            bench = Bench(state="7", reason="TRACKING", eng="1", g="300")
            link, fw = bench.link, bench.fw
            link.engage, link.token, link.arm_id = True, 77, 5
            preroll_t = bench.clock.now
            link.preroll, link.next_track, link.mode = True, preroll_t, "pose"
            fw.after(0.5, lambda: fw.set(state=state, reason=reason))
            record = {}
            with self.assertRaises(RuntimeError) as failed:
                bench.tool["preroll_wait"](link, 3000, 3000, record)
            self.assertEqual(str(failed.exception), "stopped: " + why)
            self.assertTrue(0.5 <= bench.clock.now - preroll_t <= 0.54, bench.clock.now - preroll_t)
            self.assertEqual(record["extensions"], 0)
            bench.run(0.3)
            self.stopped_once(bench, why)

    @scenario("start-45")
    def test_start_45_preroll_extends_on_a_counter_that_rose_with_no_ramp_out_seen(self):
        """Pre-roll: the firmware restarts its ramp-in and the status rows never show a ramp-out or a brake (eng
        stays 1): a pose jump, or a gap whose ramp-out and brake fall between two status polls. The counter that
        rose is the only sign, and it moves the deadline as a seen ramp-out does."""
        for name, bump in (("jump", (("jumps",),)), ("gap_and_rejoin_in_one_row", (("gaps", "rejoins"),)),
                           ("gap_then_rejoin_100ms_later", (("gaps",), ("rejoins",)))):
            bench = Bench(state="7", reason="TRACKING", eng="1", g="0", parked="0")
            link, fw = bench.link, bench.fw
            link.engage, link.token, link.arm_id = True, 77, 5
            preroll_t = bench.clock.now
            s = {"first": preroll_t}

            def step(now):
                x = min(1.0, (now - s["first"]) / 3.0)
                fw.set(g=int(1000 * x), eng=2 if x >= 1.0 else 1)

            def rose(keys, restart):
                if restart:
                    s["first"] = bench.clock.now
                fw.set(**{key: int(fw.row[key]) + 1 for key in keys})
                step(bench.clock.now)

            fw.step = step
            for i, keys in enumerate(bump):
                fw.after(2.0 + 0.1 * i, lambda keys=keys, last=i == len(bump) - 1: rose(keys, last))
            link.preroll, link.next_track, link.mode = True, preroll_t, "pose"
            record = {}
            row = bench.tool["preroll_wait"](link, 3000, 3000, record)
            took = row["host_t"] - preroll_t
            restart = 2.0 + 0.1 * (len(bump) - 1)
            self.assertTrue(restart + 3.0 <= took <= restart + 3.03, (name, took))
            self.assertGreater(took, 4.0, name + ": inside the wait of before, this shows nothing")
            self.assertEqual({r["eng"] for r in link.statuses}, {"1", "2"}, name + ": no ramp-out and no brake was shown")
            want = {key: sum(key in keys for keys in bump) for key in ("gaps", "jumps", "rejoins")}
            self.assertEqual({k: record[k] for k in ("gaps", "jumps", "rejoins", "events", "extensions")},
                             dict(want, events=1, extensions=1), name)
            shown = next(r["host_t"] for r in link.statuses if int(r[bump[0][0]]) == 1)
            self.assertAlmostEqual(record["timeout_s"], shown - preroll_t + 8.5, places=6, msg=name)
            self.assertIsNone(link.abort_reason)
            self.quiet(bench, "COM:STOP", "COM:PARK")
            self.figures[name + "_ms"] = round(1000 * took)
        self.figures.update(old_wait_ms=4000, new_wait_ms=round(1000 * record["timeout_s"]))

    @scenario("start-45")
    def test_start_45_preroll_falls_back_to_the_first_deadline_when_a_park_follows_an_extension(self):
        """Pre-roll: a 210 ms stall (gap, the deadline moves), then a 400 ms stall in the brake after it (host
        lost, state 8). The moved deadline is given up: the wait ends at in_ms + 1 s, as it did before."""
        bench = Bench(state="4", reason="ARMED")
        link, fw = bench.link, bench.fw
        gapped(fw, in_ms=3000, out_ms=3000)
        inner = fw.reply["COM:POSE"]
        fw.reply["COM:POSE"] = lambda text: None if fw.row["state"] == "8" else inner(text)    # parking takes poses
        link.engage, link.token, link.arm_id = True, 77, 5
        preroll_t = bench.clock.now
        link.preroll, link.next_track, link.mode = True, preroll_t, "pose"
        host_stall(bench, 0.5, 210)
        host_stall(bench, 1.5, 400)
        seen = []
        wait = bench.tool["preroll_wait"]
        record = {}
        fw.after(1.4, lambda: seen.append(dict(record)))
        with self.assertRaises(RuntimeError) as failed:
            wait(link, 3000, 3000, record)
        self.assertIn("timeout waiting for firmware ramp-in (eng=2, g=1000): ", str(failed.exception))
        waited = bench.clock.now - preroll_t
        # Before the park the deadline had moved to the gap row + 8.5 s.
        self.assertEqual((seen[0]["extensions"], seen[0]["events"]), (1, 1))
        self.assertTrue(9.2 <= seen[0]["timeout_s"] <= 9.25, seen[0]["timeout_s"])
        self.assertEqual((record["extensions"], record["gaps"], link.parks), (1, 1, 1))
        self.assertAlmostEqual(record["timeout_s"], 4.0, places=9)
        self.assertTrue(4.0 <= waited <= 4.02, waited)
        self.assertEqual(fw.row["state"], "8")
        self.assertEqual(fw.sent("COM:STOP"), [], "the wait itself stops nothing")
        self.figures.update(extended_to_ms=round(1000 * seen[0]["timeout_s"]), gave_up_after_ms=round(1000 * waited))

    @scenario("start-44")
    def test_start_44_start_refusals_come_before_any_reference(self):
        """What the pose tool refuses to start on, and that each refusal lies before its one COM:REF and COM:ARM."""
        (refusal,) = functions(POSE, "reference_refusal")
        rows = 0
        for state, declare, refused in (
                (dict(HOME, reason="PARKED_REFERENCE_KEPT", exact="1"), False, False),
                (dict(HOME, reason="HOST_LOST_PARKED_REFERENCE_KEPT", exact="1"), False, False),
                (dict(HOME, reason="DISARMED_REFERENCE_KEPT", exact="1"), False, False),
                (dict(HOME, reason="BOOT"), False, False),
                (dict(HOME, reason="RETURNED_UNVERIFIED_HOME", exact="0"), False, True),
                (dict(HOME, reason="RETURNED_UNVERIFIED_HOME", exact="1"), False, True),
                (dict(HOME, reason="PARK_TIMEOUT", state="6", exact="0"), False, True),
                (dict(HOME, reason="STOP_DURING_ACTION", state="6", exact="0"), False, True),
                (dict(HOME, reason="RETURNED_UNVERIFIED_HOME", exact="0"), True, False),
                (dict(HOME, reason="PARK_TIMEOUT", state="6", exact="0"), True, False)):
            text = refusal(state, declare)
            self.assertEqual(text is not None, refused, str(state))
            if refused:
                self.assertIn("--declare-home", text)
                self.assertIn(state["reason"], text)
            rows += 1
        ref, arm = MAIN.index('link.post(f"COM:REF '), MAIN.index('link.post(f"COM:ARM ')
        self.assertEqual((MAIN.count('link.post(f"COM:REF '), MAIN.count('link.post(f"COM:ARM ')), (1, 1))
        refusals = {
            "older firmware": 'raise RuntimeError("ramp, pre-roll, re-arm and stall options need COM_CONFIG rev "',
            "engine or E-stop": 'raise RuntimeError("engine not ready or E-stop input open")',
            "re-arm without a held stop": 'raise RuntimeError("a re-arm needs a held stop (state 9) with the reference kept: "',
            "inexact held counts": 'raise RuntimeError("held counts are not known exactly: use --rearm-park, then reference by hand: "',
            "held stop": 'raise RuntimeError("held stop (state 9), reference kept: --rearm-park or --rearm-resume with the owner "',
            "active": 'raise RuntimeError("commissioning already active")',
            "not at the reference": 'raise RuntimeError(f"axis 0 count is {displaced}, not at the reference; use r14_track_run.py --recover {displaced}")',
            "unverified home": "raise RuntimeError(refusal)"}
        for what, text in refusals.items():
            self.assertEqual(MAIN.count(text), 1, what)
            self.assertLess(MAIN.index(text), ref, what + ": refused only after COM:REF")
        self.assertLess(ref, arm)
        held_stop = MAIN.index('if engage and state.get("state") == "9":')
        self.assertLess(held_stop, MAIN.index(refusals["active"]))
        self.assertLess(MAIN.index('elif state.get("state") not in ("0", "6"):'), held_stop)
        self.assertLess(MAIN.index("refusal = reference_refusal(state, a.declare_home)"), MAIN.index(refusals["unverified home"]))
        # A re-arm never references: COM:REF and COM:ARM stand in the branch that is not --rearm-resume, and
        # --rearm-park has left main() before.
        main = next(node for node in ast.parse(POSE).body if isinstance(node, ast.FunctionDef) and node.name == "main")
        branch = [node for node in ast.walk(main) if isinstance(node, ast.If) and ast.unparse(node.test) == "a.rearm_resume"
                  and "COM:REF" in ast.unparse(node)]
        self.assertEqual(len(branch), 1)
        taken, other = "\n".join(ast.unparse(n) for n in branch[0].body), "\n".join(ast.unparse(n) for n in branch[0].orelse)
        self.assertTrue("COM:REF" not in taken and "COM:ARM" not in taken and "rearm(link, state)" in taken)
        self.assertTrue("COM:REF" in other and "COM:ARM" in other)
        self.assertIn('ap.error("--declare-home belongs to a new reference, not to a re-arm")', MAIN)
        self.assertIn('ap.error("--rearm-park or --rearm-resume, not both")', MAIN)
        self.assertIn("if rearming and (a.manual_reference or not a.owner_present):", MAIN)
        self.figures.update(refusal_rows=rows, refusals_before_ref=len(refusals))

    # -- stop and loss ----------------------------------------------------------------------------------------

    @scenario("stop-and-loss-48")
    def test_stop_and_loss_48_firmware_stop_ends_the_stream_with_one_stop(self):
        """The firmware stops under the stream (held, fault, disarmed): the link ends the stream with one COM:STOP,
        names the reason, sends nothing of its own after it, and leaves the field alone."""
        held_line = "COM:HELD phase=9 ref=1 reason=ESTOP_HELD pos=1200,-800,0,0,0,640 unc=0,0,0,0,0,0"
        cases = (
            ("held, status row", lambda fw: fw.set(state=9, reason="STOP_OR_EXTERNAL_HELD"), "FIRMWARE_HELD STOP_OR_EXTERNAL_HELD", 0.021),
            ("held, COM:HELD line", lambda fw: (fw.say(held_line), fw.set(state=9, reason="ESTOP_HELD")), "FIRMWARE_HELD ESTOP_HELD", 0.0011),
            ("fault", lambda fw: fw.set(state=6, ref=0, exact=0, reason="HARDWARE_PERMISSION_LOST"), "FIRMWARE_FAULT HARDWARE_PERMISSION_LOST", 0.021),
            ("disarmed", lambda fw: fw.set(state=0, reason="DISARMED_REFERENCE_KEPT"), "FIRMWARE_DISARMED DISARMED_REFERENCE_KEPT", 0.021),
            ("console error", lambda fw: fw.say("COM:ERR pose stage"), "FIRMWARE_ERROR COM:ERR pose stage", 0.0011))
        worst, late = 0.0, 0
        for what, stop, reason, within in cases:
            bench = streaming()
            link, fw = bench.link, bench.fw
            bench.run(0.307)                                      # not on the 20 ms status poll
            self.assertIsNone(link.abort_reason, what)
            self.assertGreaterEqual(len(fw.sent("COM:POSE")), 29, what)
            at = bench.clock.now
            stop(fw)
            bench.run(0.7)
            sent = self.stopped_once(bench, reason)
            self.assertLessEqual(sent - at, within, what + ": COM:STOP late")
            self.quiet(bench, "COM:PARK")
            worst = max(worst, sent - at)
            late = max(late, len([1 for t, _ in fw.sent("COM:POSE") if t > at]))
            if what == "held, status row":
                self.assertEqual((link.held["state"], link.held["reason"]), ("9", "STOP_OR_EXTERNAL_HELD"))
            if what == "held, COM:HELD line":
                self.assertEqual(link.held_lines, [held_line])
                row = bench.tool["keyed"](link.held_lines[0])
                self.assertEqual(bench.tool["six"](row, "pos"), [1200, -800, 0, 0, 0, 640])
                self.assertEqual(bench.tool["six"](row, "unc"), [0] * 6)
            self.assertEqual(link.parks, 0)
        # Poses already on the wire when the stop row arrives: at most the two of one status period.
        self.assertLessEqual(late, 2)
        self.figures.update(cases=len(cases), stop_within_ms=round(1000 * worst, 1), poses_after_firmware_stop=late)
        # Outside a stream (keeping the arm, parking, idle) the same rows end nothing.
        for mode in ("keep", "idle"):
            bench = streaming()
            bench.link.mode = mode
            bench.fw.set(state=9, reason="STOP_OR_EXTERNAL_HELD")
            bench.run(0.2)
            self.assertIsNone(bench.link.abort_reason)
            self.assertEqual(bench.fw.sent("COM:STOP"), [])
        # Firmware before rev 10 has no states 8 and 9: only the fault row ends its stream.
        bench = streaming()
        bench.link.engage = False
        bench.fw.set(state=6, reason="HARDWARE_PERMISSION_LOST")
        bench.run(0.2)
        self.stopped_once(bench, "FIRMWARE_FAULT HARDWARE_PERMISSION_LOST")
        # The end of main(): field off only when the last status is not a held stop; it reads that status also after an abort.
        end = MAIN.split("finally:", 1)[1]
        self.assertEqual(MAIN.count('link.post("R14:FIELD=0")'), 1)
        self.assertRegex(end, r'if not held_stop:\s+link\.post\("R14:FIELD=0"\)')
        self.assertIn('held_stop = link.wait(lambda r: True, what="status", even_if_stopped=True).get("state") == "9"', end)
        self.assertLess(end.index("held_stop = link.wait("), end.index('link.post("R14:FIELD=0")'))
        self.assertIn('result["held_stop"] = {"status": dict(result["final"]),', end)

    @scenario("stop-and-loss-50")
    def test_stop_and_loss_50_injected_stop_is_one_command_and_nothing_else(self):
        """--inject-stop: at its time in the profile the link sends that one command, once, and ends the stream.
        No COM:STOP of its own follows, no pose, no heartbeat, no field command, no re-arm; the status is read on
        and the outcome is recorded with the COM:AXES? line. Held (state 9) and fault are told apart."""
        tool = Bench().tool
        self.assertEqual(tool["INJECT_COMMANDS"], {"stop": "COM:STOP", "estop": "ESTOP:FULL", "field": "R14:FIELD=0"})
        self.assertEqual(tool["INJECT_EXIT"], {"INJECTED_STOP_HELD": 3, "INJECTED_STOP_FAULT": 4, "INJECTED_STOP_NOT_TAKEN": 5})
        counts = [1200, -800, 0, 0, 0, 640]
        cases = (("stop", dict(), "9", "STOP_OR_EXTERNAL_HELD", ["9"]),
                 ("estop", dict(), "9", "STOP_OR_EXTERNAL_HELD", ["9"]),
                 ("estop", dict(moving=True), "9", "STOP_OR_EXTERNAL_HELD", ["9"]),
                 ("estop", dict(healthy=False), "6", "STOP_OR_EXTERNAL_FAULT", ["6"]),
                 ("field", dict(), "6", "HELD_REFERENCE_LOST", ["9", "6"]))
        for kind, how, state, reason, path in cases:
            what = kind + " " + str(how)
            command = tool["INJECT_COMMANDS"][kind]
            bench = streaming()
            link, fw = bench.link, bench.fw
            stops(fw, **how)
            link.inject = (kind, 0.5)
            t0 = link.t0
            bench.run(0.45)
            self.assertEqual((link.injected, fw.sent(command)), (None, []), what + ": sent early")
            bench.run(0.25)                                       # main(): its loop sleeps and then finds link.injected
            shot = link.injected
            self.assertEqual((shot["kind"], shot["command"]), (kind, command))
            self.assertTrue(0.5 <= shot["at_s"] <= 0.511 and shot["host_t"] == t0 + shot["at_s"], str(shot))
            self.assertEqual((link.inject, link.mode, link.stop_sent), (None, "idle", True))
            outcome = bench.tool["injected_outcome"](link)
            bench.run(1.0)                                        # the end of main() goes on reading the status
            # The one command, once, at its time; the stream ended with it.
            self.assertEqual(fw.sent(command), [(shot["host_t"], command)], what)
            for other in set(tool["INJECT_COMMANDS"].values()) - {command}:
                self.assertEqual(fw.sent(other), [], what + ": " + other + " was sent as well")
            self.assertEqual([c for t, c in fw.sent("COM:POSE", "COM:KEEP") if t >= shot["host_t"]], [], what + ": stream went on")
            last = max(t for t, _ in fw.sent("COM:POSE"))
            self.assertTrue(0.0 < shot["host_t"] - last <= 0.0111, "the stream ended before the command")
            for word in ("COM:REF", "COM:ARM", "COM:REARM", "COM:PARK", "COM:DISARM", "R14:FIELD=1"):
                self.assertEqual(fw.sent(word), [], what + ": " + word + " was sent")
            after = {c.split()[0] for t, c in fw.got if t > shot["host_t"]}
            self.assertEqual(after, {"COM:STATUS", "COM:AXES?"}, what + ": only read-only commands after the stop")
            self.assertIsNone(link.abort_reason, what)
            # The outcome as recorded.
            self.assertEqual((outcome["state"], outcome["reason"]), (state, reason), what)
            self.assertEqual((outcome["verdict"], outcome["taken"], outcome["settled"]),
                             ("INJECTED_STOP_HELD" if state == "9" else "INJECTED_STOP_FAULT", True, True), what)
            trail = [step for step in outcome["trail"] if step["state"] != "7"]      # a row of before the next 5 ms period
            self.assertEqual([step["state"] for step in trail], path, what)
            self.assertEqual((outcome["kind"], outcome["command"], outcome["at_s"]), (kind, command, shot["at_s"]))
            self.assertEqual(outcome["away"], "1")
            self.assertEqual(outcome["exact"], "1" if state == "9" and not how.get("moving") else "0", what)
            self.assertEqual(outcome["eng"], "2")
            self.assertEqual(outcome["status"]["state"], state)
            axes = outcome["axes"]
            self.assertTrue(axes["line"].startswith("AXES:phase=" + state + " "), axes["line"])
            self.assertEqual((axes["pos"], axes["stop"], axes["unc"]), (counts, counts, [40 if how.get("moving") else 0] * 6))
            self.assertEqual((axes["ref"], axes["exact"]), ("1" if state == "9" else "0", outcome["exact"]))
            self.assertEqual(outcome["replies"][0], STOP_REPLY[command])
            self.assertTrue(outcome["held_line"].startswith(f"COM:HELD phase={state} "), outcome["held_line"])
            self.assertEqual(bench.tool["six"](bench.tool["keyed"](outcome["held_line"]), "pos"), counts)
            settle = 3.06 if kind == "field" else 1.5              # a field-off holds first: its end state has to stand for 3 s
            self.assertTrue(settle <= outcome["waited_s"] <= settle + 0.1, outcome["waited_s"])
            self.assertIsNone(outcome["link_abort"])
            self.assertTrue(0.004 <= trail[0]["t_ms"] / 1000.0 <= 0.026, outcome["trail"])
            name = kind + ("_moving" if how.get("moving") else "" if how.get("healthy", True) else "_unhealthy")
            self.figures[name] = "state" + state + "/exact" + outcome["exact"]
        self.figures.update(cases=len(cases), field_settle_ms=round(1000 * outcome["waited_s"]))

        # A pose that was on the wire is refused after the stop: the link notes it and still sends no COM:STOP.
        bench = streaming()
        link, fw = bench.link, bench.fw
        stops(fw)
        fw.reply["ESTOP:FULL"] = lambda text, stop=fw.reply["ESTOP:FULL"]: (stop(text), fw.say("COM:REJECT kind=8 token=77 arm_id=5"))
        link.inject = ("estop", 0.3)
        bench.run(0.5)
        outcome = bench.tool["injected_outcome"](link)
        self.assertEqual((link.abort_reason, outcome["link_abort"], outcome["state"]), ("POSE_REJECTED_BY_FIRMWARE",) * 2 + ("9",))
        self.assertEqual((fw.sent("COM:STOP"), len(fw.sent("ESTOP:FULL"))), ([], 1))
        # Not in the pre-roll: the time counts in the profile.
        bench = streaming()
        stops(bench.fw)
        bench.link.preroll, bench.link.inject = True, ("stop", 0.0)
        bench.run(0.4)
        self.assertEqual((bench.link.injected, bench.fw.sent("COM:STOP")), (None, []))
        bench.link.preroll, bench.link.t0 = False, bench.clock.now + 0.1
        bench.run(0.3)
        self.assertEqual(len(bench.fw.sent("COM:STOP")), 1)
        self.assertTrue(0.0 <= bench.link.injected["at_s"] <= 0.011)
        # A firmware that says nothing after the command: the outcome is still recorded, after the longest wait.
        bench = streaming()
        bench.link.inject = ("estop", 0.1)
        bench.fw.command = lambda text: bench.fw.got.append((bench.clock.now, text))
        bench.run(0.3)
        self.assertEqual(len(bench.fw.sent("ESTOP:FULL")), 1)
        outcome = bench.tool["injected_outcome"](bench.link)
        self.assertEqual((outcome["state"], outcome["error"]), (None, "no status row after the injected command"))
        self.assertEqual((outcome["verdict"], outcome["taken"], outcome["settled"]), ("INJECTED_STOP_NOT_TAKEN", False, False))
        self.assertEqual(outcome["axes"], {"error": "no reply to COM:AXES?"})
        self.assertTrue(6.0 <= outcome["waited_s"] <= 6.1)

    @scenario("stop-and-loss-50")
    def test_stop_and_loss_50_injected_stop_not_taken_is_watched_through_the_park(self):
        """--inject-stop whose command the firmware does not act on (frame lost): the stream has ended, so the
        firmware loses the host and parks by itself (state 8), for seconds. The watch does not end in state 8: it
        lasts until the park has ended (state 0) or as long as a park may take, and the verdict is
        INJECTED_STOP_NOT_TAKEN, never HELD or FAULT. The watch itself sends nothing."""
        tool = Bench().tool
        self.assertEqual(tool["INJECT_END_STATES"], ("9", "6", "0"))
        park_s = (3000 + 3000 / 2) / 1000.0 + 3.0                # main(): a.out_ms, a.in_ms

        def lost(kind, out_ms=3000, **more):
            bench = streaming()
            stage(bench.fw, in_ms=3000, out_ms=out_ms, full=True)    # no reply to the stop command: it is lost
            bench.link.inject = (kind, 0.5)
            bench.run(0.7)
            self.assertEqual(len(bench.fw.sent(tool["INJECT_COMMANDS"][kind])), 1)
            return bench, bench.tool["injected_outcome"](bench.link, **more)

        for kind in ("stop", "estop", "field"):
            bench, outcome = lost(kind, park_s=park_s)
            self.assertEqual([step["state"] for step in outcome["trail"]], ["7", "8", "0"], kind)
            self.assertTrue(238 <= outcome["trail"][1]["t_ms"] <= 275, outcome["trail"])     # the lease, from the last pose
            self.assertEqual((outcome["state"], outcome["reason"]), ("0", "HOST_LOST_PARKED_REFERENCE_KEPT"), kind)
            self.assertEqual((outcome["verdict"], outcome["taken"], outcome["settled"]), ("INJECTED_STOP_NOT_TAKEN", False, True), kind)
            quiet = 3.0 if kind == "field" else 1.0
            self.assertTrue(3.23 + quiet <= outcome["waited_s"] <= 3.35 + quiet, (kind, outcome["waited_s"]))
            command = tool["INJECT_COMMANDS"][kind]
            after = {c.split()[0] for t, c in bench.fw.got if t > outcome["host_t"]}
            self.assertEqual(after, {"COM:STATUS", "COM:AXES?"}, kind + ": the watch sends nothing but reads")
            self.assertEqual(sum(len(bench.fw.sent(c)) for c in tool["INJECT_COMMANDS"].values()), 1, kind)
            self.assertEqual(bench.fw.sent(command)[0][0], outcome["host_t"])
        self.figures.update(lost_stop_watched_ms=round(1000 * lost("stop", park_s=park_s)[1]["waited_s"]), old_watch_ms=1500)
        # A park longer than the watch: the watch ends after the time a park may take, still parking, not settled.
        # main() then stops such a run with COM:STOP as it stops any other.
        bench, outcome = lost("estop", out_ms=20000, park_s=park_s)
        self.assertEqual((outcome["state"], outcome["verdict"], outcome["settled"]), ("8", "INJECTED_STOP_NOT_TAKEN", False))
        self.assertTrue(park_s <= outcome["waited_s"] <= park_s + 0.05, outcome["waited_s"])
        self.figures["still_parking_watched_ms"] = round(1000 * outcome["waited_s"])
        # Without a park time the watch is the 6 s of INJECT_SETTLE_S, and state 8 still does not end it earlier.
        bench, outcome = lost("estop", out_ms=20000)
        self.assertEqual((outcome["state"], outcome["settled"]), ("8", False))
        self.assertTrue(6.0 <= outcome["waited_s"] <= 6.05, outcome["waited_s"])
        # Held or fault reached through a park of the firmware's own is not the outcome of the command.
        for state, reason in ((9, "STOP_OR_EXTERNAL_HELD"), (6, "HARDWARE_PERMISSION_LOST")):
            bench = streaming()
            stage(bench.fw, in_ms=3000, out_ms=3000, full=True)
            bench.link.inject = ("estop", 0.5)
            bench.fw.after(1.5, lambda bench=bench, state=state, reason=reason: bench.fw.set(state=state, reason=reason))
            bench.run(0.7)
            outcome = bench.tool["injected_outcome"](bench.link, park_s=park_s)
            self.assertEqual([step["state"] for step in outcome["trail"]], ["7", "8", str(state)])
            self.assertEqual((outcome["verdict"], outcome["taken"], outcome["settled"]), ("INJECTED_STOP_NOT_TAKEN", False, True))
        # Disarmed with no park seen (a status poll that missed it) is no stop on the command either.
        bench = streaming()
        bench.link.inject = ("stop", 0.5)
        bench.fw.after(0.9, lambda bench=bench: bench.fw.set(state=0, reason="HOST_LOST_PARKED_REFERENCE_KEPT"))
        bench.run(0.7)
        outcome = bench.tool["injected_outcome"](bench.link)
        self.assertEqual([step["state"] for step in outcome["trail"]], ["7", "0"])
        self.assertEqual((outcome["verdict"], outcome["taken"], outcome["settled"]), ("INJECTED_STOP_NOT_TAKEN", False, True))
        # The command is timed after its write: a write that takes 2 ms puts the stop 2 ms later, and status rows
        # read in the same pass before the write are rows of before the stop.
        bench = streaming()
        link, fw = bench.link, bench.fw
        stops(fw)

        def slow(text, stop=fw.reply["ESTOP:FULL"]):
            bench.clock.now += 0.002
            stop(text)

        fw.reply["ESTOP:FULL"] = slow
        link.inject = ("estop", 0.5)
        bench.run(0.7)
        wrote = fw.sent("ESTOP:FULL")[0][0]
        self.assertAlmostEqual(link.injected["host_t"], wrote + 0.002, places=9)
        self.assertAlmostEqual(link.injected["at_s"], link.injected["host_t"] - link.t0, places=9)
        outcome = bench.tool["injected_outcome"](link)
        self.assertEqual((outcome["state"], outcome["verdict"], outcome["taken"]), ("9", "INJECTED_STOP_HELD", True))
        self.assertTrue(all(step["t_ms"] > 0 for step in outcome["trail"]))
        body = POSE.split("class PoseLink", 1)[1].split("\ndef ", 1)[0]
        self.assertLess(body.index("self._send(INJECT_COMMANDS[kind])"), body.index("sent = time.perf_counter()"))
        self.assertIn('"at_s": sent - self.t0, "host_t": sent}', body)

    @scenario("stop-and-loss-50")
    def test_stop_and_loss_50_injected_stop_ends_main_without_a_second_stop(self):
        """main() with --inject-stop: the option and its refusals, the end of the profile loop, the status and
        exit code, and the end of the run, which sends COM:STOP for BLOCKED only and field off only when the
        firmware does not hold."""
        self.assertIn('ap.add_argument("--inject-stop", nargs=2, metavar=("KIND", "AT_S"),', MAIN)
        self.assertIn("if a.inject_stop[0] not in INJECT_COMMANDS or not a.inject_stop[1] >= 0 or a.rearm_park or a.inject_stall:", MAIN)
        late = MAIN.index("if a.inject_stop and a.inject_stop[1] >= duration:")
        self.assertLess(late, MAIN.index("out.mkdir(parents=True, exist_ok=False)"), "refused before the run directory exists")
        guard = MAIN.index("if not engage and a.inject_stop:")
        self.assertIn('raise RuntimeError("--inject-stop needs COM_CONFIG rev " + ENGAGE_REV)', MAIN[guard:guard + 140])
        self.assertLess(guard, MAIN.index('link.post(f"COM:REF '))
        self.assertIn("link.inject = a.inject_stop\n", MAIN)
        # The profile loop looks for the injected stop before it looks for an abort; both raise out of the loop.
        loop = MAIN.index("while time.perf_counter() - t0 < duration + 0.3:")
        self.assertEqual([line.strip() for line in MAIN[loop:].split("\n")[1:5]],
                         ["if link.injected:", "raise InjectedStop()", "if link.abort_reason:", 'raise RuntimeError("stopped: " + link.abort_reason)'])
        self.assertIn("except (ParkOnly, InjectedStop):\n        pass", MAIN)
        # The end of the run.
        end = MAIN.split("finally:", 1)[1]
        mark = end.index("if link.injected:")
        stop = end.index('if not engage or result["status"] == "BLOCKED" or unsettled:')
        self.assertIn('link.post("COM:STOP")', end[stop:stop + 120])
        self.assertLess(end.index("unsettled = False"), mark)
        self.assertLess(mark, stop, "the status must be the injected one before the COM:STOP of a blocked run is decided")
        block = [line.strip() for line in end[mark:stop].split("\n") if line.strip() and not line.strip().startswith("#")]
        # The watch gets the time a park of the firmware's own may take (as the park of a clean end does); its
        # verdict is the status; COM:STOP follows only when the firmware was in no end state even then.
        self.assertEqual(block, ["if link.injected:",
                                 'result["status"] = "INJECTED_STOP_NOT_TAKEN"',
                                 'outcome = injected_outcome(link, park_s=(a.out_ms + a.in_ms / 2) / 1000.0 + 3.0)',
                                 'result["inject_stop"]["outcome"] = outcome',
                                 'result["status"] = outcome["verdict"]',
                                 'unsettled = outcome["fallback_stop"] = not outcome["settled"]'])
        self.assertIn("done = park(link, (a.out_ms + a.in_ms / 2) / 1000.0 + 3.0)", MAIN)
        self.assertEqual(end.count('link.post("COM:STOP")'), 1)
        self.assertEqual(MAIN.count('link.post("R14:FIELD=0")'), 1)
        last = end.index('result["final"] = dict(link.wait(lambda r: True, what="status", even_if_stopped=True))')
        self.assertIn('if link.injected and result["status"] != "INJECTED_STOP_NOT_TAKEN":', end[last:last + 260])
        self.assertIn('result["status"] = "INJECTED_STOP_HELD" if result["final"].get("state") == "9" else "INJECTED_STOP_FAULT"', end[last:last + 420])
        self.assertRegex(end, r'if not held_stop:\s+link\.post\("R14:FIELD=0"\)')
        self.assertNotIn("rearm(", end)
        self.assertNotIn("COM:REARM", end)
        self.assertNotIn("COM:PARK", end)
        self.assertNotIn("park(", end)
        # Exit code: 3 held, 4 fault; neither is the 0 of a pass, the 2 of a run that is not clean, the 1 of an error.
        tail = MAIN[MAIN.index('if result["status"] in ("PASS_MOTION_COMPLETE", "PASS_PARKED_REFERENCE_KEPT"):'):]
        self.assertEqual([line.strip() for line in tail.split("\n")[:5]],
                         ['if result["status"] in ("PASS_MOTION_COMPLETE", "PASS_PARKED_REFERENCE_KEPT"):', "return 0",
                          'if result["status"] in INJECT_EXIT:', 'return INJECT_EXIT[result["status"]]',
                          'return 2 if result["status"].startswith("MOTION_COMPLETE") or result["status"] == "PARKED_UNVERIFIED_HOME" else 1'])
        # The link: its own COM:STOP is the abort path only, and the injected command closes that path.
        link = POSE.split("class PoseLink", 1)[1].split("\ndef ", 1)[0]
        shot = link.index("elif self.inject and not self.preroll and now - self.t0 >= self.inject[1]:")
        body = link[shot:link.index("elif now >= self.next_track:")]
        self.assertLess(body.index("self.stop_sent = True"), body.index("self._send(INJECT_COMMANDS[kind])"))
        self.assertLess(body.index('self.mode = "idle"'), body.index("self._send(INJECT_COMMANDS[kind])"))
        self.assertEqual(body.count("self._send("), 1)
        self.assertEqual(link.count('self._send("COM:STOP")'), 2)
        self.assertIn('if not self.injected:              # an injected stop stays the only stop command of its run\n'
                      '                    self._send("COM:STOP")', link)
        # What the firmware source makes of the three commands (read here, not run): see stop-and-loss-x30.
        runtime = squeezed(RUNTIME)
        self.assertIn('if(!strcmp(cmd,"ESTOP:FULL")||!strcmp(cmd,"R14:FIELD=0"))r14_commission_abort();', runtime)
        self.assertIn('if(!std::strcmp(command,"COM:STOP")){r14_commission_abort();', squeezed(GLUE))
        self.figures.update(exit_held=3, exit_fault=4, exit_not_taken=5)

    @scenario("stop-and-loss-49")
    def test_stop_and_loss_49_clean_end_parks_and_sends_no_stop(self):
        """The clean end of a rev 10 run: COM:PARK with token and arm_id, the heartbeat through the park, state 0
        with the reference kept, no COM:STOP. Park of out + in/2 = 4500 ms, the longest by design, inside the wait."""
        a = types.SimpleNamespace(in_ms=3000, out_ms=3000)
        timeout = eval("(a.out_ms + a.in_ms / 2) / 1000.0 + 3.0", {"a": a})
        self.assertIn("done = park(link, (a.out_ms + a.in_ms / 2) / 1000.0 + 3.0)", MAIN)
        bench = streaming()
        link, fw = bench.link, bench.fw
        stage(fw, full=True)
        parks(fw, park_ms=4500)
        bench.run(0.5)
        at = bench.clock.now
        done = bench.tool["park"](link, timeout)
        self.assertEqual([c for _, c in fw.sent("COM:PARK")], ["COM:PARK 77 5"])
        self.assertEqual((done["state"], done["ref"], done["reason"] in bench.tool["PARKED_KEPT"]), ("0", "1", True))
        self.assertEqual((link.abort_reason, link.parks, link.mode, link.rejects), (None, 0, "idle", 0))
        self.assertEqual(fw.sent("COM:STOP"), [], "a clean end needs no COM:STOP")
        self.quiet(bench)
        seen = next(r["host_t"] for r in link.statuses if r["state"] == "8")
        self.assertEqual([c for t, c in fw.sent("COM:POSE") if t > seen + 0.001], [], "poses into a park of this host")
        gap = bench.beat_gap(at - 0.5, done["host_t"])
        self.assertLess(gap, 0.25, "heartbeat lease of 250 ms through the park")
        took = done["host_t"] - at
        self.assertLess(took, timeout)
        bench.run(0.3)                                            # main(): finally, link.mode = "idle"
        self.assertEqual(fw.sent("COM:STOP"), [])
        self.figures.update(park_ms=round(1000 * took), wait_ms=round(1000 * timeout), heartbeat_gap_ms=round(1000 * gap))
        # main(): COM:STOP at the end only before rev 10 or when the run did not complete.
        end = MAIN.split("finally:", 1)[1]
        self.assertRegex(end, r'if not engage or result\["status"\] == "BLOCKED" or unsettled:\s+link\.post\("COM:STOP"\)')
        self.assertEqual(end.count("unsettled = "), 2, "set for an injected stop that reached no end state, and nowhere else")
        self.assertEqual(end.count('link.post("COM:STOP")'), 1)
        kept = MAIN.index('if done.get("reason") not in PARKED_KEPT or done.get("ref") != "1":')
        self.assertIn('raise RuntimeError("park did not keep the reference: "', MAIN[kept:kept + 200])
        self.assertEqual(bench.tool["PARKED_KEPT"], ("PARKED_REFERENCE_KEPT", "HOST_LOST_PARKED_REFERENCE_KEPT"))

        # The park is refused, or ends somewhere else than disarmed at home: an error, and main() stops with COM:STOP.
        for what, model, message in (
                ("refused", dict(accept=False), "stopped: PARK_REJECTED_BY_FIRMWARE"),
                ("stopped in the park", dict(park_ms=800, end_state=9, reason="STOP_OR_EXTERNAL_HELD"), "park ended in state 9: STOP_OR_EXTERNAL_HELD"),
                ("park fault", dict(park_ms=800, end_state=6, reason="PARK_TIMEOUT", ref=0, exact=0), "park ended in state 6: PARK_TIMEOUT"),
                ("park never ends", dict(park_ms=60000), "timeout waiting for parked at the reference")):
            bench = streaming()
            link, fw = bench.link, bench.fw
            stage(fw, full=True)
            parks(fw, **model)
            bench.run(0.3)
            with self.assertRaises(RuntimeError) as failed:
                bench.tool["park"](link, timeout)
            self.assertIn(message, str(failed.exception), what)
            link.abort(str(failed.exception))                     # main(): except -> link.abort
            bench.run(0.6)
            self.assertEqual(len(fw.sent("COM:STOP")), 1, what)
            self.assertEqual(len(fw.sent("COM:PARK")), 1, what + ": the park is not asked twice")
            self.quiet(bench)
        self.figures["park_never_ends_gives_up_ms"] = round(1000 * timeout)

    # -- return and rejoin ------------------------------------------------------------------------------------

    @scenario("return-and-rejoin-40")
    def test_return_and_rejoin_40_host_returns_into_a_park_and_streams_on(self):
        """The host stalls 400 ms; the firmware has begun to park by itself (state 8). The host counts the park,
        streams on with the same token and arm_id, and leaves the way back to the firmware ramp (3000 ms)."""
        bench = streaming()
        link, fw = bench.link, bench.fw
        stage(fw, in_ms=3000, out_ms=3000, full=True)
        link.stall = (400.0, 0.5)
        t0 = link.t0
        bench.run(5.0)
        self.assertIsNone(link.abort_reason)
        self.assertEqual((link.parks, fw.row["gaps"], fw.row["rejoins"], fw.row["state"]), (1, "1", "1", "7"))
        self.assertTrue(390 <= link.stalled["ms"] <= 400 and abs(link.stalled["at_s"] - 0.5) < 0.011, str(link.stalled))
        self.quiet(bench, "COM:STOP", "COM:PARK", "COM:KEEP")
        poses = fw.sent("COM:POSE")
        self.assertEqual({tuple(c.split()[:4]) for _, c in poses}, {("COM:POSE", "77", "5", "20")})
        # Every pose is the profile at its own send time: the host neither rewinds nor holds, it has no ramp of its own.
        self.assertEqual(len(link.targets), len(poses))
        for (sent, text), (now, t, z) in zip(poses, link.targets):
            self.assertEqual((pose_values(text), z), ([0, 0, int(round(heave(sent - t0))), 0, 0, 0], int(round(heave(t)))))
        back = next(t for t, _ in poses if t > t0 + 0.5 + 0.2)
        before = max(t for t, _ in poses if t < back)
        jump = abs(heave(back - t0) - heave(before - t0))
        spacing = max(b[0] - a[0] for a, b in zip(poses, poses[1:]) if a[0] >= back)
        self.assertLessEqual(spacing, 0.0111)
        # The firmware side of the return, as reported: gain from 0 up over in_ms, full gain again only then.
        ramp = [r for r in link.statuses if r["host_t"] > back and r["state"] == "7"]
        self.assertEqual((ramp[0]["eng"], int(ramp[0]["g"]) < 50), ("1", True), "the return began at full gain")
        gains = [int(r["g"]) for r in ramp]
        self.assertTrue(all(y >= x for x, y in zip(gains, gains[1:])) and gains[-1] == 1000)
        full = next(r["host_t"] for r in ramp if r["eng"] == "2" and r["g"] == "1000")
        self.assertTrue(2.95 <= full - back <= 3.1, full - back)
        spans = bench.tool["attenuated_spans"](link.statuses, t0)
        self.assertEqual(len(spans), 1)
        self.assertTrue(spans[0][0] <= 0.5 and abs(spans[0][1] - (full - t0)) < 1e-9, spans)
        counters = {"gaps": fw.row["gaps"], "jumps": fw.row["jumps"], "rejoins": fw.row["rejoins"]}
        report = bench.tool["engagement"](link, counters, t0 + 0.05)
        self.assertEqual(report, {"gaps": 1, "jumps": 0, "rejoins": 1, "host_lost_parks": 1, "clean": False})
        self.figures.update(stall_ms=round(link.stalled["ms"]), host_pose_jump_um=round(jump), firmware_ramp_ms=round(1000 * (full - back)),
                            attenuated_ms=round(1000 * (spans[0][1] - spans[0][0])), parks=link.parks)
        # A second park is counted again; a run without one is clean; counters the firmware did not report are not clean.
        link.stall = (400.0, bench.clock.now - t0 + 0.2)
        bench.run(1.0)
        self.assertEqual((link.parks, link.abort_reason), (2, None))
        clean = streaming()
        stage(clean.fw, full=True)
        clean.run(1.0)
        zero = {"gaps": "0", "jumps": "0", "rejoins": "0"}
        self.assertEqual(clean.tool["engagement"](clean.link, zero, clean.link.t0)["clean"], True)
        self.assertEqual(clean.tool["attenuated_spans"](clean.link.statuses, clean.link.t0), [])
        clean.link.statuses = [{k: v for k, v in r.items() if k not in zero} for r in clean.link.statuses]
        self.assertEqual(clean.tool["engagement"](clean.link, {}, clean.link.t0)["clean"], False)
        # main(): such a run is complete but not clean, and the exit code says so.
        dirty = MAIN.index('result["engagement"] = engagement(link, pc, t0 + 0.05)')
        self.assertIn('if not result["engagement"]["clean"] and result["status"] == "PASS_MOTION_COMPLETE":\n'
                      '                result["status"] = "MOTION_COMPLETE_NOT_CLEAN"', MAIN[dirty:dirty + 300])
        self.assertIn('return 2 if result["status"].startswith("MOTION_COMPLETE")', MAIN)

    @scenario("return-and-rejoin-41")
    def test_return_and_rejoin_41_host_returns_after_the_park_and_does_not_restart(self):
        """The host is away longer than the park (stall 4 s, park 3 s): the firmware is disarmed at home with the
        reference kept. The returning host ends its run with one COM:STOP; it does not arm or reference again."""
        bench = streaming()
        link, fw = bench.link, bench.fw
        stage(fw, in_ms=3000, out_ms=3000, full=True)
        link.stall = (4000.0, 0.5)
        bench.run(5.0)
        self.assertEqual((fw.row["state"], fw.row["reason"]), ("0", "HOST_LOST_PARKED_REFERENCE_KEPT"))
        self.assertIn(link.abort_reason, ("POSE_REJECTED_BY_FIRMWARE", "FIRMWARE_DISARMED HOST_LOST_PARKED_REFERENCE_KEPT"))
        back = link.t0 + 0.5 + 4.0
        sent = self.stopped_once(bench, link.abort_reason)
        late = [c for t, c in fw.sent("COM:POSE") if t >= back - 1e-9]
        self.assertLessEqual(len(late), 2, "poses into a disarmed firmware")
        self.assertLessEqual(sent - back, 0.022)
        self.quiet(bench, "COM:PARK")
        self.figures.update(stall_ms=4000, stop_after_return_ms=round(1000 * (sent - back), 1), poses_after_return=len(late),
                            reason=link.abort_reason.split()[0])
        # Each of the two signs alone.
        bench = streaming()
        bench.run(0.2)
        bench.fw.set(state=0, reason="HOST_LOST_PARKED_REFERENCE_KEPT")
        bench.run(0.3)
        self.stopped_once(bench, "FIRMWARE_DISARMED HOST_LOST_PARKED_REFERENCE_KEPT")
        bench = streaming()
        bench.run(0.2)
        bench.fw.say("COM:REJECT kind=8 token=77 arm_id=5")
        bench.run(0.3)
        self.stopped_once(bench, "POSE_REJECTED_BY_FIRMWARE")
        self.assertEqual(bench.link.rejects, 1)
        # The link has no command of its own to arm or to reference; the next run starts through the start checks.
        link_source = ast.unparse(pieces(POSE, "PoseLink")[0])
        for word in ("COM:ARM", "COM:REF", "COM:REARM", "COM:PARK", "R14:FIELD"):
            self.assertNotIn(word, link_source)
        (refusal,) = functions(POSE, "reference_refusal")
        self.assertIsNone(refusal(dict(fw.row), False), "home with the reference kept: a new run may reference")
        self.assertIsNotNone(refusal(dict(fw.row, reason="RETURNED_UNVERIFIED_HOME", exact="0", ref="0"), False))

    @scenario("return-and-rejoin-42")
    def test_return_and_rejoin_42_host_returns_to_a_held_stop_and_resumes_by_a_ramp(self):
        """A stop while the host was away left the firmware held (state 9) away from home. The returning host sends
        no pose at all and ends with one COM:STOP, field on. The way on is --rearm-resume: home poses while the
        firmware cross-fades the held counts home over 3000 ms, then the profile from its beginning: the latest
        coordinate of the stream is never sent to arms that stand at the held counts."""
        bench = streaming(pos=1200)
        link, fw = bench.link, bench.fw
        stage(fw, full=True)
        fw.model["from"] = 0
        link.stall = (1000.0, 0.5)

        def stop():
            fw.step = None
            fw.say("COM:HELD phase=9 ref=1 reason=STOP_OR_EXTERNAL_HELD pos=1200,-800,0,0,0,640 unc=0,0,0,0,0,0")
            fw.set(state=9, reason="STOP_OR_EXTERNAL_HELD", pos=1200, eng=2, g=1000)
        fw.after(0.6, stop)
        bench.run(2.5)
        back = link.t0 + 0.5 + 1.0
        sent = self.stopped_once(bench, "FIRMWARE_HELD STOP_OR_EXTERNAL_HELD")
        self.assertEqual([c for t, c in fw.sent("COM:POSE") if t >= back - 1e-9], [], "a pose to arms that are held")
        self.assertLessEqual(sent - back, 0.0011)
        self.quiet(bench, "COM:PARK")
        self.assertEqual(bench.tool["six"](bench.tool["keyed"](link.held_lines[0]), "pos"), [1200, -800, 0, 0, 0, 640])
        profile_at_return = heave(back - link.t0)
        # A plain new run on that state is refused before it references; the message names the way on.
        refused = MAIN.index('raise RuntimeError("held stop (state 9), reference kept: --rearm-park or --rearm-resume with the owner "')
        self.assertLess(refused, MAIN.index('link.post(f"COM:REF '))
        # --rearm-resume on the same firmware state.
        a = types.SimpleNamespace(in_ms=3000, out_ms=3000)
        again = held()
        stage(again.fw, in_ms=a.in_ms)
        again.link.heave = heave
        state, axes, armed, row, preroll_t = self.resume(again, a)
        fade = [(r["host_t"], int(r["pos"]), int(r["g"])) for r in again.link.statuses if r["host_t"] >= preroll_t and r["state"] == "7"]
        self.assertTrue(all(y[1] <= x[1] for x, y in zip(fade, fade[1:])) and fade[-1][1] == 0)
        self.assertEqual({c for _, c in again.fw.sent("COM:POSE")}, {"COM:POSE 77 6 20 0 0 0 0 0 0"})
        self.profile(again)
        again.run(1.1)
        self.assertIsNone(again.link.abort_reason)
        step = self.host_step(again, preroll_t)
        self.assertLessEqual(step, HEAVE_UM_PER_MS * 1.05, "the host jumped in the pose it streams")
        self.assertLess(again.link.targets[0][1], again.link.stream_s + 1e-6)
        self.assertGreater(abs(profile_at_return), abs(again.link.targets[0][2]) + 1000, "the stream was far from home at the return")
        count_step = max(abs(y[1] - x[1]) / (1000.0 * (y[0] - x[0])) for x, y in zip(fade, fade[1:]))
        self.figures.update(stall_ms=1000, poses_after_return=0, stop_after_return_ms=round(1000 * (sent - back), 1),
                            crossfade_ms=round(1000 * (row["host_t"] - preroll_t)), home_poses=again.link.prerolled,
                            host_max_step_um_per_ms=round(step, 2), profile_um_at_return=round(profile_at_return),
                            first_profile_pose_um=again.link.targets[0][2], modelled_count_step_per_ms=round(count_step, 2))


# The stop sources outside the commissioning code. The plant suite (stop-and-loss-x20, -x21, -x24) calls
# r14_commission_abort() itself; this pins that the firmware source calls it for each of them. The host main()
# of the tools is not run against the real firmware glue: one is Python on a serial port, the other C++ in a
# simulated plant, and there is no wire between them on the PC (see the matrix, "not tested on the PC").
RUNTIME = (Path(__file__).resolve().parents[1] / "main" / "StepDirRuntime.cpp").read_text(encoding="utf-8")
GLUE = (Path(__file__).resolve().parents[1] / "main" / "R14Commission.cpp").read_text(encoding="utf-8")


def squeezed(text):
    return re.sub(r"\s+", "", text)


class FirmwareStopSources(unittest.TestCase):
    @scenario("stop-and-loss-x30")
    def test_stop_and_loss_x30_every_stop_source_calls_the_abort(self):
        runtime, glue = squeezed(RUNTIME), squeezed(GLUE)
        # ESTOP:FULL and R14:FIELD=0 from the host, before anything else is done with the command.
        host = 'if(!strcmp(cmd,"ESTOP:FULL")||!strcmp(cmd,"R14:FIELD=0"))r14_commission_abort();'
        self.assertEqual(runtime.count(host), 1)
        self.assertLess(runtime.index(host), runtime.index('if(!readonly&&!board&&strcmp(cmd,"ESTOP:FULL")){'))
        # The E-stop pause, the poll watchdog trip and the deferred poll abort.
        self.assertIn("voidpause()const{isPausedEStop.store(true);#ifdefined(R14_AXIS0_COMMISSION)r14_commission_abort();#endif", runtime)
        self.assertIn("if(trip){eng.faultGatesLow();r14_commission_abort();StepDriver_stop();}", runtime)
        self.assertIn("if(g_r14PollAbortReq){g_r14PollAbortReq=false;r14_commission_abort();}", runtime)
        calls = len(re.findall(r"r14_commission_abort\(\)", RUNTIME))
        self.assertEqual(calls, 4, "a call site of r14_commission_abort() was added or removed: review the plant rows")
        # COM:STOP is the same call, taken before the USB-console check, on any source.
        stop = 'if(!std::strcmp(command,"COM:STOP")){r14_commission_abort();'
        self.assertEqual(glue.count(stop), 1)
        self.assertLess(glue.index(stop), glue.index('if(source!=COBS_SRC_SERIAL){serial_printf("COM:ERRUSBconsoleonly'))
        # The abort itself: flag, inhibit high, arm line low, under the permission lock; then the stage off.
        body = ("voidr14_commission_abort(){" + glue.split("voidr14_commission_abort(){", 1)[1]).split("voidr14_commission_tick()", 1)[0]
        self.assertIn("portENTER_CRITICAL(&permission_lock);abort_requested.store(true);gpio_set_level(GPIO_NUM_47,1);"
                      "gpio_set_level(GPIO_NUM_48,0);portEXIT_CRITICAL(&permission_lock);", body)
        # Build 21: after the inhibit, and before the stage goes off, the stream of motor 0 loses its permission
        # (its service then makes the hard stop of the stream engine). Nothing else is in the abort.
        self.assertTrue(body.endswith("portEXIT_CRITICAL(&permission_lock);r14_stream_m0_permit(false);"
                                      "//thestreamofmotor0:itsservicemakesthehardstopwithin250ustrack_off();}"), body)
        self.figures.update(abort_call_sites=calls, host_commands="ESTOP:FULL,R14:FIELD=0,COM:STOP")


if __name__ == "__main__":
    unittest.main()
