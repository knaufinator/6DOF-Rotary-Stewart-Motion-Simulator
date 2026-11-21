"""tools/r14_probe.py on a fake port (rev 11 build 5 and 6): no serial module, no port, no board.

The fake board answers with the firmware's line shapes (main/R14Probe.cpp, main/R14Commission.cpp) and
keeps the states the tool depends on: hold, stream open, test running. With R14_PROBE_PARSER set (ctest
does: the r14-probe program built from tests/test_r14_probe.cpp) every command the tool can send is also
put through the firmware's own parser.
"""

import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

TOOL = Path(__file__).resolve().parents[1] / "tools" / "r14_probe.py"
spec = importlib.util.spec_from_file_location("r14_probe", TOOL)
probe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(probe)


class Clock:
    """Time that moves only when the tool sleeps."""

    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t

    def sleep(self, seconds):
        self.t += max(seconds, 0.001)


class Board:
    """The console of a rev 11 build 6 board as the tool sees it."""

    def __init__(self, build=6, state=0):
        self.build, self.state = build, state
        # What COM:PRB LAST? says after the restart of a down test (after kind=).
        self.last = ("ok=1 judged=1 fresh=1 reason=4 hooked=1 extra0=-12 extra1=-3 extraf=-12 b0=40 b1=9 bf=40 xb0=-12 xb1=-3 xbf=-12 "
                     "mov=0 clk=3 boot_lcd_start=1 boot_en=7 rel=1 en_now=0")
        self.hold = self.open = False
        self.busy = 0                 # status polls a test still takes
        self.out = bytearray()
        self.seen = []
        self.result = "PRB:RESULT none"
        self.more = "PRB:MORE none"   # build 17: the second line of the last test
        self.pending = None
        self.fail = set()             # words of commands whose test answers ok=0
        self.hang = set()             # words of commands whose test never ends (until STOP)
        self.lines = {}               # verb: the result lines (after "PRB:<VERB> ") its tests answer, in order; the last one stays
        self.polls_of = {}            # verb: status polls its test takes (else polls)
        self.silent = False
        self.polls = 2
        self.closed = 0
        self.rebooted = None
        self.stops = 0

    # the port
    def write(self, data):
        frames = bytes(data).split(b"\0")
        for frame in frames:
            if frame:
                payload = probe.decode(frame)
                assert payload[0] == 2, "command channel"
                self.command(payload[1:].decode())
        return len(data)

    def read(self, n):
        chunk = bytes(self.out[:n])
        del self.out[:n]
        return chunk

    def close(self):
        self.closed += 1

    def say(self, text):
        self.out += probe.encode(bytes([4]) + text.encode()) + b"\0"

    def finish(self):
        if self.pending:
            self.result = self.pending
            self.say(self.result)
            self.pending = None

    def command(self, c):
        self.seen.append(c)
        if self.silent:
            return
        if c == "COM:BUILD?":
            return self.say(f"BUILD:rev=11 build={self.build}")
        if c == "COM:STATUS":
            return self.say(f"COM:state={self.state} ref=1 reason=BOOT")
        if c == "COM:PRB ENTER":
            ok = self.state == 0 and not self.hold
            self.hold = self.hold or ok
            return self.say(f"COM:{'ACCEPT' if ok else 'REJECT'} kind=14 token=0 arm_id=0")
        if c == "COM:PRB EXIT":
            ok = self.hold and not self.open and not self.busy
            if ok:
                self.hold = False
            return self.say(f"COM:{'ACCEPT' if ok else 'REJECT'} kind=15 token=0 arm_id=0")
        if c == "COM:PRB?":
            if self.busy > 0 and self.busy < 10**6:
                self.busy -= 1
                if not self.busy:
                    self.finish()
            return self.say(f"PRB:hold={int(self.hold)} open={int(self.open)} busy={int(self.busy > 0)} test=none")
        if c == "COM:PRB RESULT?":
            return self.say(self.result)
        if c == "COM:PRB MORE?" and self.build >= 17:
            return self.say(self.more)
        if c == "COM:PRB LAST?":
            if self.rebooted:
                return self.say(f"PRB:LAST kind={self.rebooted} {self.last}")
            return self.say("PRB:LAST kind=none")
        if c.startswith("COM:PRB HIST? "):
            t, first = c.split()[2:]
            v = ["0"] * 16
            if first == "0":
                v[2] = "1000"
            return self.say(f"PRB:HIST t={t} first={first} v={','.join(v)} n=2000 off=0 short=0 torn=0")
        if not c.startswith("COM:PRB "):
            return self.say("COM:ERR invalid command or bounds")
        if not self.hold:
            return self.say("COM:ERR probe: no hold (COM:PRB ENTER)")
        words = c.split()
        verb = words[2] if words[1] == "STREAM" else words[1]
        if verb == "STOP":
            self.stops += 1
            if self.busy:
                self.busy = 1
            return self.say("PRB:STOP requested")
        if self.busy:
            return self.say("COM:ERR probe: test running")
        if verb in ("OPEN", "GATE") and self.open:
            return self.say("COM:ERR probe: stream open")
        if verb not in ("OPEN", "GATE", "CLOSE") and not self.open:
            return self.say("COM:ERR probe: stream not open")
        self.say(f"PRB:START test={verb.lower()}")
        if verb in ("PANIC", "HANG", "RESET"):
            # The board restarts: no hold, nothing open, and what was in the pipe is gone.
            self.rebooted = verb.lower()
            self.hold = self.open = False
            self.busy = 0
            return
        if verb == "OPEN":
            self.open = True
        if verb == "CLOSE":
            self.open = False
        ok = 0 if verb in self.fail else 1
        self.more = f"PRB:MORE test={verb} opt=9 rcore=1 drops=3" if verb in ("STOPS", "UNDER", "RENDER") else "PRB:MORE none"
        self.pending = f"PRB:{verb} ok={ok} n=5 cnt0=100 lnk0=100"
        if verb in self.lines:
            scripted = self.lines[verb]
            self.pending = f"PRB:{verb} " + (scripted.pop(0) if len(scripted) > 1 else scripted[0])
        self.busy = 10**6 if verb in self.hang else self.polls_of.get(verb, self.polls)


def run(board, sequences, **kw):
    clock = Clock()
    link = probe.Link(board, clock.now, clock.sleep)
    return probe.execute(link, sequences, quick=True, poll=0.01, reboot_wait=0.01, **kw)


def tests_of(board):
    return [c for c in board.seen if c.startswith("COM:PRB ") and c.split()[1] in ("STREAM", "GATE")]


class Framing(unittest.TestCase):
    def test_cobs(self):
        for data in (b"", b"\0", b"a\0b", bytes(range(256)) * 3, b"x" * 254, b"x" * 255):
            self.assertEqual(probe.decode(probe.encode(data)), data)
            self.assertNotIn(0, probe.encode(data))

    def test_fields(self):
        f = probe.fields("PRB:RUN ok=1 seed=7 udf=0x0 full=1,2,3")
        self.assertEqual((f["ok"], f["udf"], f["full"]), ("1", "0x0", "1,2,3"))
        self.assertEqual(probe.fields("PRB:hold=1 open=0")["hold"], "1")
        self.assertEqual(probe.fields("COM:state=0 ref=1")["state"], "0")

    def test_split_frames(self):
        """A reply that arrives in pieces, and a frame of another channel in between."""
        clock = Clock()

        class Port:
            chunks = [b"", probe.encode(bytes([9]) + b"noise") + b"\0" + probe.encode(bytes([4])) + b"\0",
                      probe.encode(bytes([4]) + b"PRB:hold=1 open=0 busy=0")[:5],
                      probe.encode(bytes([4]) + b"PRB:hold=1 open=0 busy=0")[5:] + b"\0"]

            def write(self, data):
                self.sent = data

            def read(self, n):
                return self.chunks.pop(0) if self.chunks else b""

        link = probe.Link(Port(), clock.now, clock.sleep)
        self.assertEqual(link.ask("COM:PRB?", ("PRB:hold=",)), "PRB:hold=1 open=0 busy=0")
        self.assertEqual(link.port.sent, probe.encode(b"\x02COM:PRB?") + b"\0")
        self.assertEqual((link.other_frames, link.bad_frames), (2, 0))


class Sequences(unittest.TestCase):
    def test_stream(self):
        board = Board()
        result = run(board, ["stream"])
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual(board.seen[:3], ["COM:BUILD?", "COM:STATUS", "COM:PRB ENTER"])
        self.assertEqual(board.seen[-1], "COM:PRB EXIT")
        self.assertFalse(board.hold or board.open)
        ran = [s["command"] for s in result["steps"]]
        self.assertEqual(ran, [c for c, _ in probe.sequence_stream(True, 3)])
        self.assertEqual(ran[0], "COM:PRB STREAM OPEN 0 2000")
        self.assertEqual(ran[-1], "COM:PRB STREAM CLOSE")
        # Every bench step of the plan that the firmware can make.
        verbs = [c.split()[2] for c in ran]
        self.assertEqual(verbs.count("RUN"), 2)
        self.assertEqual(verbs.count("WIDTH"), 5)
        self.assertEqual([c.split()[3] for c in ran if " WIDTH " in c], ["0", "0", "0", "1", "2"], "random on three pads, seam, dense")
        self.assertEqual([c for c in ran if " STALL " in c][:4], [f"COM:PRB STREAM STALL {ms} 0" for ms in (1, 3, 10, 300)])
        self.assertEqual(sorted(c.split()[-1] for c in ran if " CYCLE " in c), ["0", "1", "2"])
        self.assertEqual(verbs.count("LEAD"), 1)
        self.assertTrue(ran[-2].endswith(" 3"), "the last run is the one under load")
        self.assertFalse(any(v in ("PANIC", "HANG", "RESET") for v in verbs))
        width = [s for s in result["steps"] if s.get("test") == "WIDTH"]
        self.assertEqual(len(width), 5)
        self.assertEqual((len(width[0]["hist"]["high"]), width[0]["hist"]["high"][2], len(width[0]["hist"]["low"])), (66, 1000, 66))
        json.dumps(result)

    def test_acceptance_run_sizes(self):
        full = [c for c, _ in probe.sequence_stream(False, 3)]
        self.assertEqual(full[1], "COM:PRB STREAM RUN 1 1000000000 2000 0")
        gate = [c for c, _ in probe.sequence_gate(False)]
        self.assertEqual(len(gate), 5 * 3 + 5 * 3 * 2)
        for speed in (0, 1):
            for latch in probe.LATCHES:
                for kind in (1, 2, 3):
                    self.assertTrue(any(c.startswith(f"COM:PRB GATE {speed} {latch} {kind} ") for c in gate))
        # The delay sweep covers a whole interval: 4000 us slow, 20 x 0.1 us at full speed.
        self.assertTrue(all(c.endswith(" 0 4000 49") for c in gate if c.startswith("COM:PRB GATE 0")))
        self.assertTrue(all(c.endswith(" 0 40 1") for c in gate if c.startswith("COM:PRB GATE 1")))

    def test_gate(self):
        board = Board()
        result = run(board, ["gate"])
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual(len(result["steps"]), 45)
        self.assertEqual(board.seen[-1], "COM:PRB EXIT")
        self.assertFalse(board.hold)

    def test_two_sequences_one_hold(self):
        board = Board()
        result = run(board, ["stream", "eof", "gate"])
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual(board.seen.count("COM:PRB ENTER"), 1)
        self.assertEqual(board.seen.count("COM:PRB EXIT"), 1)
        self.assertIn("COM:PRB STREAM OPEN 1 2000", board.seen)

    def test_failed_test_does_not_pass(self):
        board = Board()
        board.fail = {"STALL"}
        result = run(board, ["stream"])
        self.assertFalse(result["pass"])
        self.assertIsNone(result["error"])
        self.assertEqual(len(result["steps"]), len(probe.sequence_stream(True, 3)), "the run goes on after a failed test")
        self.assertEqual([s["ok"] for s in result["steps"] if " STALL " in s["command"]], [False] * 8)
        self.assertFalse(board.hold or board.open)


class Refusals(unittest.TestCase):
    def test_old_firmware(self):
        for build in (4, 5):
            board = Board(build=build)
            result = run(board, ["gate"])
            self.assertIn(f"build {build}", result["error"])
            self.assertNotIn("COM:PRB ENTER", board.seen, "nothing asked of a build without the verdicts this tool reads")
        board = Board(build=3)
        result = run(board, ["stream"])
        self.assertFalse(result["pass"])
        self.assertIn("build 3", result["error"])
        self.assertEqual(board.seen, ["COM:BUILD?"], "nothing of the probe is sent to a firmware without it")

    def test_not_off(self):
        for state in (4, 7, 9, 6):
            board = Board(state=state)
            result = run(board, ["stream", "gate"])
            self.assertFalse(result["pass"])
            self.assertIn("phase OFF", result["error"])
            self.assertNotIn("COM:PRB ENTER", board.seen)
            self.assertEqual(tests_of(board), [])

    def test_enter_rejected(self):
        board = Board()
        board.hold = True             # someone else's hold: ENTER is rejected
        result = run(board, ["gate"])
        self.assertIn("rejected", result["error"])
        self.assertEqual(tests_of(board), [])
        self.assertNotIn("COM:PRB EXIT", board.seen, "a hold this run did not get is not given back")

    def test_reboot_needs_consent(self):
        for name in ("panic", "hang", "reset"):
            board = Board()
            with self.assertRaises(probe.ProbeError):
                run(board, ["stream", name])
            self.assertEqual(board.seen, [], "nothing is sent")
        import contextlib
        import io
        with contextlib.redirect_stdout(io.StringIO()) as text:
            self.assertEqual(probe.main(["--seq", "panic", "--list"]), 0)
        self.assertIn("COM:PRB STREAM PANIC REBOOT", text.getvalue())

    def test_unknown_sequence(self):
        board = Board()
        with self.assertRaises(probe.ProbeError):
            run(board, ["motion"])
        self.assertEqual(board.seen, [])

    def test_no_port_without_arguments(self):
        import contextlib
        import io
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            probe.main(["--seq", "gate"])


class CleanUp(unittest.TestCase):
    def test_timeout_stops_closes_exits(self):
        board = Board()
        board.hang = {"WIDTH"}
        result = run(board, ["stream"])
        self.assertFalse(result["pass"])
        self.assertIn("still running", result["error"])
        self.assertEqual(board.stops, 1)
        tail = [c for c in board.seen if c != "COM:PRB?"][-3:]
        self.assertEqual(tail, ["COM:PRB STREAM STOP", "COM:PRB STREAM CLOSE", "COM:PRB EXIT"])
        self.assertFalse(board.hold or board.open)
        self.assertEqual(result["release"], [])
        self.assertEqual(sum(1 for c in tests_of(board) if " WIDTH " in c), 1, "no test after the one that did not end")

    def test_silent_board(self):
        board = Board()
        board.silent = True
        result = run(board, ["gate"])
        self.assertFalse(result["pass"])
        self.assertIn("no answer", result["error"])
        self.assertEqual(board.seen, ["COM:BUILD?"])

    def test_board_goes_silent_in_a_test(self):
        board = Board()
        original = board.command

        def command(c):
            if " LEAD " in c:
                board.silent = True
            original(c)

        board.command = command
        result = run(board, ["stream"])
        self.assertFalse(result["pass"])
        self.assertTrue(result["release"])
        self.assertIn("COM:PRB EXIT", board.seen, "the exit is still tried")

    def test_exit_rejected_is_reported(self):
        board = Board()
        original = board.command

        def command(c):
            if c == "COM:PRB EXIT":
                board.seen.append(c)
                return board.say("COM:REJECT kind=15 token=0 arm_id=0")
            original(c)

        board.command = command
        result = run(board, ["gate"])
        self.assertFalse(result["pass"])
        self.assertIn("hold stands", result["release"][0])

    def test_wrong_result_line(self):
        board = Board()
        original = board.finish

        def finish():
            if board.pending and board.pending.startswith("PRB:LEAD"):
                board.pending = None      # the test left no result: the one before it stands
                return
            original()

        board.finish = finish
        result = run(board, ["stream"])
        self.assertFalse(result["pass"])
        self.assertIn("another test", result["error"])
        self.assertFalse(board.hold or board.open)


class Down(unittest.TestCase):
    def test_panic(self):
        for name in ("panic", "hang", "reset"):
            board = Board()
            opened = []

            def connect():
                opened.append(1)
                return board

            result = run(board, [name], reboot_ok=True, connect=connect)
            self.assertTrue(result["pass"], result["error"])
            self.assertEqual(opened, [1])
            self.assertEqual(board.closed, 1)
            commands = [c for c in board.seen if c != "COM:PRB?"]
            self.assertEqual(commands[2:], ["COM:PRB ENTER", "COM:PRB STREAM OPEN 0 2000", "COM:PRB RESULT?",
                                            probe.DOWN[name], "COM:PRB LAST?"])
            self.assertNotIn("COM:PRB EXIT", board.seen, "the restart ended the hold")
            last = result["steps"][-1]
            self.assertEqual((last["test"], last["result"]["kind"], last["after"]["hold"]), ("LAST", name, "0"))

    def down_with(self, name, last):
        board = Board()
        board.last = last
        result = run(board, [name], reboot_ok=True, connect=lambda: board)
        return result, result["steps"][-1]

    def test_reset_without_a_measurement_does_not_pass(self):
        # The record is of this restart (fresh=1), but the counters were not readable at the boot.
        result, last = self.down_with("reset", "ok=0 judged=0 fresh=1 reason=3 hooked=0 clk=0 rel=1 en_now=0")
        self.assertFalse(result["pass"])
        self.assertEqual((last["test"], last["ok"], last["judged"]), ("LAST", False, False))
        self.assertIn("recorded, not judged", last["note"])
        # What build 5 answered for a reset (no verdict at all): not a pass either.
        result, last = self.down_with("reset", "ok=0 fresh=1 reason=3 hooked=0 boot_lcd_start=1")
        self.assertFalse(result["pass"])
        self.assertIn("recorded, not judged", last["note"])
        # ok=1 without judged=1 is not taken either.
        result, last = self.down_with("reset", "ok=1 judged=0 fresh=1 reason=3 hooked=0 rel=1 en_now=0")
        self.assertFalse(result["pass"])

    def test_reset_judged_by_the_boot_readings(self):
        result, last = self.down_with("reset", "ok=1 judged=1 fresh=1 reason=3 hooked=0 xb0=-4 xb1=0 xbf=-4 mov=0 clk=3 rel=1 en_now=0")
        self.assertTrue(result["pass"], result["error"])
        self.assertTrue(last["judged"] and last["pads_released"])
        result, last = self.down_with("reset", "ok=0 judged=1 fresh=1 reason=3 hooked=0 xb0=2 xb1=0 xbf=2 mov=0 clk=3 rel=1 en_now=0")
        self.assertFalse(result["pass"], "pulses past the linked ones")
        self.assertNotIn("note", last)

    def test_pads_left_driven_fail(self):
        for name in ("panic", "hang", "reset"):
            result, last = self.down_with(name, "ok=1 judged=1 fresh=1 reason=4 hooked=1 mov=0 clk=3 rel=1 en_now=5")
            self.assertFalse(result["pass"], name)
            self.assertFalse(last["pads_released"])
            self.assertIn("not released", last["note"])
            result, last = self.down_with(name, "ok=1 judged=1 fresh=1 reason=4 hooked=1 mov=0 clk=3 rel=0 en_now=0")
            self.assertFalse(result["pass"], name)

    def test_stale_record_fails(self):
        board = Board()
        original = board.command

        def command(c):
            if c == "COM:PRB LAST?":
                board.seen.append(c)
                return board.say("PRB:LAST kind=panic ok=1 fresh=0 reason=1 hooked=1")
            original(c)

        board.command = command
        result = run(board, ["panic"], reboot_ok=True, connect=lambda: board)
        self.assertFalse(result["pass"], "a record of an earlier restart is not this one")


class Source(unittest.TestCase):
    """Hardware-only code no PC test can run: the order of a few statements, read from the source."""

    def text(self, name):
        return (TOOL.parent.parent / "main" / name).read_text(encoding="utf-8")

    def test_rmt_log_level_is_put_back(self):
        s = self.text("R14Burst.cpp")
        get = s.index('esp_log_level_get("rmt")')
        low = s.index('esp_log_level_set("rmt",ESP_LOG_ERROR)')
        made = s.index("rmt_new_tx_channel(&cfg,&channel)")
        back = s.index('esp_log_level_set("rmt",rmt_level)')
        self.assertTrue(get < low < made < back, "level read, lowered, channel made, level put back")
        self.assertEqual(s.count('esp_log_level_set("rmt"'), 2)
        self.assertLess(back, s.index("if(made!=ESP_OK)"), "put back on the failure path too")

    def test_boot_after_a_down_test_reads_then_releases(self):
        s = self.text("R14Probe.cpp")
        boot = s[s.index("struct Boot {"):s.index("Boot boot;")]
        order = [boot.index(w) for w in ("last.boot_clk=", "last.b1[i]=", "last.boot_enable=", "esp_rom_delay_us(12000)", "last.b2[i]=",
                                         "boot_release();", "last.released=1;")]
        self.assertEqual(order, sorted(order))
        release = s[s.index("void boot_release() {"):s.index("struct Boot {")]
        pads = [release.index(w) for w in ("gpio_ll_output_disable", "func_out_sel_cfg[g].val=SIG_GPIO_OUT_IDX", "lcd_ll_stop",
                                           "lcd_cam_clk_en=0")]
        self.assertEqual(pads, sorted(pads), "pads off the bus before LCD_CAM is stopped")
        self.assertNotIn("gpio_config", boot + release)
        self.assertNotIn("gpio_reset_pin", boot + release)

    def test_hold_and_start_exclude_each_other(self):
        probe_cpp, commission = self.text("R14Probe.cpp"), self.text("R14Commission.cpp")
        self.assertIn("claim_start(busy,held)", probe_cpp)
        self.assertNotIn("busy.compare_exchange_strong", probe_cpp, "the claim is the model's (tested), not a second copy")
        self.assertIn("accepted=r14_probe_release(probe_hold);", commission)
        self.assertNotIn("r14_probe_idle", probe_cpp + commission)
        self.assertEqual(commission.count("probe_hold.store(false)"), 0, "only claim_release gives the hold back")

    def test_result_lines_name_the_underflow_bits(self):
        s = self.text("R14Probe.cpp")
        self.assertGreaterEqual(s.count("dma=0x%lx udf=0x%lx"), 6)
        self.assertNotIn(" udf=%lu", s)


class StageS1(unittest.TestCase):
    """The sequences of stage S1 of the stream engine (rev 11 build 14)."""

    def test_s1_is_the_short_six(self):
        board = Board(build=14)
        result = run(board, ["s1"])
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual(result["sequences"], ["walk", "lead", "skew", "render", "under", "stops"])
        want = [c for name in probe.S1_SHORT for c, _ in probe.sequence_s1(name, True)]
        self.assertEqual([s["command"] for s in result["steps"]], want)
        self.assertEqual((board.seen.count("COM:PRB ENTER"), board.seen.count("COM:PRB EXIT"), board.seen[-1]), (1, 1, "COM:PRB EXIT"))
        self.assertFalse(board.hold or board.open)
        opens = [c for c in want if " OPEN " in c]
        self.assertEqual(len(opens), want.count("COM:PRB STREAM CLOSE"), "every sequence closes what it opened")
        self.assertEqual(result["s1"], {"swap_bytes": False, "live_s": 28800, "tick_us": 150, "items": {
            "S1.1": "not run", "S1.2": "quick", "S1.3": "not run", "S1.4": "quick", "S1.5": "quick", "S1.6": "not run",
            "S1.7": "quick", "S1.8": "quick", "S1.8-as-written": "quick", "S1.9": "quick"}}, "a quick run passes no item of the design")
        self.assertEqual({s["sequence"] for s in result["steps"]}, set(probe.S1_SHORT))
        names = {s["test"] for s in result["steps"]}
        self.assertEqual(names, {"OPEN", "CLOSE", "WALK", "LEAD", "SKEW", "RENDER", "UNDER", "STOPS"})
        json.dumps(result)

    def test_long_ones_by_name(self):
        board = Board(build=14)
        result = run(board, ["addr", "live"])
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual([s["command"] for s in result["steps"]],
                         ["COM:PRB STREAM OPEN 1 2000", "COM:PRB STREAM ADDR 2000000 2000", "COM:PRB STREAM CLOSE",
                          "COM:PRB STREAM OPEN 1 2000", "COM:PRB STREAM LIVE 5 1", "COM:PRB STREAM CLOSE"])

    def test_acceptance_run_sizes(self):
        def full(name, **kw):
            return [c for c, _ in probe.sequence_s1(name, False, **kw)]
        self.assertEqual(full("walk"), ["COM:PRB STREAM OPEN 0 2000", "COM:PRB STREAM WALK 3", "COM:PRB STREAM CLOSE"])
        self.assertEqual(full("addr")[:2], ["COM:PRB STREAM OPEN 1 2000", "COM:PRB STREAM ADDR 1000000000 2000"])
        self.assertEqual(full("stops")[:3], ["COM:PRB STREAM OPEN 1 2000", "COM:PRB STREAM STOPS 10000 1 1", "COM:PRB STREAM STOPS 10000 0 2"])
        self.assertEqual([c for c in full("lead") if " OPEN " in c],
                         [f"COM:PRB STREAM OPEN {o} 2000 {w}" for w in (500, 2000) for o in (0, 1)])
        self.assertEqual(sum(c == "COM:PRB STREAM LEAD 200" for c in full("lead")), 4)
        self.assertEqual(full("live")[:2], ["COM:PRB STREAM OPEN 1 2000", "COM:PRB STREAM LIVE 28800 1"])
        self.assertEqual(full("live", live_s=60)[1], "COM:PRB STREAM LIVE 60 1")
        self.assertEqual(full("under")[1:3], ["COM:PRB STREAM UNDER 200 1 1", "COM:PRB STREAM UNDER 10000 0 2"], "the control first")
        self.assertEqual(full("render")[1:3], ["COM:PRB STREAM RENDER 60000 0", "COM:PRB STREAM RENDER 60000 150"])
        self.assertEqual(full("render", tick_us=200)[2], "COM:PRB STREAM RENDER 60000 200")
        # Build 19: the hard case (six different counts) follows, and it is the verdict of S1.8.
        self.assertEqual(full("render")[3:5], ["COM:PRB STREAM RENDER 60000 0 8", "COM:PRB STREAM RENDER 60000 150 8"])
        self.assertEqual([probe.render_case(c) for c in full("render")], [None, "written", "written", "hard", "hard", None])
        self.assertEqual(probe.render_case("COM:PRB STREAM RENDER 60000 0 24"), "other")
        steps = [{"sequence": "render", "command": c, "ok": True} for c in full("render")]
        steps[4]["ok"] = False
        items = probe.s1_items(["render"], steps, False, 3, probe.LIVE_S, None)
        self.assertEqual((items["S1.8"], items["S1.8-as-written"]), ("fail", "pass"), "the hard case fails S1.8 whatever the case as written shows")
        steps[4]["ok"], steps[1]["ok"] = True, False
        items = probe.s1_items(["render"], steps, False, 3, probe.LIVE_S, None)
        self.assertEqual((items["S1.8"], items["S1.8-as-written"]), ("pass", "fail"))
        self.assertEqual([c for c, _ in probe.sequence_s19("load1", False)],
                         ["COM:PRB STREAM OPEN 8 2000", "COM:PRB STREAM RENDER 60000 0 0 150", "COM:PRB STREAM RENDER 60000 0 8 150", "COM:PRB STREAM CLOSE"])
        self.assertEqual([c for c, _ in probe.sequence_s19("sixstops0", False)],
                         ["COM:PRB STREAM OPEN 1 2000", "COM:PRB STREAM STOPS 5000 17 11", "COM:PRB STREAM STOPS 5000 16 12",
                          "COM:PRB STREAM STOPS 5000 21 13", "COM:PRB STREAM STOPS 5000 25 14", "COM:PRB STREAM CLOSE"])
        self.assertEqual(probe.sequence_s19("sixstops1", False)[0][0], "COM:PRB STREAM OPEN 9 2000")
        self.assertIn("build 19", run(Board(build=18), ["load1"])["error"])
        self.assertEqual(full("skew")[1:-1], [f"COM:PRB STREAM SKEW {a} {b} 1000" for a, b in
                                              ((1, 1), (1, 7), (7, 1), (0, 5), (5, 0), (1, 9), (9, 1), (0, 11), (11, 0))])
        # The engine has its STEP lines in one byte of the word and DIR lines in both: the skew
        # is measured inside a byte and across the two, both ways round.
        pairs = [tuple(int(v) for v in c.split()[3:5]) for c in full("skew")[1:-1]]
        across = [(a, b) for a, b in pairs if (a < 8) != (b < 8)]
        self.assertGreaterEqual(len(across), 4)
        self.assertEqual(set(across), {(b, a) for a, b in across}, "every pair across the byte boundary both ways round")
        self.assertTrue(all(0 <= a <= 11 and 0 <= b <= 11 for a, b in pairs), "the twelve lines of the engine")
        # The address tests need the end-of-frame flag on every block.
        for name in ("addr", "live", "stops"):
            self.assertTrue(all(int(c.split()[3]) & 1 for c in full(name) if " OPEN " in c), name)
        # Every timeout is longer than the test can take at its design rate.
        times = {c: s for name in probe.S1 for c, s in probe.sequence_s1(name, False)}
        self.assertGreater(times["COM:PRB STREAM ADDR 1000000000 2000"], 1_000_000_000 / 500000 * 1.2)
        self.assertGreater(times["COM:PRB STREAM LIVE 28800 1"], 28800)

    def test_swapped_bytes_in_every_open(self):
        for name in probe.S1:
            opens = [c for c, _ in probe.sequence_s1(name, True, True) if " OPEN " in c]
            self.assertTrue(opens and all(int(c.split()[3]) & 4 for c in opens), name)
            plain = [c for c, _ in probe.sequence_s1(name, True, False) if " OPEN " in c]
            self.assertEqual([int(c.split()[3]) & 3 for c in opens], [int(c.split()[3]) for c in plain], name)
        board = Board(build=14)
        result = run(board, ["walk"], swap=True)
        self.assertTrue(result["pass"], result["error"])
        self.assertIn("COM:PRB STREAM OPEN 4 2000", board.seen)
        self.assertTrue(result["s1"]["swap_bytes"])

    def test_build_13_is_asked_for_nothing(self):
        for build in (6, 13):
            board = Board(build=build)
            result = run(board, ["stream", "walk"])
            self.assertFalse(result["pass"])
            self.assertIn("need rev 11 build 14", result["error"])
            self.assertEqual(board.seen, ["COM:BUILD?", "COM:STATUS"], "no probe command before the build is known to be new enough")
            self.assertEqual(result["steps"], [])

    def test_failed_test_does_not_pass(self):
        board = Board(build=14)
        board.fail = {"UNDER"}
        result = run(board, ["s1"])
        self.assertFalse(result["pass"])
        self.assertIsNone(result["error"])
        self.assertEqual([s["ok"] for s in result["steps"] if " UNDER " in s["command"]], [False, False])
        self.assertEqual(result["steps"][-1]["command"], "COM:PRB STREAM CLOSE", "the run goes on after a failed test")
        self.assertFalse(board.hold or board.open)

    def test_walk_not_ok_ends_the_run(self):
        board = Board(build=14)
        board.lines["WALK"] = ["ok=0 reps=1 lost=0 part=0 unstable=0 order=1 dma=0x8 udf=0x0 aborted=0"]
        result = run(board, ["s1"])
        self.assertFalse(result["pass"])
        self.assertIn("WALK not ok (order=1)", result["error"])
        self.assertIn("--swap-bytes", result["error"])
        self.assertEqual([s["command"] for s in result["steps"]], ["COM:PRB STREAM OPEN 0 2000", "COM:PRB STREAM WALK 1"],
                         "no S1 test after a walk that is not ok")
        self.assertFalse(any(" LEAD " in c or " SKEW " in c or " STOPS " in c for c in board.seen))
        self.assertEqual(board.seen[-1], "COM:PRB EXIT")
        self.assertFalse(board.hold or board.open, "closed and the hold given back")
        self.assertEqual(result["s1"]["items"]["S1.2"], "fail")
        self.assertEqual(result["s1"]["items"]["S1.4"], "not run")
        # order=2 (lines mixed): no hint at the swap.
        board = Board(build=14)
        board.lines["WALK"] = ["ok=0 reps=1 lost=3 part=0 unstable=0 order=2 dma=0x8 udf=0x0 aborted=0"]
        result = run(board, ["walk", "skew"])
        self.assertIn("WALK not ok (order=2)", result["error"])
        self.assertNotIn("--swap-bytes", result["error"])
        self.assertFalse(any(" SKEW " in c for c in board.seen))

    def test_ok_0_in_the_middle_is_seen_in_the_content(self):
        # One test of several answers ok=0 with the fields of the real line: the step, the
        # run and the item fail; the others stay ok and the run goes on to its end.
        board = Board(build=14)
        board.lines["SKEW"] = ["ok=1 a=1 b=1 n=20 min=-1 max=1 dma=0x8 udf=0x0 aborted=0",
                               "ok=0 a=1 b=7 n=20 min=-9 max=2 dma=0x8 udf=0x0 aborted=0",
                               "ok=1 a=7 b=1 n=20 min=-1 max=1 dma=0x8 udf=0x0 aborted=0"]
        result = run(board, ["s1"])
        self.assertFalse(result["pass"])
        self.assertIsNone(result["error"])
        skew = [s for s in result["steps"] if s.get("test") == "SKEW"]
        self.assertEqual([s["ok"] for s in skew], [True, False] + [True] * 7)
        self.assertEqual(skew[1]["result"]["min"], "-9")
        self.assertEqual(sum(not s["ok"] for s in result["steps"]), 1)
        self.assertEqual(result["steps"][-1]["command"], "COM:PRB STREAM CLOSE")
        items = result["s1"]["items"]
        self.assertEqual((items["S1.9"], items["S1.2"], items["S1.4"]), ("fail", "quick", "quick"))

    def test_fifo_underflow_fails_a_test_that_says_ok(self):
        for verb, name in (("UNDER", "under"), ("STOPS", "stops"), ("RENDER", "render"), ("ADDR", "addr"), ("LIVE", "live"),
                           ("SKEW", "skew"), ("WALK", "walk")):
            board = Board(build=14)
            board.lines[verb] = ["ok=1 n=5 none=0 cleared=1,7 dma=0x28 udf=0x20 aborted=0"]
            result = run(board, [name])
            self.assertFalse(result["pass"], verb)
            bad = [s for s in result["steps"] if s.get("test") == verb]
            self.assertTrue(bad and not any(s["ok"] for s in bad), verb)
            self.assertIn("FIFO underflow (udf=0x20)", bad[0]["note"])
        # The stage-1 tests too: their firmware verdict never looked at the bits.
        board = Board()
        board.lines["RUN"] = ["ok=1 pulses=5 dma=0x88 udf=0x80"]
        result = run(board, ["stream"])
        self.assertFalse(result["pass"])
        self.assertTrue(all(not s["ok"] and "FIFO underflow" in s["note"] for s in result["steps"] if s.get("test") == "RUN"))
        # udf=0x0 and a line without the field stay ok; a field that is no number does not pass.
        self.assertIsNone(probe.refuse("RUN", {"ok": "1", "udf": "0x0"}))
        self.assertIsNone(probe.refuse("OPEN", {"ok": "1"}))
        self.assertIn("number", probe.refuse("RUN", {"ok": "1", "udf": "zz"}))

    def test_stops_that_stopped_nothing_do_not_pass(self):
        good = "ok=1 n=50 mode=1 seed=1 bad=0 over=0 late=0 none=0 stuck=0 after_max=412 limit=700 doubt_max=250 cleared=3,6 crit_us=40 udf=0x0"
        for line, why in ((good.replace("none=0", "none=50"), "no chain live"), (good.replace("cleared=3,6", "cleared=0,6"), "cleared no block"),
                          (good.replace("cleared=3,6", "cleared=0,0"), "cleared no block")):
            board = Board(build=14)
            board.lines["STOPS"] = [line, good]
            result = run(board, ["stops"])
            self.assertFalse(result["pass"], line)
            stops = [s for s in result["steps"] if s.get("test") == "STOPS"]
            self.assertEqual([s["ok"] for s in stops], [False, True])
            self.assertIn(why, stops[0]["note"])
            self.assertEqual(result["s1"]["items"]["S1.4"], "fail")
        board = Board(build=14)
        board.lines["STOPS"] = [good]
        self.assertTrue(run(board, ["stops"])["pass"])

    def test_items_of_the_design(self):
        def full(sequences, **kw):
            clock = Clock()
            board = Board(build=14)
            return probe.execute(probe.Link(board, clock.now, clock.sleep), sequences, quick=False, poll=0.01, **kw)
        result = full(["stream", "s1", "addr", "live"])
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual(result["s1"]["items"], dict({f"S1.{i}": "pass" for i in range(1, 10)}, **{"S1.8-as-written": "pass"}))
        # S1.1 is the stream sequence at full length under load 3, nothing less.
        self.assertEqual(full(["s1"])["s1"]["items"]["S1.1"], "not run")
        self.assertEqual(full(["stream", "walk"], load=1)["s1"]["items"]["S1.1"], "quick")
        self.assertEqual(run(Board(build=14), ["stream", "walk"])["s1"]["items"]["S1.1"], "quick")
        # A live run under 8 h is no pass of S1.6.
        self.assertEqual(full(["live"], live_s=3600)["s1"]["items"]["S1.6"], "quick")
        self.assertEqual(full(["live"])["s1"]["items"]["S1.6"], "pass")
        # A sequence cut short by an error is a fail, not a pass of what ran.
        clock = Clock()
        board = Board(build=14)
        board.hang = {"UNDER"}
        cut = probe.execute(probe.Link(board, clock.now, clock.sleep), ["s1"], quick=False, poll=1.0)
        self.assertIn("test still running", cut["error"])
        self.assertEqual(cut["steps"][-1]["status"]["busy"], "1", "the last status of the test that did not end is kept")
        self.assertEqual((cut["s1"]["items"]["S1.7"], cut["s1"]["items"]["S1.4"], cut["s1"]["items"]["S1.2"]), ("fail", "not run", "pass"))

    def test_every_new_test_is_stopped_when_it_does_not_end(self):
        for verb, name in (("WALK", "walk"), ("LEAD", "lead"), ("SKEW", "skew"), ("RENDER", "render"), ("UNDER", "under"),
                           ("STOPS", "stops"), ("ADDR", "addr")):
            board = Board(build=14)
            board.hang = {verb}
            result = run(board, [name])
            self.assertFalse(result["pass"], verb)
            self.assertIn("test still running", result["error"], verb)
            self.assertEqual(board.stops, 1, verb)
            self.assertEqual(board.seen[-1], "COM:PRB EXIT", verb)
            self.assertFalse(board.hold or board.open, verb)
            self.assertEqual(result["release"], [], verb)

    def test_interrupt_in_a_new_test_stops_closes_exits(self):
        board = Board(build=14)
        board.polls_of["STOPS"] = 50
        clock = Clock()
        calls = [0]

        def sleep(seconds):
            calls[0] += 1
            if calls[0] == 30 and board.busy:
                raise KeyboardInterrupt
            clock.sleep(seconds)
        board.polls_of["OPEN"] = 1
        result = probe.execute(probe.Link(board, clock.now, sleep), ["stops"], quick=True, poll=0.01)
        self.assertEqual(result["error"], "interrupted")
        self.assertFalse(result["pass"])
        self.assertEqual(board.stops, 1)
        self.assertEqual(board.seen[-1], "COM:PRB EXIT")
        self.assertFalse(board.hold or board.open)

    def test_long_wait_log_is_thinned_and_the_result_is_handed_out(self):
        board = Board(build=14)
        board.polls_of["LIVE"] = 1500
        clock = Clock()
        saved = []
        result = probe.execute(probe.Link(board, clock.now, clock.sleep), ["live"], quick=False, poll=1.0, live_s=2000,
                               checkpoint=lambda doc: saved.append(json.loads(json.dumps(doc))))
        self.assertTrue(result["pass"], result["error"])
        sent = board.seen.count("COM:PRB?")
        logged = sum(1 for entry in result["log"] if entry[1] == "tx" and entry[2] == "COM:PRB?")
        answers = sum(1 for entry in result["log"] if entry[1] == "rx" and entry[2].startswith("PRB:hold="))
        self.assertGreater(sent, 1500)
        self.assertLess(logged, 60 + 1500 // 10 + 30)
        self.assertGreater(logged, 60 + 1500 // 10 - 30)
        self.assertEqual(answers, logged, "a poll and its answer are logged together or not at all")
        self.assertEqual(result["log_thinned"], 2 * (sent - logged))
        # Everything that is not a status poll is in the log, and the last poll of the test (busy=0) is.
        self.assertEqual([e[2] for e in result["log"] if e[1] == "tx" and e[2] != "COM:PRB?"],
                         [c for c in board.seen if c != "COM:PRB?"])
        live_at = min(i for i, e in enumerate(result["log"]) if e[2].startswith("PRB:LIVE"))
        self.assertEqual([e[2] for e in result["log"][live_at - 1:live_at + 2]],
                         ["COM:PRB?", "PRB:LIVE ok=1 n=5 cnt0=100 lnk0=100", "PRB:hold=1 open=1 busy=0 test=none"])
        # Handed out after every test and every 300 s of the wait, with the state of the test running.
        self.assertGreaterEqual(len(saved), 3 + 1500 // 300 - 1)
        self.assertTrue(all(doc["partial"] and "steps" in doc and "log" in doc and "s1" in doc for doc in saved))
        during = [doc for doc in saved if doc["steps"] and "status" in doc["steps"][-1]]
        self.assertGreaterEqual(len(during), 4)
        self.assertEqual(during[0]["steps"][-1]["command"], "COM:PRB STREAM LIVE 2000 1")
        self.assertEqual(during[0]["steps"][-1]["status"]["busy"], "1")
        self.assertFalse(during[0]["pass"])
        self.assertEqual(during[0]["s1"]["items"]["S1.6"], "running")
        self.assertNotIn("partial", result)
        self.assertFalse(any("status" in step for step in result["steps"]))
        # A stage-1 sequence is logged in full, as before.
        board = Board()
        board.polls = 200
        clock = Clock()
        old = probe.execute(probe.Link(board, clock.now, clock.sleep), ["eof"], quick=True, poll=1.0)
        self.assertEqual(old["log_thinned"], 0)
        self.assertEqual(sum(1 for e in old["log"] if e[1] == "tx" and e[2] == "COM:PRB?"), board.seen.count("COM:PRB?"))

    def test_main_leaves_the_result_so_far_beside_the_result(self):
        import contextlib
        import io
        board = Board(build=14)
        clock = Clock()
        saved = probe.open_port, probe.Link, probe.os.remove
        removed = []
        try:
            probe.open_port = lambda name: board
            probe.Link = lambda port: saved[1](port, clock.now, clock.sleep)
            with tempfile.TemporaryDirectory() as folder:
                out = os.path.join(folder, "probe.json")
                def remove(path):
                    with open(path, encoding="utf-8") as f:
                        removed.append((path, os.path.exists(path), json.load(f)))
                probe.os.remove = remove
                with contextlib.redirect_stdout(io.StringIO()) as text:
                    code = probe.main(["--port", "FAKE", "--out", out, "--seq", "walk", "--seq", "skew", "--quick"])
                probe.os.remove = saved[2]
                self.assertEqual(code, 0)
                self.assertEqual([(path, there) for path, there, _ in removed], [(out + ".partial", True)])
                partial = removed[0][2]
                self.assertTrue(partial["partial"])
                self.assertEqual((partial["port"], len(partial["steps"])), ("FAKE", 3 + 11))
                self.assertFalse(os.path.exists(out + ".partial.tmp"))
                os.remove(out + ".partial")
                with open(out, encoding="utf-8") as f:
                    doc = json.load(f)
                self.assertNotIn("partial", doc)
                self.assertIn("S1.9: quick", text.getvalue())
                # Without the patch the file is gone when the run ends.
                with contextlib.redirect_stdout(io.StringIO()):
                    probe.main(["--port", "FAKE", "--out", out, "--seq", "walk", "--quick"])
                self.assertEqual(sorted(os.listdir(folder)), ["probe.json"])
        finally:
            probe.open_port, probe.Link, probe.os.remove = saved

    def test_test_that_does_not_end_is_stopped_and_closed(self):
        board = Board(build=14)
        board.hang = {"LIVE"}
        result = run(board, ["live"])
        self.assertFalse(result["pass"])
        self.assertIn("test still running", result["error"])
        self.assertEqual(board.stops, 1)
        self.assertEqual(board.seen[-2:], ["COM:PRB?", "COM:PRB EXIT"])
        self.assertFalse(board.hold or board.open)

    def test_not_with_the_drive_sequences(self):
        board = Board(build=14)
        clock = Clock()
        with self.assertRaises(probe.ProbeError):
            probe.execute(probe.Link(board, clock.now, clock.sleep), ["walk", "burst"])
        self.assertEqual(board.seen, [])

    def test_main_lists_and_runs(self):
        import contextlib
        import io
        with contextlib.redirect_stdout(io.StringIO()) as text:
            code = probe.main(["--list", "--seq", "s1", "--seq", "addr", "--seq", "live", "--live-s", "120", "--tick-us", "100", "--swap-bytes"])
        listed = text.getvalue()
        self.assertEqual(code, 0)
        for line in ("COM:PRB STREAM WALK 3", "COM:PRB STREAM OPEN 5 2000 500", "COM:PRB STREAM SKEW 1 7 1000", "COM:PRB STREAM RENDER 60000 100",
                     "COM:PRB STREAM UNDER 10000 0 2", "COM:PRB STREAM STOPS 10000 1 1", "COM:PRB STREAM ADDR 1000000000 2000",
                     "COM:PRB STREAM LIVE 120 1"):
            self.assertIn(line, listed)
        board = Board(build=14)
        clock = Clock()
        saved = probe.open_port, probe.Link
        try:
            probe.open_port = lambda name: board
            probe.Link = lambda port: saved[1](port, clock.now, clock.sleep)
            with tempfile.TemporaryDirectory() as folder:
                out = os.path.join(folder, "probe.json")
                with contextlib.redirect_stdout(io.StringIO()):
                    code = probe.main(["--port", "FAKE", "--out", out, "--seq", "render", "--quick", "--tick-us", "120"])
                with open(out, encoding="utf-8") as f:
                    doc = json.load(f)
        finally:
            probe.open_port, probe.Link = saved
        self.assertEqual((code, doc["pass"], doc["sequences"], doc["board"]["build"]), (0, True, ["render"], 14))
        self.assertIn("COM:PRB STREAM RENDER 2000 120", board.seen)
        self.assertEqual(doc["s1"]["tick_us"], 120)

    def test_main_bounds(self):
        import contextlib
        import io
        for more in (["--live-s", "0"], ["--live-s", "86401"], ["--tick-us", "301"], ["--tick-us", "-1"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                probe.main(["--list", "--seq", "s1", *more])


class StageS1Source(unittest.TestCase):
    """What S1 must not do, read from the source: no LCD line on a pad that has a net."""

    def text(self, name):
        return (TOOL.parent.parent / "main" / name).read_text(encoding="utf-8")

    def test_lcd_lines_reach_the_three_free_pads_only(self):
        transport, probe_cpp = self.text("R14LcdStream.cpp"), self.text("R14Probe.cpp")
        self.assertIn("constexpr int kFreePads[3]={3,45,46};", transport)
        self.assertEqual(transport.count("esp_rom_gpio_connect_out_signal"), 1, "one place connects an LCD line")
        route = transport[transport.index("bool route(int gpio,int line) {"):]
        self.assertLess(route.index("if(!free_pad || line<0 || line>=kLines)return false;"), route.index("esp_rom_gpio_connect_out_signal"))
        self.assertNotIn("LCD_DATA_OUT", probe_cpp, "the probe connects LCD lines through route() only")
        self.assertNotIn("esp_rom_gpio_connect_out_signal", probe_cpp)
        calls = probe_cpp.count("r14lcd::route(")
        self.assertGreater(calls, 0)
        self.assertEqual(probe_cpp.count("r14lcd::route(kPadGpio["), calls, "every route is to a probe pad")

    def test_byte_order_is_written_at_open(self):
        transport = self.text("R14LcdStream.cpp")
        opened = transport[transport.index("int open(int words,uint32_t options) {"):transport.index("void start(uint16_t idle_word) {")]
        self.assertIn("lcd_ll_enable_swizzle(dev(),false);", opened)
        self.assertIn("lcd_ll_swap_dma_data_byte_order(dev(),(options&kSwapBytes)!=0);", opened)

    def test_two_idle_buffers(self):
        header = (TOOL.parent.parent / "main" / "R14LcdStream.h").read_text(encoding="utf-8")
        self.assertIn("constexpr int kIdleX=kRing,kIdleY=kRing+1,kDescs=kRing+2;", header)
        self.assertIn("x.buffer=hw.blk[d];", header, "every descriptor on its own buffer, the two idles too")

    def test_new_tests_are_stream_tests(self):
        s = self.text("R14Probe.cpp")
        for name in ("walk", "addr", "stops", "live", "under", "render", "skew"):
            self.assertEqual(s.count(f"void test_{name}(const Command& c) {{"), 1, name)
            self.assertIn(f"PRB:{name.upper()} ok=%d", s)
            body = s[s.index(f"void test_{name}(const Command& c) {{"):]
            body = body[:body.index("\n}\n")]
            self.assertIn("stop.load()", body, name + ": abortable")
            self.assertIn("aborted=%d", body, name)
            self.assertIn("dma=0x%lx udf=0x%lx", body, name)
        self.assertGreaterEqual(s.count("dma=0x%lx udf=0x%lx"), 13)

    def body(self, name):
        s = self.text("R14Probe.cpp")
        body = s[s.index(f"void test_{name}(const Command& c) {{"):]
        return body[:body.index("\n}\n")]

    def test_fifo_underflow_is_in_every_new_verdict(self):
        for name in ("walk", "addr", "live", "under", "render", "skew"):
            verdict = [line for line in self.body(name).splitlines() if "const bool ok=" in line or "const bool common=" in line or " && !stop.load();" in line]
            self.assertTrue(any("!udf_bits(" in line for line in verdict), name)
        self.assertIn("v.udf=udf_bits(flags)!=0;", self.body("stops"))
        model = (TOOL.parent.parent / "include" / "R14ProbeModel.h").read_text(encoding="utf-8")
        self.assertIn("if(!v.exact || !v.linked || v.udf)return false;", model)

    def test_stops_is_judged_by_the_model_and_bounds_its_wait(self):
        body, model = self.body("stops"), (TOOL.parent.parent / "include" / "R14ProbeModel.h").read_text(encoding="utf-8")
        self.assertIn("const bool ok=(control?(n==c.a[0] && after_link>0):stops_ok(v)) && turns_ok && !dscr && !step && !stop.load();", body)
        self.assertIn("const bool turns_ok=!six || rises==turns,dscr=dscr_bits(flags)!=0;", body, "build 19: six lanes that turn, and the descriptor error")
        self.assertIn("inline long long booked(){return s.six?(long long)s.made:(long long)s.e.linked[kLane];}", self.text("R14Probe.cpp"))
        self.assertIn("const bool control=(s.options&kOptNoRecheck)!=0;", body)
        self.assertIn("v.after_link=after_link;", body)
        for field in ("v.none=none;", "v.cleared_min=uint32_t(cl_min);", "v.late=late;", "v.linked=lnk>0;", "v.addr_ok=sum.ok;"):
            self.assertIn(field, body)
        self.assertIn("if(us>limit)++late;", body, "late is counted in both modes")
        self.assertNotIn("if(narrow && us>limit)", body)
        self.assertIn("if(v.bad || v.over || v.late || v.none || v.stuck || v.live_bad || !v.cleared_min)return false;", model)
        # The interrupts stay off for the stop and a bounded wait, never for 10 ms.
        self.assertIn("u-t<wait_us", body)
        self.assertNotIn("u-t<10000", body)
        self.assertIn("const int64_t wait_us=int64_t(limit)+kSettleUs+r14stream::kBlockUs;", body)
        for field in (" design=%lu,%lu", " wide=%lu", " hold_us=%lu", " wait_us=%lu", " none=%lu", " cleared=%d,%d"):
            self.assertIn(field, body)

    def test_the_first_fill_of_a_stop_runs_from_ram_and_is_timed(self):
        """Build 15. Build 14 lost pulses at the address-narrowed stop: the stop ran from flash and its first
        fill came after the DMA had read the first words of the block."""
        s, body = self.text("R14Probe.cpp"), self.body("stops")
        model = (TOOL.parent.parent / "include" / "R14ProbeModel.h").read_text(encoding="utf-8")
        stream = (TOOL.parent.parent / "include" / "R14StreamModel.h").read_text(encoding="utf-8")
        self.assertIn("IRAM_ATTR __attribute__((noinline,flatten)) void stop_first(First& f) {", s)
        first = s[s.index("void stop_first(First& f) {"):]
        first = first[:first.index("\n}\n")]
        self.assertLess(first.index("f.t=now_us();"), first.index("f.d=s.e.nearest(f.t,&word);"))
        self.assertLess(first.index("f.d=s.e.nearest(f.t,&word);"), first.index("r14lcd::fill(f.d,"))
        self.assertLess(first.index("r14lcd::fill(f.d,"), first.index("f.k2=cycles();"))
        self.assertLess(body.index("stop_first(f);"), body.index("cleared=revoke_booked(f.t,ops,doubt);\n                s.feed=false;\n                first_ok="))
        self.assertIn("if(first>uint32_t(r14stream::kStopFillUs))++late_clear;", body)
        self.assertIn("v.late_clear=late_clear;v.first_bad=first_bad;", body)
        self.assertIn("if(v.late_clear || v.first_bad || v.after_link)return false;", model)
        self.assertIn("constexpr int kStopFillUs=kRevokeLeadUs-kEditLeadUs;", stream)
        for field in (" first_us=%lu,%lu", " late_clear=%lu", " first_bad=%lu", " lead_min=%ld", " leaks=%lu", " mg=%ld,%ld,%ld"):
            self.assertIn(field, body)

    def test_render_limit_is_the_design_figure(self):
        body = self.body("render")
        model = (TOOL.parent.parent / "include" / "R14ProbeModel.h").read_text(encoding="utf-8")
        self.assertIn("constexpr uint32_t kRenderLimitUs=150;", model)
        self.assertIn("max_us<kRenderLimitUs", body)
        for field in (" var=%lu", " quiet=%d", " r_over=%lu", " turn=%lu,%lu,%lu", " plain=%lu"):
            self.assertIn(field, body)

    def test_address_disagreement_ends_and_fails_the_address_tests(self):
        s = self.text("R14Probe.cpp")
        for name in ("addr", "live"):
            body = self.body(name)
            self.assertIn("addr_fault()", body, name)
            self.assertIn("sum.ok && sum.covered", body, name)
        self.assertIn("if(s.engine && s.narrow && !s.e.narrow(d,lo,hi))bad=true;", s, "a slot the chain does not take counts")
        self.assertIn("if(bad && !s.addr_bad++)s.addr_first=", s)
        self.assertEqual(s.count("?free_for("), 2, "both services keep off the descriptor the address stands at")
        self.assertIn(" addr_miss=%llu addr_first=%llu", s)


class Tool(unittest.TestCase):
    def test_main_writes_the_file(self):
        board = Board()
        clock = Clock()
        saved = probe.open_port, probe.Link
        try:
            probe.open_port = lambda name: board
            probe.Link = lambda port: saved[1](port, clock.now, clock.sleep)
            with tempfile.TemporaryDirectory() as folder:
                out = os.path.join(folder, "probe.json")
                import contextlib
                import io
                with contextlib.redirect_stdout(io.StringIO()) as text:
                    code = probe.main(["--port", "FAKE", "--out", out, "--seq", "gate", "--quick"])
                with open(out, encoding="utf-8") as f:
                    doc = json.load(f)
        finally:
            probe.open_port, probe.Link = saved
        self.assertEqual(code, 0)
        self.assertTrue(doc["pass"])
        self.assertEqual((doc["port"], doc["sequences"], doc["board"]["build"], len(doc["steps"])), ("FAKE", ["gate"], 6, 45))
        self.assertTrue(all(line.startswith("ok   PRB:GATE ok=1") for line in text.getvalue().splitlines()))
        self.assertTrue(any(entry[1] == "tx" and entry[2] == "COM:PRB EXIT" for entry in doc["log"]))
        self.assertEqual(board.closed, 1)

    def test_no_serial_import_at_load(self):
        source = TOOL.read_text(encoding="utf-8")
        head = source.split("def open_port", 1)[0]
        self.assertNotIn("import serial", head)

    def test_commands_through_the_firmware_parser(self):
        parser = os.environ.get("R14_PROBE_PARSER")
        if not parser or not os.path.exists(parser):
            self.skipTest("R14_PROBE_PARSER not set (ctest sets it to the r14-probe program)")
        commands = sorted(set(probe.all_commands(False, 7) + probe.all_commands(True, 0)))
        done = subprocess.run([parser, "--parse"], input="\n".join(commands) + "\n", capture_output=True, text=True, timeout=60)
        rows = [line.split(" ", 1) for line in done.stdout.splitlines()]
        self.assertEqual([r[1] for r in rows], commands)
        self.assertEqual([r for r in rows if r[0] == "0"], [], "a command of the tool the firmware does not take")
        self.assertEqual(done.returncode, 0)
        # And the parser does refuse: the same program on lines the tool must never send.
        bad = ["COM:PRB STREAM PANIC", "COM:PRB STREAM STALL 300 1", "COM:PRB GATE 1 3 1 10 1 0 20 1", "COM:PRB STREAM RUN 1 0 2000 0"]
        done = subprocess.run([parser, "--parse"], input="\n".join(bad) + "\n", capture_output=True, text=True, timeout=60)
        self.assertEqual(done.returncode, 1)
        self.assertTrue(all(line.startswith("0 ") for line in done.stdout.splitlines()))


class StageS7(unittest.TestCase):
    """The renderer on core 1 (rev 11 build 17): the S1 tests with OPEN option 8, hard stops from an
    interrupt and from the other core, and the control of the hand-off."""

    def test_sequences(self):
        for name in ("render", "under", "stops"):
            for swap in (False, True):
                plain, core1 = probe.sequence_s1(name, False, swap, probe.LIVE_S, 300), probe.sequence_s7(name + "1", False, swap, 300)
                self.assertEqual(core1[1:], plain[1:], "the same tests, the same waits")
                a, b = plain[0][0].split(), core1[0][0].split()
                self.assertEqual((a[:3], a[4:], int(b[3])), (b[:3], b[4:], int(a[3]) | 8))
        for name, options in (("xstops0", 1), ("xstops1", 9)):
            steps = [c for c, _ in probe.sequence_s7(name, False)]
            self.assertEqual(steps, [f"COM:PRB STREAM OPEN {options} 2000", "COM:PRB STREAM STOPS 5000 5 3", "COM:PRB STREAM STOPS 5000 9 4",
                                     "COM:PRB STREAM STOPS 5000 4 5", "COM:PRB STREAM STOPS 5000 8 6", "COM:PRB STREAM CLOSE"])
        self.assertEqual([c for c, _ in probe.sequence_s7("xctl", True)],
                         ["COM:PRB STREAM OPEN 17 2000", "COM:PRB STREAM STOPS 50 5 7", "COM:PRB STREAM CLOSE",
                          "COM:PRB STREAM OPEN 25 2000", "COM:PRB STREAM STOPS 50 5 7", "COM:PRB STREAM CLOSE",
                          "COM:PRB STREAM OPEN 25 2000", "COM:PRB STREAM STOPS 50 9 7", "COM:PRB STREAM CLOSE"])
        with self.assertRaises(probe.ProbeError):
            probe.sequence_s7("render", False)

    def test_run_reads_the_second_line(self):
        board = Board(build=17)
        result = run(board, ["xstops1"])
        self.assertTrue(result["pass"], result["error"])
        stops = [s for s in result["steps"] if " STOPS " in s["command"]]
        self.assertEqual(len(stops), 4)
        for s in stops:
            self.assertEqual((s["more"]["test"], s["more"]["rcore"], s["more"]["drops"]), ("STOPS", "1", "3"))
        self.assertEqual(board.seen.count("COM:PRB MORE?"), len([s for s in result["steps"] if "result" in s]))

    def test_older_firmware_is_sent_nothing(self):
        for build in (15, 16):
            board = Board(build=build)
            result = run(board, ["render1"])
            self.assertFalse(result["pass"])
            self.assertIn("build 17", result["error"])
            self.assertEqual(tests_of(board), [])
        board = Board(build=15)
        self.assertTrue(run(board, ["gate"])["pass"])
        self.assertNotIn("COM:PRB MORE?", board.seen, "build 15 has no second line")


class LinkBoard(Board):
    """A rev 11 build 11 board: COM:LINK? and COM:LINK <0|1>; drop: commands it leaves unanswered once each."""

    def __init__(self, drop=()):
        super().__init__(build=11)
        self.rule, self.skip, self.drop = 1, 0, list(drop)

    def command(self, c):
        if c in self.drop:
            self.drop.remove(c)
            self.seen.append(c)
            self.skip += 1
            return None
        if c in ("COM:LINK?", "COM:LINK 0", "COM:LINK 1"):
            self.seen.append(c)
            self.rule = self.rule if c.endswith("?") else int(c[-1])
            return self.say(f"LINK:rule={self.rule} rx={len(self.seen)} rxbad=0 rxovf=0 tx={len(self.seen) - 1} skip={self.skip} "
                            "flap=0 short=0 down=0")
        return super().command(c)


class ExtraLines(unittest.TestCase):
    def test_lines_before_the_result_are_kept_with_their_test(self):
        # Build 16: RENDER sends its histogram and its long blocks before the result line.
        class Chatty(Board):
            def finish(self):
                if self.pending and self.pending.startswith("PRB:RENDER"):
                    self.say("PRB:RHIST var=0 burn=0 bin_us=10 r_n=1 v=1")
                    self.say("PRB:ROVER var=0 burn=0 limit_us=150 r_over=0 ev=none")
                super().finish()
        doc = run(Chatty(build=16), ["render"])
        renders = [s for s in doc["steps"] if s.get("test") == "RENDER"]
        self.assertEqual(len(renders), 4)
        for step in renders:
            self.assertEqual([line.split()[0] for line in step["extra"]], ["PRB:RHIST", "PRB:ROVER"])
        self.assertTrue(all("extra" not in s for s in doc["steps"] if s.get("test") != "RENDER"))
        self.assertEqual(probe.EXTRA, ("PRB:RHIST", "PRB:ROVER", "PRB:RLINES", "PRB:RUNX"))


class BoardLink(unittest.TestCase):
    KEYS = {"rule", "rx", "rxbad", "rxovf", "tx", "skip", "flap", "short", "down"}

    def main(self, board, *more):
        clock = Clock()
        saved = probe.open_port, probe.Link
        try:
            probe.open_port = lambda name: board
            probe.Link = lambda port: saved[1](port, clock.now, clock.sleep)
            with tempfile.TemporaryDirectory() as folder:
                out = os.path.join(folder, "probe.json")
                import contextlib
                import io
                with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                    code = probe.main(["--port", "FAKE", "--out", out, "--seq", "gate", "--quick", *more])
                doc = None
                if os.path.exists(out):
                    with open(out, encoding="utf-8") as f:
                        doc = json.load(f)
        finally:
            probe.open_port, probe.Link = saved
        return code, doc

    def test_counters_as_ints(self):
        clock = Clock()
        link = probe.Link(LinkBoard(), clock.now, clock.sleep)
        got = link.board_link()
        self.assertEqual(set(got), self.KEYS)
        self.assertEqual((got["rule"], got["rx"], got["tx"], got["skip"]), (1, 1, 0, 0))
        self.assertEqual(link.after_repeat, [])

    def test_board_without_the_command(self):
        clock = Clock()
        board = Board()
        link = probe.Link(board, clock.now, clock.sleep)
        self.assertEqual((link.board_link(), link.board_link(), board.seen), (None, None, ["COM:LINK?"]), "refused: asked once")
        board = Board()
        board.silent = True
        link = probe.Link(board, clock.now, clock.sleep)
        self.assertIsNone(link.board_link())
        self.assertEqual((board.seen, link.repeats, link.after_repeat), (["COM:LINK?"] * 3, 2, []))
        self.assertFalse(link.no_link, "silence is not a refusal")

    def test_port_error_in_the_read(self):
        class Port:
            def read(self, n):
                return b""

            def write(self, data):
                raise OSError("write failed")

        clock = Clock()
        link = probe.Link(Port(), clock.now, clock.sleep)
        self.assertIsNone(link.board_link())
        self.assertFalse(link.no_link)

    def test_read_after_a_query_that_stays_unanswered(self):
        clock = Clock()
        link = probe.Link(LinkBoard(drop=["COM:PRB?"] * 3), clock.now, clock.sleep)
        with self.assertRaises(probe.ProbeError):
            link.ask("COM:PRB?", ("PRB:hold=",), tries=3)
        self.assertEqual((link.repeats, len(link.after_repeat)), (2, 1))
        self.assertEqual((link.after_repeat[0]["command"], link.after_repeat[0]["link"]["skip"]), ("COM:PRB?", 3))

    def test_read_after_a_repeated_query(self):
        board = LinkBoard(drop=["COM:PRB?"])
        result = run(board, ["gate"])
        self.assertTrue(result["pass"], result["error"])
        at = board.seen.index("COM:PRB?")
        self.assertEqual(board.seen[at:at + 3], ["COM:PRB?", "COM:PRB?", "COM:LINK?"])
        self.assertEqual(board.seen.count("COM:LINK?"), 1, "execute alone reads the counters only after a repeat")
        link = result["link"]
        self.assertEqual((link["repeats"], link["bad_frames"], link["other_frames"]), (1, 0, 0))
        self.assertEqual((link["board_start"], link["board_end"], len(link["after_repeat"])), (None, None, 1))
        entry = link["after_repeat"][0]
        self.assertEqual((entry["command"], entry["link"]["skip"], set(entry["link"])), ("COM:PRB?", 1, self.KEYS))
        self.assertGreater(entry["t"], 2.0)

    def test_repeat_on_a_board_without_the_command(self):
        board = Board()
        drop, real = ["COM:PRB?"], board.command
        board.command = lambda c: board.seen.append(c) if c in drop and not drop.remove(c) else real(c)
        result = run(board, ["gate"])
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual([(e["command"], e["link"]) for e in result["link"]["after_repeat"]], [("COM:PRB?", None)])

    def test_main_reads_at_both_ends(self):
        board = LinkBoard()
        code, doc = self.main(board)
        self.assertEqual((code, doc["pass"]), (0, True))
        self.assertEqual((board.seen[0], board.seen[-1], board.seen.count("COM:LINK?")), ("COM:LINK?", "COM:LINK?", 2))
        link = doc["link"]
        self.assertEqual((link["board_start"]["rx"], link["board_end"]["rx"]), (1, len(board.seen)))
        self.assertEqual((link["board_start"]["rule"], link["after_repeat"], link["repeats"], link["other_frames"]), (1, [], 0, 0))

    def test_main_sets_the_rule_first(self):
        board = LinkBoard()
        code, doc = self.main(board, "--link-rule", "0")
        self.assertEqual(code, 0)
        self.assertEqual(board.seen[:3], ["COM:LINK 0", "COM:LINK?", "COM:BUILD?"])
        self.assertEqual((doc["link"]["board_start"]["rule"], doc["link"]["board_end"]["rule"]), (0, 0))

    def test_main_repeats_a_lost_rule_reply(self):
        board = LinkBoard(drop=["COM:LINK 0"])
        code, doc = self.main(board, "--link-rule", "0")
        self.assertEqual((code, doc["pass"]), (0, True))
        self.assertEqual(board.seen[:4], ["COM:LINK 0", "COM:LINK 0", "COM:LINK?", "COM:LINK?"])
        link = doc["link"]
        self.assertEqual((link["board_start"]["rule"], link["repeats"]), (0, 1))
        self.assertEqual([(e["command"], e["link"]["skip"]) for e in link["after_repeat"]], [("COM:LINK 0", 1)])

    def test_main_checks_the_reboot_consent_first(self):
        board = LinkBoard()
        with self.assertRaises(SystemExit):
            self.main(board, "--seq", "panic", "--link-rule", "0")
        self.assertEqual((board.seen, board.rule), ([], 1))

    def test_main_on_an_older_board(self):
        board = Board()
        code, doc = self.main(board)
        self.assertEqual((code, doc["pass"]), (0, True))
        self.assertEqual((doc["link"]["board_start"], doc["link"]["board_end"]), (None, None))
        self.assertEqual(board.seen.count("COM:LINK?"), 1, "refused once: not asked again")
        board = Board()
        drop, real = ["COM:PRB?"], board.command
        board.command = lambda c: board.seen.append(c) if c in drop and not drop.remove(c) else real(c)
        code, doc = self.main(board)
        self.assertEqual((code, doc["pass"], board.seen.count("COM:LINK?")), (0, True, 1))
        self.assertEqual([(e["command"], e["link"]) for e in doc["link"]["after_repeat"]], [("COM:PRB?", None)])
        board = Board()
        code, doc = self.main(board, "--link-rule", "1")
        self.assertEqual((code, doc, board.seen), (2, None, ["COM:LINK 1"]), "a rule the board cannot take: nothing else is sent")
        with self.assertRaises(SystemExit):
            self.main(Board(), "--link-rule", "2")


class MotionBoard:
    """The console of a rev 11 build 5 board for the drive-facing sequences: the request kinds and line
    shapes of main/R14Commission.cpp, and the rules the tool depends on (width only in phase OFF at 0
    counts after the engine has run once; the pose window clamps the stroke; a stop keeps the counts)."""

    SIGN = (1, -1, 1, -1, 1, -1)

    def __init__(self, build=10, state=0):
        self.build, self.state = build, state
        self.out = bytearray()
        self.seen = []
        self.reason = "BOOT"
        self.clock = None             # set by move(): the time the tool sees
        self.rep_s = 0                # seconds the board takes per burst (0: three polls a run)
        self.stall_at = -1            # with rep_s: the count the run stops advancing at
        self.token = self.arm_id = 0
        self.ref = 0
        self.mask = 1
        self.pos = [0] * 6
        self.width = 2
        self.ran = False              # the engine has run since boot
        self.window = self.rate = 0
        self.poses = 0
        self.rate_max = 250000
        self.hold = 0
        self.narrow = [0] * 6         # pulses of 1 us per arm
        self.wide = [0] * 6
        self.short = {}               # stroke number (from 1) -> pulses the window clamp falls short on arm 0
        self.fault_at = 0             # stroke number that ends in a fault instead of moving
        self.strokes = 0
        self.inexact = False
        self.open = 0
        self.burst = None             # [n, reps, polls left]
        self.b = {"n": 0, "sym": 0, "reps": 0, "done": 0, "last": 0, "bad": 0, "alt": 0, "dir": 1, "book": 0}
        self.bad_run = 0              # burst run (from 1) whose second burst counts one pulse short
        self.runs = 0
        self.stuck = False            # a burst run that never ends
        self.keeps = 0
        self.width_stuck = False

    def write(self, data):
        for frame in bytes(data).split(b"\0"):
            if frame:
                payload = probe.decode(frame)
                assert payload[0] == 2, "command channel"
                self.command(payload[1:].decode())
        return len(data)

    def read(self, n):
        chunk = bytes(self.out[:n])
        del self.out[:n]
        return chunk

    def close(self):
        pass

    def say(self, text):
        self.out += probe.encode(bytes([4]) + text.encode()) + b"\0"

    def answer(self, ok, kind):
        self.say(f"COM:{'ACCEPT' if ok else 'REJECT'} kind={kind} token={self.token} arm_id={self.arm_id}")

    def command(self, c):
        self.seen.append(c)
        w = c.split()
        if c == "COM:BUILD?":
            return self.say(f"BUILD:rev=11 build={self.build}")
        if c == "COM:STATUS":
            g = 1000 if self.poses >= 3 else 300 * self.poses
            return self.say(f"COM:state={self.state} ready=1 ref={self.ref} token={self.token} arm_id={self.arm_id} pos={self.pos[0]} "
                            f"target={self.pos[0]} pad={self.pos[0]} reason={self.reason} eng={2 if self.poses >= 3 else 1} g={g} away=0 exact=1")
        if c == "COM:PRB?":
            return self.say(f"PRB:hold={self.hold} open=0 busy=0 test=none")
        if c == "COM:RATEMAX?":
            return self.say(f"RATEMAX:cur={self.rate_max} hard=250000 min=2000 tune_rate={self.rate}")
        if c == "COM:AXES?":
            text = ",".join(str(v) for v in self.pos)
            unc = "3,0,0,0,0,0" if self.inexact else "0,0,0,0,0,0"
            return self.say(f"AXES:phase={self.state} ref={self.ref} away={int(self.state == 9)} exact={int(not self.inexact)} "
                            f"pos={text} tgt={text} stop={text} unc={unc}")
        if w[0] == "COM:IK?":
            z = int(w[3])
            counts = [self.SIGN[i] * z * 2 // 5 for i in range(6)]      # 0.4 pulses per um: past 1439 from 4 mm
            return self.say("IK:" + " ".join(f"c{i}={v}" for i, v in enumerate(counts)) + " lim=0 us=40")
        if c == "COM:WIDTH?":
            return self.say(f"WIDTH:us={self.width}")
        if w[0] == "COM:WIDTH":
            ok = self.state == 0 and not any(self.pos) and self.ran and not self.hold and not self.width_stuck
            if ok:
                self.width = int(w[1])
            self.say(f"WIDTH:us={self.width}")
            return self.answer(ok, 16)
        if c == "COM:STOP":
            if self.state == 7:
                self.state, self.reason = 9, "STOP_OR_EXTERNAL_HELD"
            elif self.state in (4, 10):
                self.state, self.reason, self.ref, self.burst = 6, "STOP_OR_EXTERNAL_FAULT", 0, None
            return self.say("COM:STOP requested; pulse inhibit asserted")
        if c == "COM:BURST?":
            if self.burst and not self.stuck and self.rep_s:
                done = min(self.b["reps"], int((self.clock.t - self.burst_t0) / self.rep_s))
                if self.stall_at >= 0:
                    done = min(done, self.stall_at)
                self.b["done"] = done
                if done >= self.b["reps"]:
                    self.b.update(last=self.b["n"] * self.b["dir"])
                    self.state, self.reason, self.burst = 0, "BURST_DONE_DISARMED", None
            elif self.burst and not self.stuck:
                self.burst[2] -= 1
                self.b["done"] = min(self.b["reps"], self.b["done"] + 1 + self.b["reps"] // 3)
                if self.bad_run == self.runs and self.b["done"] >= 2:
                    self.b.update(done=1, last=self.b["n"] - 1, bad=1)
                    self.state, self.reason, self.ref, self.burst = 6, "BURST_COUNT_MISMATCH", 0, None
                    self.say(f"BURST:FAULT reason=BURST_COUNT_MISMATCH rep=2 want={self.b['n']} counted={self.b['n'] - 1} sent=1 read=1 booked=0")
                elif self.burst[2] <= 0:
                    self.b.update(done=self.b["reps"], last=self.b["n"] * self.b["dir"])
                    self.state, self.reason, self.burst = 0, "BURST_DONE_DISARMED", None
            b = self.b
            return self.say(f"BURST:open={self.open} state={self.state} stage=0 n={b['n']} sym={b['sym']} reps={b['reps']} done={b['done']} "
                            f"last={b['last']} bad={b['bad']} alt={b['alt']} dir={b['dir']} book={b['book']} "
                            + (f"hold={b.get('hold', 2)} n_max=2000 " if self.build >= 12 else "n_max=200 ") + "reps_max=10000 "
                            f"sym_max=40 avg_max=50000 reason={self.reason}")
        if c == "COM:BURST OPEN":
            ok = self.state == 0 and not self.hold
            self.open = self.open or int(ok)
            return self.answer(ok, 17)
        if w[0] == "COM:BURST":
            token, arm_id, n, reps, period, sym = (int(v) for v in w[1:7])
            alt = len(w) > 7 and w[7] == "1"
            # Build 12: n to 2000 and a ninth word, hold_ms. Before it: n to 200, eight words.
            long = self.build >= 12
            hold = int(w[8]) if long and len(w) == 9 else None
            if (not probe.burst_bounds(n, reps, period, sym, alt, hold) or len(w) > (9 if long else 8) or
                    (len(w) > 7 and w[7] not in ("0", "1")) or (not long and n > 200)):
                return self.say("COM:ERR invalid command or bounds")
            ok = (self.state == 4 and self.open and token == self.token and arm_id == self.arm_id and self.mask == 1 and
                  not any(self.pos))
            if ok:
                self.runs += 1
                self.state, self.reason = 10, "BURST_500K_AXIS0"
                self.b.update(n=n, sym=sym, reps=reps, done=0, last=0, bad=0, alt=int(alt), dir=-1 if alt and reps % 2 == 0 else 1,
                              hold=2 if hold is None else hold)
                self.burst = [n, reps, 3]
                self.burst_t0 = self.clock.t if self.clock else 0
            return self.answer(ok, 18)
        if w[0] == "COM:TUNE":
            ok = self.state in (0, 9) and len(w) == 16 and int(w[1]) <= self.rate_max
            if ok:
                self.rate, self.window = int(w[1]), int(w[2])
            return self.answer(ok, 7)
        if w[0] == "COM:REF":
            ok = self.state in (0, 6, 9) and not self.hold
            if ok:
                self.token, self.mask = int(w[1]), int(w[2]) if len(w) > 2 else 1
                self.state, self.ref, self.pos, self.reason = 0, 1, [0] * 6, "MANUAL_RELATIVE_REFERENCE"
            return self.answer(ok, 1)
        if w[0] == "COM:ARM":
            ok = self.state == 0 and self.ref and int(w[1]) == self.token and not any(self.pos)
            if ok:
                self.arm_id += 1
                self.state, self.reason, self.ran, self.poses = 4, "ARMED", True, 0
            return self.answer(ok, 2)
        if w[0] == "COM:KEEP":
            self.keeps += 1
            return self.answer(self.state in (4, 7, 10) and int(w[2]) == self.arm_id, 3)
        if w[0] == "COM:DISARM":
            ok = self.state == 4 and int(w[2]) == self.arm_id
            if ok:
                self.state, self.reason = 0, "DISARMED_REFERENCE_KEPT"
            return self.answer(ok, 6)
        if w[0] == "COM:POSE":
            if self.state not in (4, 7) or int(w[2]) != self.arm_id:
                return self.answer(False, 8)
            self.state, self.reason = 7, "TRACKING_POSE_IK"
            self.poses += 1
            z = int(w[6])
            if self.poses > 3 and z and not any(self.pos):
                self.strokes += 1
                if self.fault_at == self.strokes:
                    self.state, self.reason, self.ref = 6, "TRACK_PAD_MISMATCH", 0
                    return
                for i in range(6):
                    if self.mask >> i & 1:
                        want = max(-self.window, min(self.window, self.SIGN[i] * z * 2 // 5))
                        if i == 0:
                            want -= self.short.get(self.strokes, 0) * (1 if want > 0 else -1)
                        self.pos[i] = want
                        (self.narrow if self.width == 1 else self.wide)[i] += abs(want)
            return
        return self.say("COM:ERR invalid command or bounds")


def move(board, sequences, **kw):
    clock = Clock()
    board.clock = clock
    link = probe.Link(board, clock.now, clock.sleep)
    kw.setdefault("dwell", 0.05)
    return probe.execute_motion(link, sequences, 77, poll=0.01, **kw)


def words(board, first):
    return [c for c in board.seen if c.split()[0] == first]


class Width(unittest.TestCase):
    def test_out_narrow_back_wide(self):
        board = MotionBoard()
        result = move(board, ["width"])
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual(board.seen[:3], ["COM:BUILD?", "COM:STATUS", "COM:PRB?"])
        strokes = result["steps"]
        self.assertEqual([(s["us"], s["rate"]) for s in strokes],
                         [(1, 50000), (2, 50000), (1, 100000), (2, 100000), (1, 200000), (2, 200000)])
        self.assertTrue(all(s["ok"] and s["test"] == "STROKE" for s in strokes))
        # Every arm: 1389 out and 1389 back per rate; out all narrow, back all wide.
        self.assertEqual(board.narrow, [3 * probe.STROKE] * 6)
        self.assertEqual(board.wide, [3 * probe.STROKE] * 6)
        self.assertEqual(strokes[0]["axes"]["pos"], [1389, -1389, 1389, -1389, 1389, -1389])
        self.assertEqual(strokes[1]["axes"]["pos"], [-1389, 1389, -1389, 1389, -1389, 1389])
        self.assertEqual(result["width"]["narrow_pulses_per_arm"], 3 * probe.STROKE)
        self.assertEqual((result["width"]["cycles"], result["width"]["away"], result["width"]["z_um"]), (3, False, 4000))
        # The order of one leg, and the tune the plant test of the firmware uses for this profile.
        self.assertEqual(words(board, "COM:TUNE"), [probe.tune_line(r) for r in (50000, 50000, 100000, 100000, 200000, 200000)])
        self.assertEqual(probe.tune_line(200000), "COM:TUNE 200000 1389 0 707 0 2 0 0 0 0 500 500 200 50000 20000")
        chain = [c.split()[0] + (" " + c.split()[1] if c.startswith("COM:WIDTH ") else "") for c in board.seen
                 if c.split()[0] in ("COM:REF", "COM:WIDTH", "COM:TUNE", "COM:ARM", "COM:STOP", "COM:DISARM")]
        # Since boot the engine has not run: the first width change needs one arm and disarm at the reference.
        self.assertEqual(chain[:12], ["COM:REF", "COM:WIDTH 1", "COM:ARM", "COM:DISARM", "COM:WIDTH 1", "COM:TUNE", "COM:ARM", "COM:STOP",
                                      "COM:REF", "COM:WIDTH 2", "COM:TUNE", "COM:ARM"])
        self.assertEqual(chain.count("COM:DISARM"), 1)
        self.assertEqual(chain[-2:], ["COM:STOP", "COM:REF"])
        self.assertEqual(len(words(board, "COM:REF")), 7)
        self.assertEqual((board.state, board.width, board.ref, board.pos), (0, 2, 1, [0] * 6))
        self.assertEqual(result["end"], {"state": "0", "reason": "MANUAL_RELATIVE_REFERENCE", "ref": "1", "width_us": "2"})
        # The stream: the home pose until the stage follows, then the step in one pose.
        poses = words(board, "COM:POSE")
        self.assertTrue(poses[0].endswith(" 20 0 0 0 0 0 0") and any(c.endswith(" 20 0 0 4000 0 0 0") for c in poses)
                        and any(c.endswith(" 20 0 0 -4000 0 0 0") for c in poses))
        json.dumps(result)

    def test_mask_and_cycles(self):
        board = MotionBoard()
        result = move(board, ["width"], rates=(50000,), cycles=4, mask=0b100001)
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual(board.narrow, [4 * 1389, 0, 0, 0, 0, 4 * 1389])
        self.assertEqual(len(result["steps"]), 8)
        self.assertTrue(all(c == "COM:REF 77 33" for c in words(board, "COM:REF")))

    def test_old_firmware_and_state(self):
        board = MotionBoard(build=4)
        result = move(board, ["width", "burst"])
        self.assertIn("build 4", result["error"])
        self.assertEqual(board.seen, ["COM:BUILD?"])
        # Builds 5 to 9 have COM:BURST without the DIR0 check: width only.
        board = MotionBoard(build=9)
        result = move(board, ["width", "burst"])
        self.assertIn("burst needs rev 11 build 10", result["error"])
        self.assertEqual(board.seen, ["COM:BUILD?"])
        for state in (4, 6, 7, 9, 10):
            board = MotionBoard(state=state)
            result = move(board, ["width"])
            self.assertIn("phase OFF", result["error"])
            self.assertEqual(board.seen, ["COM:BUILD?", "COM:STATUS"], "nothing is sent to a board that is not idle")
        board = MotionBoard()
        board.hold = 1
        result = move(board, ["burst"])
        self.assertIn("probe hold", result["error"])
        self.assertEqual(board.seen, ["COM:BUILD?", "COM:STATUS", "COM:PRB?"])

    def test_rate_limit_is_not_raised(self):
        board = MotionBoard()
        board.rate_max = 100000
        result = move(board, ["width"])
        self.assertIn("COM:RATEMAX", result["error"])
        self.assertFalse(result["pass"])
        self.assertEqual(words(board, "COM:REF") + words(board, "COM:RATEMAX") + words(board, "COM:ARM"), [])

    def test_stroke_short_on_the_way_out(self):
        board = MotionBoard()
        board.short = {1: 1}
        result = move(board, ["width"])
        self.assertFalse(result["pass"])
        self.assertIn("stroke", result["error"])
        self.assertIn("COM:STOP", board.seen)
        self.assertEqual(len(result["steps"]), 1)
        # The board still shows where the arms are: nothing hidden. The width is left at 1 us and that is said.
        self.assertFalse(result["width"]["away"])
        self.assertEqual(board.pos[0], 1388)
        self.assertEqual(result["end"]["width_us"], "1")
        self.assertTrue(any("COM:WIDTH 2" in r for r in result["release"]))

    def test_failure_on_the_way_back_reports_the_hidden_offset(self):
        board = MotionBoard()
        board.fault_at = 2
        result = move(board, ["width"])
        self.assertFalse(result["pass"])
        self.assertEqual([s["ok"] for s in result["steps"]], [True, False])
        self.assertTrue(result["width"]["away"])
        self.assertEqual(result["width"]["away_counts"], [1389, -1389, 1389, -1389, 1389, -1389])
        self.assertTrue(any("from home" in r for r in result["release"]))
        self.assertEqual(result["end"]["state"], "6")

    def test_stop_counts_must_be_exact(self):
        board = MotionBoard()
        board.inexact = True
        result = move(board, ["width"])
        self.assertFalse(result["pass"])
        self.assertIn("stop counts", result["error"])

    def test_width_refused_twice(self):
        board = MotionBoard()
        board.width_stuck = True
        result = move(board, ["width"])
        self.assertIn("COM:WIDTH 1: rejected", result["error"])
        self.assertEqual(words(board, "COM:POSE"), [], "no stroke without the width asked for")
        self.assertEqual(len(words(board, "COM:WIDTH")), 2)

    def test_pose_refused(self):
        board = MotionBoard()
        original = board.command

        def command(c):
            if c.startswith("COM:POSE ") and len(words(board, "COM:POSE")) >= 2:
                board.seen.append(c)
                return board.answer(False, 8)
            original(c)

        board.command = command
        result = move(board, ["width"])
        self.assertFalse(result["pass"])
        self.assertIn("pose refused", result["error"])
        self.assertIn("COM:STOP", board.seen)


class Burst(unittest.TestCase):
    def test_run(self):
        board = MotionBoard()
        result = move(board, ["burst"], burst=(100, 100, 20, 10, False), burst_runs=3)
        self.assertTrue(result["pass"], result["error"])
        self.assertLess(board.seen.index("COM:BURST?"), board.seen.index("COM:BURST OPEN"))
        self.assertEqual(board.seen.count("COM:BURST OPEN"), 1)
        self.assertEqual(words(board, "COM:REF"), ["COM:REF 77 1"])
        runs = [c for c in board.seen if c.startswith("COM:BURST 77 ")]
        self.assertEqual(runs, [f"COM:BURST 77 {i} 100 100 20 10" for i in (1, 2, 3)])
        self.assertEqual(result["burst"], {"n": 100, "reps": 100, "period_ms": 20, "sym": 10, "alt": 0, "runs": 3, "bursts": 300,
                                           "pulses": 30000, "relead": 0})
        self.assertTrue(all(s["ok"] and s["result"]["done"] == "100" for s in result["steps"]))
        self.assertGreaterEqual(board.keeps, 9, "the lease is kept while a run is in hand")
        self.assertEqual((board.state, board.ref), (0, 1))
        self.assertNotIn("COM:STOP", board.seen)
        self.assertEqual([c for c in board.seen if c.startswith("COM:WIDTH")], ["COM:WIDTH?"], "the burst sequence leaves the engine width alone")

    def test_slow_board_short_period(self):
        # 1000 bursts asked at 5 ms; the board takes 35 ms each (its tick, six stages a burst).
        # A budget from period_ms (1000 x 5 ms x 1.5 + 5 s = 12.5 s) would have ended this run.
        board = MotionBoard()
        board.rep_s = 0.035
        result = move(board, ["burst"], burst=(10, 1000, 5, 5, False))
        self.assertTrue(result["pass"], result["error"])
        step = result["steps"][-1]
        self.assertEqual(step["result"]["done"], "1000")
        self.assertGreater(step["run_s"], 34.9)
        self.assertTrue(34.9 <= step["period_ms_measured"] <= 35.3, step["period_ms_measured"])
        self.assertNotIn("COM:STOP", board.seen)

    def test_run_that_stops_advancing_is_stopped(self):
        board = MotionBoard()
        board.rep_s, board.stall_at = 0.035, 40
        result = move(board, ["burst"], burst=(10, 1000, 5, 5, False))
        self.assertFalse(result["pass"])
        self.assertIn("did not end: no burst for 5.0 s at done=40 of 1000", result["error"])
        self.assertIn("COM:STOP", board.seen)
        step = result["steps"][-1]
        self.assertTrue(6.3 <= step["seconds"] <= 7.5, step["seconds"])

    def test_open_once(self):
        board = MotionBoard()
        board.open = 1
        result = move(board, ["burst"], burst=(200, 1000, 9, 40, True))
        self.assertTrue(result["pass"], result["error"])
        self.assertNotIn("COM:BURST OPEN", board.seen)
        self.assertIn("COM:BURST 77 1 200 1000 9 40 1", board.seen)

    def test_long_burst_with_a_hold(self):
        board = MotionBoard(build=12)
        board.rep_s = 0.535
        result = move(board, ["burst"], burst=(2000, 2, 100, 40, True), burst_hold=500)
        self.assertTrue(result["pass"], result["error"])
        self.assertIn("COM:BURST 77 1 2000 2 100 40 1 500", board.seen)
        self.assertEqual((result["burst"]["hold_ms"], result["burst"]["n"], result["burst"]["bursts"]), (500, 2000, 2))
        step = result["steps"][-1]
        self.assertEqual((step["result"]["done"], step["result"]["hold"], step["result"]["n_max"]), ("2", "500", "2000"))
        self.assertGreater(step["run_s"], 1.06)
        # Not alternating: the alt word is sent as 0, the hold comes after it.
        board = MotionBoard(build=12)
        result = move(board, ["burst"], burst=(2000, 1, 100, 40, False), burst_hold=2000)
        self.assertTrue(result["pass"], result["error"])
        self.assertIn("COM:BURST 77 1 2000 1 100 40 0 2000", board.seen)

    def test_no_hold_sends_the_old_command(self):
        # Without --burst-hold the line is the one of build 10 and 11, on build 12 as well, and no hold is reported as asked.
        for build in (10, 11, 12):
            board = MotionBoard(build=build)
            result = move(board, ["burst"], burst=(200, 4, 9, 40, True))
            self.assertTrue(result["pass"], result["error"])
            self.assertIn("COM:BURST 77 1 200 4 9 40 1", board.seen)
            self.assertNotIn("hold_ms", result["burst"])
        board = MotionBoard(build=12)
        result = move(board, ["burst"], burst=(2000, 5, 100, 40, False))
        self.assertTrue(result["pass"], result["error"])
        self.assertIn("COM:BURST 77 1 2000 5 100 40", board.seen)

    def test_long_burst_needs_build_12(self):
        for kw in ({"burst": (2000, 1, 100, 40, False)}, {"burst": (201, 1, 20, 3, False)},
                   {"burst": (100, 3, 20, 10, False), "burst_hold": 2}, {"burst": (2000, 1, 100, 40, True), "burst_hold": 500}):
            for build in (10, 11):
                board = MotionBoard(build=build)
                result = move(board, ["burst"], **kw)
                self.assertFalse(result["pass"])
                self.assertIn("needs rev 11 build 12", result["error"])
                self.assertEqual(board.seen, ["COM:BUILD?"], "nothing but the build query was sent")

    def test_hold_outside_the_bounds_sends_nothing(self):
        for hold in (0, 1, 2001, -5):
            board = MotionBoard(build=12)
            result = move(board, ["burst"], burst=(2000, 1, 100, 40, False), burst_hold=hold)
            self.assertIn("outside the firmware bounds", result["error"])
            self.assertEqual(words(board, "COM:REF") + words(board, "COM:ARM") + words(board, "COM:BURST"), [])

    def test_hold_is_part_of_the_wait(self):
        # Each repeat takes 2.035 s here; a run that stalls is given period + hold + 5 s.
        board = MotionBoard(build=12)
        board.rep_s, board.stall_at = 2.035, 1
        result = move(board, ["burst"], burst=(2000, 3, 100, 40, True), burst_hold=2000)
        self.assertFalse(result["pass"])
        self.assertIn("did not end: no burst for 7.1 s at done=1 of 3", result["error"])
        self.assertIn("COM:STOP", board.seen)
        board = MotionBoard(build=12)
        board.rep_s = 2.035
        result = move(board, ["burst"], burst=(2000, 3, 100, 40, True), burst_hold=2000)
        self.assertTrue(result["pass"], result["error"])
        self.assertGreater(result["steps"][-1]["run_s"], 6.1)

    def test_stop_in_the_hold_reports_the_arm_away(self):
        # The run is stopped while the arm rests at the booked count (a hold of 2 s): the board faults there,
        # the way back is not made. The result says where arm 0 stands, before anyone references again.
        for how in ("silent", "ctrl-c"):
            board = MotionBoard(build=12)
            board.stuck = True
            inner, polls = board.command, [0]

            def command(c, board=board, inner=inner, polls=polls, how=how):
                if c == "COM:STOP" and board.state == 10:
                    board.pos[0] = 2001           # lead step and burst booked, no way back
                if c == "COM:BURST?" and board.state == 10:
                    polls[0] += 1
                    if how == "ctrl-c" and polls[0] == 5:
                        raise KeyboardInterrupt
                return inner(c)
            board.command = command
            result = move(board, ["burst"], burst=(2000, 1, 100, 40, False), burst_hold=2000)
            self.assertFalse(result["pass"])
            self.assertIn("interrupted" if how == "ctrl-c" else "did not end", result["error"])
            self.assertIn("COM:STOP", board.seen)
            self.assertEqual(words(board, "COM:REF"), ["COM:REF 77 1"], "no reference after the stop")
            end = result["end"]
            self.assertEqual((end["state"], end["ref"], end["pos"], end["pad"], end["away"], end["away_counts"]), ("6", "0", "2001", "2001", True, 2001))
            self.assertEqual(len(result["release"]), 1)
            self.assertIn("arm 0 is 2001 pulses (2.88 degrees) from home", result["release"][0])
            self.assertIn("before COM:REF", result["release"][0])

    def test_run_that_ends_well_reports_nothing_away(self):
        board = MotionBoard(build=12)
        result = move(board, ["burst"], burst=(2000, 1, 100, 40, False), burst_hold=2000)
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual(result["release"], [])
        self.assertEqual(set(result["end"]), {"state", "reason", "ref", "width_us"})
        # A fault with nothing left out (the counts at 0): the figures are in the end block, no release note.
        board = MotionBoard()
        board.bad_run = 1
        result = move(board, ["burst"])
        self.assertEqual((result["end"]["away"], result["end"]["away_counts"], result["release"]), (False, 0, []))

    def test_miscount_ends_the_run(self):
        board = MotionBoard()
        board.bad_run = 2
        result = move(board, ["burst"], burst_runs=3)
        self.assertFalse(result["pass"])
        self.assertEqual([s["ok"] for s in result["steps"]], [True, False], "no run after the one that miscounted")
        bad = result["steps"][1]
        self.assertEqual((bad["fault"]["counted"], bad["fault"]["want"], bad["fault"]["booked"]), ("99", "100", "0"))
        self.assertTrue(bad["line"].startswith("BURST:FAULT"))
        self.assertIn("BURST_COUNT_MISMATCH", result["error"])
        self.assertEqual(result["burst"] if "burst" in result else None, None)
        self.assertEqual(result["end"]["state"], "6")

    def test_run_that_does_not_end_is_stopped(self):
        board = MotionBoard()
        board.stuck = True
        result = move(board, ["burst"], burst=(100, 3, 20, 10, False))
        self.assertIn("did not end", result["error"])
        self.assertIn("COM:STOP", board.seen)
        self.assertEqual(board.state, 6)

    def test_bounds_are_the_firmware_bounds(self):
        ok = [(100, 3, 20, 10, False), (200, 4, 9, 40, True), (2, 1, 1, 1, False), (200, 50, 9, 40, False), (200, 10000, 9, 40, True),
              (100, 3, 5, 10, False), (100, 100, 20, 10, False), (100, 101, 20, 10, True)]
        ok += [(2000, 1, 100, 40, False), (2000, 1, 81, 40, False), (2000, 5, 100, 40, False), (2000, 10000, 100, 40, True),
               (1000, 2, 100, 1, False), (2000, 1, 100, 2, False), (2000, 1, 100, 40, False, 2), (2000, 1, 100, 40, True, 2000),
               (100, 3, 20, 10, False, 500)]
        bad = [(2001, 1, 100, 3, False), (2000, 1, 80, 40, False), (2000, 1, 100, 1, False), (2000, 6, 100, 40, False),
               (2000, 1, 100, 40, False, 1), (2000, 1, 100, 40, False, 2001), (2000, 1, 100, 40, False, 0), (100, 3, 20, 10, True, -5),
               (0, 1, 20, 1, False), (-5, 1, 20, 1, False), (100, 0, 20, 10, False), (100, 10001, 20, 10, True),
               (100, 3, 20, 7, False), (100, 3, 20, 100, False), (100, 3, 20, 41, False), (100, 3, 20, 0, False), (1, 1, 20, 1, False),
               (200, 3, 8, 40, False), (100, 3, 4, 10, False), (100, 3, 0, 10, False), (100, 3, 10001, 10, False), (100, 101, 20, 10, False)]
        # The same rows as tests/test_r14_commission_model.cpp (Model::burst_bounds).
        self.assertTrue(all(probe.burst_bounds(*row) for row in ok))
        self.assertFalse(any(probe.burst_bounds(*row) for row in bad))
        board = MotionBoard()
        result = move(board, ["burst"], burst=(100, 3, 4, 10, False))
        self.assertIn("outside the firmware bounds", result["error"])
        self.assertEqual(words(board, "COM:REF") + words(board, "COM:ARM"), [])

    def test_both_sequences(self):
        board = MotionBoard()
        result = move(board, ["width", "burst"], rates=(50000,))
        self.assertTrue(result["pass"], result["error"])
        self.assertEqual([s["test"] for s in result["steps"]], ["STROKE", "STROKE", "BURST"])
        self.assertEqual(board.width, 2)


class MotionConsent(unittest.TestCase):
    def quiet(self, argv):
        import contextlib
        import io
        with contextlib.redirect_stderr(io.StringIO()) as text, contextlib.redirect_stdout(io.StringIO()) as out:
            try:
                code = probe.main(argv)
            except SystemExit as stop:
                code = ("exit", stop.code)
        return code, text.getvalue(), out.getvalue()

    def test_no_port_without_consent(self):
        saved = probe.open_port
        opened = []
        probe.open_port = lambda name: opened.append(name)
        try:
            for argv in (["--port", "FAKE", "--out", "x.json", "--seq", "width"],
                         ["--port", "FAKE", "--out", "x.json", "--seq", "burst"],
                         ["--port", "FAKE", "--out", "x.json", "--seq", "width", "--seq", "gate", "--motion-ok"],
                         ["--port", "FAKE", "--out", "x.json", "--seq", "burst", "--motion-ok", "--burst", "100", "3", "4", "10"],
                         ["--port", "FAKE", "--out", "x.json", "--seq", "width", "--motion-ok", "--rates", "300000"],
                         ["--port", "FAKE", "--out", "x.json", "--seq", "width", "--motion-ok", "--mask", "64"]):
                code, text, _ = self.quiet(argv)
                self.assertEqual(code, ("exit", 2), argv)
        finally:
            probe.open_port = saved
        self.assertEqual(opened, [])

    def test_list_opens_nothing(self):
        code, _, out = self.quiet(["--seq", "width", "--seq", "burst", "--list"])
        self.assertEqual(code, 0)
        self.assertIn("COM:TUNE 200000 1389", out)
        self.assertIn("COM:BURST <token> <arm> 100 100 20 10 x 1", out)
        code, _, out = self.quiet(["--seq", "burst", "--list", "--burst", "2000", "1", "100", "40", "--burst-hold", "500"])
        self.assertEqual(code, 0)
        self.assertIn("COM:BURST <token> <arm> 2000 1 100 40 0 500 x 1", out)

    def test_burst_hold_outside_the_bounds_is_refused(self):
        for argv in (["--burst", "2000", "1", "100", "40", "--burst-hold", "1"], ["--burst", "2000", "1", "100", "40", "--burst-hold", "2001"],
                     ["--burst", "2001", "1", "100", "3"], ["--burst", "2000", "1", "80", "40"]):
            saved = probe.open_port
            opened = []
            probe.open_port = lambda name: opened.append(name)
            try:
                code, _, _ = self.quiet(["--port", "FAKE", "--out", "x.json", "--seq", "burst", "--motion-ok"] + argv)
            finally:
                probe.open_port = saved
            self.assertEqual((code, opened), (("exit", 2), []), argv)

    def test_main_runs_a_long_burst_with_a_hold(self):
        board = MotionBoard(build=12)
        clock = Clock()
        saved = probe.open_port, probe.Link
        try:
            probe.open_port = lambda name: board
            probe.Link = lambda port: saved[1](port, clock.now, clock.sleep)
            with tempfile.TemporaryDirectory() as folder:
                out = os.path.join(folder, "burst.json")
                code, _, text = self.quiet(["--port", "FAKE", "--out", out, "--seq", "burst", "--motion-ok", "--burst", "2000", "2", "100", "40",
                                            "--burst-alt", "--burst-hold", "500"])
                with open(out, encoding="utf-8") as f:
                    doc = json.load(f)
        finally:
            probe.open_port, probe.Link = saved
        self.assertEqual(code, 0)
        self.assertTrue(doc["pass"])
        self.assertEqual((doc["burst"]["bursts"], doc["burst"]["hold_ms"], doc["board"]["build"]), (2, 500, 12))
        self.assertIn(f"COM:BURST {doc['token']} 1 2000 2 100 40 1 500", board.seen)

    def test_pad_probe_runner_refuses_motion(self):
        board = Board()
        for name in ("width", "burst"):
            with self.assertRaises(probe.ProbeError):
                run(board, [name])
        self.assertEqual(board.seen, [])

    def test_main_runs_the_burst(self):
        board = MotionBoard()
        clock = Clock()
        saved = probe.open_port, probe.Link
        try:
            probe.open_port = lambda name: board
            probe.Link = lambda port: saved[1](port, clock.now, clock.sleep)
            with tempfile.TemporaryDirectory() as folder:
                out = os.path.join(folder, "burst.json")
                code, _, text = self.quiet(["--port", "FAKE", "--out", out, "--seq", "burst", "--motion-ok", "--burst", "100", "50", "20", "10"])
                with open(out, encoding="utf-8") as f:
                    doc = json.load(f)
        finally:
            probe.open_port, probe.Link = saved
        self.assertEqual(code, 0)
        self.assertTrue(doc["pass"])
        self.assertEqual((doc["burst"]["bursts"], doc["board"]["build"]), (50, 10))
        self.assertTrue(text.startswith("ok   BURST:open=1 state=0"))
        token = doc["token"]
        self.assertTrue(0 < token < 2**31)
        self.assertIn(f"COM:BURST {token} 1 100 50 20 10", board.seen)

    def test_motion_commands_are_the_ones_sent(self):
        board = MotionBoard()
        move(board, ["width", "burst"], rates=(50000,))
        sent = {c.split()[0] for c in board.seen}
        listed = {c.split()[0] for c in probe.motion_commands()}
        self.assertEqual(sent - listed, set())


if __name__ == "__main__":
    unittest.main()
