"""tools/r14_probe.py on a fake port (rev 11 build 4): no serial module, no port, no board.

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
    """The console of a rev 11 build 4 board as the tool sees it."""

    def __init__(self, build=4, state=0):
        self.build, self.state = build, state
        self.hold = self.open = False
        self.busy = 0                 # status polls a test still takes
        self.out = bytearray()
        self.seen = []
        self.result = "PRB:RESULT none"
        self.pending = None
        self.fail = set()             # words of commands whose test answers ok=0
        self.hang = set()             # words of commands whose test never ends (until STOP)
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
        if c == "COM:PRB LAST?":
            if self.rebooted:
                return self.say(f"PRB:LAST kind={self.rebooted} ok=1 fresh=1 reason=4 hooked=1 extra0=-12 extra1=-3 extraf=-12 boot_lcd_start=0")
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
        self.pending = f"PRB:{verb} ok={ok} n=5 cnt0=100 lnk0=100"
        self.busy = 10**6 if verb in self.hang else self.polls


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
            chunks = [b"", probe.encode(bytes([9]) + b"noise") + b"\0", probe.encode(bytes([4]) + b"PRB:hold=1 open=0 busy=0")[:5],
                      probe.encode(bytes([4]) + b"PRB:hold=1 open=0 busy=0")[5:] + b"\0"]

            def write(self, data):
                self.sent = data

            def read(self, n):
                return self.chunks.pop(0) if self.chunks else b""

        link = probe.Link(Port(), clock.now, clock.sleep)
        self.assertEqual(link.ask("COM:PRB?", ("PRB:hold=",)), "PRB:hold=1 open=0 busy=0")
        self.assertEqual(link.port.sent, probe.encode(b"\x02COM:PRB?") + b"\0")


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
        self.assertEqual(ran[0], "COM:PRB STREAM OPEN 0 1000")
        self.assertEqual(ran[-1], "COM:PRB STREAM CLOSE")
        # Every bench step of the plan that the firmware can make.
        verbs = [c.split()[2] for c in ran]
        self.assertEqual(verbs.count("RUN"), 2)
        self.assertEqual(verbs.count("WIDTH"), 4)
        self.assertEqual([c for c in ran if " STALL " in c][:4], [f"COM:PRB STREAM STALL {ms} 0" for ms in (1, 3, 10, 300)])
        self.assertEqual(sorted(c.split()[-1] for c in ran if " CYCLE " in c), ["0", "1", "2"])
        self.assertEqual(verbs.count("LEAD"), 1)
        self.assertTrue(ran[-2].endswith(" 3"), "the last run is the one under load")
        self.assertFalse(any(v in ("PANIC", "HANG", "RESET") for v in verbs))
        width = [s for s in result["steps"] if s.get("test") == "WIDTH"]
        self.assertEqual(len(width), 4)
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
        self.assertIn("COM:PRB STREAM OPEN 1 1000", board.seen)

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
            self.assertEqual(commands[2:], ["COM:PRB ENTER", "COM:PRB STREAM OPEN 0 1000", "COM:PRB RESULT?",
                                            probe.DOWN[name], "COM:PRB LAST?"])
            self.assertNotIn("COM:PRB EXIT", board.seen, "the restart ended the hold")
            last = result["steps"][-1]
            self.assertEqual((last["test"], last["result"]["kind"], last["after"]["hold"]), ("LAST", name, "0"))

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
        self.assertEqual((doc["port"], doc["sequences"], doc["board"]["build"], len(doc["steps"])), ("FAKE", ["gate"], 4, 45))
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


if __name__ == "__main__":
    unittest.main()
