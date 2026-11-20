"""Stage-1 probes of the 500 kpps plan (PLAN-500K.md 1b, 1c) on an R14 board with rev 11 build 4 or later.

No motion: the firmware grants the probes only in phase OFF with the engine stopped and drives only the
module pads IO3, IO45 and IO46, which connect to nothing on the board. This tool takes the hold
(COM:PRB ENTER), runs the tests of the chosen sequences one after the other, and gives the hold back
(stream closed, COM:PRB EXIT) also when a test fails, times out or the run is interrupted. Every test
answers with one line "PRB:<TEST> key=value ..."; all of them go into the result file (--out, JSON).

Sequences:
  stream   1b: open, 10^9 random pulses counted at every pause, width histograms (three pads, random
           and seam pattern), lead measurement, renderer stalls 1/3/10/300 ms and interrupts-off stalls,
           stop/start/reset cycles, the counted run again under load, close.
  eof      1b with the end-of-frame flag on every data block (firmware option 1): lead and a short run.
           Whether the stream runs at all with that flag is one of the things this measures.
  gate     1c: every latch option (immediate, TEZ, TEP, TEA, TEB) x transition type (release, forced
           high, high then release), slow and at full speed.
  panic, hang, reset
           1b step 4: the board is brought down on purpose while the stream runs and restarts.
           Never part of another sequence; each needs --reboot-ok.

--quick shortens every test (a smoke run of the tool chain, not the acceptance run).
Exit status: 0 every test ok, 1 a test not ok, 2 the run could not be made.
"""

import argparse
import json
import sys
import time

TOOL_VERSION = 1
MIN_BUILD = (11, 4)
LATCHES = (0, 1, 2, 4, 8)            # immediate, TEZ, TEP, TEA, TEB
STALLS_MS = (1, 3, 10, 300)
LEADS_US = (450, 400, 350, 300, 250, 200, 150, 100, 75, 50, 40, 30, 20, 15, 10, 5)   # order of full/none/part in PRB:LEAD
RESULT_NAME = {"OPEN": "OPEN", "CLOSE": "CLOSE", "RUN": "RUN", "WIDTH": "WIDTH", "LEAD": "LEAD", "STALL": "STALL",
               "CYCLE": "CYCLE", "GATE": "GATE"}


def encode(data):
    out = bytearray([0])
    index, code = 0, 1
    for b in data:
        if b:
            out.append(b)
            code += 1
            if code == 255:
                out[index] = code
                index = len(out)
                out.append(0)
                code = 1
        else:
            out[index] = code
            index = len(out)
            out.append(0)
            code = 1
    out[index] = code
    return bytes(out)


def decode(data):
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        i += 1
        if not code or i + code - 1 > len(data):
            raise ValueError("invalid COBS frame")
        out.extend(data[i:i + code - 1])
        i += code - 1
        if code < 255 and i < len(data):
            out.append(0)
    return bytes(out)


def fields(line):
    """key=value words of a reply line; the first word may carry a prefix (PRB:hold=1, COM:state=0)."""
    out = {}
    for word in line.split():
        if "=" in word:
            key, value = word.split("=", 1)
            out[key.rsplit(":", 1)[-1]] = value
    return out


class ProbeError(RuntimeError):
    pass


class Link:
    """The USB console, one command at a time. port: write(bytes), read(n) -> bytes (may be empty), close()."""

    def __init__(self, port, clock=time.monotonic, sleep=time.sleep):
        self.port, self.clock, self.sleep = port, clock, sleep
        self.raw = bytearray()
        self.log = []                 # every line in both directions: [seconds, "tx"|"rx", text]
        self.t0 = clock()

    def send(self, command):
        self.log.append([round(self.clock() - self.t0, 4), "tx", command])
        self.port.write(encode(bytes([2]) + command.encode()) + b"\0")

    def lines(self):
        """Reply lines that have arrived since the last call."""
        chunk = self.port.read(4096)
        if chunk:
            self.raw.extend(chunk)
        out = []
        while b"\0" in self.raw:
            frame, _, rest = bytes(self.raw).partition(b"\0")
            self.raw = bytearray(rest)
            if not frame:
                continue
            try:
                data = decode(frame)
            except ValueError:
                continue
            if len(data) < 2 or data[0] not in (4, 5):
                continue
            for text in data[1:].decode("utf-8", "replace").replace("\r", "").split("\n"):
                if text:
                    self.log.append([round(self.clock() - self.t0, 4), "rx", text])
                    out.append(text)
        return out

    def ask(self, command, prefixes, timeout=2.0):
        """Send; the first line that starts with one of the prefixes. A COM:ERR line or silence raises."""
        self.lines()
        self.send(command)
        end = self.clock() + timeout
        while True:
            for line in self.lines():
                if line.startswith(tuple(prefixes)):
                    return line
                if line.startswith("COM:ERR"):
                    raise ProbeError(f"{command}: {line}")
            if self.clock() >= end:
                raise ProbeError(f"{command}: no answer in {timeout} s")
            self.sleep(0.005)


def sequence_stream(quick, load):
    """(command, timeout_s) of the 1b bench steps, in the order of the plan."""
    pulses = 2_000_000 if quick else 1_000_000_000
    width_ms = 2000 if quick else 60000
    reps = 5 if quick else 200
    cycles = 20 if quick else 1000
    run_s = pulses / 150000 + 120       # random pulses leave at about 380 kpps; pauses on top
    steps = [("COM:PRB STREAM OPEN 0 1000", 10),
             (f"COM:PRB STREAM RUN 1 {pulses} 2000 0", run_s)]
    for pad in (0, 1, 2):
        steps.append((f"COM:PRB STREAM WIDTH 0 {pad} {11 + pad} {width_ms}", width_ms / 1000 + 30))
    steps.append((f"COM:PRB STREAM WIDTH 1 0 1 {width_ms}", width_ms / 1000 + 30))
    steps.append((f"COM:PRB STREAM LEAD {reps}", reps * 16 * 0.25 + 30))
    steps += [(f"COM:PRB STREAM STALL {ms} 0", ms / 1000 + 30) for ms in STALLS_MS]
    steps += [(f"COM:PRB STREAM STALL {ms} 1", 30) for ms in (1, 3, 10, 100)]
    steps += [(f"COM:PRB STREAM CYCLE {cycles} {mode}", cycles * 0.05 + 30) for mode in (0, 1, 2)]
    load_pulses = pulses // 10 if not quick else pulses
    steps.append((f"COM:PRB STREAM RUN 2 {load_pulses} 2000 {load}", load_pulses / 100000 + 180))
    steps.append(("COM:PRB STREAM CLOSE", 10))
    return steps


def sequence_eof(quick):
    reps = 5 if quick else 200
    pulses = 2_000_000 if quick else 50_000_000
    return [("COM:PRB STREAM OPEN 1 1000", 10),
            (f"COM:PRB STREAM LEAD {reps}", reps * 16 * 0.25 + 30),
            (f"COM:PRB STREAM RUN 3 {pulses} 2000 0", pulses / 150000 + 120),
            ("COM:PRB STREAM CLOSE", 10)]


def sequence_gate(quick):
    """Slow (4 ms timer cycle, delay in us over one cycle) then full speed (4 us cycle of two pulses, delay in 0.1 us)."""
    steps = []
    for speed in (0, 1):
        for latch in LATCHES:
            for kind in (1, 2, 3):
                for hold in ((1, 4) if speed else (2,)):
                    if speed:
                        reps, d1, dstep = (500 if quick else 20000), 40, 1
                        timeout = reps * 0.002 + 30
                    else:
                        reps, d1, dstep = (5 if quick else 82), 4000, 49
                        timeout = reps * (0.03 + 0.004 * (hold + 3)) + 30
                    steps.append((f"COM:PRB GATE {speed} {latch} {kind} {reps} {hold} 0 {d1} {dstep}", timeout))
    return steps


DOWN = {"panic": "COM:PRB STREAM PANIC REBOOT", "hang": "COM:PRB STREAM HANG REBOOT", "reset": "COM:PRB STREAM RESET REBOOT"}


def all_commands(quick=False, load=3):
    """Every command line this tool can send (for the test against the firmware parser)."""
    out = ["COM:PRB?", "COM:PRB ENTER", "COM:PRB EXIT", "COM:PRB RESULT?", "COM:PRB LAST?", "COM:PRB STREAM STOP",
           "COM:PRB STREAM OPEN 0 1000", "COM:PRB STREAM CLOSE"]
    out += [f"COM:PRB HIST? {t} {first}" for t in (0, 1) for first in (0, 16, 32, 48, 64)]
    out += [c for c, _ in sequence_stream(quick, load) + sequence_eof(quick) + sequence_gate(quick)]
    out += list(DOWN.values())
    return out


class Runner:
    def __init__(self, link, poll=0.2, connect=None, reboot_wait=4.0):
        self.link, self.poll, self.connect, self.reboot_wait = link, poll, connect, reboot_wait
        self.steps = []
        self.hold = False
        self.touched = False          # a probe command that changes something was sent
        self.entered_foreign = False

    def status(self):
        return fields(self.link.ask("COM:PRB?", ("PRB:hold=",)))

    def preflight(self):
        build = fields(self.link.ask("COM:BUILD?", ("BUILD:",)))
        got = (int(build.get("rev", 0)), int(build.get("build", 0)))
        if got < MIN_BUILD:
            raise ProbeError(f"firmware rev {got[0]} build {got[1]}: the probes need rev {MIN_BUILD[0]} build {MIN_BUILD[1]}")
        state = fields(self.link.ask("COM:STATUS", ("COM:state=",)))
        if state.get("state") != "0":
            raise ProbeError(f"board not in phase OFF (state={state.get('state')}): disarm first; nothing was sent to the probe")
        return {"rev": got[0], "build": got[1], "status": state}

    def enter(self):
        self.touched = True
        line = self.link.ask("COM:PRB ENTER", ("COM:ACCEPT kind=14", "COM:REJECT kind=14"), 3.0)
        if not line.startswith("COM:ACCEPT"):
            self.entered_foreign = True   # a hold that is not this run's, or not phase OFF any more
            raise ProbeError("COM:PRB ENTER rejected: " + line)
        self.hold = True

    def wait_idle(self, timeout):
        end = self.link.clock() + timeout
        while True:
            s = self.status()
            if s.get("busy") == "0":
                return s
            if self.link.clock() >= end:
                raise ProbeError("test still running")
            self.link.sleep(self.poll)

    def test(self, command, timeout):
        """One test: started, waited for, result read. Never raises for a test that answers ok=0."""
        step = {"command": command, "t": round(self.link.clock() - self.link.t0, 3), "ok": False}
        self.steps.append(step)
        try:
            step["start"] = self.link.ask(command, ("PRB:START",), 3.0)
            self.wait_idle(timeout)
            line = self.link.ask("COM:PRB RESULT?", ("PRB:",), 3.0)
            step["line"] = line
            name = line.split(" ", 1)[0][4:]
            step["test"] = name
            step["result"] = fields(line)
            wanted = RESULT_NAME.get(command.split()[2] if command.split()[1] == "STREAM" else command.split()[1])
            if name != wanted:
                raise ProbeError(f"result of another test: {line}")
            step["ok"] = step["result"].get("ok") == "1"
            if name == "WIDTH":
                step["hist"] = self.histogram()
            if name == "LEAD":
                step["leads_us"] = list(LEADS_US)
        except ProbeError as error:
            step["error"] = str(error)
            raise
        finally:
            step["seconds"] = round(self.link.clock() - self.link.t0 - step["t"], 3)
        return step

    def histogram(self):
        """Both histograms of the last width test: counts by width in 0.5 us samples (index 65: longer than 64)."""
        out = {}
        for kind, name in ((0, "high"), (1, "low")):
            bins = []
            for first in (0, 16, 32, 48, 64):
                f = fields(self.link.ask(f"COM:PRB HIST? {kind} {first}", ("PRB:HIST",)))
                bins += [int(v) for v in f["v"].split(",")]
            out[name] = bins[:66]
        return out

    def run(self, steps):
        """The tests in order. A test that is not ok does not end the run; one that does not answer does."""
        for command, timeout in steps:
            self.test(command, timeout)

    def down(self, kind):
        """A deliberate panic, hang or restart with the stream running; LAST? after the board is back."""
        if self.connect is None:
            raise ProbeError("no way to open the port again after the restart")
        self.test("COM:PRB STREAM OPEN 0 1000", 10)
        step = {"command": DOWN[kind], "t": round(self.link.clock() - self.link.t0, 3), "ok": False}
        self.steps.append(step)
        step["start"] = self.link.ask(DOWN[kind], ("PRB:START",), 3.0)
        self.hold = False                 # the restart ends it
        self.link.sleep(self.reboot_wait)
        try:
            self.link.port.close()
        except Exception:
            pass
        last_error = None
        for _ in range(20):
            try:
                self.link.port = self.connect()
                self.link.raw = bytearray()
                line = self.link.ask("COM:PRB LAST?", ("PRB:LAST",), 2.0)
                step["line"], step["result"] = line, fields(line)
                step["test"] = "LAST"
                # A plain restart does not pass the panic handler: only what the boot found is recorded.
                step["ok"] = step["result"].get("fresh") == "1" and (kind == "reset" or step["result"].get("ok") == "1")
                step["after"] = self.status()
                return step
            except (ProbeError, OSError) as error:
                last_error = error
                self.link.sleep(1.0)
        step["error"] = f"board not back: {last_error}"
        raise ProbeError(step["error"])

    def release(self):
        """Stop a running test, close the stream, give the hold back. Returns what could not be done."""
        problems = []
        if not self.touched:
            return problems           # refused before the probe was asked for anything
        try:
            s = self.status()
            if s.get("busy") != "0":
                self.link.ask("COM:PRB STREAM STOP", ("PRB:STOP",))
                s = self.wait_idle(30)
            if s.get("open") != "0":
                self.link.ask("COM:PRB STREAM CLOSE", ("PRB:START",))
                self.wait_idle(10)
        except ProbeError as error:
            problems.append(str(error))
        if self.hold:
            try:
                line = self.link.ask("COM:PRB EXIT", ("COM:ACCEPT kind=15", "COM:REJECT kind=15"), 3.0)
                if line.startswith("COM:ACCEPT"):
                    self.hold = False
                else:
                    problems.append("COM:PRB EXIT rejected: the hold stands, pads may still be driven")
            except ProbeError as error:
                problems.append(str(error))
        elif not problems and s.get("hold") != "0" and not self.entered_foreign:
            problems.append("the board still reports a hold")
        return problems


def execute(link, sequences, quick=False, load=3, reboot_ok=False, connect=None, poll=0.2, reboot_wait=4.0):
    """Runs the sequences; returns the result document. Nothing is sent for a reboot sequence without reboot_ok."""
    for name in sequences:
        if name in DOWN and not reboot_ok:
            raise ProbeError(f"sequence {name} restarts the board: give --reboot-ok")
        if name not in DOWN and name not in ("stream", "eof", "gate"):
            raise ProbeError(f"unknown sequence {name}")
    runner = Runner(link, poll, connect, reboot_wait)
    result = {"tool": "r14_probe", "version": TOOL_VERSION, "sequences": list(sequences), "quick": bool(quick), "load": load,
              "error": None, "release": [], "steps": runner.steps, "pass": False}
    try:
        try:
            result["board"] = runner.preflight()
            for name in sequences:
                if not runner.hold:
                    runner.enter()
                if name == "stream":
                    runner.run(sequence_stream(quick, load))
                elif name == "eof":
                    runner.run(sequence_eof(quick))
                elif name == "gate":
                    runner.run(sequence_gate(quick))
                else:
                    runner.down(name)
        except ProbeError as error:
            result["error"] = str(error)
        except KeyboardInterrupt:
            result["error"] = "interrupted"
    finally:
        result["release"] = runner.release()
    result["pass"] = (result["error"] is None and not result["release"] and bool(runner.steps)
                      and all(step["ok"] for step in runner.steps))
    result["log"] = link.log
    return result


def open_port(name):
    import serial      # here: the tests of this tool run without the module and without a port
    s = serial.Serial(port=None, baudrate=115200, timeout=0.02, write_timeout=0.5)
    s.port = name
    s.dtr = True
    s.rts = False
    s.open()
    return s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="USB console of the board, e.g. COM10")
    ap.add_argument("--out", help="result file (JSON)")
    ap.add_argument("--seq", action="append", choices=["stream", "eof", "gate", "panic", "hang", "reset"],
                    help="sequence to run; may be given more than once (default: stream gate)")
    ap.add_argument("--quick", action="store_true", help="short tests: a smoke run, not the acceptance run")
    ap.add_argument("--load", type=int, default=3, choices=range(8),
                    help="load mask of the run under load: 1 settings-store writes, 2 console output, "
                         "4 Ethernet traffic made by the operator (recorded only). Default 3")
    ap.add_argument("--reboot-ok", action="store_true", help="allow the sequences that restart the board")
    ap.add_argument("--list", action="store_true", help="print the commands of the chosen sequences and exit; no port is opened")
    args = ap.parse_args(argv)
    sequences = args.seq or ["stream", "gate"]
    if args.list:
        for name in sequences:
            steps = (sequence_stream(args.quick, args.load) if name == "stream" else sequence_eof(args.quick) if name == "eof"
                     else sequence_gate(args.quick) if name == "gate" else [("COM:PRB STREAM OPEN 0 1000", 10), (DOWN[name], 30)])
            for command, timeout in steps:
                print(f"{name:7s} {timeout:8.0f} s  {command}")
        return 0
    if not args.port or not args.out:
        ap.error("--port and --out are required")
    started = time.strftime("%Y-%m-%dT%H:%M:%S")
    try:
        link = Link(open_port(args.port))
    except Exception as error:
        print(f"port: {error}", file=sys.stderr)
        return 2
    try:
        result = execute(link, sequences, args.quick, args.load, args.reboot_ok, lambda: open_port(args.port))
    except ProbeError as error:
        print(error, file=sys.stderr)
        return 2
    finally:
        try:
            link.port.close()
        except Exception:
            pass
    result["started"], result["port"] = started, args.port
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=1)
    for step in result["steps"]:
        print(("ok   " if step["ok"] else "FAIL ") + step.get("line", step.get("error", step["command"])))
    for problem in result["release"]:
        print("RELEASE: " + problem, file=sys.stderr)
    if result["error"]:
        print("ERROR: " + result["error"], file=sys.stderr)
        return 2 if not result["steps"] else 1
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
