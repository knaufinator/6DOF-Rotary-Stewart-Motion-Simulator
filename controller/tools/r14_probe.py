"""Stage-1 probes of the 500 kpps plan (PLAN-500K.md 1a to 1d) on an R14 board with rev 11 build 6 or later.

The sequences stream, eof, gate, panic, hang and reset make no motion: the firmware grants them only in
phase OFF with the engine stopped and drives only the module pads IO3, IO45 and IO46, which connect to
nothing on the board. The sequences width (rev 11 build 5) and burst (build 10) MOVE THE DRIVES; see below.
This tool takes the hold
(COM:PRB ENTER), runs the tests of the chosen sequences one after the other, and gives the hold back
(stream closed, COM:PRB EXIT) also when a test fails, times out or the run is interrupted. Every test
answers with one line "PRB:<TEST> key=value ..."; all of them go into the result file (--out, JSON).

Sequences:
  stream   1b: open, 10^9 random pulses counted at every pause, width histograms (three pads random,
           then the seam pattern and the dense one at 500 kpps, where every low is 1.0 us and one
           repeated or dropped sample shows), lead measurement, renderer stalls 1/3/10/300 ms and
           interrupts-off stalls, stop/start/reset cycles, the counted run again under load, close.
           In every result line dma= is the raw event word of the DMA and udf= its two FIFO-underflow
           bits; only udf counts against a test: a result with udf other than 0 fails here whatever
           its ok= says (the S1 tests of build 14 also fail it on the board).
  eof      1b with the end-of-frame flag on every data block (firmware option 1): lead and a short run.
           Whether the stream runs at all with that flag is one of the things this measures.
  gate     1c: every latch option (immediate, TEZ, TEP, TEA, TEB) x transition type (release, forced
           high, high then release), slow and at full speed.
  panic, hang, reset
           1b step 4: the board is brought down on purpose while the stream runs and restarts.
           Never part of another sequence; each needs --reboot-ok. Passes only on a measurement:
           the pad counters read in the panic handler (panic, hang) and again at the next boot
           (all three; a plain restart has no other reading), nothing counted past what was linked,
           nothing still counting, and the three pads released by that boot (rel=1 en_now=0).
           A record with judged=0 is reported as recorded, not judged, and does not pass.

Stage S1 of the stream engine (DESIGN-STREAM-ENGINE.md 6; rev 11 build 14). No motion either: the same
three free pads, the same hold. Each opens the stream for itself and closes it.
Item S1.1 of the design (the 10^9 pulse run again, under load) is not one of these: it is the sequence
stream at its full length with --load 3 (the default), so the acceptance run of S1 is
  --seq stream --seq s1 --seq addr --seq live      (without --quick).
The result says for every item S1.1 to S1.9 what this run showed (s1.items: pass, fail, not run,
quick = ran short and was ok, which is no pass of the item).
  walk     S1.2: every LCD line on pad 0 in turn, five pulses on each memory bit alone: which bit a line
           plays (order=0: its own; 1: the bit of the other byte, then run the S1 sequences with
           --swap-bytes and this one must read order=0).
  lead     S1.5: the lead measurement with blocks of 500 and of 2000 words, without and with the
           end-of-frame flag.
  skew     S1.9: two LCD lines high in the same word, both captured (12.5 ns a tick): the same line on
           both pads first (the input paths alone), then lines 1 and 7 and lines 0 and 5 both ways round
           (one byte of the word), then lines 1 and 9 and lines 0 and 11 both ways round (one line in
           each byte: the skew across the byte boundary, which the engine has between its six STEP
           lines 0-5 and its DIR lines 6-11).
  render   S1.8: six lanes rendered in the esp_timer task, alone and beside a stand-in for the track
           tick (--tick-us, default 150 us every 500 us): the worst block under 150 us, more than 1024
           bytes of that task's stack never used. Two cases, both printed: as the design wrote it
           (six lanes of 250 pulses a block, item "S1.8-as-written") and the hard case (six different
           counts, RENDER variant 8), which is the verdict of S1.8.
  under    S1.7: the chain is made to run out again and again with the direction turning at random; a
           gated counter counts DIR edges inside setup or hold of a STEP. The control comes first
           (idle buffers that keep their first word, as the stage-1 probe had: it must count some),
           then 10000 underruns with the two idle buffers of the design (it must count none).
  stops    S1.4: 10000 hard stops at a random phase with the bound narrowed by the descriptor address
           (the last pulse within 700 us: 100 lead, the block playing, 100 settle), then 10000 with
           the time bound alone (within 2700 us: the guard more). Every stop must find a chain live
           (none=0) and clear a block or more (cleared=min,max with min above 0); this tool checks
           those two itself as well. design=600,<stops above 600 us> is reported, not judged.
  addr     S1.3: 10^9 dense pulses with the descriptor address read at every service (about 35 min).
           Ends at the first disagreement of address and time bound; fails also when the address
           was not seen for the blocks (addr_miss).
  live     S1.6: one chain live for --live-s seconds (default 28800, 8 h) with dense, low and random
           sections; one entry, no bound fault, the address never moving against the timer. Ends
           at the first disagreement of address and time bound.
  s1       walk lead skew render under stops, in this order (35 to 45 min by the counts of the tests;
           not timed on a board yet); addr and live are asked for by name.
A walk that is not ok ends the run there: with the lines out of order every later S1 test would
measure another line than it names. The other tests of a run go on after one that is not ok.
While a test of an S1 sequence runs, the status polls go into the log in full for the first 60 s
and then once in 10 s (log_thinned in the result counts the rest), and the result so far is written
to <out>.partial after every test and every 5 min (removed when the run ends and <out> is written):
an 8 h live run that ends with the PC or the port lost leaves that file.


Drive-facing sequences. They move arms, need --motion-ok (the owner at the bench, the arms at the
reference) and are never mixed with the sequences above in one run:
  width    1a: "out narrow, back wide". Per rate (--rates, default 50000 100000 200000 pulses/s) and
           cycle (--cycles): reference, COM:WIDTH 1, a stroke of 1389 pulses (2 deg) out on every arm of
           --mask as a pose step under COM:TUNE with the window at 1389, a dwell, COM:STOP (held, counts
           exact), reference at the far end, COM:WIDTH 2, the same stroke back, COM:STOP, reference.
           The firmware changes the width only in phase OFF with every count 0, hence the reference
           at the far end: from then on the host alone carries "1389 out", and a run that ends
           between the two strokes leaves the arms 2 deg from home (result: away=true).
           The pose rate limit (COM:RATEMAX?) must already allow the rate; this tool does not raise it.
  burst    1d: COM:BURST OPEN, axis-0 reference, arm, then --burst-runs runs of
           COM:BURST n reps period_ms sym [alt [hold_ms]]: n pulses at 500 kHz on STEP0, counted on
           the pad, booked only if exactly n, each followed by the way back on the engine. Build 12:
           n up to 2000 (2.88 deg of the arm) and --burst-hold MS, the rest at the booked count
           before the way back (2..2000 ms; the board's 2 ms when not given). The run ends
           disarmed with done == reps, or in a fault with the count (BURST:FAULT). The board reads
           DIR0 before every burst and does the lead step again if it stands the other way
           (relead counts these; BURST_DIR_NOT_SET after 8 in one repeat). The board takes
           several of its 5 ms ticks per burst, so a short period_ms is not the period it runs at:
           the tool waits as long as bursts keep being counted (no burst for period_ms + hold + 5 s ends
           the run) and reports the period it saw (period_ms_measured, host clock, 50 ms polls).

--quick shortens every test (a smoke run of the tool chain, not the acceptance run).
Exit status: 0 every test ok, 1 a test not ok, 2 the run could not be made.
"""

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))   # r14_gear next to this tool
import r14_gear   # build 31: pulses per degree of the board  # noqa: E402
import argparse
import os
import json
import sys
import time

TOOL_VERSION = 1
MIN_BUILD = (11, 6)                  # WIDTH mode 2, dma=/udf=, the verdict of LAST?
MIN_BUILD_MOTION = (11, 5)           # COM:WIDTH, COM:BURST
MIN_BUILD_BURST = (11, 10)           # DIR0 read before every burst (builds 5 to 9 can send one the wrong way)
MIN_BUILD_BURST_LONG = (11, 12)      # n above 200, hold_ms
MIN_BUILD_PADS = (11, 13)            # COM:PADSEL / COM:PADS? / COM:PADREC?: STEP pin counters of axes 1-5
MIN_BUILD_S1 = (11, 14)              # WALK ADDR STOPS LIVE UNDER RENDER SKEW, OPEN with a block size
MIN_BUILD_S7 = (11, 17)              # OPEN options 8 and 16, STOPS modes 4 5 8 9, COM:PRB MORE?
MIN_BUILD_S19 = (11, 19)             # RENDER with a load of core 1, STOPS mode +16
S1 = ("walk", "lead", "skew", "render", "under", "stops", "addr", "live")
# Design stage S7, the renderer on core 1 (OPEN option 8). render1, under1, stops1: the S1 tests of
# those names with it. xstops0, xstops1: hard stops from a timer interrupt on core 0 and from a task
# on core 1, renderer on core 0 and on core 1. xctl: the control of both (a block is linked without
# the look at the hand-off; each test is ok when it shows blocks linked behind a stop).
S7 = ("render1", "under1", "stops1", "xstops0", "xstops1", "xctl")
# Build 19. load0, load1: RENDER (both cases) with core 1 loaded, a task above the render task that
# burns --tick-us every 500 us; renderer on core 0 (the load cannot reach it: the control) and on
# core 1. The stand-in for the track tick of render and render1 runs in the esp_timer task of core
# 0: it never interrupts a block rendered there and does not load core 1. sixstops0, sixstops1: hard
# stops while six lanes of different counts run and turn (STOPS mode +16), in every way to stop.
S19 = ("load0", "load1", "sixstops0", "sixstops1")
SIX = 16
CORE1, NO_RECHECK = 8, 16
S1_SHORT = S1[:6]                    # what the name s1 stands for
LIVE_S = 28800
SKEW_PAIRS = ((1, 1), (1, 7), (7, 1), (0, 5), (5, 0), (1, 9), (9, 1), (0, 11), (11, 0))   # from the sixth on: across the byte boundary
LOG_FULL_S = 60                      # S1 tests: every status poll is logged this long,
LOG_EVERY_S = 10                     # then one in this many seconds
CHECKPOINT_S = 300                   # the result so far is handed out this often while a test runs
# The pass items of the design (6, S1) and the sequence that measures each.
S1_ITEMS = (("S1.1", "stream"), ("S1.2", "walk"), ("S1.3", "addr"), ("S1.4", "stops"), ("S1.5", "lead"), ("S1.6", "live"),
            ("S1.7", "under"), ("S1.8", "render"), ("S1.9", "skew"))
TICK_US = 150
PIN_UNREAD = 2147483647              # a pin count the firmware could not read
MOTION = ("width", "burst")
STROKE = 1389                        # 2 deg at 694.4445 pulses/deg (gear 2); build 31: 1 deg at gear 1 (pulses, the safe way)
PPD = None                           # FIX_GUARD: no figure of its own; set from the board (r14_gear.from_board) before any use
RATES = (50000, 100000, 200000)
OFF, ARMED, FAULT, TRACKING, HELD, BURST_RUN = "0", "4", "6", "7", "9", "10"
# The firmware bounds of a burst run (R14CommissionModel.h burst_bounds).
BURST_MAX, BURST_REPS_MAX, BURST_SYM_MAX, BURST_LOOPS_MAX, BURST_AVG_MAX, BURST_PERIOD_MAX_MS = 2000, 10000, 40, 1023, 50000, 10000
BURST_MAX_OLD = 200                  # builds before 12
BURST_HOLD_MIN_MS, BURST_HOLD_MAX_MS = 2, 2000
BURST_WALK_MAX = 10000               # one way only: the lead steps and bursts stay inside the window
EVENTS = ("BURST:FAULT", "COM:HELD", "COM:REJECT kind=8 ", "COM:REJECT kind=3 ")
EXTRA = ("PRB:RHIST", "PRB:ROVER", "PRB:RLINES", "PRB:RUNX")   # build 16: lines a test sends before its result
LATCHES = (0, 1, 2, 4, 8)            # immediate, TEZ, TEP, TEA, TEB
STALLS_MS = (1, 3, 10, 300)
LEADS_US = (450, 400, 350, 300, 250, 200, 150, 100, 75, 50, 40, 30, 20, 15, 10, 5)   # order of full/none/part in PRB:LEAD
RESULT_NAME = {"OPEN": "OPEN", "CLOSE": "CLOSE", "RUN": "RUN", "WIDTH": "WIDTH", "LEAD": "LEAD", "STALL": "STALL",
               "CYCLE": "CYCLE", "GATE": "GATE", "WALK": "WALK", "ADDR": "ADDR", "STOPS": "STOPS", "LIVE": "LIVE",
               "UNDER": "UNDER", "RENDER": "RENDER", "SKEW": "SKEW"}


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
        self.events = []              # lines nobody asked for that a run must not miss (EVENTS)
        self.bad_frames = 0           # frames that did not decode
        self.repeats = 0              # queries sent again after a silence (ask(tries > 1))
        self.other_frames = 0         # frames that decoded but are no reply line (not type 4/5, or under 2 bytes)
        self.board_start = self.board_end = None   # COM:LINK? after connecting and at the end (main)
        self.after_repeat = []        # COM:LINK? right after every query that had to be sent again
        self.no_link = False          # the board refused COM:LINK? (before build 11): not asked again
        self.quiet = False            # status polls (COM:PRB? and its answer) are counted, not logged
        self.thinned = 0              # log entries left out that way
        self.t0 = clock()

    def send(self, command):
        if self.quiet and command == "COM:PRB?":
            self.thinned += 1
        else:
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
                self.bad_frames += 1
                continue
            if len(data) < 2 or data[0] not in (4, 5):
                self.other_frames += 1
                continue
            for text in data[1:].decode("utf-8", "replace").replace("\r", "").split("\n"):
                if text:
                    if self.quiet and text.startswith("PRB:hold="):
                        self.thinned += 1
                    else:
                        self.log.append([round(self.clock() - self.t0, 4), "rx", text])
                    if text.startswith(EVENTS):
                        self.events.append(text)
                    out.append(text)
        return out

    def ask(self, command, prefixes, timeout=2.0, tries=1):
        """Send; the first line that starts with one of the prefixes. A COM:ERR line or silence raises.
        tries > 1 only for a query that changes nothing: after a silence it is sent again (measured on
        build 10: about one COM:PRB? in 7000 stays unanswered while the next one is answered at once).
        Whenever it had to be sent again, the board's link counters are read and kept (after_repeat)."""
        before = self.repeats
        try:
            return self._ask(command, prefixes, timeout, tries)
        finally:
            if self.repeats != before and command != "COM:LINK?":
                t = round(self.clock() - self.t0, 4)
                self.after_repeat.append({"t": t, "command": command, "link": self.board_link()})

    def _ask(self, command, prefixes, timeout, tries):
        self.lines()
        for left in range(tries - 1, -1, -1):
            self.send(command)
            end = self.clock() + timeout
            while True:
                for line in self.lines():
                    if line.startswith(tuple(prefixes)):
                        return line
                    if line.startswith("COM:ERR"):
                        raise ProbeError(f"{command}: {line}")
                if self.clock() >= end:
                    break
                self.sleep(0.005)
            if left:
                self.repeats += 1
        raise ProbeError(f"{command}: no answer in {timeout} s" + (f", {tries} times" if tries > 1 else ""))

    def board_link(self):
        """COM:LINK? (rev 11 build 11) as ints: the board's own count of console frames in, out, skipped and
        cut short. None from a board that does not know the command or does not answer."""
        if self.no_link:
            return None
        try:
            return {key: int(value) for key, value in fields(self.ask("COM:LINK?", ("LINK:",), 0.5, tries=3)).items()}
        except (ProbeError, ValueError, OSError) as error:
            self.no_link = "COM:ERR" in str(error)   # a late COM:ERR of a repeat would fail the next query
            return None

    def report(self):
        """The "link" object of a result document."""
        return {"bad_frames": self.bad_frames, "repeats": self.repeats, "other_frames": self.other_frames,
                "board_start": self.board_start, "board_end": self.board_end, "after_repeat": self.after_repeat}


def sequence_stream(quick, load):
    """(command, timeout_s) of the 1b bench steps, in the order of the plan."""
    pulses = 2_000_000 if quick else 1_000_000_000
    width_ms = 2000 if quick else 60000
    reps = 5 if quick else 200
    cycles = 20 if quick else 1000
    run_s = pulses / 150000 + 120       # random pulses leave at about 380 kpps; pauses on top
    steps = [("COM:PRB STREAM OPEN 0 2000", 10),
             (f"COM:PRB STREAM RUN 1 {pulses} 2000 0", run_s)]
    for pad in (0, 1, 2):
        steps.append((f"COM:PRB STREAM WIDTH 0 {pad} {11 + pad} {width_ms}", width_ms / 1000 + 30))
    steps.append((f"COM:PRB STREAM WIDTH 1 0 1 {width_ms}", width_ms / 1000 + 30))
    steps.append((f"COM:PRB STREAM WIDTH 2 0 1 {width_ms}", width_ms / 1000 + 30))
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
    return [("COM:PRB STREAM OPEN 1 2000", 10),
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


def sequence_s1(name, quick, swap=False, live_s=LIVE_S, tick_us=TICK_US):
    """(command, timeout_s) of one S1 sequence. swap: option 4 of OPEN (the two bytes of a word swapped) in all of them."""
    plain, eof = (4 if swap else 0), (5 if swap else 1)
    close = ("COM:PRB STREAM CLOSE", 10)
    if name == "walk":
        reps = 1 if quick else 3
        return [(f"COM:PRB STREAM OPEN {plain} 2000", 10), (f"COM:PRB STREAM WALK {reps}", reps * 10 + 30), close]
    if name == "lead":
        reps = 5 if quick else 200
        steps = []
        for words in (500, 2000):
            for options in (plain, eof):
                steps += [(f"COM:PRB STREAM OPEN {options} 2000 {words}", 10), (f"COM:PRB STREAM LEAD {reps}", reps * 16 * 0.5 + 30), close]
        return steps
    if name == "skew":
        n = 20 if quick else 1000
        return ([(f"COM:PRB STREAM OPEN {plain} 2000", 10)] + [(f"COM:PRB STREAM SKEW {a} {b} {n}", n * 0.1 + 30) for a, b in SKEW_PAIRS]
                + [close])
    if name == "render":
        ms = 2000 if quick else 60000
        return [(f"COM:PRB STREAM OPEN {plain} 2000", 10), (f"COM:PRB STREAM RENDER {ms} 0", ms / 1000 + 30),
                (f"COM:PRB STREAM RENDER {ms} {tick_us}", ms / 1000 + 30),
                (f"COM:PRB STREAM RENDER {ms} 0 8", ms / 1000 + 30), (f"COM:PRB STREAM RENDER {ms} {tick_us} 8", ms / 1000 + 30), close]
    if name == "under":
        control, n = (20, 50) if quick else (200, 10000)
        return [(f"COM:PRB STREAM OPEN {plain} 2000", 10), (f"COM:PRB STREAM UNDER {control} 1 1", control * 0.1 + 60),
                (f"COM:PRB STREAM UNDER {n} 0 2", n * 0.1 + 60), close]
    if name == "stops":
        n = 50 if quick else 10000
        return [(f"COM:PRB STREAM OPEN {eof} 2000", 10), (f"COM:PRB STREAM STOPS {n} 1 1", n * 0.05 + 30),
                (f"COM:PRB STREAM STOPS {n} 0 2", n * 0.05 + 30), close]
    if name == "addr":
        pulses = 2_000_000 if quick else 1_000_000_000
        return [(f"COM:PRB STREAM OPEN {eof} 2000", 10), (f"COM:PRB STREAM ADDR {pulses} 2000", pulses / 400000 + 120), close]
    if name == "live":
        seconds = 5 if quick else live_s
        return [(f"COM:PRB STREAM OPEN {eof} 2000", 10), (f"COM:PRB STREAM LIVE {seconds} 1", seconds + 60), close]
    raise ProbeError(f"unknown sequence {name}")


def sequence_s7(name, quick, swap=False, tick_us=TICK_US):
    """(command, timeout_s) of one S7 sequence."""
    plain, eof = (4 if swap else 0), (5 if swap else 1)
    close = ("COM:PRB STREAM CLOSE", 10)
    if name in ("render1", "under1", "stops1"):
        steps = sequence_s1(name[:-1], quick, swap, LIVE_S, tick_us)
        options = int(steps[0][0].split()[3]) | CORE1
        return [(f"COM:PRB STREAM OPEN {options} 2000", 10)] + steps[1:]
    if name in ("xstops0", "xstops1"):
        n = 50 if quick else 5000
        options = eof | (CORE1 if name == "xstops1" else 0)
        return ([(f"COM:PRB STREAM OPEN {options} 2000", 10)]
                + [(f"COM:PRB STREAM STOPS {n} {mode} {seed}", n * 0.05 + 30) for mode, seed in ((5, 3), (9, 4), (4, 5), (8, 6))] + [close])
    if name == "xctl":
        n = 50 if quick else 2000
        steps = []
        for options, mode in ((eof | NO_RECHECK, 5), (eof | NO_RECHECK | CORE1, 5), (eof | NO_RECHECK | CORE1, 9)):
            steps += [(f"COM:PRB STREAM OPEN {options} 2000", 10), (f"COM:PRB STREAM STOPS {n} {mode} 7", n * 0.05 + 30), close]
        return steps
    raise ProbeError(f"unknown sequence {name}")


def sequence_s19(name, quick, swap=False, tick_us=TICK_US):
    """(command, timeout_s) of one sequence of build 19."""
    plain, eof = (4 if swap else 0), (5 if swap else 1)
    close = ("COM:PRB STREAM CLOSE", 10)
    core = CORE1 if name.endswith("1") else 0
    if name in ("load0", "load1"):
        ms = 2000 if quick else 60000
        return [(f"COM:PRB STREAM OPEN {plain | core} 2000", 10), (f"COM:PRB STREAM RENDER {ms} 0 0 {tick_us}", ms / 1000 + 30),
                (f"COM:PRB STREAM RENDER {ms} 0 8 {tick_us}", ms / 1000 + 30), close]
    if name in ("sixstops0", "sixstops1"):
        n = 50 if quick else 5000
        return ([(f"COM:PRB STREAM OPEN {eof | core} 2000", 10)]
                + [(f"COM:PRB STREAM STOPS {n} {SIX | mode} {seed}", n * 0.05 + 30) for mode, seed in ((1, 11), (0, 12), (5, 13), (9, 14))] + [close])
    raise ProbeError(f"unknown sequence {name}")


def render_case(command):
    """Which case of S1.8 a RENDER command is: "written", "hard", "other"; None: not a RENDER."""
    parts = command.split()
    if len(parts) < 5 or parts[2] != "RENDER":
        return None
    variant = int(parts[5]) if len(parts) > 5 else 0
    return "written" if variant == 0 else "hard" if variant == 8 else "other"


def expand(sequences):
    """The name s1 stands for its short sequences."""
    out = []
    for name in sequences:
        out += list(S1_SHORT) if name == "s1" else [name]
    return out


DOWN = {"panic": "COM:PRB STREAM PANIC REBOOT", "hang": "COM:PRB STREAM HANG REBOOT", "reset": "COM:PRB STREAM RESET REBOOT"}


def all_commands(quick=False, load=3):
    """Every command line this tool can send (for the test against the firmware parser)."""
    out = ["COM:PRB?", "COM:PRB ENTER", "COM:PRB EXIT", "COM:PRB RESULT?", "COM:PRB LAST?", "COM:PRB STREAM STOP",
           "COM:PRB STREAM OPEN 0 2000", "COM:PRB STREAM CLOSE"]
    out += [f"COM:PRB HIST? {t} {first}" for t in (0, 1) for first in (0, 16, 32, 48, 64)]
    out += [c for c, _ in sequence_stream(quick, load) + sequence_eof(quick) + sequence_gate(quick)]
    out += list(DOWN.values())
    for swap in (False, True):
        for name in S1:
            out += [c for c, _ in sequence_s1(name, quick, swap, LIVE_S, 0 if quick else 300)]
        for name in S7:
            out += [c for c, _ in sequence_s7(name, quick, swap, 0 if quick else 300)]
        for name in S19:
            out += [c for c, _ in sequence_s19(name, quick, swap, 0 if quick else 300)]
    out.append("COM:PRB MORE?")
    return out


def refuse(name, result):
    """What this tool holds against a result line whatever its ok= says; None: nothing.
    udf: the FIFO-underflow bits of the DMA (the stream ran empty), in every test that prints them.
    STOPS: a stop that found no chain live, or one that cleared no block, stopped nothing."""
    try:
        if "udf" in result and int(result["udf"], 16) != 0:
            return "FIFO underflow (udf=" + result["udf"] + ")"
        if name == "STOPS":
            if int(result.get("none", "0")) != 0:
                return "stops that found no chain live (none=" + result["none"] + ")"
            if "cleared" in result and int(result["cleared"].split(",")[0]) < 1:
                return "a stop cleared no block (cleared=" + result["cleared"] + ")"
    except ValueError:
        return "a field of the result does not read as a number"
    return None


def s1_items(sequences, steps, quick, load, live_s, error):
    """For every pass item of the design what this run showed: "pass", "fail", "not run", "quick"
    (every test of it ran and was ok, but short: --quick, a load other than 3 for S1.1, a live run
    under 8 h; no pass of the item), or, in the result so far only, "running"."""
    out = {}
    for item, name in S1_ITEMS:
        mine = [step for step in steps if step.get("sequence") == name]
        if name not in sequences or not mine:
            out[item] = "not run"
            continue
        if name in S1:
            wanted = len(sequence_s1(name, quick, False, live_s, TICK_US))
        else:
            wanted = len(sequence_stream(quick, load))
        if "status" in mine[-1] and "error" not in mine[-1] and all(step["ok"] for step in mine[:-1]):
            out[item] = "running"
        elif not all(step["ok"] for step in mine):
            out[item] = "fail"
        elif len(mine) < wanted:
            out[item] = "fail" if error else "not run"
        elif quick or (name == "stream" and load != 3) or (name == "live" and live_s < LIVE_S):
            out[item] = "quick"
        else:
            out[item] = "pass"
        if name == "render":
            # Two cases: the hard one is the verdict of S1.8, the one the design wrote is kept beside it.
            whole, plan = out[item], [c for c, _ in sequence_s1(name, quick, False, live_s, TICK_US)]
            for key, case in ((item, "hard"), (item + "-as-written", "written")):
                ran = [step for step in mine if render_case(step["command"]) == case]
                wanted = sum(1 for c in plan if render_case(c) == case)
                if whole == "running" or not wanted:
                    out[key] = whole
                elif not all(step["ok"] for step in ran):
                    out[key] = "fail"
                elif len(ran) < wanted:
                    out[key] = "fail" if error and whole == "fail" and not ran else "not run"
                else:
                    out[key] = "quick" if quick else "pass"
            if whole == "fail" and "fail" not in (out[item], out[item + "-as-written"]):
                out[item] = "fail"            # OPEN or CLOSE failed: no case stands
    return out


class Runner:
    def __init__(self, link, poll=0.2, connect=None, reboot_wait=4.0):
        self.link, self.poll, self.connect, self.reboot_wait = link, poll, connect, reboot_wait
        self.steps = []
        self.hold = False
        self.touched = False          # a probe command that changes something was sent
        self.entered_foreign = False
        self.sequence = None          # the sequence the next tests belong to (kept in every step)
        self.thin = False             # S1: the status polls of a long wait are thinned in the log
        self.checkpoint = None        # called after every test and every CHECKPOINT_S of a wait
        self.running = None           # the step a test is waited for, for its last status
        self.more = False             # build 17: COM:PRB MORE? is asked behind every result

    def status(self):
        return fields(self.link.ask("COM:PRB?", ("PRB:hold=",), tries=3))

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
        start = self.link.clock()
        end, logged, saved = start + timeout, start, start
        try:
            while True:
                now = self.link.clock()
                if self.thin and now - start >= LOG_FULL_S:
                    self.link.quiet = now - logged < LOG_EVERY_S
                if not self.link.quiet:
                    logged = now
                s = self.status()
                if self.running is not None:
                    self.running["status"] = s        # the last one: done= and of= of a test that never ended
                if s.get("busy") == "0":
                    return s
                if self.link.clock() >= end:
                    raise ProbeError("test still running")
                if self.checkpoint and now - saved >= CHECKPOINT_S:
                    saved = now
                    self.checkpoint()
                self.link.sleep(self.poll)
        finally:
            self.link.quiet = False

    def test(self, command, timeout):
        """One test: started, waited for, result read. Never raises for a test that answers ok=0."""
        step = {"command": command, "t": round(self.link.clock() - self.link.t0, 3), "ok": False}
        if self.sequence:
            step["sequence"] = self.sequence
        self.steps.append(step)
        mark = len(self.link.log)
        try:
            step["start"] = self.link.ask(command, ("PRB:START",), 3.0)
            self.running = step
            try:
                self.wait_idle(timeout)
            finally:
                self.running = None           # the last status stays in the step of a test that did not end
            step.pop("status", None)
            line = self.link.ask("COM:PRB RESULT?", ("PRB:",), 3.0)
            step["line"] = line
            name = line.split(" ", 1)[0][4:]
            step["test"] = name
            step["result"] = fields(line)
            if self.more:
                step["more"] = fields(self.link.ask("COM:PRB MORE?", ("PRB:MORE",), 3.0))
            wanted = RESULT_NAME.get(command.split()[2] if command.split()[1] == "STREAM" else command.split()[1])
            if name != wanted:
                raise ProbeError(f"result of another test: {line}")
            step["ok"] = step["result"].get("ok") == "1"
            extra = [text for t, way, text in self.link.log[mark:] if way == "rx" and text.startswith(EXTRA)]
            if extra:
                step["extra"] = extra     # build 16: the lines a test sends before its result
            why = refuse(name, step["result"])
            if why:
                step["ok"] = False
                step["note"] = why
            if name == "WIDTH":
                step["hist"] = self.histogram()
            if name == "LEAD":
                step["leads_us"] = list(LEADS_US)
        except ProbeError as error:
            step["error"] = str(error)
            raise
        finally:
            step["seconds"] = round(self.link.clock() - self.link.t0 - step["t"], 3)
            if self.checkpoint:
                self.checkpoint()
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
        """The tests in order. A test that is not ok does not end the run; one that does not answer does,
        and so does a WALK that is not ok: every later S1 test names LCD lines, and with the lines out
        of order it would measure another line than it says."""
        for command, timeout in steps:
            step = self.test(command, timeout)
            if step.get("test") == "WALK" and not step["ok"]:
                raise ProbeError("WALK not ok (order=" + str(step["result"].get("order")) + "): the LCD lines are not where the S1 "
                                 "tests take them to be; the later tests were not run"
                                 + (" (order=1: run again with --swap-bytes)" if step["result"].get("order") == "1" else ""))

    def down(self, kind):
        """A deliberate panic, hang or restart with the stream running; LAST? after the board is back."""
        if self.connect is None:
            raise ProbeError("no way to open the port again after the restart")
        self.test("COM:PRB STREAM OPEN 0 2000", 10)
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
                # The verdict is the firmware's (judge_down, R14ProbeModel.h), for all three kinds.
                # A record of this restart is not a measurement by itself: judged=1 says the pad
                # counters were read (in the panic handler, or at the boot for a plain restart).
                r = step["result"]
                step["judged"] = r.get("judged") == "1"
                step["pads_released"] = r.get("rel") == "1" and r.get("en_now") == "0"
                step["ok"] = r.get("fresh") == "1" and r.get("ok") == "1" and step["judged"] and step["pads_released"]
                if r.get("fresh") == "1" and not step["judged"]:
                    step["note"] = "recorded, not judged: the pad counters were not readable for this restart"
                elif r.get("fresh") == "1" and not step["pads_released"]:
                    step["note"] = f"the probe pads were not released at the boot (rel={r.get('rel')} en_now={r.get('en_now')})"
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


def execute(link, sequences, quick=False, load=3, reboot_ok=False, connect=None, poll=0.2, reboot_wait=4.0, swap=False,
            live_s=LIVE_S, tick_us=TICK_US, checkpoint=None):
    """Runs the sequences; returns the result document. Nothing is sent for a reboot sequence without reboot_ok.
    checkpoint(document): called with the result so far ("partial": true) after every test and every
    CHECKPOINT_S while one runs."""
    sequences = expand(sequences)
    for name in sequences:
        if name in MOTION:
            raise ProbeError(f"sequence {name} moves the drives: it runs alone (execute_motion), not with the pad probes")
        if name in DOWN and not reboot_ok:
            raise ProbeError(f"sequence {name} restarts the board: give --reboot-ok")
        if name not in DOWN and name not in ("stream", "eof", "gate") + S1 + S7 + S19:
            raise ProbeError(f"unknown sequence {name}")
    runner = Runner(link, poll, connect, reboot_wait)
    result = {"tool": "r14_probe", "version": TOOL_VERSION, "sequences": list(sequences), "quick": bool(quick), "load": load,
              "error": None, "release": [], "steps": runner.steps, "pass": False}
    s1 = any(name in S1 for name in sequences)
    runner.thin = any(name in S7 + S19 for name in sequences)
    if s1:
        result["s1"] = {"swap_bytes": bool(swap), "live_s": live_s, "tick_us": tick_us}
        runner.thin = True

    def finish():
        result["pass"] = (result["error"] is None and not result["release"] and bool(runner.steps)
                          and all(step["ok"] for step in runner.steps))
        if s1:
            result["s1"]["items"] = s1_items(sequences, runner.steps, quick, load, live_s, result["error"])
        result["link"] = link.report()
        result["log"] = link.log
        result["log_thinned"] = link.thinned

    if checkpoint:
        def save():
            finish()
            checkpoint(dict(result, partial=True))
        runner.checkpoint = save
    try:
        try:
            result["board"] = runner.preflight()
            got = (result["board"]["rev"], result["board"]["build"])
            if any(name in S1 for name in sequences) and got < MIN_BUILD_S1:
                raise ProbeError(f"firmware rev {got[0]} build {got[1]}: the S1 sequences need rev {MIN_BUILD_S1[0]} "
                                 f"build {MIN_BUILD_S1[1]}; nothing was sent to the probe")
            if any(name in S7 for name in sequences) and got < MIN_BUILD_S7:
                raise ProbeError(f"firmware rev {got[0]} build {got[1]}: the S7 sequences need rev {MIN_BUILD_S7[0]} "
                                 f"build {MIN_BUILD_S7[1]}; nothing was sent to the probe")
            if any(name in S19 for name in sequences) and got < MIN_BUILD_S19:
                raise ProbeError(f"firmware rev {got[0]} build {got[1]}: the sequences of build 19 need rev {MIN_BUILD_S19[0]} "
                                 f"build {MIN_BUILD_S19[1]}; nothing was sent to the probe")
            runner.more = got >= MIN_BUILD_S7
            for name in sequences:
                if not runner.hold:
                    runner.enter()
                runner.sequence = name
                if name in S1:
                    runner.run(sequence_s1(name, quick, swap, live_s, tick_us))
                elif name in S7:
                    runner.run(sequence_s7(name, quick, swap, tick_us))
                elif name in S19:
                    runner.run(sequence_s19(name, quick, swap, tick_us))
                elif name == "stream":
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
        runner.checkpoint = None
        result["release"] = runner.release()
    finish()
    return result

def burst_bounds(n, reps, period_ms, sym, alt, hold_ms=None):
    """The firmware's own bounds of a burst run; the same arithmetic, integers only. hold_ms None: not sent."""
    if hold_ms is not None and not BURST_HOLD_MIN_MS <= hold_ms <= BURST_HOLD_MAX_MS:
        return False
    if not (1 <= n <= BURST_MAX and 1 <= reps <= BURST_REPS_MAX and 1 <= period_ms <= BURST_PERIOD_MAX_MS):
        return False
    if not (1 <= sym <= BURST_SYM_MAX) or n % sym or not 2 <= n // sym <= BURST_LOOPS_MAX:
        return False
    if period_ms * 1000 * BURST_AVG_MAX < (2 * n + 2) * 1000000:
        return False
    return bool(alt) or reps * n <= BURST_WALK_MAX


def motion_commands(token=7, arm_id=3, mask=63):
    """One of every command line the drive-facing sequences send (for the tests)."""
    return ["COM:WIDTH?", "COM:WIDTH 1", "COM:WIDTH 2", "COM:BURST?", "COM:BURST OPEN", f"COM:BURST {token} {arm_id} 100 100 20 10",
            f"COM:BURST {token} {arm_id} 200 1000 9 40 1", f"COM:BURST {token} {arm_id} 2000 1 100 40 0 2000", f"COM:REF {token} {mask}", f"COM:ARM {token}", f"COM:KEEP {token} {arm_id}",
            f"COM:DISARM {token} {arm_id}", tune_line(200000), f"COM:POSE {token} {arm_id} 20 0 0 -9000 0 0 0", "COM:IK? 0 0 9000 0 0 0",
            "COM:STOP", "COM:STATUS", "COM:AXES?", "COM:RATEMAX?", "COM:BUILD?", "COM:PRB?", "COM:PADSEL 1", "COM:PADS?", "COM:PADREC?"]


def tune_line(rate):
    """Pose path as a rate-capped step: no filter, no slew, no lead; window = the stroke; a step of up to
    50 mm in one pose; shortest ramps; 200 ms of stream silence before the firmware eases home."""
    return f"COM:TUNE {rate} {STROKE} 0 707 0 2 0 0 0 0 500 500 200 50000 20000"


def six(text):
    return [int(v) for v in text.split(",")]


def pads_end(link):
    """rev 11 build 13: the pin count of every counted axis beside its booked count (None = not counted), and
    the record the firmware latched when it stopped on a pin count (None when it did not)."""
    row = fields(link.ask("COM:PADS?", ("PADS:",)))
    axes = [i for i in range(6) if int(row["axes"]) >> i & 1]
    out = {"set": int(row["set"]), "axes": axes, "sample_us": int(row["sample_us"]), "tol": int(row["tol"])}
    for key in ("pos", "pin", "diff", "perr", "peak"):
        values = six(row[key])
        out[key] = [values[i] if i in axes else None for i in range(6)]
    if "peak_us" in row:
        out["peak_us"] = [v if i in axes else None for i, v in enumerate(six(row["peak_us"]))]
    out["unread"] = [i for i in axes if out["pin"][i] == PIN_UNREAD]
    out["mismatch_axes"] = [i for i in axes if i not in out["unread"] and out["diff"][i] != 0]
    record = fields(link.ask("COM:PADREC?", ("PADREC:",)))
    out["record"] = None if record.get("axis", "-1") == "-1" else record
    return out


class Mover:
    """The drive-facing sequences. Every wait keeps the lease (COM:KEEP or the pose stream) alive."""

    POSE_MS = 20

    def __init__(self, link, steps, token, poll=0.02):
        self.link, self.steps, self.token, self.poll = link, steps, token, poll
        self.arm_id = 0
        self.primed = False           # the engine has run once: its gates have latched low since
        self.summary = None
        self.away = None              # counts of the arms from home that only this run knows (after the far-end reference)
        self.bursting = False         # a burst run was sent and has not ended well: arm 0 may stand at the booked count
        self.sent = False

    # ---- single commands
    def request(self, command, kind, timeout=3.0):
        self.sent = True
        line = self.link.ask(command, (f"COM:ACCEPT kind={kind} ", f"COM:REJECT kind={kind} "), timeout)
        if not line.startswith("COM:ACCEPT"):
            raise ProbeError(f"{command}: rejected")
        return fields(line)

    def status(self):
        return fields(self.link.ask("COM:STATUS", ("COM:state=",)))

    def axes(self):
        f = fields(self.link.ask("COM:AXES?", ("AXES:",)))
        return {"phase": f["phase"], "exact": f["exact"], "pos": six(f["pos"]), "tgt": six(f["tgt"]), "unc": six(f["unc"])}

    def keep(self):
        self.link.send(f"COM:KEEP {self.token} {self.arm_id}")

    def wait_state(self, wanted, timeout, keep=False):
        end = self.link.clock() + timeout
        while True:
            s = self.status()
            if s.get("state") == wanted:
                return s
            if s.get("state") == FAULT or self.link.clock() >= end:
                raise ProbeError(f"state {s.get('state')} ({s.get('reason')}), wanted {wanted}")
            if keep:
                self.keep()
            self.link.sleep(self.poll)

    def stop(self):
        """COM:STOP; never raises."""
        try:
            self.link.ask("COM:STOP", ("COM:STOP requested",))
        except ProbeError:
            pass

    def arm(self):
        self.arm_id = int(self.request(f"COM:ARM {self.token}", 2)["arm_id"])
        self.wait_state(ARMED, 5.0, keep=True)
        self.primed = True

    def width(self, us):
        """Sets the STEP high time. The firmware takes it only stopped, at 0 counts, the gates latched low."""
        if fields(self.link.ask("COM:WIDTH?", ("WIDTH:us=",)))["us"] == str(us):
            return
        for attempt in (0, 1):
            self.sent = True
            line = self.link.ask(f"COM:WIDTH {us}", ("COM:ACCEPT kind=16 ", "COM:REJECT kind=16 "), 3.0)
            if line.startswith("COM:ACCEPT"):
                break
            if attempt or self.primed:
                raise ProbeError(f"COM:WIDTH {us}: rejected")
            # Since boot the engine has not run: no gate has latched low yet. One arm and disarm at the reference.
            self.arm()
            self.request(f"COM:DISARM {self.token} {self.arm_id}", 6)
            self.wait_state(OFF, 3.0)
        got = fields(self.link.ask("COM:WIDTH?", ("WIDTH:us=",)))["us"]
        if got != str(us):
            raise ProbeError(f"width in force {got} us, wanted {us}")

    # ---- 1a
    def heave(self, mask):
        """A heave (um) whose IK count is past the stroke on every driven arm, both ways; the sign per arm."""
        for z in range(1000, 50001, 1000):
            up = fields(self.link.ask(f"COM:IK? 0 0 {z} 0 0 0", ("IK:",)))
            down = fields(self.link.ask(f"COM:IK? 0 0 {-z} 0 0 0", ("IK:",)))
            if up["lim"] != "0" or down["lim"] != "0":
                break
            c = [int(up[f"c{i}"]) for i in range(6)]
            d = [int(down[f"c{i}"]) for i in range(6)]
            driven = [i for i in range(6) if mask >> i & 1]
            if all(abs(c[i]) >= STROKE + 50 and abs(d[i]) >= STROKE + 50 and (c[i] > 0) != (d[i] > 0) for i in driven):
                return z, [(1 if c[i] > 0 else -1) if i in driven else 0 for i in range(6)]
        raise ProbeError("no heave within 50 mm takes every driven arm past the stroke without an IK limit")

    def stream(self, z, done, timeout, what):
        """Streams the pose until done(status) is true. A refused pose, a fault or the time ends it."""
        end = self.link.clock() + timeout
        mark = len(self.link.events)
        while True:
            self.link.send(f"COM:POSE {self.token} {self.arm_id} {self.POSE_MS} 0 0 {z} 0 0 0")
            s = self.status()
            if any(e.startswith(("COM:REJECT kind=8", "COM:HELD")) for e in self.link.events[mark:]):
                raise ProbeError(f"{what}: pose refused or run stopped by the board")
            if s.get("state") not in (ARMED, TRACKING):
                raise ProbeError(f"{what}: state {s.get('state')} ({s.get('reason')})")
            if done(s):
                return s
            if self.link.clock() >= end:
                raise ProbeError(f"{what}: not reached in {timeout:.1f} s")
            self.link.sleep(self.POSE_MS / 1000.0)

    def stroke(self, us, rate, mask, z, signs, dwell):
        """Reference where the arms are, set the width, one stroke of STROKE pulses, stop held. The stop counts."""
        step = {"command": f"stroke us={us} rate={rate} z_um={z}", "t": round(self.link.clock() - self.link.t0, 3), "ok": False,
                "test": "STROKE", "us": us, "rate": rate}
        self.steps.append(step)
        try:
            self.request(f"COM:REF {self.token} {mask}", 1)
            self.width(us)
            self.request(tune_line(rate), 7)
            self.arm()
            self.stream(0, lambda s: s.get("state") == TRACKING and s.get("eng") == "2" and s.get("g") == "1000", 4.0, "ramp-in")
            want = [sign * STROKE for sign in signs] if z > 0 else [-sign * STROKE for sign in signs]
            t0 = self.link.clock()

            def there(_):
                a = self.axes()
                return a["pos"] == want and a["tgt"] == want
            self.stream(z, there, STROKE / rate + 3.0, "stroke")
            step["stroke_s"] = round(self.link.clock() - t0, 3)
            end = self.link.clock() + dwell
            self.stream(z, lambda _: self.link.clock() >= end, dwell + 2.0, "dwell")
            self.link.ask("COM:STOP", ("COM:STOP requested",))
            self.wait_state(HELD, 3.0)
            a = self.axes()
            step["axes"] = a
            if a["pos"] != want or a["tgt"] != want or a["exact"] != "1" or any(a["unc"]):
                raise ProbeError(f"stop counts {a['pos']} (unc {a['unc']}), wanted exactly {want}")
            step["ok"] = True
            return a["pos"]
        except ProbeError as error:
            step["error"] = str(error)
            raise
        finally:
            step["seconds"] = round(self.link.clock() - self.link.t0 - step["t"], 3)

    def run_width(self, rates, cycles, mask, dwell):
        limit = fields(self.link.ask("COM:RATEMAX?", ("RATEMAX:",)))
        if int(limit["cur"]) < max(rates):
            raise ProbeError(f"pose rate limit {limit['cur']} is under {max(rates)}: raise it (COM:RATEMAX) or choose --rates")
        z, signs = self.heave(mask)
        summary = {"mask": mask, "z_um": z, "signs": signs, "narrow_pulses_per_arm": 0, "cycles": 0}
        self.summary = summary            # in the result also when the run ends early
        try:
            for rate in rates:
                for _ in range(cycles):
                    out = self.stroke(1, rate, mask, z, signs, dwell)
                    self.away = out               # the far-end reference of the way back zeroes the board's counts
                    back = self.stroke(2, rate, mask, -z, signs, dwell)
                    if [-v for v in back] != out:
                        raise ProbeError(f"way back {back} is not the way out {out} reversed")
                    self.away = None
                    summary["narrow_pulses_per_arm"] += STROKE
                    summary["cycles"] += 1
            # Home again by the counts: the reference is taken there, the width stays at 2 us.
            self.request(f"COM:REF {self.token} {mask}", 1)
        finally:
            summary["away"] = self.away is not None
            summary["away_counts"] = self.away
        return summary

    # ---- 1d
    def burst_status(self):
        return fields(self.link.ask("COM:BURST?", ("BURST:open=",)))

    def run_burst(self, n, reps, period_ms, sym, alt, runs, hold_ms=None):
        if not burst_bounds(n, reps, period_ms, sym, alt, hold_ms):
            raise ProbeError(f"burst n={n} reps={reps} period_ms={period_ms} sym={sym} alt={int(bool(alt))}"
                             + ("" if hold_ms is None else f" hold_ms={hold_ms}") + ": outside the firmware bounds")
        summary = {"n": n, "reps": reps, "period_ms": period_ms, "sym": sym, "alt": int(bool(alt)), "runs": 0, "bursts": 0, "pulses": 0, "relead": 0}
        if hold_ms is not None:
            summary["hold_ms"] = hold_ms
        if self.burst_status()["open"] != "1":
            self.request("COM:BURST OPEN", 17)
        self.request(f"COM:REF {self.token} 1", 1)
        for _ in range(runs):
            step = {"command": "", "t": round(self.link.clock() - self.link.t0, 3), "ok": False, "test": "BURST"}
            self.steps.append(step)
            mark = len(self.link.events)
            try:
                self.arm()
                step["command"] = (f"COM:BURST {self.token} {self.arm_id} {n} {reps} {period_ms} {sym}"
                                   + (f" {int(bool(alt))} {hold_ms}" if hold_ms is not None else " 1" if alt else ""))
                self.bursting = True
                self.request(step["command"], 18)
                # The board paces the bursts by its commissioning tick (several ticks of 5 ms each),
                # not by period_ms alone: the wait follows the count, it is not a budget. A hold
                # is time in which no burst is counted. The lease is kept all the while (keep()).
                quiet = period_ms / 1000.0 + (hold_ms or 0) / 1000.0 + 5.0
                t0 = moved = self.link.clock()
                seen = 0
                while True:
                    self.keep()
                    b = self.burst_status()
                    if b["state"] != BURST_RUN:
                        break
                    now = self.link.clock()
                    if int(b["done"]) != seen:
                        seen, moved = int(b["done"]), now
                    if now - moved >= quiet:
                        raise ProbeError(f"burst run did not end: no burst for {quiet:.1f} s at done={seen} of {reps}")
                    self.link.sleep(0.05)
                step["run_s"] = round(self.link.clock() - t0, 3)
                if int(b["done"]) > 0:
                    step["period_ms_measured"] = round(step["run_s"] * 1000.0 / int(b["done"]), 2)
                step["result"] = b
                step["line"] = "BURST:" + " ".join(f"{k}={v}" for k, v in b.items())
                faults = [e for e in self.link.events[mark:] if e.startswith("BURST:FAULT")]
                if faults:
                    step["fault"] = fields(faults[-1])
                    step["line"] = faults[-1]
                step["ok"] = (b["state"] == OFF and b["reason"] == "BURST_DONE_DISARMED" and int(b["done"]) == reps and
                              b["bad"] == "0" and b["book"] == "0" and not faults)
                summary["bursts"] += int(b["done"])
                summary["pulses"] += int(b["done"]) * n
                summary["relead"] += int(b.get("relead", 0))
                if not step["ok"]:
                    raise ProbeError(f"burst run ended state={b['state']} reason={b['reason']} done={b['done']} last={b['last']} bad={b['bad']} "
                                     f"relead={b.get('relead', '-')}")
                summary["runs"] += 1
                self.bursting = False
            except ProbeError as error:
                step["error"] = str(error)
                raise
            finally:
                step["seconds"] = round(self.link.clock() - self.link.t0 - step["t"], 3)
        return summary


def execute_motion(link, sequences, token, rates=RATES, cycles=1, mask=63, dwell=0.5, burst=(100, 100, 20, 10, False), burst_runs=1,
                   poll=0.02, burst_hold=None, pads_set=None):
    """Runs width and/or burst; returns the result document. The caller has the owner's word (--motion-ok)."""
    steps = []
    mover = Mover(link, steps, token, poll)
    result = {"tool": "r14_probe", "version": TOOL_VERSION, "sequences": list(sequences), "error": None, "release": [],
              "steps": steps, "pass": False, "token": token}
    got = (0, 0)
    try:
        try:
            build = fields(link.ask("COM:BUILD?", ("BUILD:",)))
            got = (int(build.get("rev", 0)), int(build.get("build", 0)))
            global PPD
            if got >= (11, 30):
                # Build 31: degrees in the messages at the board's gear (r14_gear, BUILD? gear= with COM:GEAR?).
                PPD = r14_gear.from_board(lambda c, p: link.ask(c, (p,)))
            else:
                PPD = r14_gear.pulses_per_deg(2)   # a board before build 30 has no gear setting: gear 2
            result["pulses_per_deg"] = PPD
            if got < MIN_BUILD_MOTION:
                raise ProbeError(f"firmware rev {got[0]} build {got[1]}: width and burst need rev {MIN_BUILD_MOTION[0]} "
                                 f"build {MIN_BUILD_MOTION[1]}")
            if "burst" in sequences and got < MIN_BUILD_BURST:
                raise ProbeError(f"firmware rev {got[0]} build {got[1]}: burst needs rev {MIN_BUILD_BURST[0]} build {MIN_BUILD_BURST[1]} "
                                 f"(DIR0 checked before every burst)")
            if "burst" in sequences and (burst[0] > BURST_MAX_OLD or burst_hold is not None) and got < MIN_BUILD_BURST_LONG:
                raise ProbeError(f"firmware rev {got[0]} build {got[1]}: a burst above {BURST_MAX_OLD} pulses or with a hold needs "
                                 f"rev {MIN_BUILD_BURST_LONG[0]} build {MIN_BUILD_BURST_LONG[1]}")
            state = fields(link.ask("COM:STATUS", ("COM:state=",)))
            if state.get("state") != OFF:
                raise ProbeError(f"board not in phase OFF (state={state.get('state')}): disarm first; nothing was sent")
            if fields(link.ask("COM:PRB?", ("PRB:hold=",))).get("hold") != "0":
                raise ProbeError("the probe hold is taken (COM:PRB EXIT first); nothing was sent")
            result["board"] = {"rev": got[0], "build": got[1], "status": state}
            if pads_set is not None:
                # Which STEP pins beside axis 0 are counted: taken only here, in phase OFF with every count 0.
                if got < MIN_BUILD_PADS:
                    raise ProbeError(f"firmware rev {got[0]} build {got[1]}: the pin counters of axes 1-5 need rev "
                                     f"{MIN_BUILD_PADS[0]} build {MIN_BUILD_PADS[1]}; nothing was sent")
                chosen = fields(link.ask(f"COM:PADSEL {pads_set}", ("PADSEL:",)))
                if chosen.get("set") != str(pads_set):
                    raise ProbeError(f"COM:PADSEL {pads_set} refused (counts not 0, or no counter free): {chosen}; no motion was sent")
                result["board"]["pads_selected"] = chosen
            for name in sequences:
                if name == "width":
                    result["width"] = mover.run_width(tuple(rates), cycles, mask, dwell)
                else:
                    result["burst"] = mover.run_burst(*burst, burst_runs, burst_hold)
        except ProbeError as error:
            result["error"] = str(error)
        except KeyboardInterrupt:
            result["error"] = "interrupted"
    finally:
        if mover.sent:
            # Whatever happened: the gate closed. A run that ended well is in phase OFF and stays so.
            try:
                s = mover.status()
                if s.get("state") not in (OFF, HELD, FAULT) or result["error"]:
                    mover.stop()
                    s = mover.status()
                result["end"] = {"state": s.get("state"), "reason": s.get("reason"), "ref": s.get("ref")}
                if mover.bursting:
                    # A burst run that did not end well (a fault, a stop in the hold): the way back was not
                    # made. The board's counts show where arm 0 stands; a new reference would hide it.
                    result["end"]["pos"], result["end"]["pad"] = s.get("pos"), s.get("pad")
                    off = int(s.get("pad") or 0) or int(s.get("pos") or 0)
                    result["end"]["away"], result["end"]["away_counts"] = off != 0, off
                    if off:
                        result["release"].append(f"arm 0 is {off} pulses ({(f'{off / PPD:.2f}' if PPD else 'unknown')} degrees) from home (board counts "
                                                 f"pos={s.get('pos')} pad={s.get('pad')}): bring it home before COM:REF, which "
                                                 "would take that place as the new home")
                result["end"]["width_us"] = fields(link.ask("COM:WIDTH?", ("WIDTH:us=",)))["us"]
                if result["end"]["width_us"] != "2":
                    result["release"].append("the STEP high time is 1 us: COM:WIDTH 2 (phase OFF, counts 0) before any other motion")
                if got >= MIN_BUILD_PADS:
                    result["end"]["pads"] = pads_end(link)
                    record = result["end"]["pads"]["record"]
                    if record:
                        result["release"].append(f"the firmware stopped on a pin count: axis {record.get('axis')} booked "
                                                 f"{record.get('pos')} pin {record.get('pin')} diff {record.get('diff')} "
                                                 f"({record.get('reason')}); the record stands until COM:REF: investigate first")
                    elif result["end"]["pads"]["mismatch_axes"]:
                        result["release"].append(f"pin counts off the booked counts with no stop on record: axes "
                                                 f"{result['end']['pads']['mismatch_axes']} diff {result['end']['pads']['diff']}: "
                                                 "investigate before COM:REF or COM:PADSEL")
            except ProbeError as error:
                mover.stop()
                result["release"].append(str(error))
        if mover.summary is not None:
            result.setdefault("width", mover.summary)
        if mover.away is not None:
            result["release"].append(f"the arms are {mover.away} pulses from home and the board's counts do not show it: "
                                     "bring them home and reference again")
    result["pass"] = result["error"] is None and not result["release"] and bool(steps) and all(step["ok"] for step in steps)
    result["link"] = link.report()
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
    ap.add_argument("--seq", action="append",
                    choices=["stream", "eof", "gate", "panic", "hang", "reset", "width", "burst", "s1", *S1, *S7, *S19],
                    help="sequence to run; may be given more than once (default: stream gate)")
    ap.add_argument("--swap-bytes", action="store_true",
                    help="S1 sequences: open the stream with option 4 (the two bytes of a word swapped on the way out); "
                         "for a board whose walk reads order=1")
    ap.add_argument("--live-s", type=int, default=LIVE_S, help="live: seconds the chain stays live (default 28800)")
    ap.add_argument("--tick-us", type=int, default=TICK_US,
                    help="render: us the stand-in for the track tick burns every 500 us in the second run (default 150)")
    ap.add_argument("--quick", action="store_true", help="short tests: a smoke run, not the acceptance run")
    ap.add_argument("--load", type=int, default=3, choices=range(8),
                    help="load mask of the run under load: 1 settings-store writes, 2 console output, "
                         "4 Ethernet traffic made by the operator (recorded only). Default 3")
    ap.add_argument("--reboot-ok", action="store_true", help="allow the sequences that restart the board")
    ap.add_argument("--motion-ok", action="store_true",
                    help="allow width and burst: they MOVE THE DRIVES. The owner is at the bench and the arms are at the reference")
    ap.add_argument("--rates", type=int, nargs="+", default=list(RATES), help="width: pulse rates of the strokes, pulses/s")
    ap.add_argument("--cycles", type=int, default=1, help="width: out-and-back cycles per rate (1389 narrow pulses per arm each)")
    ap.add_argument("--mask", type=int, default=63, help="width: axis mask of the driven arms (default all six)")
    ap.add_argument("--dwell", type=float, default=0.5, help="width: seconds at each end of a stroke")
    ap.add_argument("--burst", type=int, nargs=4, default=[100, 100, 20, 10], metavar=("N", "REPS", "PERIOD_MS", "SYM"),
                    help="burst: pulses per burst, bursts per run, period, pulses per hardware loop pass (default 100 100 20 10)")
    ap.add_argument("--burst-alt", action="store_true", help="burst: the direction alternates from burst to burst")
    ap.add_argument("--burst-runs", type=int, default=1, help="burst: runs, each armed anew")
    ap.add_argument("--pads-set", type=int, choices=(0, 1, 2),
                    help="rev 11 build 13, with width or burst: the STEP pins counted beside axis 0, sent as COM:PADSEL "
                         "before the sequence: 1 = axes 1 2 3, 2 = axes 4 5, 0 = none (four counters in the chip)")
    ap.add_argument("--burst-hold", type=int, metavar="MS",
                    help="burst: rest at the booked count before the way back, 2..2000 ms (rev 11 build 12; default: not sent, "
                         "the board's 2 ms)")
    ap.add_argument("--link-rule", type=int, choices=(0, 1),
                    help="COM:LINK N after connecting (rev 11 build 11): when the board keeps a frame off the USB console, "
                         "0 the host flag reads false, 1 it has read false for 50 ms (the board's default)")
    ap.add_argument("--list", action="store_true", help="print the commands of the chosen sequences and exit; no port is opened")
    args = ap.parse_args(argv)
    sequences = expand(args.seq or ["stream", "gate"])
    if not 1 <= args.live_s <= 86400 or not 0 <= args.tick_us <= 300:
        ap.error("--live-s 1..86400, --tick-us 0..300")
    moving = [name for name in sequences if name in MOTION]
    if moving and len(moving) != len(sequences):
        ap.error("width and burst move the drives: not in one run with the pad probes")
    if moving and not args.list:
        if not args.motion_ok:
            ap.error("width and burst move the drives: give --motion-ok with the owner at the bench")
        if (not 1 <= args.mask <= 63 or args.cycles < 1 or args.burst_runs < 1 or not 0 <= args.dwell <= 10 or
                any(not 2000 <= r <= 250000 for r in args.rates)):
            ap.error("--mask 1..63, --cycles and --burst-runs from 1, --dwell 0..10, --rates 2000..250000")
        if "burst" in moving and not burst_bounds(*args.burst, args.burst_alt, args.burst_hold):
            ap.error("--burst: outside the firmware bounds (n 1..2000, sym divides n with 2..1023 passes, average under 50000 pulses/s, "
                     "reps x n within 10000 unless --burst-alt, --burst-hold 2..2000)")
    if args.list:
        for name in moving:
            if name == "width":
                for rate in args.rates:
                    print(f"width   COM:WIDTH 1; {tune_line(rate)}; stroke out; COM:STOP; COM:REF; COM:WIDTH 2; stroke back; COM:STOP; COM:REF")
            else:
                n, reps, period, sym = args.burst
                print(f"burst   COM:BURST OPEN; COM:BURST <token> <arm> {n} {reps} {period} {sym}"
                      + (f" {int(args.burst_alt)} {args.burst_hold}" if args.burst_hold is not None else " 1" if args.burst_alt else "")
                      + f" x {args.burst_runs}")
        for name in [] if moving else sequences:
            steps = (sequence_stream(args.quick, args.load) if name == "stream" else sequence_eof(args.quick) if name == "eof"
                     else sequence_gate(args.quick) if name == "gate"
                     else sequence_s1(name, args.quick, args.swap_bytes, args.live_s, args.tick_us) if name in S1
                     else sequence_s7(name, args.quick, args.swap_bytes, args.tick_us) if name in S7
                     else sequence_s19(name, args.quick, args.swap_bytes, args.tick_us) if name in S19
                     else [("COM:PRB STREAM OPEN 0 2000", 10), (DOWN[name], 30)])
            for command, timeout in steps:
                print(f"{name:7s} {timeout:8.0f} s  {command}")
        return 0
    if not args.port or not args.out:
        ap.error("--port and --out are required")
    if not args.reboot_ok and any(name in DOWN for name in sequences):
        ap.error("panic, hang and reset restart the board: give --reboot-ok")
    started = time.strftime("%Y-%m-%dT%H:%M:%S")
    partial = args.out + ".partial"

    def checkpoint(document):
        # The result so far, whole or not at all: written beside and moved into place.
        document["started"], document["port"] = started, args.port
        try:
            with open(partial + ".tmp", "w", encoding="utf-8") as f:
                json.dump(document, f, indent=1)
            os.replace(partial + ".tmp", partial)
        except OSError as error:
            print(f"checkpoint: {error}", file=sys.stderr)

    try:
        link = Link(open_port(args.port))
    except Exception as error:
        print(f"port: {error}", file=sys.stderr)
        return 2
    try:
        if args.link_rule is not None:
            link.ask(f"COM:LINK {args.link_rule}", ("LINK:",), tries=3)
        link.board_start = link.board_link()
        if moving:
            import secrets
            result = execute_motion(link, sequences, secrets.randbelow(2**31 - 1) + 1, args.rates, args.cycles, args.mask, args.dwell,
                                    (*args.burst, args.burst_alt), args.burst_runs, burst_hold=args.burst_hold,
                                    pads_set=args.pads_set)
        else:
            result = execute(link, sequences, args.quick, args.load, args.reboot_ok, lambda: open_port(args.port),
                             swap=args.swap_bytes, live_s=args.live_s, tick_us=args.tick_us, checkpoint=checkpoint)
        link.board_end = link.board_link()
        result["link"] = link.report()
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
    try:
        os.remove(partial)
    except OSError:
        pass
    for step in result["steps"]:
        print(("ok   " if step["ok"] else "FAIL ") + step.get("line", step.get("error") or step["command"])
              + (f"   [{step['note']}]" if step.get("note") and "line" in step else ""))
        for line in step.get("extra", ()):
            print("     " + line)
    for item, verdict in result.get("s1", {}).get("items", {}).items():
        print(f"{item}: {verdict}")
    for problem in result["release"]:
        print("RELEASE: " + problem, file=sys.stderr)
    if result["error"]:
        print("ERROR: " + result["error"], file=sys.stderr)
        return 2 if not result["steps"] else 1
    return 0 if result["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
