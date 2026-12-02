"""Pin pulse counters of the STEP pins (rev 11 build 13): COM:PADSEL / COM:PADS? / COM:PADREC?.

Axis 0 is always counted on its STEP pin. Build 13 can count three more at a time (the chip has four
counters): COM:PADSEL 1 = axes 1 2 3, 2 = axes 4 5, 0 = none (boot). A pin count that leaves the booked count
of its axis stops the run in the firmware, which latches one record of it until the next COM:REF.

ask(command, prefix) is the caller's link (r14_track_run.Link.ask). Nothing here is sent to a board older than
build 13, which answers none of it.
"""
import re

MIN_BUILD = (11, 13)
UNREAD = 2147483647                 # a pin count the firmware could not read


def _row(line):
    return dict(re.findall(r"(\w+)=(\S+)", line))


def _num(text):
    try:
        return int(text)
    except ValueError:
        return text


def board_build(ask):
    """(rev, build) from COM:BUILD?, None when the board does not answer it."""
    try:
        row = _row(ask("COM:BUILD?", "BUILD:"))
        return int(row["rev"]), int(row["build"])
    except Exception:  # noqa: BLE001 - an older board: no pad counters to ask for
        return None


def parse_pads(line):
    row = _row(line)
    axes = [i for i in range(6) if int(row["axes"]) >> i & 1]
    out = {"set": int(row["set"]), "axes": axes, "sample_us": int(row["sample_us"]), "tol": int(row["tol"])}
    for key in ("pos", "pin", "diff", "perr", "peak"):
        values = [int(v) for v in row[key].split(",")]
        if len(values) != 6:
            raise ValueError("PADS: " + key + " is not six values: " + line)
        out[key] = [values[i] if i in axes else None for i in range(6)]
    if "peak_us" in row:            # the sample time of each peak (0: the peak is 0)
        times = [int(v) for v in row["peak_us"].split(",")]
        if len(times) != 6:
            raise ValueError("PADS: peak_us is not six values: " + line)
        out["peak_us"] = [times[i] if i in axes else None for i in range(6)]
    out["unread"] = [i for i in axes if out["pin"][i] == UNREAD]
    out["mismatch_axes"] = [i for i in axes if i not in out["unread"] and out["diff"][i] != 0]
    return out


def parse_record(line):
    """The latched record of a mismatch stop, None when there is none (axis=-1)."""
    row = {k: _num(v) for k, v in _row(line).items()}
    return None if row.get("axis", -1) == -1 else row


def read(ask, build=None):
    """The pin counts at this moment and the latched record. None on a board older than build 13."""
    build = build or board_build(ask)
    if not build or tuple(build) < MIN_BUILD:
        return None
    out = parse_pads(ask("COM:PADS?", "PADS:"))
    out["build"] = list(build)
    out["record"] = parse_record(ask("COM:PADREC?", "PADREC:"))
    return out


def select(ask, pad_set):
    """COM:PADSEL: only disarmed at rest with every count 0 (after the reference, before the arm)."""
    build = board_build(ask)
    if not build or build < MIN_BUILD:
        raise RuntimeError(f"--pads-set needs rev {MIN_BUILD[0]} build {MIN_BUILD[1]}; the board is {build}")
    row = _row(ask(f"COM:PADSEL {pad_set}", "PADSEL:"))
    if row.get("set") != str(pad_set):
        raise RuntimeError(f"COM:PADSEL {pad_set} refused (not disarmed at rest with every count 0, a probe hold, "
                           "or no counter free): " + str(row))
    return {"set": int(row["set"]), "axes": [i for i in range(6) if int(row["axes"]) >> i & 1]}


def unstopped(pads):
    """A pin count off its booked count with no stop on record (only one pulse at held counts is let stand)."""
    return (f"PIN COUNT OFF WITHOUT A STOP: axes {pads['mismatch_axes']} booked {pads['pos']} pin {pads['pin']} "
            f"diff {pads['diff']}. COM:REF and COM:PADSEL would be refused or would zero it: investigate first.")


def describe(record):
    return (f"PIN COUNT MISMATCH STOP: axis {record.get('axis')} booked {record.get('pos')} pin {record.get('pin')} "
            f"diff {record.get('diff')} reason {record.get('reason')} at {record.get('at_us')} us (state {record.get('state')}). "
            "The record stands until the next COM:REF; investigate before any further motion.")


def record_end(ask, result):
    """End of a run: result['pads'], and result['pad_mismatch_stop'] when the firmware stopped on a pin count,
    result['pad_mismatch_unstopped'] when a pin count is off with no stop on record. Read once per run: a run
    that read them before a reference of its own keeps that reading."""
    if "pads" in result:
        return
    try:
        pads = read(ask)
    except Exception as e:  # noqa: BLE001 - a record only
        result["pads_error"] = str(e)
        return
    if pads is None:
        return
    result["pads"] = pads
    if pads["record"]:
        result["pad_mismatch_stop"] = pads["record"]
        print(describe(pads["record"]), flush=True)
    elif pads["mismatch_axes"]:
        result["pad_mismatch_unstopped"] = pads["mismatch_axes"]
        print(unstopped(pads), flush=True)
