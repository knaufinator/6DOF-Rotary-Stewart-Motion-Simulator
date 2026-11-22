"""Build 30: the drive gear the board scales by, the one source of pulses per degree for the tools.

The AASD-15A electronic gear (Pn098/Pn102) is set by the owner at the drives and told to the board
with COM:GEAR n (stored) and COM:GEAR CONFIRM n (this boot). The board reports it:
  BUILD:rev=11 build=30 commit=... gear=2
  GEAR:gear=2 confirmed=0 arm_ok=1 why=NONE ppd_milli=694444 live_max=41000 ...
A board before build 30 has no gear field and is gear 2 (694.4445 pulses a degree of the arm).

Use:
    import r14_gear
    ppd = r14_gear.from_board(ask)          # ask(command, prefix) -> reply line
    deg = counts / ppd
A tool that converts with a constant of its own calls r14_gear.require(ask, 2) and stops on any other
gear instead of reporting angles twice or half their size.
"""

PULSES_PER_DEG_GEAR2 = 694.4445      # 2500 x 4 / 2 x 50 / 360, every build before 30
ENC_PER_ARM_TURN = 500000            # 2500 lines x 4 x 50:1


def pulses_per_deg(gear):
    """Pulses a degree of the arm at drive gear 1 or 2."""
    if gear not in (1, 2):
        raise ValueError("drive gear %r: only 1 and 2 are supported" % (gear,))
    return PULSES_PER_DEG_GEAR2 if gear == 2 else ENC_PER_ARM_TURN / 360.0


def fields(line):
    """key=value words of a reply line (the first word, 'BUILD:rev=11', counts as rev=11)."""
    out = {}
    for word in line.replace(":", " ", 1).split():
        if "=" in word:
            k, v = word.split("=", 1)
            out[k] = v
    return out


def gear_of(build_line):
    """The gear a BUILD: line names; 2 for a board before build 30 (no gear field)."""
    f = fields(build_line)
    if int(f.get("build", "0")) < 30 and "gear" not in f:
        return 2
    return int(f["gear"])


def from_board(ask):
    """Pulses a degree of the arm as the board has them. ask(command, prefix) returns the reply line."""
    b = ask("COM:BUILD?", "BUILD:")
    g = gear_of(b)
    if int(fields(b).get("build", "0")) >= 30:
        q = fields(ask("COM:GEAR?", "GEAR:"))
        if int(q["gear"]) != g:
            raise RuntimeError("BUILD? says gear %d, COM:GEAR? says %s" % (g, q["gear"]))
        ppd = int(q["ppd_milli"]) / 1000.0
        if abs(ppd - pulses_per_deg(g)) > 0.001:
            raise RuntimeError("COM:GEAR? ppd_milli %s does not fit gear %d" % (q["ppd_milli"], g))
        return pulses_per_deg(g)
    return pulses_per_deg(g)


def require(ask, gear):
    """Stop unless the board is at this gear (for tools that still convert with a constant)."""
    g = gear_of(ask("COM:BUILD?", "BUILD:"))
    if g != gear:
        raise RuntimeError("the board is at drive gear %d; this tool converts at gear %d (pulses per degree %.4f)"
                           % (g, gear, pulses_per_deg(gear)))
    return pulses_per_deg(g)
