"""Builds 30/31: the drive gear and the arm travel limit the board scales by, the ONE source of pulses per
degree for every tool that turns counts into degrees (bench, camera, analysis).

The AASD-15A electronic gear (Pn098/Pn102) is set by the owner at the drives and told to the board
with COM:GEAR n (stored) and COM:GEAR CONFIRM n (this boot). Build 31 adds the arm travel limit in
degrees from home (COM:LIMIT <deg>, stored, default 60). The board reports both:
  BUILD:rev=11 build=31 commit=... mark=b gear=2 limit_md=60000 net=0
  GEAR:gear=2 confirmed=0 arm_ok=1 why=NONE ppd_milli=694444 live_max=41666 ceiling=41666 ... limit_md=60000
  LIMIT:deg=60.000 milli=60000 ... gear=2 counts=41666 counts_g1=83333 counts_g2=41666
A board before build 30 has no gear field and is gear 2 (694.4445 pulses a degree of the arm); a board
before build 31 has no limit (59.04 degrees: 41000 pulses at gear 2, 82000 at gear 1).

Use:
    import r14_gear
    ppd = r14_gear.from_board(ask)          # ask(command, prefix) -> reply line; cross-checked
    deg = counts / ppd
    info = r14_gear.board(ask)              # gear, ppd, limit_md, limit counts, the stream bounds
    r14_gear.require(ask, 2)                # a tool that still converts with a constant of its own
A tool that is given pulses per degree by its operator (a board before build 30) checks it with
r14_gear.check_ppd(ppd) and, against a board of build 30 or later, with r14_gear.agree(ask, ppd).
Analysis of saved records: r14_gear.from_record(rec).
"""

PULSES_PER_DEG_GEAR2 = 694.4445      # 2500 x 4 / 2 x 50 / 360, every build before 30
ENC_PER_ARM_TURN = 500000            # 2500 lines x 4 x 50:1
LIMIT_MILLI_DEFAULT, LIMIT_MILLI_MIN, LIMIT_MILLI_MAX = 60000, 1000, 60000   # build 31 (R14Gear.h r14limit)
LIMIT_MILLI_BUILD29 = 59040          # the 41000 of builds 27-30 at gear 2
PPD_TOLERANCE = 0.005                # an operator's pulses per degree must be one of the two gears within 0.5 %


def pulses_per_deg(gear):
    """Pulses a degree of the arm at drive gear 1 or 2."""
    if gear not in (1, 2):
        raise ValueError("drive gear %r: only 1 and 2 are supported" % (gear,))
    return PULSES_PER_DEG_GEAR2 if gear == 2 else ENC_PER_ARM_TURN / 360.0


def gear_of_ppd(ppd):
    """The gear (1 or 2) of a pulses-per-degree figure, None when it is neither (within PPD_TOLERANCE)."""
    for g in (1, 2):
        if abs(float(ppd) / pulses_per_deg(g) - 1.0) <= PPD_TOLERANCE:
            return g
    return None


def check_ppd(ppd):
    """An operator's pulses per degree: returns its gear, raises when it is neither gear."""
    g = gear_of_ppd(ppd)
    if g is None:
        raise ValueError("pulses per degree %s is neither gear 1 (%.3f) nor gear 2 (%.3f)" % (ppd, pulses_per_deg(1), pulses_per_deg(2)))
    return g


def limit_counts(milli, gear):
    """r14limit::counts: the travel limit (milli-degrees) in pulses at the gear (floor)."""
    return int(int(milli) * ENC_PER_ARM_TURN // (360000 * (1 if gear == 1 else 2)))


def fields(line):
    """key=value words of a reply line (the first word, 'BUILD:rev=11', counts as rev=11)."""
    out = {}
    for word in line.replace(":", " ", 1).split():
        if "=" in word:
            k, v = word.split("=", 1)
            out[k] = v
    return out


def build_of(build_line):
    return int(fields(build_line).get("build", "0"))


def gear_of(build_line):
    """The gear a BUILD: line names; 2 for a board before build 30 (no gear field)."""
    f = fields(build_line)
    if int(f.get("build", "0")) < 30 and "gear" not in f:
        return 2
    return int(f["gear"])


def board(ask):
    """What the board scales by, every figure cross-checked. ask(command, prefix) returns the reply line.
    Keys: build, gear, ppd, ppd_milli, limit_md, limit_deg, limit_counts, live_max, ceiling, m0_window, default,
    div_default, div_max, confirmed, arm_ok (from COM:GEAR?, build 30 on), net (None before build 31)."""
    b = ask("COM:BUILD?", "BUILD:")
    bf = fields(b)
    build = int(bf.get("build", "0"))
    g = gear_of(b)
    out = {"build": build, "gear": g, "ppd": pulses_per_deg(g), "ppd_milli": int(round(pulses_per_deg(g) * 1000)),
           "limit_md": LIMIT_MILLI_BUILD29, "net": None, "confirmed": 0, "arm_ok": 1}
    if build >= 30:
        q = fields(ask("COM:GEAR?", "GEAR:"))
        if int(q["gear"]) != g:
            raise RuntimeError("BUILD? says gear %d, COM:GEAR? says %s" % (g, q["gear"]))
        ppd = int(q["ppd_milli"]) / 1000.0
        if abs(ppd - pulses_per_deg(g)) > 0.001:
            raise RuntimeError("COM:GEAR? ppd_milli %s does not fit gear %d" % (q["ppd_milli"], g))
        for k in ("live_max", "ceiling", "m0_window", "default", "div_default", "div_max", "confirmed", "arm_ok"):
            if k in q:
                out[k] = int(q[k])
        out["ppd_milli"] = int(q["ppd_milli"])
        if "limit_md" in q:
            out["limit_md"] = int(q["limit_md"])
    if build >= 31:
        l = fields(ask("COM:LIMIT?", "LIMIT:deg="))
        md = int(l["milli"])
        if md != out["limit_md"] or ("limit_md" in bf and int(bf["limit_md"]) != md):
            raise RuntimeError("the travel limit differs between BUILD? / COM:GEAR? / COM:LIMIT?: %s %s %s" % (bf.get("limit_md"), out["limit_md"], md))
        if int(l["gear"]) != g or int(l["counts"]) != limit_counts(md, g):
            raise RuntimeError("COM:LIMIT? counts %s at gear %s do not fit %d milli-degrees at gear %d" % (l["counts"], l["gear"], md, g))
        out["net"] = int(bf["net"]) if "net" in bf else None
    out["limit_deg"] = out["limit_md"] / 1000.0
    out["limit_counts"] = limit_counts(out["limit_md"], g)
    if build >= 31 and out.get("live_max") is not None and out["live_max"] != out["limit_counts"]:
        raise RuntimeError("COM:GEAR? live_max %d is not the limit %d" % (out["live_max"], out["limit_counts"]))
    return out


def from_board(ask):
    """Pulses a degree of the arm as the board has them. ask(command, prefix) returns the reply line."""
    return board(ask)["ppd"]


def agree(ask, ppd):
    """An operator's pulses per degree against the board: returns the board's figure, raises when the gears
    differ. A board before build 30 cannot say its gear: the operator's figure is returned (checked to be a gear)."""
    g = check_ppd(ppd)
    info = board(ask)
    if info["build"] < 30:
        return pulses_per_deg(g)
    if info["gear"] != g:
        raise RuntimeError("the board is at drive gear %d (%.3f pulses/deg); the operator said %.3f (gear %d)" % (info["gear"], info["ppd"], ppd, g))
    return info["ppd"]


def require(ask, gear):
    """Stop unless the board is at this gear (for tools that still convert with a constant)."""
    g = board(ask)["gear"]
    if g != gear:
        raise RuntimeError("the board is at drive gear %d; this tool converts at gear %d (pulses per degree %.4f)"
                           % (g, gear, pulses_per_deg(gear)))
    return pulses_per_deg(g)


def from_record(rec, default_gear=None):
    """Pulses per degree of a saved run record (analysis tools): its 'pulses_per_deg', else its 'gear', else
    the BUILD: fields it kept (a board before build 30: gear 2); default_gear when it names none (None: refuse)."""
    if rec.get("pulses_per_deg"):
        check_ppd(rec["pulses_per_deg"])
        return float(rec["pulses_per_deg"])
    if str(rec.get("gear")) in ("1", "2"):
        return pulses_per_deg(int(rec["gear"]))
    b = rec.get("build")
    if isinstance(b, str):
        b = fields(b)
    if isinstance(b, dict) and ("gear" in b or 0 < int(b.get("build", "0")) < 30):
        return pulses_per_deg(int(b.get("gear", 2)))
    if default_gear is None:
        raise RuntimeError("the record names no drive gear (pulses_per_deg, gear or build): give the gear")
    return pulses_per_deg(default_gear)
