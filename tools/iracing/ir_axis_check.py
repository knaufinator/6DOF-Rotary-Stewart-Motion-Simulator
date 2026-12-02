r"""ir_axis_check.py: MEASURE iRacing's axis signs from an .ibt file (iRacing's own disk telemetry, Alt+L in the car).
Nothing here is taken from documents: every sign is a relation inside the file between two quantities that physics ties
together, so the result holds for the iRacing build that wrote the file. Pure Python (no numpy).

  gravity (car parked or steady):  LongAccel / g ~ sin(nose-up pitch)   LatAccel / g ~ sin(roll that lowers that side)
     -> sign of Pitch relative to LongAccel, of Roll relative to LatAccel; VertAccel ~ +g says Z is up and gravity is in.
  kinematics (car moving):  LongAccel ~ d(Speed)/dt            -> LongAccel + = speeding up
                            LatAccel  ~ Speed x YawRate          -> LatAccel and YawRate share a side
                            YawRate ~ d(Yaw)/dt, RollRate ~ d(Roll)/dt, PitchRate ~ d(Pitch)/dt
  world (needs Lat/Lon, disk files only): compass heading of the GPS track vs. YawRate -> YawRate + = turning left?
     (a compass heading grows when turning RIGHT)
A sign is reported only with enough excitation (std over a floor) and |corr| >= 0.7; otherwise "not judged".
The plugin's defaults (app/plugins/ir_shm.h IR_SIGNS_DEFAULT) are printed next to what the file says.

  python ir_axis_check.py FILE.ibt [--json OUT]
"""
import argparse, json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ibt as I

G = 9.80665
# What app/plugins/ir_shm.h assumes (contract value = sign x iRacing value).
DEFAULTS = {"surge_from_LongAccel": +1, "sway_from_LatAccel": -1, "heave_from_VertAccel": +1, "roll_from_Roll": +1,
            "pitch_from_Pitch": -1, "yaw_rate_from_YawRate": +1, "roll_rate_from_RollRate": +1,
            "pitch_rate_from_PitchRate": -1}


def mean(a): return sum(a) / len(a) if a else float("nan")


def std(a):
    if len(a) < 2: return 0.0
    m = mean(a)
    return math.sqrt(sum((x - m) ** 2 for x in a) / len(a))


def corr(a, b):
    if len(a) < 10: return float("nan")
    ma, mb, sa, sb = mean(a), mean(b), std(a), std(b)
    if sa < 1e-12 or sb < 1e-12: return float("nan")
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (len(a) * sa * sb)


def grad(a, dt):
    n = len(a)
    if n < 2: return [0.0] * n
    return [((a[min(i + 1, n - 1)] - a[max(i - 1, 0)]) / ((min(i + 1, n - 1) - max(i - 1, 0)) * dt)) for i in range(n)]


def unwrap(a):
    out, off = [], 0.0
    for i, x in enumerate(a):
        if i:
            d = x - a[i - 1]
            if d > math.pi: off -= 2 * math.pi
            elif d < -math.pi: off += 2 * math.pi
        out.append(x + off)
    return out


def pick(a, mask): return [x for x, m in zip(a, mask) if m]


def judge(c, excite, floor):
    if not (excite >= floor): return "not judged (excitation %.4g < %.4g)" % (excite, floor)
    if not math.isfinite(c) or abs(c) < 0.7: return "not judged (|corr| %.2f < 0.7)" % (abs(c) if math.isfinite(c) else 0)
    return "+1" if c > 0 else "-1"


def analyze(path):
    f = I.Ibt(path)
    dt = 1.0 / f.tick_rate
    n = f.record_count

    def col(name):
        if name not in f.by_name: return None
        return [float(x) for x in f.column(name, 0 if f.by_name[name].count > 1 else None)]

    c = {k: col(k) for k in ("Speed", "LongAccel", "LatAccel", "VertAccel", "Roll", "Pitch", "Yaw", "RollRate",
                             "PitchRate", "YawRate", "Lat", "Lon", "IsOnTrack")}
    missing = [k for k in ("Speed", "LongAccel", "LatAccel", "VertAccel", "Roll", "Pitch", "Yaw", "YawRate") if c[k] is None]
    out = {"file": os.path.abspath(path), "records": n, "tick_rate": f.tick_rate, "missing": missing, "checks": {},
           "plugin_defaults": DEFAULTS}
    if missing: return out
    ck = out["checks"]
    on = [x > 0.5 for x in c["IsOnTrack"]] if c["IsOnTrack"] else [True] * n
    spd = c["Speed"]
    dv = grad(spd, dt)
    still = [o and s < 0.5 for o, s in zip(on, spd)]
    if sum(still) > 30:
        m = mean(pick(c["VertAccel"], still)) / G
        ck["VertAccel_mean_still_g"] = round(m, 4)
        ck["Z_up_gravity_included"] = abs(m - 1.0) < 0.1
    # Steady: the car's own acceleration is small, so the accelerometers see mostly gravity. Slow (pit lane,
    # parked) where the slope is the only signal; a moving car's small lateral forces would drown a bank.
    steady = [o and s < 8.0 and abs(d) < 0.3 and abs(y) < 0.05 and abs(la) < 2.0
              for o, s, d, y, la in zip(on, spd, dv, c["YawRate"], c["LatAccel"])]
    if sum(steady) > 30:
        lp = [x / G for x in pick(c["LongAccel"], steady)]
        pp = [math.sin(x) for x in pick(c["Pitch"], steady)]
        la = [x / G for x in pick(c["LatAccel"], steady)]
        rr = [math.sin(x) for x in pick(c["Roll"], steady)]
        ck["steady_samples"] = len(lp)
        r = corr(lp, pp)
        ck["LongAccel_vs_sin(Pitch)"] = {"corr": round(r, 3) if math.isfinite(r) else None,
                                         "pitch_std_rad": round(std(pp), 5),
                                         "LongAccel_and_Pitch_same_sign": judge(r, std(pp), 0.002)}
        r = corr(la, rr)
        ck["LatAccel_vs_sin(Roll)"] = {"corr": round(r, 3) if math.isfinite(r) else None,
                                       "roll_std_rad": round(std(rr), 5),
                                       "LatAccel_and_Roll_same_sign": judge(r, std(rr), 0.002)}
        # Parked on a slope: one mean says the relation without any correlation (a flat garage says nothing).
        mlp, mpp, mla, mrr = mean(lp), mean(pp), mean(la), mean(rr)
        ck["steady_means"] = {"LongAccel_g": round(mlp, 4), "sin_Pitch": round(mpp, 5), "LatAccel_g": round(mla, 4),
                              "sin_Roll": round(mrr, 5)}
        if abs(mpp) > 0.003:
            ck["steady_means"]["LongAccel_g_over_sin_Pitch"] = round(mlp / mpp, 3)
        if abs(mrr) > 0.003:
            ck["steady_means"]["LatAccel_g_over_sin_Roll"] = round(mla / mrr, 3)
    moving = [o and s > 3.0 for o, s in zip(on, spd)]
    ck["moving_samples"] = sum(moving)
    if sum(moving) > 60:
        # A reset, a tow or a teleport jumps the values between two rows: those derivatives are not physics.
        mv = [m and abs(d) < 30.0 for m, d in zip(moving, dv)]
        a, b = pick(c["LongAccel"], mv), pick(dv, mv)
        r = corr(a, b)
        ck["LongAccel_vs_dSpeed"] = {"corr": round(r, 3), "LongAccel_plus_is_speeding_up": judge(r, std(b), 0.3)}
        cen = pick([s * y for s, y in zip(spd, c["YawRate"])], mv)
        r = corr(pick(c["LatAccel"], mv), cen)
        ck["LatAccel_vs_Speed*YawRate"] = {"corr": round(r, 3), "LatAccel_and_YawRate_same_side": judge(r, std(cen), 0.5)}
        for rate, ang, floor in (("YawRate", "Yaw", 0.05), ("RollRate", "Roll", 0.01), ("PitchRate", "Pitch", 0.01)):
            if c[rate] is None: continue
            dd = grad(unwrap(c[ang]), dt)
            ok = [m and abs(x) < 3.0 for m, x in zip(mv, dd)]
            d = pick(dd, ok)
            r = corr(pick(c[rate], ok), d)
            ck["%s_vs_d%s" % (rate, ang)] = {"corr": round(r, 3), "same_sign": judge(r, std(d), floor)}
        if c["Lat"] is not None and c["Lon"] is not None:
            lat = [math.radians(x) for x in c["Lat"]]
            lon = [math.radians(x) for x in c["Lon"]]
            north, east = grad(lat, dt), [e * math.cos(la) for e, la in zip(grad(lon, dt), lat)]
            hdg = unwrap([math.atan2(e, nn) for e, nn in zip(east, north)])
            dh_all = grad(hdg, dt)
            ok = [m and abs(x) < 3.0 for m, x in zip(mv, dh_all)]
            dh = pick(dh_all, ok)
            r = corr(pick(c["YawRate"], ok), dh)
            ck["YawRate_vs_compass_turn"] = {"corr": round(r, 3),
                                             "YawRate_plus_is_left": judge(-r, std(dh), 0.05)}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file")
    ap.add_argument("--json")
    a = ap.parse_args()
    s = json.dumps(analyze(a.file), indent=2)
    print(s)
    if a.json:
        with open(a.json, "w") as fh: fh.write(s)
    return 0


if __name__ == "__main__":
    sys.exit(main())
