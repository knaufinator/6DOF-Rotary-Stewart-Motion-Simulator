r"""test_ibt_tools.py: ibt.py (read/write) and ir_axis_check.py on a SYNTHETIC drive written in iRacing's frame as
ir_shm.h assumes it (X forward, Y left, Z up, accelerations include gravity, Pitch + = nose down, Roll + = right side
down, YawRate + = left). ir_axis_check.py must recover every one of those relations from the file alone.
With --real FILE also checks a real iRacing disk file (teamjorge/ibt valid_test_file.ibt): it parses, and the parked
car's gravity relations hold (LongAccel against Pitch opposite, LatAccel against Roll same, VertAccel ~ +1 g).

  python test_ibt_tools.py --out DIR [--real FILE.ibt]
"""
import argparse, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ibt as I
import ir_axis_check as A

G = 9.80665
FAIL = []


def check(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond: FAIL.append(what)


def synth(path):
    rate, secs = 60, 60.0
    dt = 1.0 / rate
    vars_ = [("SessionTime", 5, 1, "s", ""), ("IsOnTrack", 1, 1, "", ""), ("Speed", 4, 1, "m/s", ""),
             ("LongAccel", 4, 1, "m/s^2", ""), ("LatAccel", 4, 1, "m/s^2", ""), ("VertAccel", 4, 1, "m/s^2", ""),
             ("Roll", 4, 1, "rad", ""), ("Pitch", 4, 1, "rad", ""), ("Yaw", 4, 1, "rad", ""),
             ("RollRate", 4, 1, "rad/s", ""), ("PitchRate", 4, 1, "rad/s", ""), ("YawRate", 4, 1, "rad/s", ""),
             ("VelocityX", 4, 1, "m/s", ""), ("Lat", 5, 1, "deg", ""), ("Lon", 5, 1, "deg", "")]
    rows = []
    psi, north, east, lat0, R = 0.3, 0.0, 0.0, 45.0, 6371000.0
    n = int(secs * rate)
    for i in range(n):
        t = i * dt
        if t < 10.0:      # parked on a changing slope and bank
            v, dv, r = 0.0, 0.0, 0.0
            p_up, dp = 0.03 * math.sin(0.5 * t), 0.015 * math.cos(0.5 * t)
            roll, droll = 0.02 * math.cos(0.4 * t), -0.008 * math.sin(0.4 * t)
        else:             # driving: speed swings, left and right turns, a little body roll and pitch
            v, dv = 20 + 5 * math.sin(0.3 * t), 1.5 * math.cos(0.3 * t)
            r = 0.3 * math.sin(0.2 * t)
            p_up, dp = 0.02 * math.sin(1.1 * t), 0.022 * math.cos(1.1 * t)
            roll, droll = 0.03 * math.sin(0.7 * t), 0.021 * math.cos(0.7 * t)
        psi += r * dt
        hdg = 1.0 - psi                                   # compass heading (clockwise) = - yaw (counter-clockwise)
        north += v * math.cos(hdg) * dt
        east += v * math.sin(hdg) * dt
        rows.append({
            "SessionTime": 100 + t, "IsOnTrack": True, "Speed": v,
            "LongAccel": dv + G * math.sin(p_up),
            "LatAccel": v * r + G * math.cos(p_up) * math.sin(roll),
            "VertAccel": G * math.cos(p_up) * math.cos(roll),
            "Roll": roll, "Pitch": -p_up, "Yaw": math.atan2(math.sin(psi), math.cos(psi)),
            "RollRate": droll, "PitchRate": -dp, "YawRate": r, "VelocityX": v,
            "Lat": lat0 + math.degrees(north / R), "Lon": 7.0 + math.degrees(east / (R * math.cos(math.radians(lat0)))),
        })
    I.write_ibt(path, vars_, rows, tick_rate=rate)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--real")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, "synthetic_drive.ibt")
    rows = synth(path)
    f = I.Ibt(path)
    check(f.record_count == len(rows) and f.tick_rate == 60 and not f.is_live, "synthetic .ibt round trip: header")
    check(abs(f.value("LatAccel", 1234) - rows[1234]["LatAccel"]) < 1e-4 and abs(f.value("Lat", 99) - rows[99]["Lat"]) < 1e-12,
          "synthetic .ibt round trip: values")
    res = A.analyze(path)["checks"]
    print(res)
    check(res.get("Z_up_gravity_included") is True, "Z up, gravity included")
    check(res.get("LongAccel_vs_sin(Pitch)", {}).get("LongAccel_and_Pitch_same_sign") == "-1", "Pitch + = nose down recovered")
    check(res.get("LatAccel_vs_sin(Roll)", {}).get("LatAccel_and_Roll_same_sign") == "+1", "LatAccel and Roll same side recovered")
    check(res.get("LongAccel_vs_dSpeed", {}).get("LongAccel_plus_is_speeding_up") == "+1", "LongAccel + = speeding up recovered")
    check(res.get("LatAccel_vs_Speed*YawRate", {}).get("LatAccel_and_YawRate_same_side") == "+1", "LatAccel and YawRate same side recovered")
    check(res.get("YawRate_vs_dYaw", {}).get("same_sign") == "+1", "YawRate = d(Yaw)/dt recovered")
    check(res.get("RollRate_vs_dRoll", {}).get("same_sign") == "+1", "RollRate = d(Roll)/dt recovered")
    check(res.get("PitchRate_vs_dPitch", {}).get("same_sign") == "+1", "PitchRate = d(Pitch)/dt recovered")
    check(res.get("YawRate_vs_compass_turn", {}).get("YawRate_plus_is_left") == "+1", "YawRate + = left recovered from GPS")
    # The mirror world (every sign the other way) must give the other answers: the check is not a constant.
    mirror = os.path.join(a.out, "synthetic_mirror.ibt")
    vars_ = [(v.name, v.type, v.count, v.unit, v.desc) for v in f.vars]
    mrows = [dict(r, LatAccel=-r["LatAccel"], Pitch=-r["Pitch"], PitchRate=-r["PitchRate"]) for r in rows]
    I.write_ibt(mirror, vars_, mrows)
    mres = A.analyze(mirror)["checks"]
    check(mres["LongAccel_vs_sin(Pitch)"]["LongAccel_and_Pitch_same_sign"] == "+1", "mirror: Pitch sign flips")
    check(mres["LatAccel_vs_Speed*YawRate"]["LatAccel_and_YawRate_same_side"] == "-1", "mirror: LatAccel side flips")
    if a.real:
        r = I.Ibt(a.real)
        check(r.record_count > 100 and r.num_vars > 100 and r.tick_rate == 60, "real .ibt parses (%d records, %d vars)"
              % (r.record_count, r.num_vars))
        rr = A.analyze(a.real)["checks"]
        print(rr)
        check(rr.get("Z_up_gravity_included") is True, "real: VertAccel ~ +1 g parked (Z up, gravity in)")
        sm = rr.get("steady_means", {})
        check(sm.get("LongAccel_g_over_sin_Pitch", 0) < -0.5, "real: parked LongAccel/g ~ -sin(Pitch) (Pitch + = nose down)")
        check(sm.get("LatAccel_g_over_sin_Roll", 0) > 0.5, "real: parked LatAccel/g ~ +sin(Roll)")
    print("FAILED: %d" % len(FAIL) if FAIL else "OK")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
