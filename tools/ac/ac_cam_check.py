r"""ac_cam_check.py: arm 0 angle SCALE and SIGN, camera against the board. MEASURED, after a run.
  board : every RX "LIVE:" reply in the app's r14.log (QPC seconds; the link polls COM:LIVE? at 2 Hz in a live6 run): pos= is
          lane 0's position in counts -> degrees with the board's ppd (1388.889 at gear 1)
  camera: cam_samples.csv of the runner (camhub arm 0 through view-m05-g1cal.json, degrees from the view home; time.monotonic
          moved onto QPC with the offset in the header; the guard home at rest is subtracted)
For lags -100..+300 ms (camera behind the board's reply time) the camera is interpolated at each board time (only where a
camera reading lies within 60 ms); the lag with the best correlation is kept; slope = least squares camera_deg / board_deg.
Verdict (informative; the rig gate decides): ok when n >= 20, the board moved >= 4 deg peak to peak, |corr| >= 0.9 and
0.85 <= |slope| <= 1.15. sign = sign(slope) (+1: the camera's positive is the board's positive; expected +1, bench measurement, engine 0:
+2000 pulses read +2.663 deg). The camera loses arm 0
past about 35 deg: points with |camera| > 33 deg are left out.
  python ac_cam_check.py r14.log cam_samples.csv [--ppd 1388.889]
"""
import argparse, bisect, json, re


def load(r14, cam):
    pos = []
    for line in open(r14, encoding="utf-8", errors="replace"):
        w = line.split(" ", 3)
        if len(w) >= 3 and w[1] == "RX" and w[2].startswith("LIVE:state="):
            m = re.search(r" pos=(-?\d+)", line)
            if m: pos.append((float(w[0]), int(m.group(1))))
    f = open(cam); head = f.readline().strip().split(",")
    off = float([h for h in head if h.startswith("qpc_minus_mono=")][0].split("=")[1])
    hm = [h for h in head if h.startswith("home=")]; home = float(hm[0].split("=")[1]) if hm and hm[0].split("=")[1] not in ("None", "") else 0.0
    cs = []
    for line in f:
        t, d = line.strip().split(",")[:2]; cs.append((float(t) + off, float(d) - home))
    return pos, cs


def analyze(r14, cam, ppd=1388.889, expect_sign=1):
    pos, cs = load(r14, cam)
    out = {"label": "MEASURED", "board_points": len(pos), "camera_samples": len(cs)}
    if len(pos) < 5 or len(cs) < 20: out.update(ok=False, why="too few points"); return out
    ct = [c[0] for c in cs]
    best = None
    for lag_ms in range(-100, 301, 10):
        xs, ys = [], []
        for t, p in pos:
            tc = t + lag_ms / 1000.0   # camera time = board reply time + lag
            i = bisect.bisect_left(ct, tc)
            if i <= 0 or i >= len(ct): continue
            t0, d0 = cs[i - 1]; t1, d1 = cs[i]
            if tc - t0 > 0.06 or t1 - tc > 0.06 or t1 <= t0: continue
            d = d0 + (d1 - d0) * (tc - t0) / (t1 - t0)
            if abs(d) > 33.0: continue
            xs.append(p / ppd); ys.append(d)
        n = len(xs)
        if n < 5: continue
        mx, my = sum(xs) / n, sum(ys) / n
        sxx = sum((x - mx) ** 2 for x in xs); syy = sum((y - my) ** 2 for y in ys); sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
        if sxx <= 0 or syy <= 0: continue
        r = sxy / (sxx * syy) ** 0.5
        if best is None or abs(r) > abs(best["corr"]):
            k = sum(x * y for x, y in zip(xs, ys)) / max(1e-9, sum(x * x for x in xs))   # through the origin (both from home)
            best = {"lag_ms": lag_ms, "n": n, "corr": round(r, 4), "slope": round(k, 4), "board_pp_deg": round(max(xs) - min(xs), 2),
                    "board_max_abs_deg": round(max(abs(x) for x in xs), 2), "cam_max_abs_deg": round(max(abs(y) for y in ys), 2),
                    "rms_resid_deg": round((sum((y - k * x) ** 2 for x, y in zip(xs, ys)) / n) ** 0.5, 3)}
    if best is None: out.update(ok=False, why="no overlap between camera and board times"); return out
    out.update(best); out["sign"] = 1 if best["slope"] >= 0 else -1
    why = []
    if best["n"] < 20: why.append("n %d < 20" % best["n"])
    if best["board_pp_deg"] < 4.0: why.append("board moved only %.1f deg" % best["board_pp_deg"])
    if abs(best["corr"]) < 0.9: why.append("|corr| %.3f < 0.9" % abs(best["corr"]))
    if not 0.85 <= abs(best["slope"]) <= 1.15: why.append("|slope| %.3f outside 0.85..1.15" % abs(best["slope"]))
    if expect_sign and out["sign"] != expect_sign: why.append("sign %+d, expected %+d (bench measurement: engine 0 +2000 pulses read +2.66 deg on the camera)" % (out["sign"], expect_sign))
    out["ok"] = not why; out["why"] = "; ".join(why) or "OK"
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("r14"); ap.add_argument("cam"); ap.add_argument("--ppd", type=float, default=1388.889); ap.add_argument("--expect-sign", type=int, default=1)
    a = ap.parse_args(); print(json.dumps(analyze(a.r14, a.cam, a.ppd, a.expect_sign), indent=1))
