r"""ac_axis_check.py: MEASURE the sign of every AC channel the plugin uses, from an ACRAW1 recording of a car that moves
(the owner driving, or a replay if AC updates the physics page in replays). The truth comes from the car's own geometry, not
from documents:
  forward  = midpoint of the front contact points - midpoint of the rear ones (tyreContactPoint FL FR RL RR, world frame)
  right    = midpoint of the right contact points - midpoint of the left ones
  up       = world +Y (READ-FROM-CODE: AC's world is Y-up; cross-checked below by two physical priors)
  surge_t  = d(velocity)/dt . forward / g      sway_t = d(velocity)/dt . right / g      heave_t = d(velocity)/dt . up / g
  roll_t   = asin(-(right . up))  (+ = right side down)     pitch_t = asin(forward . up)  (+ = nose up)
  yaw_t    = -(d(forward)/dt . right)  (+ = nose turns left)
Each AC channel (accG.z, accG.x, accG.y, roll, pitch, localAngularVel.y) is smoothed like the truth (+-30 ms) and correlated
with it. sign = sign(corr); the plugin's <axis>_inv = 1 where the sign is negative. An axis is VERIFIED only with
|corr| >= 0.7 and enough excitation (truth std over a floor). Physical priors (independent of the Y-up assumption): braking
dives the nose (corr(surge, pitch) > 0) and a car rolls to the outside of a turn (corr(sway, roll) < 0).
Output: JSON (stdout, and --out ac_axes.json for the runner). MEASURED from the file named.
  python ac_axis_check.py REC.acraw [--out ac_axes.json] [--min-speed 5]
"""
import argparse, hashlib, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ac_layout as L

G = 9.81
AXES = ("surge", "sway", "heave", "roll", "pitch", "yaw")
SRC = ("accG.z", "accG.x", "accG.y", "roll", "pitch", "localAngularVel.y")
FLOOR = (0.05, 0.08, 0.02, 0.003, 0.002, 0.05)    # truth std needed to judge the axis (g, g, g, rad, rad, rad/s)


def smooth(x, w):
    if w < 1: return x
    k = np.ones(2 * w + 1) / (2 * w + 1)
    return np.convolve(x, k, mode="same")


def analyze(path, min_speed=5.0, win_s=0.03):
    _, recs = L.read_rec(path)
    raw = [r for r in recs if r["type"] == L.REC_RAW]
    if len(raw) < 500: return {"ok": False, "why": "only %d raw samples" % len(raw)}
    t = np.array([r["t"] for r in raw])
    P = [r["phys"] for r in raw]
    vel = np.array([list(p.velocity) for p in P]); spd = np.linalg.norm(vel, axis=1)
    cp = np.array([[list(p.tyreContactPoint[i]) for i in range(4)] for p in P])     # n x 4 x 3
    ac = np.array([[p.accG[2], p.accG[0], p.accG[1], p.roll, p.pitch, p.localAngularVel[1]] for p in P])
    rate = (len(t) - 1) / (t[-1] - t[0]); w = max(1, int(round(win_s * rate)))
    fwd3 = (cp[:, 0] + cp[:, 1]) / 2 - (cp[:, 2] + cp[:, 3]) / 2
    rgt3 = (cp[:, 1] + cp[:, 3]) / 2 - (cp[:, 0] + cp[:, 2]) / 2
    geom_ok = np.linalg.norm(fwd3, axis=1) > 0.5
    up = np.array([0.0, 1.0, 0.0])
    f3n = fwd3 / np.maximum(np.linalg.norm(fwd3, axis=1, keepdims=True), 1e-9)
    r3n = rgt3 / np.maximum(np.linalg.norm(rgt3, axis=1, keepdims=True), 1e-9)
    fh = fwd3.copy(); fh[:, 1] = 0; fh /= np.maximum(np.linalg.norm(fh, axis=1, keepdims=True), 1e-9)
    rh = rgt3.copy(); rh[:, 1] = 0; rh /= np.maximum(np.linalg.norm(rh, axis=1, keepdims=True), 1e-9)
    # central differences over +-w samples (real time stamps)
    i = np.arange(w, len(t) - w)
    dt = (t[i + w] - t[i - w])[:, None]
    a_w = (vel[i + w] - vel[i - w]) / dt
    dfh = (fh[i + w] - fh[i - w]) / dt
    truth = np.stack([np.sum(a_w * fh[i], 1) / G, np.sum(a_w * rh[i], 1) / G, a_w[:, 1] / G,
                      np.arcsin(np.clip(-(r3n[i] @ up), -1, 1)), np.arcsin(np.clip(f3n[i] @ up, -1, 1)),
                      -np.sum(dfh * rh[i], 1)], 1)
    acs = np.stack([smooth(ac[:, k], w)[i] for k in range(6)], 1)
    truth[:, 3] = smooth(truth[:, 3], w); truth[:, 4] = smooth(truth[:, 4], w)
    m = (spd[i] >= min_speed) & geom_ok[i] & np.all(np.isfinite(truth), 1)
    out = {"file": path, "sha256": hashlib.sha256(open(path, "rb").read()).hexdigest(), "label": "MEASURED", "samples": int(len(t)),
           "rate_hz": round(float(rate), 2), "used": int(m.sum()), "min_speed": min_speed, "speed_max_ms": round(float(spd.max()), 2),
           "heave_accG_y_mean_g": round(float(np.mean(ac[:, 2])), 4), "axes": {}, "inv": {}}
    if m.sum() < 300:
        out.update(ok=False, why="the car moved (>= %.0f m/s) in only %d samples" % (min_speed, int(m.sum())))
        return out
    allv = True
    for k, ax in enumerate(AXES):
        x, y = acs[m, k], truth[m, k]
        sx, sy = float(np.std(x)), float(np.std(y))
        c = float(np.corrcoef(x, y)[0, 1]) if sx > 0 and sy > 0 else 0.0
        ver = abs(c) >= 0.7 and sy >= FLOOR[k]
        allv &= ver
        out["axes"][ax] = {"ac": SRC[k], "corr": round(c, 4), "sign": 1 if c >= 0 else -1, "ratio_std": round(sx / sy, 3) if sy > 0 else None,
                           "truth_std": round(sy, 5), "floor": FLOOR[k], "verified": ver}
        out["inv"][ax] = 1 if c < 0 else 0
    sg = {ax: out["axes"][ax]["sign"] for ax in AXES}
    bs = lambda k: acs[m, AXES.index(k)] * sg[k]
    pr_pitch = float(np.corrcoef(bs("surge"), bs("pitch"))[0, 1]); pr_roll = float(np.corrcoef(bs("sway"), bs("roll"))[0, 1])
    out["priors"] = {"corr_surge_pitch": round(pr_pitch, 3), "want": "> 0 (braking dives the nose)",
                     "corr_sway_roll": round(pr_roll, 3), "want_roll": "< 0 (rolls to the outside of a turn)"}
    pri_ok = pr_pitch > 0.1 and pr_roll < -0.1
    out["verified_all"] = bool(allv); out["priors_ok"] = bool(pri_ok)
    out["ok"] = bool(allv and pri_ok)
    out["why"] = "OK" if out["ok"] else "; ".join([ax + " not verified" for ax in AXES if not out["axes"][ax]["verified"]] + ([] if pri_ok else ["physical priors not met"]))
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("file"); ap.add_argument("--out", default=""); ap.add_argument("--min-speed", type=float, default=5.0)
    a = ap.parse_args()
    r = analyze(a.file, a.min_speed)
    s = json.dumps(r, indent=1); print(s)
    if a.out: open(a.out, "w").write(s)
    sys.exit(0 if r.get("ok") else 1)
