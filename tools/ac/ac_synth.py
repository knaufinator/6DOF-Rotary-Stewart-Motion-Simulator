r"""ac_synth.py: a SYNTHETIC Assetto Corsa writer for tests (no game): it creates the three pages under a TEST prefix
(never the real "Local\acpmf_": refused) and writes a kinematically consistent drive at --hz (default 333.33, AC's physics
step) for --secs. Every field the plugin and ac_axis_check.py read is consistent: world velocity, wheel contact points (FL FR
RL RR), body accelerations, roll / pitch angles and the yaw rate all come from one path, so ac_axis_check.py must recover
the --truth sign convention from the contact points alone.

Truth convention (--truth sx,sy,sz,sroll,spitch,syaw, default -1,1,1,1,1,-1): the synthetic "AC" reports
  accG.x = sx * sway_right_g, accG.y = sy * up_g, accG.z = sz * surge_g, roll = sroll * right_side_down,
  pitch = spitch * nose_up, localAngularVel.y = syaw * yaw_left_rate
Hiccups for tests: --stall-at S --stall-ms M (no update for M ms at S s), --pause-at S --pause-s P (status PAUSE, no update).
Writes the body then packetId last (two copies), so a reader racing it can see a torn copy.
SIMULATION / test data only: never use for rungs.
  python ac_synth.py --prefix Local\stewart_acsim_ --secs 30
"""
import argparse, ctypes, json, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ac_layout as L, ac_win as W

G = 9.81


def state(t, k):
    """Path at time t: returns dict of world/body quantities. k = amplitude scale."""
    v = 22.0 + 8.0 * math.sin(0.31 * t)                       # m/s forward speed
    dv = 8.0 * 0.31 * math.cos(0.31 * t)                      # m/s2 surge (+ = speeding up)
    psi_dot = k * (0.45 * math.sin(0.73 * t) + 0.15 * math.sin(2.1 * t))   # rad/s, + = nose turns RIGHT in this world
    psi = k * (-0.45 / 0.73 * math.cos(0.73 * t) - 0.15 / 2.1 * math.cos(2.1 * t))
    up = k * (-0.03 * 81.0 * math.sin(9.0 * t))               # m/s2 heave (bumps)
    yb = k * 0.03 * math.sin(9.0 * t)                         # m heave displacement
    vy = k * 0.03 * 9.0 * math.cos(9.0 * t)                   # m/s heave velocity
    roll_rd = -0.02 * (v * psi_dot / G) + k * 0.004 * math.sin(3.3 * t)   # rad, + = right side down: rolls to the outside
    pitch_nu = 0.012 * dv / 2.5 + k * 0.004 * math.sin(1.7 * t)           # rad, + = nose up: squats accelerating, dives braking
    return dict(v=v, dv=dv, psi=psi, psi_dot=psi_dot, up=up, yb=yb, roll=roll_rd, pitch=pitch_nu, sway=v * psi_dot, vy=vy)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prefix", default=r"Local\stewart_acsim_"); ap.add_argument("--hz", type=float, default=1000.0 / 3.0)
    ap.add_argument("--secs", type=float, default=30.0); ap.add_argument("--amp", type=float, default=1.0)
    ap.add_argument("--truth", default="-1,1,1,1,1,-1"); ap.add_argument("--stall-at", type=float, default=-1); ap.add_argument("--stall-ms", type=float, default=0)
    ap.add_argument("--pause-at", type=float, default=-1); ap.add_argument("--pause-s", type=float, default=0)
    ap.add_argument("--status", type=int, default=2); ap.add_argument("--ready-file", default="")
    a = ap.parse_args()
    if a.prefix.lower() == L.REAL_PREFIX.lower(): sys.exit("refused: the real AC page names (%s) are never written" % L.REAL_PREFIX)
    sx, sy, sz, sr, sp, syaw = [float(x) for x in a.truth.split(",")]
    W.set_priority(W.HIGH); W.no_power_throttling()
    phys = W.Mapping(a.prefix + "physics", 4096, create=True)
    gfx = W.Mapping(a.prefix + "graphics", 1024, create=True)
    sta = W.Mapping(a.prefix + "static", 2048, create=True)
    def wstr(m, off, s, n): m.write(off, s.encode("utf-16-le")[: 2 * (n - 1)].ljust(2 * n, b"\0"))
    wstr(sta, L.STATIC_SM, "1.7", 15); wstr(sta, L.STATIC_AC, "synthetic", 15)
    wstr(sta, L.STATIC_CAR, "synthetic_car", 33); wstr(sta, L.STATIC_TRACK, "synthetic_track", 33)
    gfx.write(L.GFX_STATUS, ctypes.c_int32(a.status))
    p = L.Physics(); pid = 0; x = z = 0.0; t_prev = 0.0
    half_track, half_wb, h0 = 0.8, 1.3, 0.35
    print(json.dumps({"synth": "ready", "prefix": a.prefix, "hz": a.hz, "truth": a.truth}), flush=True)
    if a.ready_file: open(a.ready_file, "w").write("ready")
    t0 = time.perf_counter(); n = 0; period = 1.0 / a.hz
    while True:
        n += 1
        t_due = t0 + n * period
        while True:
            d = t_due - time.perf_counter()
            if d <= 0: break
            time.sleep(d - 0.001 if d > 0.0015 else 0)
        t = time.perf_counter() - t0
        if t > a.secs: break
        if a.stall_at >= 0 and a.stall_at <= t < a.stall_at + a.stall_ms / 1000.0: continue
        if a.pause_at >= 0 and a.pause_at <= t < a.pause_at + a.pause_s:
            gfx.write(L.GFX_STATUS, ctypes.c_int32(3)); continue
        gfx.write(L.GFX_STATUS, ctypes.c_int32(a.status))
        s = state(t, a.amp); dt = t - t_prev; t_prev = t
        fwd = (math.sin(s["psi"]), 0.0, math.cos(s["psi"])); right = (math.cos(s["psi"]), 0.0, -math.sin(s["psi"]))
        x += s["v"] * fwd[0] * dt; z += s["v"] * fwd[2] * dt
        cg = (x, 100.0 + h0 + s["yb"], z)
        p.velocity[:] = [s["v"] * fwd[0], s["vy"], s["v"] * fwd[2]]
        p.accG[:] = [sx * s["sway"] / G, sy * s["up"] / G, sz * s["dv"] / G]
        p.roll = sr * s["roll"]; p.pitch = sp * s["pitch"]; p.heading = s["psi"]
        p.localAngularVel[:] = [0.0, syaw * (-s["psi_dot"]), 0.0]
        p.localVelocity[:] = [0.0, 0.0, s["v"]]; p.speedKmh = s["v"] * 3.6
        for i, (fb, lr) in enumerate(((1, -1), (1, 1), (-1, -1), (-1, 1))):   # FL FR RL RR
            dy = -h0 - lr * half_track * s["roll"] + fb * half_wb * s["pitch"]   # right side down: right wheels (lr=+1) lower; nose up: front higher
            p.tyreContactPoint[i][:] = [cg[0] + fb * half_wb * fwd[0] + lr * half_track * right[0], cg[1] + dy,
                                        cg[2] + fb * half_wb * fwd[2] + lr * half_track * right[2]]
        pid += 1; p.packetId = pid
        b = bytes(p)
        phys.write(4, b[4:])                 # body first,
        phys.write(0, b[:4])                 # packetId last
        gfx.write(L.GFX_ICURTIME, ctypes.c_int32(int(t * 1000)))
        gfx.write(L.GFX_CARCOORD, (ctypes.c_float * 3)(*cg))
    print(json.dumps({"synth": "done", "writes": pid, "secs": round(time.perf_counter() - t0, 3)}), flush=True)
    for m in (phys, gfx, sta): m.close()


if __name__ == "__main__":
    main()
