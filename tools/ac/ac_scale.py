r"""ac_scale.py: the plugin's standardization in Python (app/plugins/ac_shm.h ac_to_motion + ac_scale_axes and its
asymmetric scaler), for checks and for the rung simulation inputs. Defaults = the plugin's defaults: surge G
-1.5/+1.0, sway G +-1.5, heave G +-1.0, roll / pitch +-0.5 rad, yaw rate +-1.5 rad/s; channels accG.z, accG.x, accG.y, roll,
pitch, localAngularVel.y; invert per axis (the measured ac_axes.json)."""
import struct

AXES = ("surge", "sway", "heave", "roll", "pitch", "yaw")
MIN = (-1.5, -1.5, -1.0, -0.5, -0.5, -1.5)
MAX = (1.0, 1.5, 1.0, 0.5, 0.5, 1.5)
f32 = lambda x: struct.unpack("<f", struct.pack("<f", x))[0]


def parse_inv(s):
    if not s: return (0,) * 6
    if isinstance(s, dict): return tuple(int(bool(s.get(k, 0))) for k in AXES)
    w = set(x.strip() for x in s.split(",") if x.strip())
    return tuple(int(k in w) for k in AXES)


def channels(p):
    return (p.accG[2], p.accG[0], p.accG[1], p.roll, p.pitch, p.localAngularVel[1])


def scale_one(raw, mn, mx):
    raw = f32(raw)
    if raw < 0: d = mn if mn < -0.001 else -1.0; v = f32(f32(raw / f32(d)) * -100.0)
    else: d = mx if mx > 0.001 else 1.0; v = f32(f32(raw / f32(d)) * 100.0)
    return max(-100.0, min(100.0, v))


def scale(p, inv=None, mn=MIN, mx=MAX):
    inv = inv or (0,) * 6; raw = channels(p)
    return [scale_one(-r if inv[i] else r, mn[i], mx[i]) for i, r in enumerate(raw)], list(raw)
