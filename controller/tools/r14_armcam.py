#!/usr/bin/env python3
"""Camera angle of the blue foam-wrapped axis-0 arm (uncalibrated image-plane estimate).

The arm leaves the hub to the right of the frame. The room is dim and only the top of the arm
is lit, so for each image column in a fixed band the
longest vertical run of lit blue pixels locates that band; a straight line through
the brightness-weighted band centres gives the arm angle. Positive is counter-clockwise in the image (arm tip up).
"""
import math
import sys
import cv2
import numpy as np

X0, X1 = 800, 1140          # columns used: clear of the hub and of the frame edge
Y0, Y1 = 40, 680
RUN_MIN, RUN_MAX = 8, 80    # vertical extent of the lit top band of the arm in pixels
HSV_LO, HSV_HI = (92, 60, 45), (114, 255, 255)
BAND_PAD = 10                # rows around the located band included in the centroid


def arm_angle(frame, band=None):
    """Return (angle_deg, columns_used, rms_px, y_at_x0) or None when the arm is not found.

    `band` is (x0, x1, y0, y1[, hue_lo, hue_hi]) for an arm elsewhere in the image (another camera
    position, a second arm); without it the axis-0 band of the side view is used.

    The room lighting flickers, and a fixed brightness threshold moves the band edges with it
    (0.25 deg of false angle). So the threshold only locates the band; its position in each
    column is the brightness-weighted centroid above half of that column's own peak.
    """
    x0, x1, y0, y1 = (band or (X0, X1, Y0, Y1))[:4]
    hue_lo, hue_hi = band[4:6] if band and len(band) >= 6 else (HSV_LO[0], HSV_HI[0])
    hsv = cv2.cvtColor(frame[y0:y1, x0:x1:2], cv2.COLOR_BGR2HSV)       # every second column
    mask = cv2.inRange(hsv, (hue_lo,) + HSV_LO[1:], (hue_hi,) + HSV_HI[1:])
    m = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 1), np.uint8)) > 0
    rows = np.arange(m.shape[0], dtype=np.int32)[:, None]
    # Length of the lit run ending at each pixel, then the longest run per column.
    run = np.where(m, rows - np.maximum.accumulate(np.where(m, -1, rows), axis=0), 0)
    end = run.argmax(axis=0)
    length = run.max(axis=0)
    ok = (length >= RUN_MIN) & (length <= RUN_MAX)
    if ok.sum() < 30:
        return None
    near = (rows >= end - length + 1 - BAND_PAD) & (rows <= end + BAND_PAD)
    blue = (hsv[:, :, 0] >= hue_lo) & (hsv[:, :, 0] <= hue_hi) & (hsv[:, :, 1] >= HSV_LO[1] - 10)
    v = np.where(near & blue, hsv[:, :, 2], 0).astype(np.float32)
    w = np.clip(v - 0.5 * v.max(axis=0), 0, None)
    total = w.sum(axis=0)
    ok &= total > 0
    if ok.sum() < 30:
        return None
    xs = (x0 + 2 * np.flatnonzero(ok)).astype(float)
    ys = y0 + (w * rows).sum(axis=0)[ok] / total[ok]
    keep = np.ones(len(xs), bool)
    for _ in range(3):
        slope, icpt = np.polyfit(xs[keep], ys[keep], 1)
        res = ys - (slope * xs + icpt)
        rms = float(np.sqrt(np.mean(res[keep] ** 2)))
        new = np.abs(res) <= max(3.0, 2.5 * rms)
        if new.sum() < 30 or (new == keep).all():
            break
        keep = new
    return (-math.degrees(math.atan(slope)), int(keep.sum()), rms, float(slope * x0 + icpt))


def arm_blob(frame, band):
    """Position of an arm seen too obliquely for a line fit: (y, y_left, y_right, x, pixels) or None.

    `band` is (x0, x1, y0, y1[, hue_lo, hue_hi]). y and x are the brightness-weighted centroid of
    the blue pixels in the band, y_left and y_right the centroid row of the left and right half of
    the columns that hold blue: the end that moves more is the arm tip. Image rows grow downwards.

    The weight is the brightness above 0.3 of the band's own bright level, so the lighting flicker
    does not move the centroid with the dim edge of the blob (0.6 px of noise instead of 1 px).
    """
    x0, x1, y0, y1 = band[:4]
    hue_lo, hue_hi = band[4:6] if len(band) >= 6 else (HSV_LO[0], HSV_HI[0])
    hsv = cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (hue_lo, HSV_LO[1], 25), (hue_hi,) + HSV_HI[1:])
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    count = int(mask.sum())
    if count < 300:
        return None
    v = hsv[:, :, 2]
    w = np.clip(np.where(mask, v, 0).astype(np.float32) - 0.3 * np.percentile(v[mask], 95), 0, None)
    rows = np.arange(w.shape[0], dtype=np.float32)[:, None]
    cols = np.flatnonzero(w.sum(axis=0) > 0)
    mid = (cols[0] + cols[-1] + 1) // 2

    def centre(part):
        total = part.sum()
        return float(y0 + (part * rows).sum() / total) if total > 0 else float("nan")
    return (centre(w), centre(w[:, :mid]), centre(w[:, mid:]),
            float(x0 + (w * np.arange(w.shape[1], dtype=np.float32)[None, :]).sum() / w.sum()), count)


def patch_template(frame, band):
    """Half-resolution grey image of the part in `band` (x0, x1, y0, y1), taken while it rests."""
    x0, x1, y0, y1 = band[:4]
    return cv2.resize(cv2.cvtColor(frame[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY), None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)


def arm_patch(frame, band, template):
    """Position of a part that has no colour to find it by (a bare arm tip): (y, nan, nan, x, score) or None.

    `band` is (x0, x1, y0, y1, reach_y[, reach_x]): where the part rests and how far it may travel.
    The template taken at rest is searched for by normalised correlation, which the lighting flicker
    does not change; y and x are the centre of the best match, refined below a pixel. None when the
    best match is poor (score under 0.5) or lies on the border of the searched area, where the part
    itself may be outside. The tuple has the layout of arm_blob().
    """
    x0, x1, y0, y1, reach_y = band[:5]
    reach_x = band[5] if len(band) >= 6 else 24
    sx0, sy0 = max(0, x0 - reach_x), max(0, y0 - reach_y)
    sx1, sy1 = min(frame.shape[1], x1 + reach_x), min(frame.shape[0], y1 + reach_y)
    area = cv2.resize(cv2.cvtColor(frame[sy0:sy1, sx0:sx1], cv2.COLOR_BGR2GRAY), None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    score = cv2.matchTemplate(area, template, cv2.TM_CCOEFF_NORMED)
    _, best, _, (px, py) = cv2.minMaxLoc(score)
    if best < 0.5 or px in (0, score.shape[1] - 1) or py in (0, score.shape[0] - 1):
        return None

    def refine(lo, mid, hi):
        d = lo - 2 * mid + hi
        return 0.0 if d >= 0 else float(np.clip(0.5 * (lo - hi) / d, -0.5, 0.5))
    fy = refine(score[py - 1, px], best, score[py + 1, px]) if 0 < py < score.shape[0] - 1 else 0.0
    fx = refine(score[py, px - 1], best, score[py, px + 1]) if 0 < px < score.shape[1] - 1 else 0.0
    return (sy0 + 2 * (py + fy) + (y1 - y0) / 2, float("nan"), float("nan"), sx0 + 2 * (px + fx) + (x1 - x0) / 2, float(best))


def annotate(frame, result, text="", band=None, row=0):
    """Draw the fitted line over its band; `row` stacks the captions of several arms."""
    out = frame.copy()
    x0, x1 = (band or (X0, X1))[:2]
    if result:
        angle, n, rms, y0 = result
        slope = -math.tan(math.radians(angle))
        cv2.line(out, (x0, int(round(y0))), (x1, int(round(y0 + slope * (x1 - x0)))), (0, 255, 255), 2)
        text = f"{angle:+.2f} deg n={n} rms={rms:.1f} {text}"
    cv2.putText(out, text, (20, 40 + 34 * row), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
    return out


if __name__ == "__main__":
    for path in sys.argv[1:]:
        img = cv2.imread(path)
        r = arm_angle(img)
        print(path, r)
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        for name, (x0, x1, y0, y1) in {"arm": (850, 1100, 265, 335), "above": (850, 1000, 150, 230),
                                       "below": (850, 1100, 380, 480), "green": (1220, 1270, 60, 200)}.items():
            p = hsv[y0:y1, x0:x1].reshape(-1, 3)
            print("  ", name, "H/S/V median", np.median(p, axis=0), "p5", np.percentile(p, 5, axis=0), "p95", np.percentile(p, 95, axis=0))
        cv2.imwrite(path.rsplit(".", 1)[0] + "-angle.jpg", annotate(img, r))
