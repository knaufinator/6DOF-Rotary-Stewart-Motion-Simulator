"""SVG line charts of the report: theme tokens for the HTML page ("css"), literal light colors for standalone files ("light")."""
import json
import math
from html import escape

LIGHT = {"s1": "#2a78d6", "s2": "#eb6834", "s3": "#1baf7a", "s4": "#eda100", "s5": "#008300", "s6": "#6250d6",
         "ink": "#151a22", "ink2": "#4a5361", "ink3": "#6f7886", "rule": "#d9dde3", "surface": "#ffffff"}
FONT = "'IBM Plex Sans', 'Segoe UI', Helvetica, Arial, sans-serif"
MARGIN = (58, 16, 30, 46)  # left, right, top, bottom of one panel


def col(name, mode):
    return f"var(--{name})" if mode == "css" else LIGHT[name]


def ticks(lo, hi, n=6):
    span = hi - lo
    mag = 10 ** math.floor(math.log10(span / n))
    step = next(m * mag for m in (1, 2, 2.5, 5, 10) if span / (m * mag) <= n)
    out, v = [], math.ceil(lo / step - 1e-9) * step
    while v <= hi + 1e-9 * span:
        out.append(round(v, 10))
        v += step
    return out


def marker(shape, x, y, color, mode, r=4.0):
    ring = f"fill:{color};stroke:{col('surface', mode)};stroke-width:1.5"
    if shape == "square":
        return f'<rect x="{x - r * 0.85:.1f}" y="{y - r * 0.85:.1f}" width="{r * 1.7:.1f}" height="{r * 1.7:.1f}" style="{ring}"/>'
    if shape == "triangle":
        return f'<path d="M{x:.1f},{y - r * 1.15:.1f} L{x + r * 1.1:.1f},{y + r * 0.85:.1f} L{x - r * 1.1:.1f},{y + r * 0.85:.1f} Z" style="{ring}"/>'
    if shape == "diamond":
        return f'<path d="M{x:.1f},{y - r * 1.2:.1f} L{x + r * 1.2:.1f},{y:.1f} L{x:.1f},{y + r * 1.2:.1f} L{x - r * 1.2:.1f},{y:.1f} Z" style="{ring}"/>'
    return f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.1f}" style="{ring}"/>'


def swatch(s, x, y, mode, w=26):
    """Legend key of one series: its line style and its marker."""
    c = col(s["color"], mode)
    out = ""
    if s.get("line", True):
        dash = f";stroke-dasharray:{s['dash']}" if s.get("dash") else ""
        out += f'<line x1="{x}" y1="{y}" x2="{x + w}" y2="{y}" style="stroke:{c};stroke-width:2{dash}"/>'
    if s.get("marker"):
        out += marker(s["marker"], x + w / 2, y, c, mode)
    elif s.get("dots"):
        out += f'<circle cx="{x + w / 2}" cy="{y}" r="2.2" style="fill:{c}"/>'
    return out


def panel(p, ox, oy, w, h, mode, uid):
    """One plot at (ox, oy) of size w x h: (svg, hover metadata)."""
    ml, mr, mt, mb = MARGIN
    x0, x1 = p["xlim"]
    y0, y1 = p["ylim"]
    pl, pr, pt, pb = ox + ml, ox + w - mr, oy + mt, oy + h - mb
    sx = lambda v: pl + (v - x0) / (x1 - x0) * (pr - pl)
    sy = lambda v: pb - (v - y0) / (y1 - y0) * (pb - pt)
    ink2, ink3, rule = col("ink2", mode), col("ink3", mode), col("rule", mode)
    o = []
    if p.get("title"):
        o.append(f'<text x="{pl}" y="{oy + 16}" style="fill:{col("ink", mode)};font-size:13px;font-weight:600">{escape(p["title"])}</text>')
    yfmt, xfmt = p.get("yfmt", "{:g}"), p.get("xfmt", "{:g}")
    for v in p.get("yticks") or ticks(y0, y1):
        zero = abs(v) < 1e-12 and y0 < 0
        o.append(f'<line x1="{pl}" y1="{sy(v):.1f}" x2="{pr}" y2="{sy(v):.1f}" style="stroke:{ink3 if zero else rule};stroke-width:1"/>')
        o.append(f'<text x="{pl - 7}" y="{sy(v) + 4:.1f}" text-anchor="end" style="fill:{ink2};font-size:11.5px">{escape(yfmt.format(v))}</text>')
    for v in p.get("xticks") or ticks(x0, x1, 8):
        o.append(f'<line x1="{sx(v):.1f}" y1="{pb}" x2="{sx(v):.1f}" y2="{pb + 4}" style="stroke:{ink3};stroke-width:1"/>')
        o.append(f'<text x="{sx(v):.1f}" y="{pb + 17}" text-anchor="middle" style="fill:{ink2};font-size:11.5px">{escape(xfmt.format(v))}</text>')
    o.append(f'<line x1="{pl}" y1="{pb}" x2="{pr}" y2="{pb}" style="stroke:{ink3};stroke-width:1"/>')
    o.append(f'<text x="{(pl + pr) / 2:.1f}" y="{pb + 35}" text-anchor="middle" style="fill:{ink2};font-size:12px">{escape(p["xlabel"])}</text>')
    o.append(f'<text transform="translate({ox + 14},{(pt + pb) / 2:.1f}) rotate(-90)" text-anchor="middle" style="fill:{ink2};font-size:12px">{escape(p["ylabel"])}</text>')
    o.append(f'<clipPath id="{uid}"><rect x="{pl}" y="{pt - 6}" width="{pr - pl}" height="{pb - pt + 12}"/></clipPath><g clip-path="url(#{uid})">')
    if p.get("diag"):
        a, b = max(x0, y0), min(x1, y1)
        o.append(f'<line x1="{sx(a):.1f}" y1="{sy(a):.1f}" x2="{sx(b):.1f}" y2="{sy(b):.1f}" style="stroke:{ink3};stroke-width:1.2;stroke-dasharray:5 4"/>')
    for v in p.get("hlines", []):
        o.append(f'<line x1="{pl}" y1="{sy(v):.1f}" x2="{pr}" y2="{sy(v):.1f}" style="stroke:{ink3};stroke-width:1.2;stroke-dasharray:5 4"/>')
    meta = []
    for s in p["series"]:
        c = col(s["color"], mode)
        pts = [(sx(x), sy(y)) for x, y in s["pts"]]
        if s.get("line", True) and len(pts) > 1:
            dash = f";stroke-dasharray:{s['dash']}" if s.get("dash") else ""
            d = "M" + " L".join(f"{x:.1f},{y:.1f}" for x, y in pts)
            o.append(f'<path d="{d}" style="fill:none;stroke:{c};stroke-width:2;stroke-linejoin:round;stroke-linecap:round{dash}"/>')
        if s.get("marker"):
            o += [marker(s["marker"], x, y, c, mode) for x, y in pts]
        elif s.get("dots"):
            o += [f'<circle cx="{x:.1f}" cy="{y:.1f}" r="2" style="fill:{c}"/>' for x, y in pts]
        meta.append({"n": s["name"], "c": s["color"], "p": [[round(x, 4), round(y, 4)] for x, y in s["pts"]]})
    o.append("</g>")
    hover = {"x": [x0, x1], "y": [y0, y1], "px": [pl, pr], "py": [pt, pb], "xu": p.get("xunit", ""), "yu": p.get("yunit", ""),
             "xd": p.get("xdigits", 2), "yd": p.get("ydigits", 2), "snap": bool(p.get("snap")), "series": meta}
    return "".join(o), hover


def legend_svg(items, x, y, width, mode):
    """Legend rows starting at (x, y): (svg, height used)."""
    o, cx, cy = [], x, y
    for s in items:
        need = 26 + 8 + 6.4 * len(s["name"]) + 22
        if cx + need > x + width and cx > x:
            cx, cy = x, cy + 20
        o.append(swatch(s, cx, cy, mode))
        o.append(f'<text x="{cx + 33}" y="{cy + 4}" style="fill:{col("ink2", mode)};font-size:12px">{escape(s["name"])}</text>')
        cx += need
    return "".join(o), cy - y + 22


def standalone(panels, legend, cols=None, pw=700, ph=340):
    """One self-contained light SVG: legend on top, the panels in a grid."""
    cols = cols or len(panels)
    rows = math.ceil(len(panels) / cols)
    width = pw * cols
    leg, lh = legend_svg(legend, MARGIN[0], 18, width - MARGIN[0] - 16, "light") if len(legend) > 1 else ("", 4)
    body = []
    for i, p in enumerate(panels):
        svg, _ = panel(p, (i % cols) * pw, lh + (i // cols) * ph, pw, ph, "light", f"clip{i}")
        body.append(svg)
    height = lh + rows * ph
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}" font-family="{FONT}">'
            f'<rect width="{width}" height="{height}" fill="{LIGHT["surface"]}"/>{leg}{"".join(body)}</svg>\n')


def themed(panels, legend, name, pw=700, ph=340):
    """HTML for the page: an HTML legend and one responsive SVG per panel, each carrying its hover data."""
    o = ['<div class="chartset">']
    if len(legend) > 1:
        o.append('<div class="legend">')
        for s in legend:
            o.append(f'<span><svg viewBox="0 0 26 12" width="26" height="12" aria-hidden="true">{swatch(s, 0, 6, "css")}</svg>{escape(s["name"])}</span>')
        o.append("</div>")
    o.append(f'<div class="panels n{len(panels)}">')
    for i, p in enumerate(panels):
        svg, hover = panel(p, 0, 0, pw, ph, "css", f"{name}-clip{i}")
        o.append(f'<div class="plot"><svg class="chart" viewBox="0 0 {pw} {ph}" role="img" aria-label="{escape(p.get("title") or p["ylabel"], quote=True)}" '
                 f'data-hover="{escape(json.dumps(hover, separators=(",", ":")), quote=True)}">{svg}</svg></div>')
    o.append("</div></div>")
    return "".join(o)
