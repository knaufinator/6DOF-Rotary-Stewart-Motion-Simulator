"""Builds the motor-0 IK pose-stream test report from the run folders: README.md + figures/*.svg + report.html.

usage: make_report.py <evidence folder> <output folder>
"""
import math
import re
import statistics
import sys
from html import escape
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import report_charts as ch
from report_data import PPD, drive_model, load, peaks, settings, trace

EV, OUT = Path(sys.argv[1]), Path(sys.argv[2])
TITLE = "R14 motor 0 IK pose-stream test report"
FW_SHA = "e01d1ef22dd57d4202d8605fb003c187162a5dcf7ce65e546c8bc26c0dcbdd03"
MINUS, DASH = "\u2212", "\u2014"
PW, PH = 480, 320


# ---------------------------------------------------------------- formatting
def num(v, n=1):
    if v is None:
        return DASH
    s = f"{v:.{n}f}"
    if float(s) == 0:
        s = s.lstrip("-")
    return s.replace("-", MINUS)


def sgn(v, n=1):
    if v is None:
        return DASH
    s = f"{v:+.{n}f}"
    if float(s) == 0:
        s = s[1:]
    return s.replace("-", MINUS)


def pct(gain):
    return sgn((gain - 1) * 100, 1)


def whole(v):
    return DASH if v is None else f"{int(round(v))}"


def bold(s, on):
    return f"**{s}**" if on else s


def spans(nums):
    """'020-024, 027' for a sorted list of run numbers."""
    out, start, prev = [], None, None
    for n in nums:
        if prev is not None and int(n) == int(prev) + 1:
            prev = n
            continue
        if start is not None:
            out.append(start if start == prev else f"{start}\u2013{prev}")
        start = prev = n
    out.append(start if start == prev else f"{start}\u2013{prev}")
    return ", ".join(out)


def rng(vals, n=1, unit=""):
    vals = [v for v in vals if v is not None]
    lo, hi = min(vals), max(vals)
    return f"{num(lo, n)}{unit}" if num(lo, n) == num(hi, n) else f"{num(lo, n)} to {num(hi, n)}{unit}"


# ---------------------------------------------------------------- data
runs = load(EV)
R = {r["num"]: r for r in runs}
SETS = settings(runs)
SID = {r["num"]: s["id"] for s in SETS for r in s["runs"]}
BYID = {s["id"]: s for s in SETS}
NICK = {"S04": "baseline", "S12": "tune A", "S13": "tune B", "S14": "tune C"}
for sid, want in {"S01": (False, 0, 0), "S04": (True, 0, 0), "S10": (True, 0, 20), "S11": (True, 0, 30), "S12": (True, 40, 24)}.items():
    k = BYID[sid]["key"]
    assert (k[0], k[3], k[4]) == want, (sid, k)


def short(sid):
    interp, stream, interval, lp, lead, tau = BYID[sid]["key"]
    s = f"interp {interval:g} ms" if interp else "hold"
    if stream != 10:
        s += f", stream {stream:g} ms"
    if lp:
        s += f", low-pass {lp:g} Hz"
    if lead:
        s += f", lead {lead:g} ms"
    return s


def label(sid):
    return f"{sid} {NICK[sid]}" if sid in NICK else f"{sid} {short(sid)}"


def pick(*nums):
    return [R[n] for n in nums]


BASE_SMALL = pick("020", "021", "022", "023", "024", "027", "028", "029", "030")
LEAD20 = pick("080", "081", "082", "083", "084", "085")
LEAD30 = pick("086", "087", "088", "089", "090", "091")
TUNEA_SMALL = pick("110", "111", "112", "113", "114", "115")
TUNEA_LARGE = pick("120", "121", "122", "123", "124", "125", "126")
BASE_LARGE = pick("060", "061", "062", "063", "064")
SAME = [r for r in runs if r["kind"] == "sine" and abs(r["hz"] - 1) < 1e-6 and r["amp_nominal"] == 5]
SINES = [r for r in runs if r["kind"] == "sine"]
STEPS = [r for r in runs if r["kind"] == "step"]
K, TAU, DELAY, MODEL_RMS = drive_model(pick("020", "021", "022", "023", "024", "027", "028", "029", "030"))
TUNEA_ALL = [r for r in SINES if SID[r["num"]] == "S12"]
BASE_ALL = [r for r in SINES if SID[r["num"]] == "S04"]


def notes(r):
    out = []
    if abs(r["arm_gain"] - 1) > 0.05:
        out.append("arm amplitude off by more than 5 %")
    if r["sat"]:
        out.append("rate cap bound")
    if r["clamp"]:
        out.append("window clamped")
    if r["issued_max"] is not None and r["issued_max"] >= 0.995 * r["rate"]:
        out.append("issued rate at the cap")
    if r["wrapped"]:
        out.append("lag unwrapped by one period")
    return "; ".join(out)


# ---------------------------------------------------------------- document model
class Doc:
    def __init__(self):
        self.blocks = []

    def add(self, kind, **kw):
        self.blocks.append((kind, kw))

    def h2(self, text):
        self.add("h2", text=text)

    def h3(self, text):
        self.add("h3", text=text)

    def p(self, text):
        self.add("p", text=text)

    def ul(self, items):
        self.add("ul", items=items)

    def code(self, text):
        self.add("code", text=text)

    def table(self, caption, head, rows, left=(0,), note=None):
        self.add("table", caption=caption, head=head, rows=rows, left=set(left), note=note)

    def fig(self, name, caption, panels, legend, cols=None):
        self.add("fig", name=name, caption=caption, panels=panels, legend=legend, cols=cols)

    def tiles(self, items):
        self.add("tiles", items=items)


def inline(s):
    s = escape(str(s), quote=False)
    s = re.sub(r"`([^`]+)`", r"<code>\1</code>", s)
    return re.sub(r"\*\*([^*]+)\*\*", r"<strong>\1</strong>", s)


def slug(text):
    return re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")


def to_markdown(doc, meta):
    o = [f"# {TITLE}", ""]
    o += ["| | |", "|---|---|"] + [f"| **{k}** | {v} |" for k, v in meta] + [""]
    for kind, b in doc.blocks:
        if kind == "h2":
            o += [f"## {b['text']}", ""]
        elif kind == "h3":
            o += [f"### {b['text']}", ""]
        elif kind == "p":
            o += [b["text"], ""]
        elif kind == "ul":
            o += [f"- {i}" for i in b["items"]] + [""]
        elif kind == "code":
            o += ["```", b["text"], "```", ""]
        elif kind == "tiles":
            o += [f"- **{t[0]}:** {t[1]} ({t[2]})" for t in b["items"]] + [""]
        elif kind == "table":
            head = b["head"]
            o += [f"**{b['caption']}**", "", "| " + " | ".join(head) + " |",
                  "|" + "|".join("---" if i in b["left"] else "---:" for i in range(len(head))) + "|"]
            o += ["| " + " | ".join(str(c) for c in row) + " |" for row in b["rows"]]
            o += [""] + ([f"_{b['note']}_", ""] if b["note"] else [])
        elif kind == "fig":
            (OUT / "figures").mkdir(parents=True, exist_ok=True)
            (OUT / "figures" / f"{b['name']}.svg").write_text(
                ch.standalone(b["panels"], b["legend"], cols=b["cols"] or min(2, len(b["panels"])), pw=PW, ph=PH), encoding="utf-8", newline="\n")
            alt = re.sub(r"^Figure \d+\. ", "", b["caption"]).split(". ")[0]
            o += [f"![{alt}](figures/{b['name']}.svg)", "", f"_{b['caption']}_", ""]
    return "\n".join(o)


def to_html(doc, meta):
    heads = [b["text"] for kind, b in doc.blocks if kind == "h2"]
    o = [PAGE_HEAD, '<div class="wrap"><header>',
         '<p class="eyebrow">6DOF rotary Stewart platform \u00b7 R14 PCB \u00b7 bring-up evidence</p>', f"<h1>{escape(TITLE)}</h1>", '<dl class="meta">']
    o += [f"<div><dt>{escape(k)}</dt><dd>{inline(v)}</dd></div>" for k, v in meta]
    o += ["</dl></header>", '<nav class="toc" aria-label="Contents"><ol>']
    o += [f'<li><a href="#{slug(h)}">{escape(h.split(" ", 1)[1])}</a></li>' for h in heads]
    o += ["</ol></nav>", "<main>"]
    opened = False
    for kind, b in doc.blocks:
        if kind == "h2":
            num_, text = b["text"].split(" ", 1)
            o.append(("</section>" if opened else "") + f'<section id="{slug(b["text"])}"><h2><span>{escape(num_)}</span>{escape(text)}</h2>')
            opened = True
        elif kind == "h3":
            o.append(f'<h3 id="{slug(b["text"])}">{inline(b["text"])}</h3>')
        elif kind == "p":
            o.append(f"<p>{inline(b['text'])}</p>")
        elif kind == "ul":
            o.append("<ul>" + "".join(f"<li>{inline(i)}</li>" for i in b["items"]) + "</ul>")
        elif kind == "code":
            o.append(f'<div class="scroll"><pre>{escape(b["text"])}</pre></div>')
        elif kind == "tiles":
            o.append('<div class="tiles">' + "".join(
                f'<div class="tile"><p class="k">{escape(t[0])}</p><p class="v">{escape(t[1])}</p><p class="s">{escape(t[2])}</p></div>' for t in b["items"]) + "</div>")
        elif kind == "table":
            cls = lambda i: ' class="l"' if i in b["left"] else ""
            o.append(f'<figure class="tbl"><figcaption>{inline(b["caption"])}</figcaption><div class="scroll"><table><thead><tr>')
            o += [f"<th{cls(i)}>{inline(h)}</th>" for i, h in enumerate(b["head"])]
            o.append("</tr></thead><tbody>")
            for row in b["rows"]:
                o.append("<tr>" + "".join(f"<td{cls(i)}>{inline(c)}</td>" for i, c in enumerate(row)) + "</tr>")
            o.append("</tbody></table></div>" + (f'<p class="note">{inline(b["note"])}</p>' if b["note"] else "") + "</figure>")
        elif kind == "fig":
            o.append(f'<figure class="fig">{ch.themed(b["panels"], b["legend"], b["name"], pw=PW, ph=PH)}<figcaption>{inline(b["caption"])}</figcaption></figure>')
    o += ["</section></main>", f'<footer><p>Generated by <code>host-tools/make_report.py</code> from {len(runs)} run folders. Every figure in the tables is read from the run\'s <code>result.json</code>.</p></footer></div>', PAGE_SCRIPT]
    return "\n".join(o)


PAGE_HEAD = """<title>R14 Motor 0 IK Test Report</title>
<meta name="claude:viewport-fit-sides" content="cover">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@400;500&family=IBM+Plex+Sans+Condensed:wght@400;500;600&family=IBM+Plex+Sans:wght@400;500;600&display=swap">
<style>
:root{--bg:#f5f6f8;--surface:#ffffff;--surface2:#eceef2;--ink:#151a22;--ink2:#4a5361;--ink3:#6f7886;--rule:#d9dde3;--accent:#0d5f73;--shadow:rgb(20 30 45 / .14);
--s1:#2a78d6;--s2:#eb6834;--s3:#1baf7a;--s4:#eda100;--s5:#008300;--s6:#6250d6;
--sans:'IBM Plex Sans','Segoe UI',Helvetica,Arial,sans-serif;--cond:'IBM Plex Sans Condensed','Arial Narrow','Segoe UI',Arial,sans-serif;--mono:'IBM Plex Mono',Consolas,'Courier New',monospace}
@media (prefers-color-scheme: dark){:root:not([data-theme="light"]){--bg:#12151a;--surface:#1a1e25;--surface2:#232831;--ink:#e8ebef;--ink2:#b3bac5;--ink3:#8c95a3;--rule:#2c323b;--accent:#6fc3d6;--shadow:rgb(0 0 0 / .5);
--s1:#3987e5;--s2:#d95926;--s3:#199e70;--s4:#c98500;--s5:#008300;--s6:#9085e9;color-scheme:dark}}
:root[data-theme="dark"]{--bg:#12151a;--surface:#1a1e25;--surface2:#232831;--ink:#e8ebef;--ink2:#b3bac5;--ink3:#8c95a3;--rule:#2c323b;--accent:#6fc3d6;--shadow:rgb(0 0 0 / .5);
--s1:#3987e5;--s2:#d95926;--s3:#199e70;--s4:#c98500;--s5:#008300;--s6:#9085e9;color-scheme:dark}
*{box-sizing:border-box}
body{background:var(--bg);color:var(--ink);font:15px/1.58 var(--sans);padding-block:28px 56px;padding-left:max(16px,env(safe-area-inset-left,0px));padding-right:max(16px,env(safe-area-inset-right,0px))}
.wrap{max-width:1180px;margin:0 auto;display:flex;flex-direction:column;gap:28px}
header{border-top:3px solid var(--accent);padding-top:18px;display:flex;flex-direction:column;gap:12px}
.eyebrow{margin:0;font:500 12px/1.3 var(--cond);letter-spacing:.09em;text-transform:uppercase;color:var(--accent)}
h1{margin:0;font:600 clamp(26px,4.4vw,38px)/1.12 var(--cond);letter-spacing:-.005em;text-wrap:balance}
.meta{margin:0;display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,250px),1fr));gap:10px 28px}
.meta dt{font:500 11.5px/1.3 var(--cond);letter-spacing:.07em;text-transform:uppercase;color:var(--ink3)}
.meta dd{margin:2px 0 0;font-size:14px;overflow-wrap:anywhere}
.toc ol{margin:0;padding:12px 16px 12px 36px;columns:2 260px;column-gap:36px;background:var(--surface);border:1px solid var(--rule);border-radius:6px;font-size:14px}
.toc li{break-inside:avoid;padding:2px 0}
a{color:var(--accent);text-underline-offset:2px}
main{display:flex;flex-direction:column;gap:40px;min-width:0}
section{display:flex;flex-direction:column;gap:14px;min-width:0;scroll-margin-top:16px}
h2{margin:0;padding-bottom:8px;border-bottom:1px solid var(--rule);font:600 23px/1.2 var(--cond);text-wrap:balance}
h2 span{color:var(--accent);margin-right:.55em;font-variant-numeric:tabular-nums}
h3{margin:14px 0 0;font:600 17px/1.3 var(--cond);text-wrap:balance}
p,ul{margin:0;max-width:74ch}
ul{padding-left:20px;display:flex;flex-direction:column;gap:5px}
code,pre{font-family:var(--mono);font-size:.86em}
code{background:var(--surface2);padding:1px 4px;border-radius:3px;overflow-wrap:anywhere}
.scroll{overflow-x:auto;max-width:100%;border:1px solid var(--rule);border-radius:6px;background:var(--surface)}
pre{margin:0;padding:12px 14px;font-size:12.5px;line-height:1.5}
.tiles{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,205px),1fr));gap:10px}
.tile{background:var(--surface);border:1px solid var(--rule);border-radius:6px;padding:12px 14px;display:flex;flex-direction:column;gap:3px;min-width:0}
.tile p{margin:0}
.tile .k{font:500 11.5px/1.3 var(--cond);letter-spacing:.07em;text-transform:uppercase;color:var(--ink3)}
.tile .v{font:600 24px/1.2 var(--cond);font-variant-numeric:tabular-nums}
.tile .s{font-size:12.5px;line-height:1.4;color:var(--ink2)}
figure{margin:0;display:flex;flex-direction:column;gap:6px;min-width:0}
figcaption{font-size:13.5px;line-height:1.45;color:var(--ink2);max-width:90ch}
.tbl figcaption{font-weight:600;color:var(--ink)}
.fig figcaption{order:2}
table{border-collapse:collapse;min-width:100%;font:13px/1.35 var(--cond);font-variant-numeric:tabular-nums}
th,td{padding:5px 9px;text-align:right}
th{vertical-align:bottom;font-weight:600;color:var(--ink2);background:var(--surface2);min-width:4.6em}
td{white-space:nowrap;border-top:1px solid var(--rule);background:var(--surface)}
th.l,td.l{text-align:left}
td.l:not(:first-child){white-space:normal;min-width:13em}
th:first-child,td:first-child{position:sticky;left:0;z-index:1;border-right:1px solid var(--rule)}
td strong{color:var(--accent)}
.note{font-size:12.5px;color:var(--ink3);max-width:90ch}
.chartset{background:var(--surface);border:1px solid var(--rule);border-radius:6px;padding:12px;display:flex;flex-direction:column;gap:8px}
.legend{display:flex;flex-wrap:wrap;gap:4px 18px;font:13px/1.4 var(--cond);color:var(--ink2)}
.legend span{display:inline-flex;align-items:center;gap:6px}
.panels{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,400px),1fr));gap:8px}
.plot{position:relative;min-width:0;max-width:640px}
svg.chart{display:block;width:100%;height:auto;font-family:var(--cond);touch-action:pan-y}
.tip{position:absolute;top:4px;pointer-events:none;background:var(--surface);border:1px solid var(--rule);border-radius:4px;padding:6px 9px;font:12.5px/1.45 var(--cond);font-variant-numeric:tabular-nums;box-shadow:0 3px 10px var(--shadow);white-space:nowrap;z-index:2}
.tip b{display:block;font-weight:600}
.tip i{display:inline-block;width:9px;height:9px;border-radius:2px;margin-right:6px}
footer{border-top:1px solid var(--rule);padding-top:12px;font-size:12.5px;color:var(--ink3)}
footer p{max-width:none}
</style>"""

PAGE_SCRIPT = """<script>
document.querySelectorAll('svg.chart').forEach(function (svg) {
  var m = JSON.parse(svg.dataset.hover), box = svg.parentElement, vb = svg.viewBox.baseVal, ns = 'http://www.w3.org/2000/svg';
  var tip = document.createElement('div'); tip.className = 'tip'; tip.hidden = true; box.appendChild(tip);
  var g = document.createElementNS(ns, 'g'); g.setAttribute('pointer-events', 'none'); svg.appendChild(g);
  var sx = function (v) { return m.px[0] + (v - m.x[0]) / (m.x[1] - m.x[0]) * (m.px[1] - m.px[0]); };
  var sy = function (v) { return m.py[1] - (v - m.y[0]) / (m.y[1] - m.y[0]) * (m.py[1] - m.py[0]); };
  var fmt = function (v, d) { return v.toFixed(d).replace('-', '\\u2212'); };
  function nearest(pts, x) { var b = null; pts.forEach(function (p) { if (!b || Math.abs(p[0] - x) < Math.abs(b[0] - x)) b = p; }); return b; }
  function leave() { tip.hidden = true; g.replaceChildren(); }
  function move(e) {
    var r = svg.getBoundingClientRect(), vx = (e.clientX - r.left) / r.width * vb.width;
    if (vx < m.px[0] - 10 || vx > m.px[1] + 10) return leave();
    var x = m.x[0] + (vx - m.px[0]) / (m.px[1] - m.px[0]) * (m.x[1] - m.x[0]), tol = (m.x[1] - m.x[0]) * 0.03;
    if (m.snap) { var best = null; m.series.forEach(function (s) { var p = nearest(s.p, x); if (p && (best === null || Math.abs(p[0] - x) < Math.abs(best - x))) best = p[0]; }); x = best; tol = (m.x[1] - m.x[0]) * 0.004; }
    g.replaceChildren(); tip.replaceChildren();
    var line = document.createElementNS(ns, 'line');
    line.setAttribute('x1', sx(x)); line.setAttribute('x2', sx(x)); line.setAttribute('y1', m.py[0]); line.setAttribute('y2', m.py[1]);
    line.style.stroke = 'var(--ink3)'; line.style.strokeWidth = 1; g.appendChild(line);
    var head = document.createElement('b'); head.textContent = fmt(x, m.xd) + ' ' + m.xu; tip.appendChild(head);
    var shown = 0;
    m.series.forEach(function (s) {
      var p = nearest(s.p, x);
      if (!p || Math.abs(p[0] - x) > tol || p[1] < m.y[0] || p[1] > m.y[1]) return;
      var c = document.createElementNS(ns, 'circle');
      c.setAttribute('cx', sx(p[0])); c.setAttribute('cy', sy(p[1])); c.setAttribute('r', 4.5);
      c.style.fill = 'var(--' + s.c + ')'; c.style.stroke = 'var(--surface)'; c.style.strokeWidth = 2; g.appendChild(c);
      var row = document.createElement('div'), sw = document.createElement('i');
      sw.style.background = 'var(--' + s.c + ')'; row.appendChild(sw);
      row.appendChild(document.createTextNode(s.n + ': ' + fmt(p[1], m.yd) + ' ' + m.yu)); tip.appendChild(row); shown++;
    });
    if (!shown) return leave();
    tip.hidden = false;
    var left = sx(x) / vb.width * r.width;
    if (left > r.width / 2) { tip.style.left = 'auto'; tip.style.right = (r.width - left + 12) + 'px'; } else { tip.style.right = 'auto'; tip.style.left = (left + 12) + 'px'; }
  }
  svg.addEventListener('pointermove', move); svg.addEventListener('pointerdown', move); svg.addEventListener('pointerleave', leave);
});
</script>"""


# ---------------------------------------------------------------- tables
def sine_amp_table(rows):
    head = ["Run", "FW", "Rate cap (pps)", "Window (\u00b1\u00b0)", "Requested amp (\u00b0)", "Freq (Hz)", "Requested peak (\u00b0/s)",
            "Engine amp (\u00b0)", "\u0394 engine (%)", "Arm amp (\u00b0)", "\u0394 arm (\u00b0)", "\u0394 arm (%)", "Arm peak (\u00b0/s)", "\u0394 peak (\u00b0/s)"]
    out = []
    for r in rows:
        out.append([r["num"], r["fw"], whole(r["rate"]), num(r["window"] / PPD, 2), num(r["req_amp"], 3), f"{r['hz']:g}", num(r["req_peak"], 1),
                    num(r["eng_amp"], 3), pct(r["eng_gain"]), num(r["arm_amp"], 3), sgn(r["arm_amp"] - r["req_amp"], 3),
                    bold(pct(r["arm_gain"]), abs(r["arm_gain"] - 1) > 0.05), num(r["arm_peak"], 1), sgn(r["arm_peak"] - r["req_peak"], 1)])
    return head, out


def sine_time_table(rows):
    head = ["Run", "Engine lag (ms)", "Arm lag (ms)", "Arm phase (\u00b0)", "Arm error rms (\u00b0)", "Arm error max (\u00b0)", "Engine error rms (\u00b0)",
            "Arm shape residual (\u00b0)", "Rate ripple rms (pps)", "Peak issued (pps)", "Cap-bound ticks", "Window clamps", "Home residual (\u00b0)", "Notes"]
    out = []
    for r in rows:
        out.append([r["num"], num(r["lag_eng"], 1), num(r["lag_arm"], 1), num(r["phase_arm"], 1), num(r["arm_err_rms"], 2), num(r["arm_err_max"], 2),
                    num(r["eng_err_rms"], 3), num(r["arm_fit_rms"], 3), whole(r["ripple"]), whole(r["issued_max"]), whole(r["sat"]), whole(r["clamp"]),
                    sgn(r["home_deg"], 3), notes(r) or DASH])
    return head, out


def edge_name(e):
    lvl = lambda v: "0" if abs(v) < 0.01 else sgn(v, 1 if abs(v - round(v)) > 0.05 else 0)
    return f"{lvl(e['from'])} \u2192 {lvl(e['to'])}"


def step_table(rows):
    head = ["Run", "Rate cap (pps)", "Window (\u00b1\u00b0)", "Requested edge (\u00b0)", "Ramp at cap (ms)", "Engine t50 (ms)", "Engine rise (ms)", "Engine settle (ms)",
            "Engine overshoot (%)", "Engine peak (\u00b0/s)", "Arm delay (ms)", "Arm t50 (ms)", "Arm rise (ms)", "Arm settle (ms)", "Arm overshoot (%)",
            "Arm final error (\u00b0)", "Arm peak (\u00b0/s)", "Arm t50 \u2212 engine t50 (ms)"]
    out = []
    for r in rows:
        for e in r["edges"]:
            out.append([r["num"], whole(r["rate"]), num(r["window"] / PPD, 2), edge_name(e), num(e["ramp_ms"], 1), num(e["eng_t50"], 1), num(e["eng_rise"], 1), num(e["eng_settle"], 1),
                        bold(num(e["eng_over"], 1), e["eng_over"] > 5), num(e["eng_peak"], 1), num(e["arm_delay"], 1), num(e["arm_t50"], 1), num(e["arm_rise"], 1),
                        num(e["arm_settle"], 0), bold(num(e["arm_over"], 1), e["arm_over"] > 5), sgn(e["arm_final"], 3), num(e["arm_peak"], 1), num(e["arm_after_eng"], 1)])
    return head, out


def by_size(r):
    """Edges of one step run grouped by size: [(size, edges)]."""
    groups = {}
    for e in r["edges"]:
        groups.setdefault(round(e["size"]), []).append(e)
    return sorted(groups.items())


mean = statistics.fmean

# ---------------------------------------------------------------- chart helpers
FAMILY = [("S12 tune A", TUNEA_SMALL, "s1", "circle"), ("S04 baseline", BASE_SMALL, "s2", "square"),
          ("S10 lead 20 ms", LEAD20, "s3", "triangle"), ("S11 lead 30 ms", LEAD30, "s4", "diamond")]


def family_series(fn):
    return [{"name": name, "pts": [(r["hz"], fn(r)) for r in rows], "color": c, "marker": mk} for name, rows, c, mk in FAMILY]


def freq_panel(title, ylabel, fn, ylim, yunit, yd=1, hlines=()):
    return {"title": title, "series": family_series(fn), "xlim": (0, 10.5), "ylim": ylim, "xticks": [1, 2, 4, 6, 8, 10], "xlabel": "Frequency (Hz)",
            "ylabel": ylabel, "xunit": "Hz", "yunit": yunit, "xdigits": 1, "ydigits": yd, "snap": True, "hlines": list(hlines)}


def sine_trace_panel(num_, title, t0, t1):
    tr = trace(EV, R[num_]["run"], t0, t1)
    return {"title": title, "xlim": (t0, t1), "ylim": (-6, 6), "xlabel": "Time in the run (s)", "ylabel": "Arm 0 angle (\u00b0)",
            "xunit": "s", "yunit": "\u00b0", "xdigits": 3, "ydigits": 2,
            "series": [{"name": "Requested", "pts": tr["req"], "color": "ink3", "dash": "5 4"},
                       {"name": "Engine count", "pts": tr["eng"], "color": "s6"},
                       {"name": "Arm (camera)", "pts": tr["arm"], "color": "s5", "dots": True}]}


def step_trace_panel(num_, title, edge=0.5, before=0.03, after=0.22, ylim=(-0.5, 6.0)):
    tr = trace(EV, R[num_]["run"], edge - before, edge + after)
    ms = lambda pts: [((t - edge) * 1000, v) for t, v in pts]
    return {"title": title, "xlim": (-before * 1000, after * 1000), "ylim": ylim, "xlabel": "Time after the requested edge (ms)", "ylabel": "Arm 0 angle (\u00b0)",
            "xunit": "ms", "yunit": "\u00b0", "xdigits": 0, "ydigits": 2,
            "series": [{"name": "Requested", "pts": ms(tr["req"]), "color": "ink3", "dash": "5 4"},
                       {"name": "Engine count", "pts": ms(tr["eng"]), "color": "s6"},
                       {"name": "Arm (camera)", "pts": ms(tr["arm"]), "color": "s5", "dots": True}]}


TRACE_LEGEND = [{"name": "Requested", "color": "ink3", "dash": "5 4"}, {"name": "Engine count", "color": "s6"}, {"name": "Arm (camera)", "color": "s5", "dots": True}]
FAMILY_LEGEND = [{"name": n, "color": c, "marker": mk} for n, _, c, mk in FAMILY]

# ---------------------------------------------------------------- headline numbers
base_lag = [r["lag_arm"] for r in BASE_ALL]
tune_lag = [r["lag_arm"] for r in TUNEA_ALL]
tune_gain = [(r["arm_gain"] - 1) * 100 for r in TUNEA_ALL]
r030, r115, r061, r121, r070, r100, r013 = (R[n] for n in ("030", "115", "061", "121", "070", "100", "013"))
swing16 = max((e for r in STEPS if r["swing"] for e in r["edges"] if e["size"] > 12), key=lambda e: e["arm_peak"])
top_arm_speed = swing16["arm_peak"]
cap_deg = 200000 / PPD
home_max = max(abs(r["home_deg"]) for r in runs)
tuneA_tight = [R["130"], R["132"]]  # tool default window, just above the step
tuneA_full = [R["140"], R["141"], R["142"], R["143"]]  # window opened to the full travel
tuneA_steps = tuneA_tight + tuneA_full
past = lambda e: e["eng_over"] * e["size"] / 100  # engine travel beyond the edge target, degrees
arm_past = lambda e: e["arm_over"] * e["size"] / 100
outward = lambda e: abs(e["to"]) > abs(e["from"])
full_edges = [e for r in tuneA_full for e in r["edges"]]
full_deg = [past(e) for e in full_edges]
PEAKS = {r["num"]: peaks(EV, r["run"]) for r in tuneA_steps}
full_eng_peak = max(max(abs(v) for v in PEAKS[r["num"]][:2]) for r in tuneA_full)
tuneA_arm_over = max(e["arm_over"] for r in tuneA_steps for e in r["edges"])
tuneA_arm_deg = max(arm_past(e) for r in tuneA_steps for e in r["edges"])
arm_rise_fast = [statistics.fmean(e["arm_rise"] for e in R[n]["edges"]) for n in ("045", "046", "048")]
over_deg = [past(e) for r in tuneA_tight for e in r["edges"] if not outward(e)]
rise5_tight = [e["arm_rise"] for e in R["132"]["edges"]]
rise5_full = [e["arm_rise"] for n in ("141", "143") for e in R[n]["edges"]]
rise2_tight = [e["arm_rise"] for e in R["130"]["edges"]]
rise2_full = [e["arm_rise"] for n in ("140", "142") for e in R[n]["edges"]]
AFTER = sorted((e["arm_after_eng"], r["num"]) for r in STEPS for e in r["edges"])
accel_max = max(SINES, key=lambda r: r["req_accel"])
first_utc, last_utc = min(r["utc"] for r in runs), max(r["utc"] for r in runs)

META = [
    ("Unit under test", "Arm 0 (axis mask 1) of the 6DOF rotary Stewart platform: R14 PCB (ESP32-S3, fingerprint `10BDA3538C0C`, COM10), AASD-15A drive, 694.4445 pulses per arm degree"),
    ("Firmware", f"Production firmware with the commissioning pose interface, `COM_CONFIG rev=3` (runs 001\u2013064) and `rev=4` (runs 070\u2013143); rev 4 image sha256 `{FW_SHA}`"),
    ("Runs", f"{len(runs)} camera-monitored runs ({len(SINES)} sine, {len(STEPS)} step), {first_utc} to {last_utc}; all {sum(r['status'].startswith('PASS') for r in runs)} passed"),
    ("Evidence", "`G:\\My Drive\\projects\\6dof\\firmware\\bringup\\2026-11-17-motor0-ik\\` (one folder per run: `result.json`, `capture.csv`, `camera-angle.csv`, `camera.avi`)"),
]

# ---------------------------------------------------------------- the report
d = Doc()

d.h2("1 Summary")
d.p("Arm 0 was driven through the firmware's inverse kinematics from a stream of platform poses, one motion cue setting at a time, while a camera measured the real arm. "
    "This report lists, for every setting, what was **requested**, what the firmware's step engine **counted**, what the **arm** did, and the differences. "
    "A motion cue setting here is one combination of the pose-stage parameters set by `COM:TUNE`: hold or interpolate, pose stream period, low-pass, and lead.")
d.tiles([
    ("Arm lag behind the request", f"{num(min(base_lag), 0)}\u2013{num(max(base_lag), 0)} ms \u2192 {num(min(tune_lag), 0)}\u2013{num(max(tune_lag), 0)} ms", "baseline \u2192 tune A, over all sine runs, by camera (camera latency included)"),
    ("Arm amplitude at 10 Hz", f"{pct(r030['arm_gain'])} % \u2192 {pct(r115['arm_gain'])} %", "difference from the 1\u00b0 request, baseline \u2192 tune A"),
    ("Engine tracking error", f"{num(r070['eng_err_rms'], 2)}\u00b0 \u2192 {num(r100['eng_err_rms'], 2)}\u00b0 rms", "engine count against the request at the same instant, 5\u00b0 at 1 Hz"),
    ("Fastest arm motion", f"{num(top_arm_speed, 0)} \u00b0/s", f"16\u00b0 swing at the {num(cap_deg, 0)} \u00b0/s (200 000 pps) firmware ceiling, no drive alarm"),
    ("Runs passed", f"{sum(r['status'].startswith('PASS') for r in runs)} of {len(runs)}", f"engine count back at 0 every time, arm home within {num(home_max, 3)}\u00b0"),
])
d.ul([
    f"**Baseline (S04, interpolate over 20 ms, no lead):** the arm follows {num(min(base_lag), 0)} to {num(max(base_lag), 0)} ms behind the request and its amplitude falls with frequency: "
    f"{pct(R['022']['arm_gain'])} % at 2 Hz, {pct(R['024']['arm_gain'])} % at 4 Hz, {pct(r030['arm_gain'])} % at 10 Hz.",
    f"**Tune A (S12, interpolate over 15 ms, low-pass 40 Hz, lead 24 ms):** arm lag {num(min(tune_lag), 0)} to {num(max(tune_lag), 0)} ms at every frequency and amplitude tested, "
    f"arm amplitude within {sgn(min(tune_gain), 1)} to {sgn(max(tune_gain), 1)} % of the request from 1 to 10 Hz. At 8\u00b0 and 2 Hz the amplitude difference went from {pct(r061['arm_gain'])} % to {pct(r121['arm_gain'])} %.",
    f"**What is left:** the drive itself. Fitted to the baseline runs it behaves as a {num(TAU * 1000, 1)} ms first-order lag plus {num(DELAY * 1000, 1)} ms of pure delay (the delay includes the camera's own latency, which is not known separately). "
    "The lead cancels the first-order part; a pure delay cannot be cancelled by a filter.",
    f"**Steps:** the engine reaches the {num(cap_deg, 0)} \u00b0/s ceiling and completes a 5\u00b0 step in about {num(mean(e['eng_rise'] for e in R['046']['edges']), 0)} ms; the arm's 10\u201390 % rise time stops improving near "
    f"{num(min(arm_rise_fast), 0)}\u2013{num(max(arm_rise_fast), 0)} ms once the rate cap is 140 000 pps or more. That floor is the drive, not the firmware. "
    f"With tune A and the full \u00b110\u00b0 window the lead drives the engine count {rng(full_deg, 1)}\u00b0 past every step target and back; the arm overshoot stays within {num(tuneA_arm_deg, 2)}\u00b0 (section 7).",
    f"**Limits found:** the firmware pose rate ceiling of 200 000 pps ({num(cap_deg, 0)} \u00b0/s at the arm) was reached without a drive alarm. With lead the engine has to swing wider than the request at high frequency (up to {pct(r115['eng_gain'])} % at 10 Hz), "
    "so tune A touches the ceiling at about 7.5\u00b0 at 4 Hz, 6\u00b0 at 5 Hz, 3\u00b0 at 8 Hz and 2.2\u00b0 at 10 Hz. No torque or following-error limit of the drive was found inside the \u00b110\u00b0 travel allowed for this test.",
    "**Not covered:** motors 1 to 5 (they wait for the owner to be present), all six arms moving together, and any change to drive parameters.",
])

d.h2("2 Setup and method")
d.h3("Hardware and firmware")
d.ul([
    "R14 PCB (ESP32-S3 native USB, COM10, fingerprint `10BDA3538C0C`) driving AASD-15A servo drives by step and direction. 694.4445 pulses move the arm one degree (250 000 pulses per arm revolution).",
    "Only arm 0 moved. The firmware computes the IK for all six arms on every pose and admits only the axes in the axis mask (mask 1) to the step engine.",
    "There are no hall sensors: the reference is the home position the arms were resting in, stated by the operator at the start of each run (`--manual-reference`). Requested travel never exceeded \u00b110\u00b0; "
    f"the largest engine excursion over all runs was {num(max(max(r['fw_max_pos'], -r['fw_min_pos']) for r in runs) / PPD, 3)}\u00b0 and the largest camera reading {num(max(max(r['cam_max'], -r['cam_min']) for r in runs), 2)}\u00b0.",
    f"No test-only firmware was built. The pose stage is part of the production image behind the commissioning interface (`COM:POSE`, `COM:TUNE`, `COM:CAP`). Rev 3 ran 001\u2013064; rev 4 (070 onward) added the lead term and spreads each interval's steps evenly. Rev 4 image sha256 `{FW_SHA}`.",
    "Drive parameters (Pn) were not read or changed.",
])
d.h3("Signal path")
d.p("The host converts the wanted arm-0 angle into a platform heave through the firmware's own IK table (read back at the start of each run) and streams it as poses. In the firmware each pose passes through, in order:")
d.ul([
    "**Hold or interpolate:** the pose is applied at once (hold), or reached linearly over the interval sent with it (interpolate).",
    "**Low-pass:** optional second-order low-pass (Q 0.707) on the pose.",
    "**Lead:** optional; adds lead time \u00d7 pose rate to the pose, the rate being smoothed over the lead smoothing time (4 ms in every run). It makes up for a first-order lag downstream.",
    "**IK:** pose to six arm targets in pulses.",
    "**Window clamp:** the arm-0 target is limited to \u00b1window pulses around the reference. The tool sets the window per run to the requested amplitude plus the predicted lead swing plus a margin; runs 140 to 143 open it to the full \u00b110\u00b0 (`--window-deg 10`).",
    f"**Rate cap:** the move issued per 1 ms stage tick is limited to the rate cap (20 000 to 200 000 pps; 200 000 pps = {num(cap_deg, 0)} \u00b0/s is the firmware maximum).",
    "**Step engine:** generates the step pulses; its position count is the last thing the firmware knows. The drive closes its own loop; there is no position feedback to the firmware.",
])
d.h3("What is compared")
d.ul([
    "**Requested:** the arm-0 angle the host asked for, a sine (amplitude, frequency) or a square step profile. Requested peak speed of a sine is amplitude \u00d7 2\u03c0 \u00d7 frequency.",
    "**Engine:** the step engine's position count for arm 0, captured inside the firmware every 2 to 16 ms depending on the run length (up to 2048 samples per run), in degrees. It shows what the pose stage did to the request.",
    f"**Arm:** the arm angle measured by the camera about every {num(statistics.median(r['cam_sample_ms'] for r in runs if r['cam_sample_ms']), 0)} ms (about every 20 ms in runs 001–017, 140 and 141, which measured every second frame), relative to its angle just before the run. It shows what the drive and the mechanics added.",
    "**Amplitude and \u0394:** amplitude of the best-fit sine at the requested frequency over the full-amplitude part of the run. \u0394 is actual minus requested, in degrees and in percent of the request.",
    "**Lag and phase:** delay of the best-fit sine behind the request (positive = late), and the same as a phase angle at that frequency.",
    "**Error rms and max:** actual minus requested at the same instant. It is dominated by lag: 80 ms of lag on a 5\u00b0 1 Hz sine alone gives 1.76\u00b0 rms. **Shape residual** is what is left of the arm trace after its own best-fit sine is removed: noise plus distortion.",
    "**Rate ripple:** rms difference between the issued step rate and the ideal sinusoidal rate, in pulses per second. It measures how rough the pulse train is.",
    "**Cap-bound ticks:** number of 1 ms stage ticks in which the wanted move exceeded the rate cap, so less was issued than wanted. **Window clamps:** ticks in which the target was held at the window.",
    "**Steps:** delay = time from the requested edge to 10 % of the step, t50 = to 50 %, rise = 10 % to 90 %, settle = last time outside the larger of \u00b12 % of the step and \u00b10.05\u00b0, final error = median of the last fifth of the dwell minus the target. Ramp at cap = step size \u00f7 rate cap, the fastest the cap allows.",
    "**Home residual:** camera angle after the run minus before it.",
])
d.h3("Accuracy of the measurement")
d.ul([
    f"Camera noise with the drive enabled and the arm still: {rng([r['cam_noise'] for r in runs], 3)}\u00b0 rms. Detection ratio {rng([r['detect'] for r in runs], 2)} in every run.",
    f"The camera scale is not calibrated. Slow runs read {pct(R['001']['arm_gain'])} % at 1\u00b0 and {pct(R['002']['arm_gain'])} % at 10\u00b0, so amplitude differences below about 3 % at 1\u20132\u00b0 and below about 1 % at 5\u201310\u00b0 are within the scale error.",
    "Arm lag includes the camera's capture latency, which is unknown. Differences in lag between settings are not affected by it; the absolute value is.",
    "Arm settle times near the dwell length (about 900 ms or more) mean the trace never stayed inside the band, which for 2\u00b0 and 5\u00b0 steps is as narrow as the camera noise. Read those as not resolved, not as slow settling.",
])

# -- 3 settings
d.h2("3 Motion cue settings tested")
d.p("Settings are numbered in the order they were first used. S04 is the reference (baseline) and S12 (tune A) is the recommended setting. The rate cap is not part of the setting; it is listed per run.")
rows = []
for s in SETS:
    interp, stream, interval, lp, lead, tau = s["key"]
    kinds = [r["kind"] for r in s["runs"]]
    rows.append([s["id"] + (f" ({NICK[s['id']]})" if s["id"] in NICK else ""), f"interpolate over {interval:g} ms" if interp else "hold", f"{stream:g}", f"{lp:g} Hz" if lp else "off",
                 f"{lead:g} ms" if lead else "off", ", ".join(sorted({r["fw"] for r in s["runs"]})), ", ".join(whole(c) for c in sorted({r["rate"] for r in s["runs"]})),
                 f"{kinds.count('sine')} sine, {kinds.count('step')} step" if "step" in kinds else f"{kinds.count('sine')} sine", spans([r["num"] for r in s["runs"]])])
d.table("Table 1. Motion cue settings", ["Setting", "Pose handling", "Stream period (ms)", "Low-pass", "Lead", "Firmware", "Rate caps used (pps)", "Runs", "Run numbers"], rows, left=(0, 1, 3, 4, 5, 6, 7, 8))
d.p("As a firmware command a setting is `COM:TUNE <rate> <window> <low-pass mHz> <Q x1000> <interpolate> <divider> <slew um/s> <slew urad/s> <lead us> <lead smoothing us>`. "
    f"Tune A at the 200 000 pps cap is `{R['100']['tune_command'].replace(' 3672 ', ' <window> ')}`. The exact command of every run is in its `result.json` (`tune_command`).")

# -- 4 same request
d.h2("4 One request through every setting")
ref = SAME[0]
d.p(f"Sixteen runs asked for the same motion, a {num(ref['req_amp'], 3)}\u00b0 sine at 1 Hz (requested peak speed {num(ref['req_peak'], 1)} \u00b0/s), so the settings can be compared directly. "
    f"Rows are in run order. The rate cap differs between runs; the requested peak rate is {whole(ref['req_peak_pps'])} pps, below every cap used.")
rows = []
for r in SAME:
    rows.append([label(SID[r["num"]]), r["num"], r["fw"], whole(r["rate"]), num(r["eng_amp"], 3), pct(r["eng_gain"]), num(r["arm_amp"], 3), sgn(r["arm_amp"] - r["req_amp"], 3), pct(r["arm_gain"]),
                 num(r["lag_eng"], 1), num(r["lag_arm"], 1), num(r["eng_err_rms"], 3), num(r["arm_err_rms"], 2), whole(r["ripple"]), whole(r["sat"])])
d.table(f"Table 2. Requested {num(ref['req_amp'], 3)}\u00b0 at 1 Hz: actual and difference by setting",
        ["Setting", "Run", "FW", "Rate cap (pps)", "Engine amp (\u00b0)", "\u0394 engine (%)", "Arm amp (\u00b0)", "\u0394 arm (\u00b0)", "\u0394 arm (%)", "Engine lag (ms)", "Arm lag (ms)",
         "Engine error rms (\u00b0)", "Arm error rms (\u00b0)", "Rate ripple rms (pps)", "Cap-bound ticks"], rows, left=(0,))
best_lag, worst_lag = min(SAME, key=lambda r: r["lag_arm"]), max(SAME, key=lambda r: r["lag_arm"])
d.ul([
    f"At 1 Hz every setting reproduces the amplitude: arm amplitude is within {sgn(min((r['arm_gain'] - 1) * 100 for r in SAME), 1)} to {sgn(max((r['arm_gain'] - 1) * 100 for r in SAME), 1)} % of the request, inside the camera scale error. The settings differ in timing and smoothness.",
    f"Arm lag spans {num(best_lag['lag_arm'], 1)} ms ({label(SID[best_lag['num']])}) to {num(worst_lag['lag_arm'], 1)} ms ({label(SID[worst_lag['num']])}). The arm is always about 56 ms behind the engine, so engine lag sets the order.",
    f"Without lead, smoothness costs lag: hold is quickest at the engine ({num(R['011']['lag_eng'], 1)} ms) and roughest ({whole(R['011']['ripple'])} pps ripple); the 10 Hz low-pass is smoothest ({whole(R['016']['ripple'])} pps) and slowest ({num(R['016']['lag_eng'], 1)} ms).",
    f"Lead removes engine lag at a cost in ripple: 20 ms of lead brings the engine to {num(R['073']['lag_eng'], 1)} ms, 30 ms to {num(R['074']['lag_eng'], 1)} ms (ahead of the request), with ripple rising from {whole(r070['ripple'])} to {whole(R['073']['ripple'])} and {whole(R['074']['ripple'])} pps.",
    f"Tune A puts the engine on the request (lag {num(r100['lag_eng'], 1)} ms, error {num(r100['eng_err_rms'], 3)}\u00b0 rms against {num(r070['eng_err_rms'], 3)}\u00b0 for the baseline) with {whole(r100['ripple'])} pps ripple, because its 40 Hz low-pass smooths what the lead amplifies.",
])
d.fig("fig1-trace-5deg-1hz", f"Figure 1. Requested, engine and arm angle over one second of the same 5\u00b0 1 Hz request. Baseline (run 070): engine {num(r070['lag_eng'], 0)} ms and arm {num(r070['lag_arm'], 0)} ms behind. "
      f"Tune A (run 100): engine on the request, arm {num(r100['lag_arm'], 0)} ms behind.",
      [sine_trace_panel("070", "S04 baseline, run 070", 3.0, 4.0), sine_trace_panel("100", "S12 tune A, run 100", 3.0, 4.0)], TRACE_LEGEND)


def err_series(num_, name, color):
    tr = trace(EV, R[num_]["run"], 3.0, 5.0)
    return {"name": name, "pts": [(t, a - q) for (t, a), (_, q) in zip(tr["arm"], tr["arm_req"])], "color": color}


d.fig("fig2-error-5deg-1hz", f"Figure 2. Arm minus requested angle at the same instant, same two runs, two seconds. Baseline {num(r070['arm_err_rms'], 2)}\u00b0 rms, tune A {num(r100['arm_err_rms'], 2)}\u00b0 rms. "
      "The remaining error is a sine a quarter period away from the request: it is lag, not amplitude.",
      [{"title": "Arm \u2212 requested, 5\u00b0 at 1 Hz", "xlim": (3.0, 5.0), "ylim": (-3, 3), "xlabel": "Time in the run (s)", "ylabel": "Difference (\u00b0)", "xunit": "s", "yunit": "\u00b0", "xdigits": 3, "ydigits": 2,
        "series": [err_series("100", "S12 tune A", "s1"), err_series("070", "S04 baseline", "s2")]}],
      [{"name": "S12 tune A", "color": "s1"}, {"name": "S04 baseline", "color": "s2"}], cols=1)

# -- 5 frequency response
d.h2("5 Frequency response by setting")
d.p("Four settings were swept in frequency at small amplitude: 2\u00b0 up to 6 Hz and 1\u00b0 at 8 and 10 Hz for the lead settings and tune A; the baseline used 2\u00b0 up to 4 Hz and 1\u00b0 from 5 Hz. "
    "Each cell is actual minus requested amplitude in percent, or the lag in milliseconds.")
HZ = [0.5, 1, 2, 3, 4, 5, 6, 8, 10]
fams = [("S04 baseline", BASE_SMALL), ("S10 lead 20 ms", LEAD20), ("S11 lead 30 ms", LEAD30), ("S12 tune A", TUNEA_SMALL)]


def freq_table(caption, fn, note=None):
    rows = []
    for hz in HZ:
        row = [f"{hz:g}"]
        for _, fam in fams:
            hit = [r for r in fam if abs(r["hz"] - hz) < 1e-6]
            row.append(fn(hit[0]) if hit else DASH)
        rows.append(row)
    d.table(caption, ["Freq (Hz)"] + [f[0] for f in fams], rows, note=note)


freq_table("Table 3. Engine amplitude minus requested (%)", lambda r: pct(r["eng_gain"]),
           "The lead settings make the engine swing wider than the request on purpose; that is what holds the arm amplitude up.")
freq_table("Table 4. Arm amplitude minus requested (%)", lambda r: bold(pct(r["arm_gain"]), abs(r["arm_gain"] - 1) > 0.05),
           "Bold: more than 5 % from the request. Runs 082\u2013085, 087\u2013091 and 112\u2013115 had some window clamps (the tool's window margin was too small for the lead swing at the time), which trims the peaks slightly; see the per-setting tables.")
freq_table("Table 5. Arm lag behind the request (ms)", lambda r: num(r["lag_arm"], 1) + ("*" if r["wrapped"] else ""),
           "* The sine fit of runs 029 and 030 reported the lag one period early; one period has been added.")
d.fig("fig3-frequency-response", "Figure 3. Actual against requested by frequency for the four swept settings. The dashed line is the request (0 % difference). Values are in Tables 3 to 5.",
      [freq_panel("Engine amplitude \u2212 requested", "Difference (%)", lambda r: (r["eng_gain"] - 1) * 100, (-40, 100), "%", hlines=[0]),
       freq_panel("Arm amplitude \u2212 requested", "Difference (%)", lambda r: (r["arm_gain"] - 1) * 100, (-60, 20), "%", hlines=[0]),
       freq_panel("Arm lag behind the request", "Lag (ms)", lambda r: r["lag_arm"], (0, 100), "ms")], FAMILY_LEGEND)
d.ul([
    f"**Baseline:** the engine itself loses amplitude ({pct(r030['eng_gain'])} % at 10 Hz, from the 20 ms interpolation) and the drive loses more; the arm ends at {pct(r030['arm_gain'])} %. Lag stays {num(min(r['lag_arm'] for r in BASE_SMALL), 0)} to {num(max(r['lag_arm'] for r in BASE_SMALL), 0)} ms.",
    f"**Lead 20 ms:** lag is flat near 60 ms, but the lead is shorter than the lag it has to cancel, so the arm still droops to {pct(R['085']['arm_gain'])} % at 10 Hz.",
    f"**Lead 30 ms:** too much. The arm overshoots the request by {pct(R['088']['arm_gain'])} to {pct(R['090']['arm_gain'])} % from 4 to 8 Hz and the engine swings {pct(R['091']['eng_gain'])} % wide at 10 Hz.",
    f"**Tune A:** arm amplitude {sgn(min((r['arm_gain'] - 1) * 100 for r in TUNEA_SMALL), 1)} to {sgn(max((r['arm_gain'] - 1) * 100 for r in TUNEA_SMALL), 1)} % and lag {num(min(r['lag_arm'] for r in TUNEA_SMALL), 1)} to {num(max(r['lag_arm'] for r in TUNEA_SMALL), 1)} ms across the band: the flattest response of the four.",
])
d.h3("Drive model from the baseline sweep")
d.p(f"Dividing arm by engine in the nine baseline runs (020\u2013024, 027\u2013030) gives the response of everything after the firmware. It fits a gain of {num(K, 3)}, a first-order lag of {num(TAU * 1000, 1)} ms and a pure delay of {num(DELAY * 1000, 1)} ms "
    f"(rms misfit {num(MODEL_RMS, 3)} in amplitude ratio). The gain above 1 is the camera scale at small amplitude. The lead time of tune A (24 ms) was set from this lag; the interpolation interval and the 40 Hz low-pass were then chosen so the engine neither leads nor lags at low frequency.")

# -- 6 per-setting detail
d.h2("6 Requested against actual for every run, by setting")
d.p("One block per setting. The first table of a block compares amplitude and speed, the second timing, error and pulse-train quality, the third (where the setting has step runs) each step edge. "
    "Notes are generated from fixed rules: arm amplitude more than 5 % from the request, any cap-bound tick, any window clamp, issued rate within 0.5 % of the cap, and a corrected lag.")
COMMENT = {
    "S01": "Every pose is applied as a step and held until the next; the rate cap is the only smoothing, which is why the cap-bound count is high in every run (each 10 ms pose step runs at the cap). "
           "Quickest unfiltered sine tracking at the engine, roughest pulse train. All rate-cap step runs used this setting so that nothing but the cap shapes the edge.",
    "S02": "Hold at half the pose rate: about 7 ms more lag than S01 and the roughest pulse train of the whole test. Nothing gained.",
    "S03": "Interpolation over exactly one stream period. A pose that arrives late leaves the output waiting, so the pulse train is about 3 (rev 3) to 8 (rev 4) times rougher than with the 20 ms interval, for 9 ms less lag.",
    "S04": "The reference. Interpolating over two stream periods gives the smoothest unfiltered pulse train and no cap-bound ticks on a sine in rev 4, at the price of 23 to 26 ms of engine lag and an amplitude that falls with frequency. "
           "Runs 062\u2013064 (8\u00b0 at 3 to 5 Hz, rev 3) show cap-bound ticks although the requested peak speed is below the cap: rev 3 issued each interval's steps in bursts, which rev 4 spreads evenly.",
    "S05": "S04 at half the pose rate. Indistinguishable from S04 at 1 Hz (lag +1 ms).",
    "S06": "Hold with a 20 Hz low-pass: about 3 ms less engine lag than the baseline interpolation at 1 Hz and about the same smoothness.",
    "S07": "Hold with a 10 Hz low-pass: the smoothest pulse train of the test and the largest lag.",
    "S08": "The 10 ms interpolation of S03 smoothed by a 40 Hz low-pass: lag and ripple land between S03 and S04.",
    "S09": "Baseline plus 10 ms of lead: 10 ms less lag at the engine and the arm, ripple roughly tripled.",
    "S10": "Baseline plus 20 ms of lead. Lag is flat near 60 ms from 1 to 10 Hz. The lead is shorter than the drive lag plus the interpolation lag, so the arm amplitude still falls from 6 Hz up.",
    "S11": "Baseline plus 30 ms of lead: over-compensated. The arm exceeds the request by about 10 % from 4 to 8 Hz, the engine demand nearly doubles at 10 Hz, and cap-bound ticks appear at 1\u20132\u00b0 amplitudes.",
    "S12": "The recommended setting. Sine: lag 57 to 61 ms and amplitude within about 6 % at every point tested, including 8\u00b0 at 1 to 3 Hz and 30 s at 8\u00b0 2 Hz. "
           "Runs 123\u2013126 were sized to sit at the rate ceiling and show cap-bound ticks with the arm still on amplitude. "
           f"Steps: the lead makes the engine overshoot a step edge. With the tool's default window just above the step (runs 130, 132), the window stops it on outward edges at {num(R['132']['edges'][0]['eng_over'], 1)} to {num(R['130']['edges'][0]['eng_over'], 1)} % of the step, "
           f"and on edges that return to zero the engine count runs {num(min(over_deg), 1)} to {num(max(over_deg), 1)}\u00b0 past zero. With the window opened to the full \u00b110\u00b0 (runs 140\u2013143) nothing bounds it "
           f"and the engine count runs {rng(full_deg, 1)}\u00b0 past the target on every edge, about the same for a 2\u00b0 and a 5\u00b0 step. "
           f"The drive lag absorbs it: the arm overshoot stays at or below {num(tuneA_arm_deg, 2)}\u00b0 ({num(tuneA_arm_over, 1)} % of a 2\u00b0 step) in all six runs. Section 7 compares the two windows.",
    "S13": "Tune A with the low-pass at 30 Hz: the same at 1 Hz with slightly less ripple. Not swept in frequency.",
    "S14": "20 ms interpolation, 30 Hz low-pass and 30 ms of lead: the same at 1 Hz with the least ripple of the lead settings. Not swept in frequency.",
}
table_no = 6
for s in SETS:
    sid = s["id"]
    d.h3(f"{sid}: {s['name']}" + (f" ({NICK[sid]})" if sid in NICK else ""))
    d.p(COMMENT[sid])
    sines = [r for r in s["runs"] if r["kind"] == "sine"]
    stepr = [r for r in s["runs"] if r["kind"] == "step"]
    if sines:
        d.table(f"Table {table_no}. {sid} sine runs: requested and actual amplitude and speed", *sine_amp_table(sines))
        d.table(f"Table {table_no + 1}. {sid} sine runs: timing, error and pulse train", *sine_time_table(sines), left=(0, 13))
        table_no += 2
    if stepr:
        d.table(f"Table {table_no}. {sid} step runs: every edge", *step_table(stepr),
                note="Bold: overshoot above 5 %. Arm settle values near the dwell length are not resolved (see section 2).")
        table_no += 1

# -- 7 steps
d.h2("7 Step response and speed")
d.p("A step asks for an instant change, so the request cannot be met; the comparison is against the fastest ramp the rate cap allows (step size \u00f7 cap). "
    "Each run has four edges; the table gives the mean over edges of the same size and the worst overshoot and final error.")
rows = []
for r in STEPS:
    for size, edges in by_size(r):
        rows.append([r["num"], label(SID[r["num"]]), f"{size:g}", whole(r["rate"]), num(r["window"] / PPD, 2), num(r["cap_deg_s"], 0), num(mean(e["ramp_ms"] for e in edges), 1),
                     num(mean(e["eng_t50"] for e in edges), 1), num(mean(e["eng_rise"] for e in edges), 1), num(max(e["eng_over"] for e in edges), 1), num(max(e["eng_peak"] for e in edges), 0),
                     num(mean(e["arm_t50"] for e in edges), 1), num(mean(e["arm_rise"] for e in edges), 1), num(max(e["arm_over"] for e in edges), 1),
                     num(max(e["arm_peak"] for e in edges), 0), num(max(abs(e["arm_final"]) for e in edges), 3), num(mean(e["arm_after_eng"] for e in edges), 1)])
d.table(f"Table {table_no}. Step runs: requested step and cap against engine and arm response",
        ["Run", "Setting", "Edge size (\u00b0)", "Rate cap (pps)", "Window (\u00b1\u00b0)", "Cap (\u00b0/s)", "Ramp at cap (ms)", "Engine t50 (ms)", "Engine rise (ms)", "Engine overshoot max (%)", "Engine peak (\u00b0/s)",
         "Arm t50 (ms)", "Arm rise (ms)", "Arm overshoot max (%)", "Arm peak (\u00b0/s)", "Arm final error max (\u00b0)", "Arm t50 \u2212 engine t50 (ms)"], rows, left=(0, 1))
table_no += 1
cap_runs = pick("041", "042", "043", "044", "045", "046")
cap_series = lambda name, key, color, mk: {"name": name, "pts": [(r["cap_deg_s"], mean(e[key] for e in r["edges"])) for r in cap_runs], "color": color, "marker": mk}
d.fig("fig4-step-vs-rate-cap", "Figure 4. 5\u00b0 steps in hold mode (runs 041\u2013046): time to half the step and 10\u201390 % rise against the rate cap, mean of four edges. "
      "The engine follows the cap all the way; the arm stops gaining above about 200 \u00b0/s (140 000 pps).",
      [{"title": "5\u00b0 step response against rate cap", "xlim": (0, 300), "ylim": (0, 160), "xticks": [28.8, 57.6, 100.8, 144, 201.6, 288], "xfmt": "{:.0f}", "xlabel": "Rate cap (\u00b0/s)", "ylabel": "Time (ms)",
        "xunit": "\u00b0/s cap", "yunit": "ms", "xdigits": 0, "ydigits": 1, "snap": True,
        "series": [cap_series("Engine t50", "eng_t50", "s6", "circle"), cap_series("Engine rise", "eng_rise", "s2", "diamond"),
                   cap_series("Arm t50", "arm_t50", "s5", "square"), cap_series("Arm rise", "arm_rise", "s1", "triangle")]}],
      [{"name": "Engine t50", "color": "s6", "marker": "circle"}, {"name": "Engine rise", "color": "s2", "marker": "diamond"},
       {"name": "Arm t50", "color": "s5", "marker": "square"}, {"name": "Arm rise", "color": "s1", "marker": "triangle"}], cols=1)
d.fig("fig5-step-traces", "Figure 5. First edge (0 to +5\u00b0) of four step runs at the 200 000 pps cap. The engine reaches the step within about 25 ms in all four; the arm starts about 50 ms after the edge and rises in about 45 to 60 ms. "
      f"With tune A the engine overshoots: to the window with the tool's default window (run 132), to {num(5 + past(R['143']['edges'][0]), 1)}\u00b0 with the full \u00b110\u00b0 window (run 143). The arm does not follow it.",
      [step_trace_panel("046", "S01 hold, run 046", ylim=(-0.5, 7.5)), step_trace_panel("131", "S04 baseline, run 131", ylim=(-0.5, 7.5)),
       step_trace_panel("132", "S12 tune A, window \u00b15.33\u00b0, run 132", ylim=(-0.5, 7.5)), step_trace_panel("143", "S12 tune A, window \u00b110\u00b0, run 143", ylim=(-0.5, 7.5))], TRACE_LEGEND)
e16 = swing16
d.ul([
    f"**The engine does what the cap allows.** In hold mode its 10\u201390 % rise tracks the ramp at cap from {num(mean(e['eng_rise'] for e in R['041']['edges']), 0)} ms at 20 000 pps to {num(mean(e['eng_rise'] for e in R['046']['edges']), 0)} ms at 200 000 pps, with no overshoot and zero final error.",
    f"**The arm has a floor.** Arm rise goes {', '.join(num(mean(e['arm_rise'] for e in r['edges']), 0) for r in cap_runs)} ms over the same six caps. A first-order lag of {num(TAU * 1000, 1)} ms alone has a 10\u201390 % rise of {num(2.197 * TAU * 1000, 0)} ms, "
    "so above 140 000 pps the edge is shaped by the drive.",
    f"**The arm trails the engine by a near-constant amount:** arm t50 minus engine t50 has a median of {num(statistics.median(v for v, _ in AFTER), 1)} ms over all {len(AFTER)} edges, and {sum(48 <= v <= 62 for v, _ in AFTER)} of them fall between 48 and 62 ms. "
    f"The largest, {num(AFTER[-1][0], 1)} ms, is one edge of run {AFTER[-1][1]} where the arm started late.",
    f"**Fastest motion:** a 16\u00b0 swing at the ceiling (run 051) had the engine at {num(e16['eng_peak'], 0)} \u00b0/s and the arm at {num(e16['arm_peak'], 0)} \u00b0/s by camera, overshoot {num(e16['arm_over'], 1)} %, final error {sgn(e16['arm_final'], 3)}\u00b0.",
    f"**Arm overshoot** is {rng([e['arm_over'] for r in STEPS if r['step_deg'] > 3 for e in r['edges']], 1)} % on 5\u00b0 to 16\u00b0 edges and up to {num(max(e['arm_over'] for r in STEPS if r['step_deg'] < 3 for e in r['edges']), 1)} % on 2\u00b0 edges, where 0.05\u00b0 of camera noise is already 2.5 %.",
    f"**Lead shortens the arm's rise only where it is free to overshoot.** With the default window, tune A (run 132) and the baseline (run 131) have a similar arm rise ({num(mean(rise5_tight), 0)} and {num(mean(e['arm_rise'] for e in R['131']['edges']), 0)} ms): the engine is already at the rate ceiling during the edge. "
    f"With the full window (runs 141, 143) the arm rise on 5\u00b0 edges has a median of {num(statistics.median(rise5_full), 0)} ms. The comparison follows.",
])

d.h3("Tune A steps: default window against the full \u00b110\u00b0 window")
d.p("The lead adds lead time \u00d7 pose rate to the pose. A step interpolated over 15 ms is a pose rate of 133 \u00b0/s for 2\u00b0 and 333 \u00b0/s for 5\u00b0, so 24 ms of lead asks for about 3\u00b0 and 8\u00b0 beyond the step while the edge lasts, before the low-pass and the rate smoothing round it off. "
    "Runs 130 and 132 used the tool's default window, which sits just above the step and cuts the led target off on outward edges. Runs 140 to 143 repeat the same steps with the window opened to the full \u00b110\u00b0 (`--window-deg 10`), "
    "so only the rate cap limits how far the engine gets while the led target is ahead of it. Runs 142 and 143 repeat 140 and 141 with the arm measured on every camera frame.")
rows = []
for n in ("130", "140", "142", "132", "141", "143"):
    r = R[n]
    pk = PEAKS[n]
    out_e, ret_e = [e for e in r["edges"] if outward(e)], [e for e in r["edges"] if not outward(e)]
    rows.append([n, num(r["step_deg"], 0), num(r["window"] / PPD, 2), num(r["cam_sample_ms"], 0), whole(r["clamp"]), rng([past(e) for e in out_e], 2), rng([past(e) for e in ret_e], 2),
                 f"{sgn(pk[0], 2)} / {sgn(pk[1], 2)}", f"{sgn(pk[2], 2)} / {sgn(pk[3], 2)}", num(max(arm_past(e) for e in r["edges"]), 2), num(max(e["arm_over"] for e in r["edges"]), 1),
                 rng([e["arm_rise"] for e in r["edges"]], 0), rng([e["arm_t50"] for e in r["edges"]], 0), num(max(abs(e["arm_final"]) for e in r["edges"]), 3), sgn(r["home_deg"], 3), r["alarms"]])
d.table(f"Table {table_no}. Tune A step runs at 200 000 pps: requested step against engine and arm, by travel window",
        ["Run", "Requested step (\u00b1\u00b0)", "Window (\u00b1\u00b0)", "Camera sample (ms)", "Window clamps", "Engine past target, outward edges (\u00b0)", "Engine past target, return edges (\u00b0)",
         "Engine count max / min (\u00b0)", "Engine target max / min (\u00b0)", "Arm overshoot max (\u00b0)", "Arm overshoot max (%)", "Arm rise (ms)", "Arm t50 (ms)", "Arm final error max (\u00b0)", "Home residual (\u00b0)", "Alarm word"],
        rows, note="Engine past target is the engine overshoot of an edge in degrees. Engine count and engine target extremes are read from each run's `capture.csv` (one sample every 3 ms). Arm rise and t50 are the range over the four edges.")
table_no += 1
d.ul([
    f"**Unbounded, the engine count runs {rng(full_deg, 1)}\u00b0 past the target on every edge** ({len(full_edges)} edges, outward and return, both step sizes). With the default window that happened only on return edges ({rng(over_deg, 1)}\u00b0). "
    f"The overshoot is about the same for a 2\u00b0 and a 5\u00b0 step, which fits the rate cap limiting how far the engine gets before the lead term ends. The largest engine position was {num(full_eng_peak, 2)}\u00b0 on a 5\u00b0 step.",
    f"**The led target reached the \u00b110\u00b0 window on the 5\u00b0 step** (runs 141 and 143, {whole(R['141']['clamp'])} and {whole(R['143']['clamp'])} window clamps) and peaked at {num(max(abs(v) for n in ('140', '142') for v in PEAKS[n][2:]), 2)}\u00b0 on the 2\u00b0 step. The travel window is the only bound on the led target.",
    f"**The arm does not follow the overshoot.** Arm overshoot is at most {num(max(arm_past(e) for e in full_edges), 2)}\u00b0 with the full window and {num(max(arm_past(e) for r in tuneA_tight for e in r['edges']), 2)}\u00b0 with the default one, both near the camera noise. "
    f"Final error, home residual (within {num(max(abs(r['home_deg']) for r in tuneA_full), 3)}\u00b0) and the alarm word (`0x00`) are unchanged.",
    f"**The arm's rise is shorter with the full window:** median {num(statistics.median(rise5_full), 0)} ms against {num(statistics.median(rise5_tight), 0)} ms on 5\u00b0 edges and {num(statistics.median(rise2_full), 0)} ms against {num(statistics.median(rise2_tight), 0)} ms on 2\u00b0 edges. "
    f"The time to half the step shows no consistent change: {rng([e['arm_t50'] for e in R['141']['edges']], 0)} ms (run 141) and {rng([e['arm_t50'] for e in R['143']['edges']], 0)} ms (run 143) against {rng([e['arm_t50'] for e in R['132']['edges']], 0)} ms (run 132). "
    "Differences of a few milliseconds are below what a 10 ms camera sample resolves.",
    "**What this does not show:** the six-arm loaded case. Here the drive carried one unloaded arm, and reversing a 2\u00b0 excursion at the rate ceiling cost it nothing measurable.",
])

# -- 8 limits
d.h2("8 Limits found")
rows = []
for r in TUNEA_LARGE + [R["127"]]:
    eng_peak = r["eng_amp"] * 2 * math.pi * r["hz"]
    rows.append([r["num"] + (" (30 s)" if r["num"] == "127" else ""), num(r["req_amp"], 2), f"{r['hz']:g}", num(r["req_peak"], 1), pct(r["eng_gain"]), num(eng_peak, 1), num(eng_peak / cap_deg * 100, 0),
                 whole(r["issued_max"]), whole(r["sat"]), whole(r["clamp"]), num(r["arm_amp"], 3), pct(r["arm_gain"]), num(r["arm_peak"], 1), num(r["lag_arm"], 1)])
d.table(f"Table {table_no}. Tune A at large amplitude: requested speed against what the engine had to issue",
        ["Run", "Requested amp (\u00b0)", "Freq (Hz)", "Requested peak (\u00b0/s)", "\u0394 engine (%)", "Engine sine peak (\u00b0/s)", "Engine peak as % of cap", "Peak issued (pps)", "Cap-bound ticks", "Window clamps",
         "Arm amp (\u00b0)", "\u0394 arm (%)", "Arm peak (\u00b0/s)", "Arm lag (ms)"], rows)
table_no += 1
rows = []
for r in BASE_LARGE:
    rows.append([r["num"], num(r["req_amp"], 2), f"{r['hz']:g}", num(r["req_peak"], 1), pct(r["eng_gain"]), whole(r["issued_max"]), whole(r["sat"]), num(r["arm_amp"], 3),
                 bold(pct(r["arm_gain"]), abs(r["arm_gain"] - 1) > 0.05), num(r["arm_peak"], 1), num(r["lag_arm"], 1)])
d.table(f"Table {table_no}. Baseline at 8\u00b0 (rev 3) for comparison",
        ["Run", "Requested amp (\u00b0)", "Freq (Hz)", "Requested peak (\u00b0/s)", "\u0394 engine (%)", "Peak issued (pps)", "Cap-bound ticks", "Arm amp (\u00b0)", "\u0394 arm (%)", "Arm peak (\u00b0/s)", "Arm lag (ms)"], rows)
table_no += 1
speed = lambda rows_: [(r["req_peak"], r["arm_peak"]) for r in rows_]
d.fig("fig6-speed-requested-vs-actual", "Figure 6. Arm peak speed against requested peak speed for every sine run of the baseline and of tune A. On the dashed line the arm delivers the speed that was asked for. "
      "The baseline falls below it as speed and frequency rise; tune A stays on it up to the highest speed requested.",
      [{"title": "Peak speed: arm against request", "xlim": (0, 260), "ylim": (0, 260), "xlabel": "Requested peak speed (\u00b0/s)", "ylabel": "Arm peak speed (\u00b0/s)", "diag": True,
        "xunit": "\u00b0/s requested", "yunit": "\u00b0/s", "xdigits": 1, "ydigits": 1, "snap": True,
        "series": [{"name": "S12 tune A", "pts": speed(TUNEA_ALL), "color": "s1", "marker": "circle", "line": False},
                   {"name": "S04 baseline", "pts": speed(BASE_ALL), "color": "s2", "marker": "square", "line": False}]}],
      [{"name": "S12 tune A", "color": "s1", "marker": "circle", "line": False}, {"name": "S04 baseline", "color": "s2", "marker": "square", "line": False}], cols=1)
gain_at = {r["hz"]: r["eng_gain"] for r in TUNEA_SMALL}
d.ul([
    f"**Firmware rate ceiling: 200 000 pps = {num(cap_deg, 0)} \u00b0/s at the arm (2400 motor rpm).** Reached on steps (runs 046, 048, 051, 130\u2013132, 140\u2013143) and on sines (124\u2013126) with no drive alarm, no lost reference and the arm returning home within {num(home_max, 3)}\u00b0. This is the limit of the firmware setting, not of the drive.",
    "**Speed envelope with lead.** The engine has to swing wider than the request as frequency rises (Table 3), so the ceiling is met at a lower requested speed. From the measured tune A engine gain, the sine peak of the engine meets the ceiling at about "
    + ", ".join(f"{num(cap_deg / (2 * math.pi * hz * gain_at[hz]), 1)}\u00b0 at {hz:g} Hz" for hz in (4.0, 6.0, 8.0, 10.0)) + ". "
    "Cap-bound ticks start earlier than that (run 123, 7.5\u00b0 at 4 Hz), because the ripple on the pulse train rides on top of the sine. Inside the cap-bound region the arm amplitude was still within 4 % of the request.",
    f"**Drive response.** {num(TAU * 1000, 1)} ms first-order lag plus {num(DELAY * 1000, 1)} ms delay (camera latency included). It sets the remaining {num(min(tune_lag), 0)}\u2013{num(max(tune_lag), 0)} ms arm lag and the {num(min(arm_rise_fast), 0)}\u2013{num(max(arm_rise_fast), 0)} ms floor of the arm's step rise. It can only be reduced at the drive.",
    f"**Lead limit.** 24 ms is the most the arm takes cleanly; 30 ms over-drives it by about 10 % at 4 to 8 Hz (S11). Lead multiplies the pulse-train ripple by 3 to 7 without a low-pass.",
    f"**Not found within \u00b110\u00b0.** No following-error or overload alarm at any point (alarm word `0x00` in all {len(runs)} runs), up to {num(top_arm_speed, 0)} \u00b0/s at the arm and a requested peak acceleration of {whole(accel_max['req_accel'])} \u00b0/s\u00b2 (run {accel_max['num']}). "
    "Torque saturation was not reached.",
    "**Travel.** Not explored on purpose: without hall sensors the test stayed inside the prescribed \u00b110\u00b0.",
])

# -- 9 integrity
d.h2("9 Integrity checks")
ik_mean = [float(r["ik_us"]) for r in runs if r["ik_us"] is not None]
ik_max = [float(r["ik_max_us"]) for r in runs if r["ik_max_us"] is not None]
d.table(f"Table {table_no}. Checks over all {len(runs)} runs", ["Check", "Requested or expected", "Actual"], [
    ["Run status", "pass", f"{sum(r['status'].startswith('PASS') for r in runs)} of {len(runs)} pass, no abort"],
    ["Drive alarm word after the run", "`0x00`", ", ".join(f"`{a}`" for a in sorted({str(r["alarms"]) for r in runs}))],
    ["Engine count after the run", "0 pulses", f"{rng([r['end_count'] for r in runs], 0)} pulses"],
    ["Arm back at home (camera)", "0\u00b0", f"{sgn(min(r['home_deg'] for r in runs), 3)}\u00b0 to {sgn(max(r['home_deg'] for r in runs), 3)}\u00b0"],
    ["Largest engine excursion", "within \u00b110\u00b0", f"{num(max(max(r['fw_max_pos'], -r['fw_min_pos']) for r in runs) / PPD, 3)}\u00b0"],
    ["Poses rejected by the firmware", "0", whole(sum(r["pose_rejects"] or 0 for r in runs))],
    ["IK evaluation time, mean per run", "well under the 1000 \u00b5s stage tick", f"{rng(ik_mean, 0)} \u00b5s"],
    ["IK evaluation time, worst case", "under 1000 \u00b5s", f"{num(max(ik_max), 0)} \u00b5s"],
    ["Pose stage period", "1000 \u00b5s", f"mean {rng([r['stage_mean_us'] for r in runs], 1)} \u00b5s, standard deviation up to {num(max(r['stage_std_us'] for r in runs if r['stage_std_us'] is not None), 1)} \u00b5s"],
    ["Host stream period (10 ms runs)", "10 ms", f"mean {rng([r['stream_mean'] for r in runs if r['key'][1] == 10], 3)} ms, standard deviation up to {num(max(r['stream_std'] for r in runs if r['key'][1] == 10), 2)} ms, longest gap {num(max(r['stream_max'] for r in runs if r['key'][1] == 10), 1)} ms"],
    ["Camera detection ratio", "1.00", rng([r["detect"] for r in runs], 2)],
    ["Camera noise, arm still, drive enabled", DASH, f"{rng([r['cam_noise'] for r in runs], 3)}\u00b0 rms"],
], left=(0, 1, 2))
table_no += 1

# -- 10 recommendation
d.h2("10 Recommended setting and next steps")
d.p("Use **tune A (S12)** for arm 0 at the current drive parameters:")
d.code("python controller/tools/r14_pose_run.py --manual-reference --out <folder> --amp-deg <deg> --hz <Hz> \\\n"
       "    --rate 200000 --interp --interval-ms 15 --stream-ms 10 --lp-hz 40 --lead-ms 24 --lead-tau-ms 4 --cam-every 1\n\n"
       "firmware command:  " + R["100"]["tune_command"].replace(" 3672 ", " <window> "))
d.ul([
    f"**What it gives:** arm lag {num(min(tune_lag), 0)}\u2013{num(max(tune_lag), 0)} ms instead of {num(min(base_lag), 0)}\u2013{num(max(base_lag), 0)} ms, flat amplitude to 10 Hz, engine on the request at low frequency.",
    f"**What it costs:** about three times the pulse-train ripple of the baseline ({whole(r100['ripple'])} against {whole(r070['ripple'])} pps at 5\u00b0 1 Hz), less speed headroom at high frequency (section 8), and engine overshoot on step-like input: with the full \u00b110\u00b0 window the engine count ran {rng(full_deg, 1)}\u00b0 past every step target and back, while the arm overshoot stayed within {num(tuneA_arm_deg, 2)}\u00b0 (section 7).",
    f"**Firmware follow-up, optional on this evidence:** bound the lead term so a step-like cue cannot push the engine target past the pose. On arm 0 alone the overshoot did no harm (runs 140\u2013143: no alarm, arm overshoot within {num(max(arm_past(e) for e in full_edges), 2)}\u00b0, home within {num(max(abs(r['home_deg']) for r in tuneA_full), 3)}\u00b0). "
    "The reasons to bound it anyway: today only the travel window limits the led target (it reached \u00b110\u00b0 on a 5\u00b0 step), the engine reverses at the rate ceiling on every edge, and the six-arm loaded case is untested. Cues that are already rate-limited, such as the sine runs, do not show the effect.",
    "**Drive side, owner's decision:** the remaining lag is in the drive. Position feed-forward (Pn113, with its filter Pn114) or a higher position-loop gain (Pn115, Pn116) would reduce the 23 ms lag at its source, and the drive's own command smoothing (Pn109 to Pn112), if it is on, would account for part of the 34 ms delay. "
    "None of these were read or changed in this test. If any is changed, the lead has to be re-fitted (lead time \u2248 the remaining first-order lag) by repeating runs 020\u2013030 and 110\u2013115.",
    "**Motors 1 to 5:** not commanded. The tool refuses any axis mask other than arm 0 without `--owner-present`. The same sweep (5\u00b0 1 Hz, the small-amplitude frequency sweep, one 5\u00b0 step at 200 000 pps) per motor will show whether one tune fits all six drives.",
])

# -- 11 caveats
d.h2("11 Known issues and caveats")
d.ul([
    "**Camera scale and latency** are uncalibrated (section 2). Small amplitude differences and the absolute value of the arm lag carry that uncertainty; differences between settings do not.",
    "**Runs 029 and 030:** the sine fit reported the arm lag one period early (negative). This report adds one period (74.7 and 72.6 ms); the `result.json` files hold the raw values.",
    "**Window clamps in runs 082\u2013085, 087\u2013091 and 112\u2013115:** the tool's travel window did not yet allow for the full lead swing, so the led target was clipped for a few ticks per cycle. The arm amplitude in those runs is slightly understated. The margin was corrected before runs 120\u2013127, which have no clamps.",
    "**Window clamps in step runs 130 and 132** are by design: the tool's default window sits just above the step and stops the lead overshoot on outward edges. Runs 141 and 143 have clamps because the led target reached the full \u00b110\u00b0 window; runs 140 and 142 have none.",
    "**Runs 140 and 141** measured the arm on every second camera frame (about 20 ms, the tool's default) instead of every frame (about 10 ms, `--cam-every 1`) as in runs 020 to 132. Runs 142 and 143 repeat them on every frame. The engine figures of 140 and 141 are not affected; their arm timing has half the resolution and their arm peak speed reads low.",
    "**Run 143, edge +5 \u2192 0:** the camera delivered no sample between 33 and 70 ms after the edge, so the arm rise (24 ms), arm t50 and arm peak speed (227 \u00b0/s) of that edge are not reliable.",
    "**Rev 3 cap-bound ticks with interpolation** (runs 012, 017, 062\u2013064) come from rev 3 issuing an interval's steps in bursts. Rev 4 issues them evenly; the same request in rev 4 (run 070) has none.",
    "**Hold-mode cap-bound ticks** (S01, S02) are expected: each pose is a small step that runs at the cap. There the cap acts as the smoother.",
    "**Arm settle time** is not resolved where it is near the dwell length; the settle band is the size of the camera noise.",
    "**One arm only.** With all six arms moving the platform, the inertia and gravity load on each drive differ from this test, which will change the drive response and may change the best lead.",
])

# -- 12 reproduction
d.h2("12 Reproducing the test")
d.ul([
    "Firmware source: branch `r14-fixture-handshake` (working tree, uncommitted at the time of the test). Pose stage in `controller/include/R14PoseStage.h`, commissioning commands in `controller/main/R14Commission.cpp`, host tests in `controller/tests/test_r14_pose_stage.cpp`.",
    f"Flashed image: `firmware-rev4/stewart_platform-rev4.bin` in the evidence folder, sha256 `{FW_SHA}`; the source difference from rev 3 is `firmware-rev4/rev3-to-rev4.patch`.",
    "Host tools: `controller/tools/r14_pose_run.py` (one run: stream, capture, camera, metrics), `r14_armcam.py` (arm angle from the camera), `r14_pose_summary.py` (one line per run, `summary.csv`). Copies are in the evidence folder under `host-tools/`.",
    "This report: `make_report.py <evidence folder> <output folder>` with `report_data.py` and `report_charts.py`, kept in `generator/` beside this file and in the evidence folder under `host-tools/`. It reads only the run folders.",
])
d.code("# sine, tune A, 5 deg at 1 Hz (run 100)\n"
       "python r14_pose_run.py --manual-reference --out run-100 --amp-deg 5 --hz 1 --hold 4 --cam-every 1 \\\n"
       "    --rate 200000 --interp --interval-ms 15 --lp-hz 40 --lead-ms 24\n\n"
       "# 5 deg bipolar step at the rate ceiling, hold mode (run 046)\n"
       "python r14_pose_run.py --manual-reference --out run-046 --amp-deg 5 --step --bipolar --dwell 1.0 --rate 200000 --cam-every 1\n\n"
       "# 5 deg bipolar step, tune A, full +/-10 deg window, refused unless the arm rests at its home image angle (run 143)\n"
       "python r14_pose_run.py --manual-reference --out run-143 --amp-deg 5 --step --bipolar --dwell 1.0 --cam-every 1 \\\n"
       "    --rate 200000 --interp --interval-ms 15 --lp-hz 40 --lead-ms 24 --window-deg 10 --home-raw-deg 0.93\n\n"
       "# summary table and this report\n"
       "python r14_pose_summary.py <evidence folder> --csv\n"
       "python generator/make_report.py <evidence folder> <output folder>")
d.p("Preconditions for any run: arms resting at home, drive powered, camera on the arm-0 marker, and the operator present for anything other than arm 0.")

OUT.mkdir(parents=True, exist_ok=True)
(OUT / "README.md").write_text(to_markdown(d, META), encoding="utf-8", newline="\n")
(OUT / "report.html").write_text(to_html(d, META), encoding="utf-8", newline="\n")
print("settings", len(SETS), "runs", len(runs), "blocks", len(d.blocks), "tables to", table_no - 1)
print("drive model", K, TAU, DELAY, MODEL_RMS)
