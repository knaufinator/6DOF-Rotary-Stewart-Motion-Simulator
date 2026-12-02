// Tuning wizard: the report (the numbers and graphs the wizard shows, written to a directory). See tune_engine.h.
#include "tune_engine.h"
#include "InverseKinematics.h"
#include "cJSON.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>
#ifdef _WIN32
#include <direct.h>
#endif

namespace tune {

namespace {
const char* const kAxisColor[6] = {"#2a78d4", "#e8790f", "#1b9e5a", "#c43c39", "#8a5bd1", "#7a6a55"};
const char* const kMetricName[8] = {"travel", "speed", "w20", "accel", "w100", "drive speed", "drive FE", "window"};
const char* const kMetricColor[8] = {"#2a78d4", "#e8790f", "#1b9e5a", "#c43c39", "#8a5bd1", "#7a6a55", "#d4489b", "#6f8f2f"};
const char* const kBandColor[3] = {"#2a78d4", "#e8790f", "#c43c39"};
const char* const kManColor[MAN_COUNT] = {"#d9d9d9", "#c43c39", "#e8790f", "#d4a017", "#8a5bd1", "#2a78d4", "#1b9e5a", "#6f8f2f"};

struct Svg {
    std::string s;
    int w, h;
    Svg(int W, int H, const std::string& title) : w(W), h(H) {
        char b[512];
        snprintf(b, sizeof(b), "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%d\" height=\"%d\" viewBox=\"0 0 %d %d\" font-family=\"Segoe UI, Arial, sans-serif\" font-size=\"12\">\n"
                               "<rect width=\"100%%\" height=\"100%%\" fill=\"#ffffff\"/>\n<text x=\"12\" y=\"20\" font-size=\"15\" font-weight=\"600\" fill=\"#222\">", W, H, W, H);
        s += b; s += esc(title); s += "</text>\n";
    }
    static std::string esc(const std::string& t) {
        std::string o; for (char c : t) { if (c == '<') o += "&lt;"; else if (c == '>') o += "&gt;"; else if (c == '&') o += "&amp;"; else o += c; } return o;
    }
    void text(double x, double y, const std::string& t, const char* anchor = "start", const char* fill = "#333", int size = 12, double rot = 0) {
        char b[256];
        if (rot != 0) snprintf(b, sizeof(b), "<text x=\"%.1f\" y=\"%.1f\" text-anchor=\"%s\" fill=\"%s\" font-size=\"%d\" transform=\"rotate(%.0f %.1f %.1f)\">", x, y, anchor, fill, size, rot, x, y);
        else snprintf(b, sizeof(b), "<text x=\"%.1f\" y=\"%.1f\" text-anchor=\"%s\" fill=\"%s\" font-size=\"%d\">", x, y, anchor, fill, size);
        s += b; s += esc(t); s += "</text>\n";
    }
    void rect(double x, double y, double ww, double hh, const char* fill, const char* tip = nullptr) {
        char b[256]; snprintf(b, sizeof(b), "<rect x=\"%.1f\" y=\"%.1f\" width=\"%.1f\" height=\"%.1f\" fill=\"%s\">", x, y, std::max(0.0, ww), std::max(0.0, hh), fill);
        s += b; if (tip) { s += "<title>"; s += esc(tip); s += "</title>"; } s += "</rect>\n";
    }
    void line(double x1, double y1, double x2, double y2, const char* stroke, double wd = 1, const char* dash = nullptr) {
        char b[256]; snprintf(b, sizeof(b), "<line x1=\"%.1f\" y1=\"%.1f\" x2=\"%.1f\" y2=\"%.1f\" stroke=\"%s\" stroke-width=\"%.1f\"%s%s%s/>\n", x1, y1, x2, y2, stroke, wd,
                              dash ? " stroke-dasharray=\"" : "", dash ? dash : "", dash ? "\"" : "");
        s += b;
    }
    void poly(const std::vector<std::pair<double, double>>& p, const char* stroke, double wd = 1.4) {
        if (p.size() < 2) return;
        s += "<polyline fill=\"none\" stroke=\""; s += stroke; char b[64]; snprintf(b, sizeof(b), "\" stroke-width=\"%.1f\" points=\"", wd); s += b;
        for (auto& q : p) { snprintf(b, sizeof(b), "%.1f,%.1f ", q.first, q.second); s += b; }
        s += "\"/>\n";
    }
    void circle(double x, double y, double r, const char* fill, const char* tip = nullptr) {
        char b[200]; snprintf(b, sizeof(b), "<circle cx=\"%.1f\" cy=\"%.1f\" r=\"%.1f\" fill=\"%s\">", x, y, r, fill); s += b;
        if (tip) { s += "<title>"; s += esc(tip); s += "</title>"; } s += "</circle>\n";
    }
    bool save(const std::string& path) const {
        FILE* f = fopen(path.c_str(), "wb"); if (!f) return false;
        fputs(s.c_str(), f); fputs("</svg>\n", f); fclose(f); return true;
    }
};
std::string fmt(const char* f, double v) { char b[64]; snprintf(b, sizeof(b), f, v); return b; }

// Budget bars: per arm, the use of each limit (%), with the 100 % line and the margin line.
void svg_budget(const std::string& path, const std::string& title, const Analysis& a, int s, const RigModel& rig) {
    const int W = 980, H = 420, L = 60, R = 170, T = 40, B = 50;
    Svg g(W, H, title);
    double ymax = 1.2;
    for (int arm = 0; arm < 6; ++arm) { const Budget& b = a.bud[s][arm]; for (double v : {b.travel, b.speed, b.w20, b.acc, b.w100, b.drv_speed, b.drv_fe}) ymax = std::max(ymax, v * 1.05); }
    ymax = std::ceil(ymax * 5.0) / 5.0;
    const double pw = W - L - R, ph = H - T - B;
    auto Y = [&](double v) { return T + ph * (1.0 - v / ymax); };
    for (double v = 0; v <= ymax + 1e-9; v += ymax > 3 ? 0.5 : 0.2) { g.line(L, Y(v), L + pw, Y(v), "#eeeeee"); g.text(L - 6, Y(v) + 4, fmt("%.0f%%", v * 100), "end", "#666", 11); }
    g.line(L, Y(1.0), L + pw, Y(1.0), "#c43c39", 1.5); g.text(L + pw + 4, Y(1.0) + 4, "limit", "start", "#c43c39", 11);
    const double lim = 1.0 - rig.margin;
    g.line(L, Y(lim), L + pw, Y(lim), "#e8790f", 1.2, "5,4"); g.text(L + pw + 4, Y(lim) + 4, "1 - margin", "start", "#e8790f", 11);
    const int M = 7; const double gw = pw / 6.0, bw = gw * 0.8 / M;
    for (int arm = 0; arm < 6; ++arm) {
        const Budget& b = a.bud[s][arm];
        const double v[M] = {b.travel, b.speed, b.w20, b.acc, b.w100, b.drv_speed, b.drv_fe};
        for (int m = 0; m < M; ++m) {
            const double x = L + gw * arm + gw * 0.1 + bw * m;
            const double vv = std::min(v[m], ymax);
            std::string tip = "arm " + std::to_string(arm) + " " + kMetricName[m] + ": " + fmt("%.1f%%", v[m] * 100.0);
            g.rect(x, Y(vv), bw - 1, Y(0) - Y(vv), kMetricColor[m], tip.c_str());
        }
        g.text(L + gw * arm + gw / 2, H - B + 18, "arm " + std::to_string(arm), "middle", "#333", 12);
    }
    g.line(L, Y(0), L + pw, Y(0), "#999");
    for (int m = 0; m < M; ++m) { g.rect(W - R + 70, T + 18 * m, 12, 12, kMetricColor[m]); g.text(W - R + 88, T + 18 * m + 10, kMetricName[m], "start", "#333", 11); }
    g.save(path);
}
// Blame: per app axis, stacked by band (weighted limit demand, % of the total).
void svg_blame(const std::string& path, const std::string& title, const Analysis& a, int s, const RigModel& rig) {
    const int W = 760, H = 380, L = 60, R = 150, T = 40, B = 50;
    Svg g(W, H, title);
    double tot = 0; for (int i = 0; i < 6; ++i) for (int b = 0; b < 3; ++b) tot += a.blame[s][i][b];
    double ymax = 0.2; for (int i = 0; i < 6; ++i) ymax = std::max(ymax, tot > 0 ? (a.blame[s][i][0] + a.blame[s][i][1] + a.blame[s][i][2]) / tot * 1.1 : 0.0);
    ymax = std::min(1.0, std::ceil(ymax * 10.0) / 10.0);
    const double pw = W - L - R, ph = H - T - B;
    auto Y = [&](double v) { return T + ph * (1.0 - v / ymax); };
    for (double v = 0; v <= ymax + 1e-9; v += 0.1) { g.line(L, Y(v), L + pw, Y(v), "#eeeeee"); g.text(L - 6, Y(v) + 4, fmt("%.0f%%", v * 100), "end", "#666", 11); }
    const double gw = pw / 6.0;
    char bb[32];
    for (int i = 0; i < 6; ++i) {
        double y0 = 0;
        for (int b = 0; b < 3; ++b) {
            const double v = tot > 0 ? a.blame[s][i][b] / tot : 0;
            std::string tip = std::string(kAxisName[i]) + " " + band_name(b, rig, bb, sizeof(bb)) + ": " + fmt("%.1f%%", v * 100);
            g.rect(L + gw * i + gw * 0.2, Y(y0 + v), gw * 0.6, Y(y0) - Y(y0 + v), kBandColor[b], tip.c_str());
            y0 += v;
        }
        g.text(L + gw * i + gw / 2, H - B + 18, kAxisName[i], "middle", "#333", 12);
    }
    g.line(L, Y(0), L + pw, Y(0), "#999");
    for (int b = 0; b < 3; ++b) { g.rect(W - R + 20, T + 18 * b, 12, 12, kBandColor[b]); g.text(W - R + 38, T + 18 * b + 10, band_name(b, rig, bb, sizeof(bb)), "start", "#333", 11); }
    g.save(path);
}
// Event timeline: one row per event type, a mark per event coloured by the axis blamed; maneuvers along the bottom.
void svg_timeline(const std::string& path, const std::string& title, const Analysis& a, int s, double lap_s) {
    const int W = 1200, L = 130, R = 20, T = 40;
    std::vector<int> rows;
    for (int t = 0; t < EV_COUNT; ++t) {
        bool any = false;
        for (const Event& e : a.cue_ev) if (e.type == t) any = true;
        for (const Event& e : a.ev[s]) if (e.type == t) any = true;
        if (any) rows.push_back(t);
    }
    const int rh = 26, H = T + int(rows.size()) * rh + 90;
    Svg g(W, H, title);
    const double pw = W - L - R, xs = pw / std::max(1.0, lap_s);
    auto X = [&](double t) { return L + t * xs; };
    for (size_t r = 0; r < rows.size(); ++r) {
        const double y = T + rh * double(r) + rh / 2.0;
        g.line(L, y, L + pw, y, "#eeeeee");
        g.text(L - 6, y + 4, ev_name(rows[r]), "end", ev_hard(rows[r]) ? "#c43c39" : "#333", 11);
        auto draw = [&](const Event& e) {
            if (e.type != rows[r]) return;
            const int c = e.dof >= 0 ? e.dof : 0;
            char tip[300];
            snprintf(tip, sizeof(tip), "%.2f s %s %s%d: %.0f%% of limit; %s %.0f%%; %s", e.tp, ev_name(e.type), e.arm >= 0 ? "arm " : "axis ", e.arm >= 0 ? e.arm : e.axis,
                     e.peak * 100, kAxisName[c], e.share * 100, man_name(e.maneuver));
            const double x0 = X(e.t0), x1 = std::max(X(e.t1), x0 + 2.0);
            g.rect(x0, y - 7, x1 - x0, 14, kAxisColor[c], tip);
        };
        for (const Event& e : a.cue_ev) draw(e);
        for (const Event& e : a.ev[s]) draw(e);
    }
    const double ym = T + rh * double(rows.size()) + 8;
    for (const Segment& sg : a.segs) {
        std::string tip = std::string(man_name(sg.m)) + fmt(" %.2f", sg.t0) + fmt("-%.2f s", sg.t1);
        g.rect(X(sg.t0), ym, std::max(0.5, (sg.t1 - sg.t0) * xs), 14, kManColor[sg.m], tip.c_str());
    }
    g.text(L - 6, ym + 11, "maneuver", "end", "#333", 11);
    for (double t = 0; t <= lap_s; t += lap_s > 120 ? 20 : 10) g.text(X(t), ym + 30, fmt("%.0f s", t), "middle", "#666", 10);
    double lx = L;
    for (int i = 0; i < 6; ++i) { g.rect(lx, ym + 42, 12, 12, kAxisColor[i]); g.text(lx + 16, ym + 52, kAxisName[i], "start", "#333", 11); lx += 80; }
    lx += 20;
    for (int m = 0; m < MAN_COUNT; ++m) { g.rect(lx, ym + 42, 12, 12, kManColor[m]); g.text(lx + 16, ym + 52, man_name(m), "start", "#333", 11); lx += 16 + 7.0 * double(strlen(man_name(m))) + 14; }
    g.save(path);
}
// Build 34 governor: requested against governed pose per app axis (heave, surge, sway; the rotations when anything was given up
// there), and the three fractions under them. The template is gov DESIGN.md Fig. 1.
void svg_governor(const std::string& path, const std::string& title, const Replay& r, const Analysis& a) {
    std::vector<int> axes = {2, 0, 1};
    for (int i = 3; i < 6; ++i) if (a.gov.ax[i].max > 0.005) axes.push_back(i);
    const int W = 1200, L = 70, R = 20, T = 40, ph = 150, gap = 26;
    const int H = T + int(axes.size() + 1) * (ph + gap) + 40;
    Svg g(W, H, title);
    const double lap = std::max(1.0, r.lap_s), pw = W - L - R, xs = pw / lap;
    auto X = [&](double t) { return L + t * xs; };
    const size_t N = r.ev.size(), step = std::max<size_t>(1, N / 4000);
    double y0 = T;
    for (int ax : axes) {
        int d = 0; for (int k = 0; k < 6; ++k) if (kDevToApp[k] == ax) d = k;
        const double sc = d < 3 ? 1.0 : double(IK_RAD_TO_DEG);
        double lo = 1e30, hi = -1e30;
        for (size_t k = 0; k < N; k += step) { lo = std::min({lo, double(r.ev[k].pose[d]) * sc, double(r.ev[k].gpose[d]) * sc}); hi = std::max({hi, double(r.ev[k].pose[d]) * sc, double(r.ev[k].gpose[d]) * sc}); }
        if (!(hi > lo)) { lo -= 1; hi += 1; }
        auto Y = [&](double v) { return y0 + ph - (v - lo) / (hi - lo) * ph; };
        g.rect(L, y0, pw, ph, "#fafafa");
        std::vector<std::pair<double, double>> pr, pg;
        for (size_t k = 0; k < N; k += step) { const double t = double(r.ev[k].t_us) * 1e-6; pr.push_back({X(t), Y(double(r.ev[k].pose[d]) * sc)}); pg.push_back({X(t), Y(double(r.ev[k].gpose[d]) * sc)}); }
        g.poly(pr, "#9a9a9a", 1.2); g.poly(pg, kAxisColor[ax], 1.2);
        g.text(L - 6, y0 + 12, kAxisName[ax], "end", kAxisColor[ax], 12);
        g.text(L - 6, y0 + 26, d < 3 ? "mm" : "deg", "end", "#666", 10);
        g.text(L - 6, y0 + ph, fmt("%.0f", lo), "end", "#666", 10); g.text(L - 6, y0 + 8, fmt("%.0f", hi), "end", "#666", 10);
        char lab[200]; snprintf(lab, sizeof(lab), "grey: requested, colour: governed. Delivered %.1f %% of the requested motion; given up p99 %.2f, most %.1f %s",
                                a.gov.ax[ax].delivered * 100.0, a.gov.ax[ax].p99, a.gov.ax[ax].max, d < 3 ? "mm" : "deg");
        g.text(L + 6, y0 + 14, lab, "start", "#333", 11);
        y0 += ph + gap;
    }
    // Fractions.
    auto Yf = [&](double v) { return y0 + ph - v * ph; };
    g.rect(L, y0, pw, ph, "#fafafa");
    static const char* const kFc[3] = {"#1b9e5a", "#e8790f", "#8a5bd1"};
    for (int gi = 0; gi < 3; ++gi) {
        std::vector<std::pair<double, double>> p;
        for (size_t k = 0; k < N; k += step) p.push_back({X(double(r.ev[k].t_us) * 1e-6), Yf(r.ev[k].gs[gi])});
        g.poly(p, kFc[gi], 1.1);
    }
    g.text(L - 6, y0 + 12, "fraction", "end", "#333", 11); g.text(L - 6, y0 + 8 + ph - 8, "0", "end", "#666", 10);
    g.text(L + 6, y0 + 14, "fraction kept per give-up group: green = first (default heave), orange = second (surge+sway), violet = last (rotations); 1 = nothing given up", "start", "#333", 11);
    for (double t = 0; t <= lap; t += lap > 120 ? 20 : 10) g.text(X(t), y0 + ph + 16, fmt("%.0f s", t), "middle", "#666", 10);
    g.save(path);
}
void svg_spectra(const std::string& path, const std::string& title, const std::vector<float>& f, const std::vector<float>* p, const char* const* names, const char* unit, const RigModel& rig) {
    const int W = 900, H = 420, L = 70, R = 120, T = 40, B = 50;
    Svg g(W, H, title);
    if (f.size() < 3) { g.text(L, T + 20, "lap too short for a spectrum"); g.save(path); return; }
    const double fmin = std::max(0.05, double(f[1])), fmax = double(f.back());
    double pmax = 1e-12;
    for (int i = 0; i < 6; ++i) for (size_t k = 1; k < p[i].size(); ++k) pmax = std::max(pmax, double(p[i][k]));
    const double lmax = std::ceil(std::log10(pmax)), lmin = lmax - 7;
    const double pw = W - L - R, ph = H - T - B;
    auto X = [&](double v) { return L + pw * (std::log10(v) - std::log10(fmin)) / (std::log10(fmax) - std::log10(fmin)); };
    auto Y = [&](double v) { const double l = std::log10(std::max(v, 1e-30)); return T + ph * (1.0 - (std::max(l, lmin) - lmin) / (lmax - lmin)); };
    for (double d = lmin; d <= lmax; d += 1) { g.line(L, Y(std::pow(10, d)), L + pw, Y(std::pow(10, d)), "#eeeeee"); g.text(L - 6, Y(std::pow(10, d)) + 4, fmt("1e%.0f", d), "end", "#666", 10); }
    for (double v : {0.1, 0.3, 1.0, 3.0, 10.0, 30.0, 100.0}) if (v >= fmin && v <= fmax) { g.line(X(v), T, X(v), T + ph, "#eeeeee"); g.text(X(v), T + ph + 16, fmt("%g Hz", v), "middle", "#666", 10); }
    for (double v : {double(rig.band_lo), double(rig.band_hi)}) if (v >= fmin && v <= fmax) g.line(X(v), T, X(v), T + ph, "#999", 1.2, "5,4");
    for (int i = 0; i < 6; ++i) {
        std::vector<std::pair<double, double>> pts;
        for (size_t k = 1; k < f.size() && k < p[i].size(); ++k) pts.push_back({X(f[k]), Y(p[i][k])});
        g.poly(pts, kAxisColor[i]);
        g.rect(W - R + 16, T + 18 * i, 12, 12, kAxisColor[i]); g.text(W - R + 34, T + 18 * i + 10, names[i], "start", "#333", 11);
    }
    g.text(14, T + ph / 2, unit, "middle", "#666", 11, -90);
    g.save(path);
}
void svg_compare(const std::string& path, const std::string& title, const Analysis& before, const Analysis& after, int s, const Suggestion& sug) {
    const int W = 980, H = 400, L = 60, R = 200, T = 40, B = 50;
    Svg g(W, H, title);
    double wb[6], wa[6]; double ymax = 1.2;
    for (int arm = 0; arm < 6; ++arm) {
        auto worst = [&](const Budget& b) { return std::max({b.travel, b.speed, b.w20, b.acc, b.w100, b.drv_speed_judged ? b.drv_speed : 0.0, b.drv_fe}); };
        wb[arm] = worst(before.bud[s][arm]); wa[arm] = worst(after.bud[s][arm]); ymax = std::max(ymax, std::max(wb[arm], wa[arm]) * 1.05);
    }
    ymax = std::ceil(ymax * 5.0) / 5.0;
    const double pw = (W - L - R) * 0.6, ph = H - T - B;
    auto Y = [&](double v) { return T + ph * (1.0 - v / ymax); };
    for (double v = 0; v <= ymax + 1e-9; v += ymax > 3 ? 0.5 : 0.2) { g.line(L, Y(v), L + pw, Y(v), "#eeeeee"); g.text(L - 6, Y(v) + 4, fmt("%.0f%%", v * 100), "end", "#666", 11); }
    g.line(L, Y(1.0), L + pw, Y(1.0), "#c43c39", 1.5);
    const double gw = pw / 6.0;
    for (int arm = 0; arm < 6; ++arm) {
        g.rect(L + gw * arm + gw * 0.15, Y(std::min(wb[arm], ymax)), gw * 0.33, Y(0) - Y(std::min(wb[arm], ymax)), "#b0b0b0", ("before " + fmt("%.0f%%", wb[arm] * 100)).c_str());
        g.rect(L + gw * arm + gw * 0.52, Y(std::min(wa[arm], ymax)), gw * 0.33, Y(0) - Y(std::min(wa[arm], ymax)), "#2a78d4", ("after " + fmt("%.0f%%", wa[arm] * 100)).c_str());
        g.text(L + gw * arm + gw / 2, H - B + 18, "arm " + std::to_string(arm), "middle", "#333", 12);
    }
    g.text(L, T - 6, "worst budget per arm: before (grey) / after (blue)", "start", "#333", 11);
    // Cue kept per axis.
    const double x0 = L + pw + 60, bw2 = (W - x0 - 20) / 6.0;
    auto Y2 = [&](double v) { return T + ph * (1.0 - v); };
    for (int i = 0; i < 6; ++i) {
        g.rect(x0 + bw2 * i + 4, Y2(sug.kept[i]), bw2 - 8, Y2(0) - Y2(sug.kept[i]), kAxisColor[i], (std::string(kAxisName[i]) + fmt(" kept %.0f%%", sug.kept[i] * 100)).c_str());
        g.text(x0 + bw2 * i + bw2 / 2, H - B + 18, kAxisName[i], "middle", "#333", 10);
        g.text(x0 + bw2 * i + bw2 / 2, Y2(sug.kept[i]) - 4, fmt("%.0f%%", sug.kept[i] * 100), "middle", "#333", 10);
    }
    g.text(x0, T - 6, "shape match per axis (1 - nrmse; lag counts as loss; amplitude kept in report.md)", "start", "#333", 11);
    g.save(path);
}
void mkdirs(const std::string& dir) {
    std::string cur;
    for (size_t i = 0; i < dir.size(); ++i) {
        cur += dir[i];
        if ((dir[i] == '/' || dir[i] == '\\') && cur.size() > 3) {
#ifdef _WIN32
            _mkdir(cur.c_str());
#endif
        }
    }
#ifdef _WIN32
    _mkdir(dir.c_str());
#endif
}
void add_budget(cJSON* o, const Budget& b) {
    cJSON_AddNumberToObject(o, "travel", b.travel); cJSON_AddNumberToObject(o, "window", b.window); cJSON_AddNumberToObject(o, "speed", b.speed);
    cJSON_AddNumberToObject(o, "w20", b.w20); cJSON_AddNumberToObject(o, "acc", b.acc); cJSON_AddNumberToObject(o, "w100", b.w100);
    cJSON_AddNumberToObject(o, "drive_speed", b.drv_speed); cJSON_AddNumberToObject(o, "drive_fe", b.drv_fe);
    cJSON_AddBoolToObject(o, "drive_speed_judged", b.drv_speed_judged);   // REVIEW R3
    cJSON_AddNumberToObject(o, "speed_ex_gap", b.ng_speed); cJSON_AddNumberToObject(o, "w20_ex_gap", b.ng_w20);   // REVIEW R5
    cJSON_AddNumberToObject(o, "acc_ex_gap", b.ng_acc); cJSON_AddNumberToObject(o, "w100_ex_gap", b.ng_w100); cJSON_AddBoolToObject(o, "speed_peak_on_gap", b.gap_speed);
    cJSON_AddNumberToObject(o, "delivered_speed", b.d_speed); cJSON_AddNumberToObject(o, "delivered_w20", b.d_w20); cJSON_AddNumberToObject(o, "delivered_w100", b.d_w100);
    cJSON_AddNumberToObject(o, "t_travel", b.t_travel); cJSON_AddNumberToObject(o, "t_speed", b.t_speed); cJSON_AddNumberToObject(o, "t_w20", b.t_w20);
    cJSON_AddNumberToObject(o, "t_acc", b.t_acc); cJSON_AddNumberToObject(o, "t_w100", b.t_w100);
    cJSON* ss = cJSON_AddObjectToObject(o, "share_speed"); cJSON* st = cJSON_AddObjectToObject(o, "share_travel");
    for (int i = 0; i < 6; ++i) { cJSON_AddNumberToObject(ss, kAxisName[i], b.share_speed[i]); cJSON_AddNumberToObject(st, kAxisName[i], b.share_travel[i]); }
}
cJSON* event_json(const Event& e, const RigModel& rig) {
    cJSON* o = cJSON_CreateObject();
    char bb[32];
    cJSON_AddStringToObject(o, "type", ev_name(e.type)); cJSON_AddBoolToObject(o, "hard", ev_hard(e.type));
    if (e.arm >= 0) cJSON_AddNumberToObject(o, "arm", e.arm);
    if (e.axis >= 0) cJSON_AddStringToObject(o, "axis", kAxisName[e.axis]);
    cJSON_AddNumberToObject(o, "t0", e.t0); cJSON_AddNumberToObject(o, "t1", e.t1); cJSON_AddNumberToObject(o, "t_peak", e.tp);
    cJSON_AddNumberToObject(o, "count", e.count); cJSON_AddNumberToObject(o, "peak", e.peak);
    if (e.stream_gap) { cJSON_AddNumberToObject(o, "stream_gap_frames", e.stream_gap); cJSON_AddNumberToObject(o, "stream_gap_t", e.gap_t); }   // R5
    cJSON_AddStringToObject(o, "blame_axis", kAxisName[e.dof < 0 ? 0 : e.dof]); cJSON_AddStringToObject(o, "blame_band", band_name(e.band, rig, bb, sizeof(bb)));
    cJSON_AddNumberToObject(o, "blame_share", e.share); cJSON_AddStringToObject(o, "maneuver", man_name(e.maneuver));
    cJSON* bl = cJSON_AddObjectToObject(o, "blame");
    for (int i = 0; i < 6; ++i) { cJSON* a = cJSON_AddArrayToObject(bl, kAxisName[i]); for (int b = 0; b < 3; ++b) cJSON_AddItemToArray(a, cJSON_CreateNumber(e.blame[i][b])); }
    return o;
}
}  // namespace

bool write_report(const std::string& dir, const Replay& r, const Analysis& a, const Suggestion* sug, const Analysis* after, std::string& err,
                  std::vector<std::string>* files) {
    mkdirs(dir);
    const RigModel& rig = r.rig;
    auto P = [&](const std::string& f) { if (files) files->push_back(dir + "\\" + f); return dir + "\\" + f; };
    char bb[32];
    // JSON
    cJSON* root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "label", "SIMULATION (app tuning wizard; firmware headers app/src/r14fw)");
    cJSON_AddStringToObject(root, "lap", r.lap_name.c_str()); cJSON_AddStringToObject(root, "lap_kind", r.lap_kind.c_str());
    cJSON_AddBoolToObject(root, "lap_app_applied", r.lap_app_applied);
    cJSON_AddNumberToObject(root, "lap_s", r.lap_s); cJSON_AddNumberToObject(root, "eval_dt_s", r.eval_dt); cJSON_AddNumberToObject(root, "ppd", r.ppd);
    cJSON_AddNumberToObject(root, "limit_counts", rig.limit_counts()); cJSON_AddNumberToObject(root, "win_counts", rig.win_counts());
    cJSON_AddNumberToObject(root, "div_counts", rig.div_counts()); cJSON_AddNumberToObject(root, "margin", rig.margin);
    cJSON_AddNumberToObject(root, "replay_wall_s", r.wall_s);
    { cJSON* sc = cJSON_AddArrayToObject(root, "axis_scale_device"); for (int i = 0; i < 6; ++i) cJSON_AddItemToArray(sc, cJSON_CreateNumber(r.scale[i])); }
    { cJSON* cs = cJSON_AddObjectToObject(root, "cue_stage");
      cJSON_AddNumberToObject(cs, "frames", r.cue_frames); cJSON_AddNumberToObject(cs, "primes", r.cue_primes); cJSON_AddNumberToObject(cs, "skips", r.cue_skips);
      cJSON_AddNumberToObject(cs, "soft", r.cue_soft); cJSON_AddNumberToObject(cs, "bound", r.cue_bound); cJSON_AddNumberToObject(cs, "held", r.cue_held); cJSON_AddNumberToObject(cs, "dups", r.cue_dups);
      cJSON_AddNumberToObject(cs, "pose_gaps", r.pose_gaps); cJSON_AddNumberToObject(cs, "pose_jumps", r.pose_jumps); cJSON_AddNumberToObject(cs, "pose_rejoins", r.pose_rejoins);
      cJSON_AddNumberToObject(cs, "evals_ik_limited", r.evals_limited); cJSON_AddNumberToObject(cs, "evals_window_hit", r.evals_win);
      cJSON* rc = cJSON_AddObjectToObject(cs, "rms_cue_pct"); for (int i = 0; i < 6; ++i) cJSON_AddNumberToObject(rc, kAxisName[i], a.rms_cue[i]); }
    { cJSON* rj = cJSON_Parse(rig.to_json().c_str()); if (rj) cJSON_AddItemToObject(root, "rig", rj); }
    {   // Build 34 pose governor (SIMULATION).
        cJSON* go = cJSON_AddObjectToObject(root, "governor");
        cJSON_AddBoolToObject(go, "on", r.gov_on);
        cJSON_AddStringToObject(go, "setting", rig.gov_text().c_str());
        if (r.gov_on) {
            cJSON_AddNumberToObject(go, "eval_div", r.eval_div); cJSON_AddNumberToObject(go, "dt_used_s", r.gov_dt_used); cJSON_AddNumberToObject(go, "travel", r.gov_travel);
            cJSON_AddNumberToObject(go, "evals", r.gov_evals); cJSON_AddNumberToObject(go, "held", r.gov_held); cJSON_AddNumberToObject(go, "edge", r.gov_edge); cJSON_AddNumberToObject(go, "yielded", r.gov_yielded);
            cJSON* cu = cJSON_AddArrayToObject(go, "cut"); cJSON* sm = cJSON_AddArrayToObject(go, "s_min"); cJSON* b1 = cJSON_AddArrayToObject(go, "below1_pct");
            for (int g = 0; g < 3; ++g) { cJSON_AddItemToArray(cu, cJSON_CreateNumber(r.gov_cut[g])); cJSON_AddItemToArray(sm, cJSON_CreateNumber(r.gov_s_min[g])); cJSON_AddItemToArray(b1, cJSON_CreateNumber(a.gov.below1_pct[g])); }
            cJSON* ax = cJSON_AddObjectToObject(go, "given_up");
            for (int i = 0; i < 6; ++i) {
                cJSON* o = cJSON_AddObjectToObject(ax, kAxisName[i]); const GovAxis& A = a.gov.ax[i];
                cJSON_AddStringToObject(o, "unit", i < 3 ? "mm" : "deg");
                cJSON_AddNumberToObject(o, "mean", A.mean); cJSON_AddNumberToObject(o, "p99", A.p99); cJSON_AddNumberToObject(o, "max", A.max); cJSON_AddNumberToObject(o, "t_max_s", A.t_max);
                cJSON_AddNumberToObject(o, "delivered", A.delivered);
            }
            cJSON* ms = cJSON_AddObjectToObject(go, "heave_given_up_by_maneuver_pct"); for (int m = 0; m < MAN_COUNT; ++m) cJSON_AddNumberToObject(ms, man_name(m), a.gov.man_share[m]);
            cJSON* ep = cJSON_AddArrayToObject(go, "episodes");
            for (const GovEpisode& e : a.gov.episodes) {
                cJSON* o = cJSON_CreateObject(); cJSON_AddItemToArray(ep, o);
                cJSON_AddNumberToObject(o, "t0", e.t0); cJSON_AddNumberToObject(o, "t1", e.t1); cJSON_AddStringToObject(o, "maneuver", man_name(e.maneuver));
                cJSON_AddNumberToObject(o, "heave_max_mm", e.heave_max); cJSON_AddStringToObject(o, "axis_most", kAxisName[e.axis]); cJSON_AddNumberToObject(o, "giveup_max", e.giveup_max);
                cJSON* q = cJSON_AddArrayToObject(o, "s_min"); for (int g = 0; g < 3; ++g) cJSON_AddItemToArray(q, cJSON_CreateNumber(e.s_min[g]));
            }
            cJSON* ln = cJSON_AddArrayToObject(go, "lines"); for (const std::string& t : a.gov.lines) cJSON_AddItemToArray(ln, cJSON_CreateString(t.c_str()));
        }
    }
    { cJSON* nt = cJSON_AddArrayToObject(root, "rig_notes"); for (const std::string& n : rig.notes) cJSON_AddItemToArray(nt, cJSON_CreateString(n.c_str())); }
    { cJSON* ce = cJSON_AddArrayToObject(root, "cue_events"); for (const Event& e : a.cue_ev) cJSON_AddItemToArray(ce, event_json(e, rig)); }
    cJSON* sets = cJSON_AddArrayToObject(root, "lane_sets");
    for (int s = 0; s < 2; ++s) {
        const LaneRun& L = r.lane[s];
        cJSON* o = cJSON_CreateObject(); cJSON_AddItemToArray(sets, o);
        cJSON_AddStringToObject(o, "name", L.ls.name.c_str());
        cJSON_AddNumberToObject(o, "vmax", L.ls.vmax); cJSON_AddNumberToObject(o, "w20", L.ls.w20); cJSON_AddNumberToObject(o, "acc", L.ls.acc);
        cJSON_AddNumberToObject(o, "w100", L.ls.w100); cJSON_AddNumberToObject(o, "css", L.ls.css);
        cJSON_AddBoolToObject(o, "ran", L.ran); cJSON_AddStringToObject(o, "refused", L.refused.c_str());
        if (!L.ran) continue;
        cJSON_AddBoolToObject(o, "ok_with_margin", a.ok[s]); cJSON_AddNumberToObject(o, "worst_budget", a.worst[s]); cJSON_AddNumberToObject(o, "hard_events", a.hard[s]);
        cJSON_AddBoolToObject(o, "ok_ex_stream_gaps", a.ok_ex_gap[s]); cJSON_AddNumberToObject(o, "worst_ex_stream_gaps", a.worst_ex_gap[s]);
        cJSON_AddNumberToObject(o, "events_on_stream_gaps", a.events_on_gap[s]); cJSON_AddNumberToObject(o, "hard_on_stream_gaps", a.hard_on_gap[s]);
        cJSON_AddNumberToObject(o, "spread_max", L.spread_max); cJSON_AddNumberToObject(o, "div_ceiling", L.div_judge);
        cJSON_AddNumberToObject(o, "div_events", L.div_events); cJSON_AddNumberToObject(o, "div_first_s", L.div_first_s);
        cJSON_AddNumberToObject(o, "blocks_500k", L.n500_any); cJSON_AddNumberToObject(o, "chase_events", a.chase_events[s]);
        cJSON_AddNumberToObject(o, "css_blocks", L.css_blocks); cJSON_AddNumberToObject(o, "css_scaled", L.css_scaled); cJSON_AddNumberToObject(o, "css_hold", L.css_hold);
        cJSON_AddNumberToObject(o, "css_forced", L.css_forced); cJSON_AddNumberToObject(o, "css_min_pm", L.css_min_pm);
        cJSON* hits = cJSON_AddArrayToObject(o, "rule_hit_blocks_per_lane");
        for (int arm = 0; arm < 6; ++arm) { cJSON* h = cJSON_CreateObject(); cJSON_AddItemToArray(hits, h);
            cJSON_AddNumberToObject(h, "rate", L.hits[arm][0]); cJSON_AddNumberToObject(h, "acc", L.hits[arm][1]); cJSON_AddNumberToObject(h, "w20", L.hits[arm][2]);
            cJSON_AddNumberToObject(h, "w100", L.hits[arm][3]); cJSON_AddNumberToObject(h, "clamp", L.hits[arm][4]); cJSON_AddNumberToObject(h, "err_max", L.err_max[arm]); }
        cJSON* bud = cJSON_AddArrayToObject(o, "budgets_per_arm");
        for (int arm = 0; arm < 6; ++arm) { cJSON* b = cJSON_CreateObject(); add_budget(b, a.bud[s][arm]); cJSON_AddItemToArray(bud, b); }
        cJSON* ec = cJSON_AddObjectToObject(o, "event_counts");
        for (int t = 0; t < EV_COUNT; ++t) cJSON_AddNumberToObject(ec, ev_name(t), a.ev_count[s][t]);
        cJSON* bl = cJSON_AddObjectToObject(o, "blame_axis_band");
        for (int i = 0; i < 6; ++i) { cJSON* x = cJSON_AddArrayToObject(bl, kAxisName[i]); for (int b = 0; b < 3; ++b) cJSON_AddItemToArray(x, cJSON_CreateNumber(a.blame[s][i][b])); }
        cJSON* ev = cJSON_AddArrayToObject(o, "events"); for (const Event& e : a.ev[s]) cJSON_AddItemToArray(ev, event_json(e, rig));
        cJSON* ln = cJSON_AddArrayToObject(o, "sentences"); for (const std::string& t : a.lines[s]) cJSON_AddItemToArray(ln, cJSON_CreateString(t.c_str()));
        cJSON* al = cJSON_AddArrayToObject(o, "axis_summary"); for (const std::string& t : a.axis_lines[s]) cJSON_AddItemToArray(al, cJSON_CreateString(t.c_str()));
    }
    {   // REVIEW R2 / R1 / R5 / R4: which settings, the shaping as recorded, the stream, the cue kept
        cJSON_AddStringToObject(root, "lap_settings", rig.settings_src.c_str());
        cJSON_AddStringToObject(root, "lap_recorded_shaping", r.lap_shaped.empty() ? "identity" : r.lap_shaped.c_str());
        cJSON_AddBoolToObject(root, "model_shaping_skipped", r.shape_skipped);
        cJSON* sg = cJSON_AddObjectToObject(root, "stream");
        cJSON_AddNumberToObject(sg, "gaps", a.stream_gaps); cJSON_AddNumberToObject(sg, "frames_skipped", a.stream_frames_skipped);
        cJSON_AddNumberToObject(sg, "repeated", a.stream_dups); cJSON_AddNumberToObject(sg, "stalls", a.stream_stalls);
        cJSON_AddNumberToObject(sg, "single_skips_not_gaps", a.stream_small_skips); cJSON_AddNumberToObject(sg, "gap_frames", rig.gap_frames);
        cJSON* xf = cJSON_AddObjectToObject(sg, "evaluations_left_out_of_ex_gap_budgets");
        cJSON_AddNumberToObject(xf, "speed", a.gap_ex_frac[0]); cJSON_AddNumberToObject(xf, "w20", a.gap_ex_frac[1]);
        cJSON_AddNumberToObject(xf, "acc", a.gap_ex_frac[2]); cJSON_AddNumberToObject(xf, "w100", a.gap_ex_frac[3]);
        cJSON* ge = cJSON_AddArrayToObject(sg, "events");
        for (const Event& e : a.cue_ev) if (e.type == EV_STREAM_GAP) {
            cJSON* x = cJSON_CreateObject(); cJSON_AddNumberToObject(x, "t0", e.t0); cJSON_AddNumberToObject(x, "t1", e.t1);
            cJSON_AddNumberToObject(x, "steps", e.count); cJSON_AddNumberToObject(x, "frames", e.stream_gap); cJSON_AddItemToArray(ge, x);
        }
        if (a.have_ref) {
            cJSON* k = cJSON_AddObjectToObject(root, "cue_kept");
            cJSON* am = cJSON_AddArrayToObject(k, "amplitude_kept"); cJSON* lg = cJSON_AddArrayToObject(k, "lag_ms");
            cJSON* sm = cJSON_AddArrayToObject(k, "shape_match"); cJSON* ml = cJSON_AddArrayToObject(k, "shape_match_lag_removed");
            for (int i = 0; i < 6; ++i) { cJSON_AddItemToArray(am, cJSON_CreateNumber(a.amp_kept[i])); cJSON_AddItemToArray(lg, cJSON_CreateNumber(a.lag_ms[i]));
                                          cJSON_AddItemToArray(sm, cJSON_CreateNumber(a.kept[i])); cJSON_AddItemToArray(ml, cJSON_CreateNumber(a.match_lag[i])); }
        }
    }
    { cJSON* mj = cJSON_AddArrayToObject(root, "maneuver_segments");
      for (const Segment& sg : a.segs) { cJSON* o = cJSON_CreateObject(); cJSON_AddNumberToObject(o, "t0", sg.t0); cJSON_AddNumberToObject(o, "t1", sg.t1); cJSON_AddStringToObject(o, "m", man_name(sg.m)); cJSON_AddItemToArray(mj, o); } }
    if (sug && sug->valid) {
        cJSON* o = cJSON_AddObjectToObject(root, "suggestion");
        cJSON_AddNumberToObject(o, "lane_set", sug->lane_set); cJSON_AddBoolToObject(o, "feasible", sug->feasible); cJSON_AddStringToObject(o, "summary", sug->summary.c_str());
        cJSON_AddStringToObject(o, "scope", sug->scope.c_str());
        cJSON* g = cJSON_AddArrayToObject(o, "gain"); cJSON* lp = cJSON_AddArrayToObject(o, "lp_hz"); cJSON* kp = cJSON_AddArrayToObject(o, "cue_kept");
        cJSON* ak = cJSON_AddArrayToObject(o, "amplitude_kept"); cJSON* lg = cJSON_AddArrayToObject(o, "lag_ms");
        for (int i = 0; i < 6; ++i) { cJSON_AddItemToArray(g, cJSON_CreateNumber(sug->best.gain[i])); cJSON_AddItemToArray(lp, cJSON_CreateNumber(sug->best.lp_hz[i])); cJSON_AddItemToArray(kp, cJSON_CreateNumber(sug->kept[i]));
                                      cJSON_AddItemToArray(ak, cJSON_CreateNumber(sug->amp_kept[i])); cJSON_AddItemToArray(lg, cJSON_CreateNumber(sug->lag_ms[i])); }
        cJSON* pl = cJSON_AddArrayToObject(o, "per_lap");   // REVIEW R7
        for (const SuggestLap& l : sug->laps) { cJSON* x = cJSON_CreateObject(); cJSON_AddItemToArray(pl, x);
            cJSON_AddStringToObject(x, "lap", l.name.c_str()); cJSON_AddStringToObject(x, "settings", l.settings_src.c_str());
            cJSON_AddBoolToObject(x, "ok_ex_stream_gaps", l.ok); cJSON_AddNumberToObject(x, "worst_ex_stream_gaps", l.worst);
            cJSON_AddBoolToObject(x, "ok_with_margin", l.ok_all); cJSON_AddNumberToObject(x, "worst_budget", l.worst_all);
            cJSON_AddNumberToObject(x, "hard_events", l.hard); cJSON_AddNumberToObject(x, "events_on_stream_gaps", l.events_on_gap); }
        cJSON* st = cJSON_AddArrayToObject(o, "steps"); for (const SuggestStep& x : sug->steps) cJSON_AddItemToArray(st, cJSON_CreateString(x.text.c_str()));
        if (after && after->valid) {
            cJSON* af = cJSON_AddArrayToObject(o, "confirm_replay");
            for (int s = 0; s < 2; ++s) { if (!((after->lane_mask >> s) & 1)) continue; cJSON* x = cJSON_CreateObject(); cJSON_AddItemToArray(af, x);
                cJSON_AddNumberToObject(x, "lane_set", s); cJSON_AddBoolToObject(x, "ok_with_margin", after->ok[s]); cJSON_AddNumberToObject(x, "worst_budget", after->worst[s]); cJSON_AddNumberToObject(x, "hard_events", after->hard[s]);
                cJSON* bud = cJSON_AddArrayToObject(x, "budgets_per_arm"); for (int arm = 0; arm < 6; ++arm) { cJSON* b = cJSON_CreateObject(); add_budget(b, after->bud[s][arm]); cJSON_AddItemToArray(bud, b); } }
        }
    }
    {
        char* txt = cJSON_Print(root);
        FILE* f = fopen(P("report.json").c_str(), "wb");
        if (!f) { cJSON_free(txt); cJSON_Delete(root); err = "cannot write " + dir; return false; }
        fputs(txt, f); fclose(f); cJSON_free(txt); cJSON_Delete(root);
    }
    // CSV
    {
        FILE* f = fopen(P("events.csv").c_str(), "w");
        if (f) {
            fprintf(f, "lane_set,type,hard,arm,axis,t0,t1,t_peak,count,peak,blame_axis,blame_band,blame_share,maneuver,stream_gap_frames,stream_gap_t\n");
            auto row = [&](int s, const Event& e) { fprintf(f, "%d,%s,%d,%d,%s,%.4f,%.4f,%.4f,%d,%.4f,%s,%s,%.4f,%s,%d,%.4f\n", s, ev_name(e.type), ev_hard(e.type) ? 1 : 0, e.arm,
                e.axis >= 0 ? kAxisName[e.axis] : "", e.t0, e.t1, e.tp, e.count, e.peak, kAxisName[e.dof < 0 ? 0 : e.dof], band_name(e.band, rig, bb, sizeof(bb)), e.share, man_name(e.maneuver),
                e.stream_gap, e.gap_t); };
            for (const Event& e : a.cue_ev) row(-1, e);
            for (int s = 0; s < 2; ++s) for (const Event& e : a.ev[s]) row(s, e);
            fclose(f);
        }
        f = fopen(P("budgets.csv").c_str(), "w");
        if (f) {
            fprintf(f, "lane_set,arm,travel,window,speed,w20,acc,w100,drive_speed,drive_fe,delivered_speed,delivered_w20,delivered_w100,t_travel,t_speed,t_w20,t_acc,t_w100\n");
            for (int s = 0; s < 2; ++s) if ((a.lane_mask >> s) & 1) for (int arm = 0; arm < 6; ++arm) { const Budget& b = a.bud[s][arm];
                fprintf(f, "%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f\n", s, arm, b.travel, b.window, b.speed, b.w20, b.acc, b.w100,
                        b.drv_speed, b.drv_fe, b.d_speed, b.d_w20, b.d_w100, b.t_travel, b.t_speed, b.t_w20, b.t_acc, b.t_w100); }
            fclose(f);
        }
        f = fopen(P("blame.csv").c_str(), "w");
        if (f) {
            fprintf(f, "lane_set,axis,band_lo,band_mid,band_hi\n");
            for (int s = 0; s < 2; ++s) if ((a.lane_mask >> s) & 1) for (int i = 0; i < 6; ++i) fprintf(f, "%d,%s,%.5f,%.5f,%.5f\n", s, kAxisName[i], a.blame[s][i][0], a.blame[s][i][1], a.blame[s][i][2]);
            fclose(f);
        }
        f = fopen(P("maneuvers.csv").c_str(), "w");
        if (f) { fprintf(f, "t0,t1,maneuver\n"); for (const Segment& sg : a.segs) fprintf(f, "%.2f,%.2f,%s\n", sg.t0, sg.t1, man_name(sg.m)); fclose(f); }
    }
    // SVG
    for (int s = 0; s < 2; ++s) {
        if (!((a.lane_mask >> s) & 1)) continue;
        const std::string tag = "set" + std::to_string(s);
        svg_budget(P("budget_" + tag + ".svg"), "Budget use per arm (demand peak / limit) - " + r.lane[s].ls.name + " - " + r.lap_name + " [SIMULATION]", a, s, rig);
        svg_blame(P("blame_" + tag + ".svg"), "What causes the limit demand: axis x band - " + r.lane[s].ls.name + " [SIMULATION]", a, s, rig);
        svg_timeline(P("timeline_" + tag + ".svg"), "Events (colour = axis blamed) and maneuvers - " + r.lane[s].ls.name + " - " + r.lap_name + " [SIMULATION]", a, s, r.lap_s);
    }
    svg_spectra(P("spectra_cue.svg"), "Cue output spectrum per axis (% of axis scale) [SIMULATION]", a.spec_f, a.spec_cue, kAxisName, "PSD (%^2/Hz)", rig);
    {
        static const char* const arms[6] = {"arm 0", "arm 1", "arm 2", "arm 3", "arm 4", "arm 5"};
        svg_spectra(P("spectra_arm.svg"), "Arm angle spectrum (deg) [SIMULATION]", a.spec_fa, a.spec_arm, arms, "PSD (deg^2/Hz)", rig);
    }
    if (r.gov_on && a.gov.on)
        svg_governor(P("governor.svg"), "Pose governor: requested against governed pose, and the fractions - " + r.lap_name + " [SIMULATION]", r, a);
    if (sug && sug->valid && after && after->valid && ((after->lane_mask >> sug->lane_set) & 1))
        svg_compare(P("suggestion_compare.svg"), "Suggestion: " + r.lane[sug->lane_set].ls.name + " [SIMULATION]", a, *after, sug->lane_set, *sug);
    // Markdown summary
    {
        FILE* f = fopen(P("report.md").c_str(), "w");
        if (!f) { err = "cannot write report.md"; return false; }
        const time_t now = time(nullptr); char ts[64]; strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M", localtime(&now));
        fprintf(f, "# Tuning analysis: %s\n\nSIMULATION, written by the app (stewart-platform --tune-analyze) %s. Lap %s (%s, %.1f s%s). "
                   "Chain compiled from the firmware headers in app/src/r14fw (READ-FROM-CODE); the rig values and their tags are in report.json.\n\n",
                r.lap_name.c_str(), ts, r.lap_name.c_str(), r.lap_kind.c_str(), r.lap_s, r.lap_app_applied ? ", COM:RAW values: the run's own sign/gain" : "");
        fprintf(f, "**Settings: %s.**%s\n\n", rig.settings_src.c_str(),
                r.lap_shaped.empty() ? "" : (" Recorded with the link's shaping on (EV shape " + r.lap_shaped + "): replayed as recorded, the model's shaping not applied again.").c_str());
        if (a.stream_gaps)
            fprintf(f, "Stream: %u gaps in the frame index (%u frames skipped, %u repeated, %u stalls of 30 ms or more): the game / USB, not an axis. "
                       "Limit events on a gap are listed but not blamed on an axis. The stream-gap free budgets leave out %.0f %% of the evaluations "
                       "for speed, %.0f %% for w20, %.0f %% for accel and %.0f %% for w100.\n\n", a.stream_gaps, a.stream_frames_skipped, a.stream_dups, a.stream_stalls,
                    a.gap_ex_frac[0] * 100, a.gap_ex_frac[1] * 100, a.gap_ex_frac[2] * 100, a.gap_ex_frac[3] * 100);
        for (const std::string& n : rig.notes) fprintf(f, "- %s\n", n.c_str());
        fprintf(f, "\nGear %d (%.3f pulses/deg), travel limit %.3f deg = %d pulses, window %d, divergence ceiling %d, margin %.0f %%. Cue: preset %d, gain %.3f, lim %.0f %%, tilt %s. Pose: lp %.1f Hz, div %d. Shaping: %s.\n\n",
                rig.gear, r.ppd, rig.limit_deg, rig.limit_counts(), rig.win_counts(), rig.div_counts(), rig.margin * 100.0, rig.preset, rig.cue_gain, rig.lim_pct,
                rig.tilt_on ? "COM:TILT on" : "OFF (the preset's own tilt is active)", rig.pose_lp_hz, rig.pose_div, rig.shape.text().c_str());
        fprintf(f, "## Pose governor (build 34): %s\n\n", rig.gov_text().c_str());
        if (r.gov_on && a.gov.on) {
            fprintf(f, "Replayed at %.1f ms evaluations (divider %d: the board's measured period with the governor on), budget period %.1f ms, travel %d pulses.\n\n",
                    r.eval_dt * 1e3, r.eval_div, r.gov_dt_used * 1e3, int(r.gov_travel));
            fprintf(f, "| axis | delivered | given up mean | p99 | max | at |\n|---|---|---|---|---|---|\n");
            for (int i = 0; i < 6; ++i) {
                const GovAxis& A = a.gov.ax[i]; const char* u = i < 3 ? "mm" : "deg";
                fprintf(f, "| %s | %.1f %% | %.2f %s | %.2f %s | %.1f %s | %.2f s |\n", kAxisName[i], A.delivered * 100.0, A.mean, u, A.p99, u, A.max, u, A.t_max);
            }
            fprintf(f, "\n");
            for (const std::string& t : a.gov.lines) fprintf(f, "- %s\n", t.c_str());
            fprintf(f, "\nGraph: governor.svg\n\n");
        } else fprintf(f, "Off in this replay: the stage gives the IK its pose as build 33b does, and every arm is held back on its own by the lane rules.\n\n");
        for (int s = 0; s < 2; ++s) {
            const LaneRun& L = r.lane[s];
            fprintf(f, "## Lane set %d: %s (vmax %d, w20 %d, acc %d, w100 %d, css %d)\n\n", s, L.ls.name.c_str(), L.ls.vmax, L.ls.w20, L.ls.acc, L.ls.w100, L.ls.css);
            if (!L.ran) {
                if (L.refused.empty()) fprintf(f, "Off (the comparison set; 500k is the target).\n\n");
                else fprintf(f, "Not replayed: the board refuses this run line, %s.\n\n", L.refused.c_str());
                continue;
            }
            fprintf(f, "**%s.** Worst budget %.0f %% (aim at most %.0f %%: the margin covers model error), %d hard events, spread max %d of %d, divergence events %u.\n\n",
                    a.ok[s] ? "Inside every limit with the margin" : "Outside the limits", a.worst[s] * 100.0, (1.0 - rig.margin) * 100.0, a.hard[s], L.spread_max, L.div_judge, L.div_events);
            if (a.stream_gaps)
                fprintf(f, "With the stream gaps left out (what a setting can change): **%s**, worst %.0f %%; %d events sit on a gap (%d hard).\n\n",
                        a.ok_ex_gap[s] ? "inside" : "OUTSIDE", a.worst_ex_gap[s] * 100.0, a.events_on_gap[s], a.hard_on_gap[s]);
            bool judged = true; for (int arm = 0; arm < 6; ++arm) judged = judged && a.bud[s][arm].drv_speed_judged;
            fprintf(f, "| arm | travel | speed | w20 | accel | w100 | drive speed%s | drive FE |\n|---|---|---|---|---|---|---|---|\n", judged ? "" : " (not judged)");
            for (int arm = 0; arm < 6; ++arm) { const Budget& b = a.bud[s][arm];
                fprintf(f, "| %d | %.0f %% | %.0f %% | %.0f %% | %.0f %% | %s | %.0f %% | %.0f %% |\n", arm, b.travel * 100, b.speed * 100, b.w20 * 100, b.acc * 100,
                        L.ls.w100 ? fmt("%.0f %%", b.w100 * 100).c_str() : "off", b.drv_speed * 100, b.drv_fe * 100); }
            if (!judged)
                fprintf(f, "\nDrive speed is shown, not judged: the lane rate cap (vmax %d pps = %.0f rpm) is at or below Pn051 (%d rpm), so the delivered speed cannot pass Pn051; "
                           "it is the rate rule seen again (REVIEW R3). 500k means 500k.\n", L.ls.vmax, double(L.ls.vmax) * rig.motor_rpm_per_pps(), rig.pn051);
            fprintf(f, "\nEvents:");
            for (int t = 0; t < EV_COUNT; ++t) if (a.ev_count[s][t]) fprintf(f, " %s %u;", ev_name(t), a.ev_count[s][t]);
            fprintf(f, "\n\nBy axis:\n\n");
            for (const std::string& t : a.axis_lines[s]) fprintf(f, "- %s\n", t.c_str());
            fprintf(f, "\nWhere and why (hard events first, then the largest):\n\n");
            for (const std::string& t : a.lines[s]) fprintf(f, "- %s\n", t.c_str());
            fprintf(f, "\nGraphs: budget_set%d.svg, blame_set%d.svg, timeline_set%d.svg\n\n", s, s, s);
        }
        if (sug && sug->valid) {
            fprintf(f, "## Suggestion (lane set %d), %s\n\n%s\n\n", sug->lane_set, sug->scope.c_str(), sug->summary.c_str());
            for (const SuggestStep& x : sug->steps) fprintf(f, "1. %s\n", x.text.c_str());
            if (!sug->laps.empty()) {
                fprintf(f, "\n| lap | settings | stream gaps left out | counting gaps | hard | events on gaps |\n|---|---|---|---|---|---|\n");
                for (const SuggestLap& l : sug->laps)
                    fprintf(f, "| %s | %s | %s %.0f %% | %s %.0f %% | %d | %d |\n", l.name.c_str(), l.settings_src.c_str(), l.ok ? "inside" : "OUTSIDE", l.worst * 100,
                            l.ok_all ? "inside" : "OUTSIDE", l.worst_all * 100, l.hard, l.events_on_gap);
            }
            fprintf(f, "\n| axis | amplitude kept | lag | shape match |\n|---|---|---|---|\n");
            for (int i = 0; i < 6; ++i) fprintf(f, "| %s | %.0f %% | %.0f ms | %.0f %% |\n", kAxisName[i], sug->amp_kept[i] * 100, sug->lag_ms[i], sug->kept[i] * 100);
            fprintf(f, "\nAmplitude kept: rms of the shaped cue over the unshaped. Lag: the delay that best lines them up. Shape match: 1 - nrmse, where the lag counts as loss (REVIEW R4).");
            if (after && after->valid) {
                fprintf(f, "\n\nConfirming replay:");
                for (int s = 0; s < 2; ++s) if ((after->lane_mask >> s) & 1) fprintf(f, " set %d %s, worst %.0f %%, %d hard;", s, after->ok[s] ? "inside" : "OUTSIDE", after->worst[s] * 100, after->hard[s]);
            }
            fprintf(f, "\n\nGraph: suggestion_compare.svg\n");
        }
        fprintf(f, "\nSpectra: spectra_cue.svg, spectra_arm.svg. Numbers: report.json, events.csv, budgets.csv, blame.csv, maneuvers.csv.\n");
        fclose(f);
    }
    return true;
}

}  // namespace tune
