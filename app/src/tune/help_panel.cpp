// Help > Motion guide: the embedded docs/motion-guide.md (tune/motion_guide.h) in an ImGui window, and the small "?" buttons the
// tuning wizard puts next to each page and setting (what the dynamics do, tilt coordination, the governor and the
// wizard's settings, reachable from the app). A light markdown reader: headings, bullets, numbered lists, tables, code blocks,
// quotes; **bold** and `code` marks are dropped; a figure is named with its path (the SVG/PNG files are in docs/figs/).
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "motion_guide.h"
#include "imgui.h"
#include <algorithm>
#include <cctype>
#include <string>
#include <vector>

namespace {
struct HelpUi {
    bool show = false;
    int sel = 0;
    bool scroll_top = false;
    char filter[64] = "";
};
HelpUi& hui() { static HelpUi u; return u; }

std::string plain(const std::string& in) {
    std::string o; o.reserve(in.size());
    for (size_t i = 0; i < in.size(); ++i) {
        if (in[i] == '*' && i + 1 < in.size() && in[i + 1] == '*') { ++i; continue; }
        if (in[i] == '`') continue;
        o += in[i];
    }
    // [text](link) -> text (link)
    std::string r; size_t i = 0;
    while (i < o.size()) {
        const size_t a = o.find('[', i);
        if (a == std::string::npos) { r += o.substr(i); break; }
        const size_t b = o.find("](", a), c = b == std::string::npos ? b : o.find(')', b);
        if (b == std::string::npos || c == std::string::npos || (o.find('[', a + 1) != std::string::npos && o.find('[', a + 1) < b)) { r += o.substr(i, a - i + 1); i = a + 1; continue; }
        r += o.substr(i, a - i) + o.substr(a + 1, b - a - 1);
        const std::string link = o.substr(b + 2, c - b - 2);
        if (link.find("http") == 0 || link.find(".md") != std::string::npos) r += " (" + link + ")";
        i = c + 1;
    }
    return r;
}
std::vector<std::string> cells(const std::string& row) {
    std::vector<std::string> v; std::string cur; bool code = false;
    for (size_t i = 0; i < row.size(); ++i) {
        const char ch = row[i];
        if (ch == '`') code = !code;
        if (ch == '|' && !code) { v.push_back(cur); cur.clear(); continue; }
        cur += ch;
    }
    v.push_back(cur);
    if (!v.empty() && v.front().find_first_not_of(' ') == std::string::npos) v.erase(v.begin());
    if (!v.empty() && v.back().find_first_not_of(' ') == std::string::npos) v.pop_back();
    for (std::string& c : v) { const size_t a = c.find_first_not_of(' '), b = c.find_last_not_of(' '); c = a == std::string::npos ? "" : c.substr(a, b - a + 1); }
    return v;
}

void render_body(const std::string& body, int table_id) {
    std::vector<std::string> lines;
    { size_t i = 0; while (i <= body.size()) { size_t e = body.find('\n', i); if (e == std::string::npos) e = body.size(); std::string l = body.substr(i, e - i); if (!l.empty() && l.back() == '\r') l.pop_back(); lines.push_back(l); i = e + 1; } }
    bool fence = false;
    for (size_t k = 0; k < lines.size(); ++k) {
        const std::string& l = lines[k];
        if (l.compare(0, 3, "```") == 0) { fence = !fence; continue; }
        if (fence) { ImGui::TextUnformatted(l.c_str()); continue; }
        if (l.compare(0, 7, "<a id=\"") == 0 || l.compare(0, 4, "<!--") == 0) continue;
        if (l.empty()) { ImGui::Spacing(); continue; }
        if (l[0] == '|') {   // a table: this row and the rows after it
            std::vector<std::vector<std::string>> rows;
            size_t j = k;
            for (; j < lines.size() && !lines[j].empty() && lines[j][0] == '|'; ++j) {
                if (lines[j].find("---") != std::string::npos && lines[j].find_first_not_of("|-: ") == std::string::npos) continue;
                rows.push_back(cells(lines[j]));
            }
            k = j - 1;
            size_t nc = 0; for (auto& r : rows) nc = std::max(nc, r.size());
            if (nc == 0 || nc > 12) continue;
            ImGui::PushID(int(k) + table_id * 100000);
            if (ImGui::BeginTable("t", int(nc), ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
                for (size_t r = 0; r < rows.size(); ++r) {
                    ImGui::TableNextRow();
                    for (size_t c = 0; c < nc; ++c) {
                        ImGui::TableNextColumn();
                        const std::string t = c < rows[r].size() ? plain(rows[r][c]) : "";
                        if (r == 0) ImGui::TextColored(ImVec4(0.6f, 0.8f, 1, 1), "%s", t.c_str()); else ImGui::TextWrapped("%s", t.c_str());
                    }
                }
                ImGui::EndTable();
            }
            ImGui::PopID();
            continue;
        }
        if (l.compare(0, 4, "### ") == 0) { ImGui::Spacing(); ImGui::TextColored(ImVec4(0.95f, 0.8f, 0.4f, 1), "%s", plain(l.substr(4)).c_str()); continue; }
        if (l.compare(0, 2, "![") == 0) {
            const size_t b = l.find("]("), c = l.rfind(')');
            const std::string alt = b != std::string::npos ? l.substr(2, b - 2) : l;
            const std::string path = b != std::string::npos && c != std::string::npos ? l.substr(b + 2, c - b - 2) : "";
            ImGui::TextColored(ImVec4(0.5f, 0.9f, 0.6f, 1), "[figure] %s", alt.c_str());
            ImGui::SameLine(); ImGui::TextDisabled("(docs/%s in the repo)", path.c_str());
            continue;
        }
        if (l.compare(0, 2, "> ") == 0) { ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.75f, 0.75f, 0.75f, 1)); ImGui::TextWrapped("| %s", plain(l.substr(2)).c_str()); ImGui::PopStyleColor(); continue; }
        size_t ind = l.find_first_not_of(' ');
        if (ind != std::string::npos && l.compare(ind, 2, "- ") == 0) {
            ImGui::Indent(float(ind) * 6.0f + 4.0f); ImGui::Bullet(); ImGui::SameLine(); ImGui::TextWrapped("%s", plain(l.substr(ind + 2)).c_str()); ImGui::Unindent(float(ind) * 6.0f + 4.0f);
            continue;
        }
        if (ind != std::string::npos && ind < l.size() && isdigit((unsigned char)l[ind])) {
            const size_t dot = l.find(". ", ind);
            if (dot != std::string::npos && dot < ind + 4) { ImGui::Indent(float(ind) * 6.0f + 4.0f); ImGui::TextWrapped("%s", plain(l.substr(ind)).c_str()); ImGui::Unindent(float(ind) * 6.0f + 4.0f); continue; }
        }
        ImGui::TextWrapped("%s", plain(l).c_str());
    }
}
}  // namespace

void HelpShow(const char* anchor) {
    HelpUi& u = hui();
    u.show = true;
    const int i = anchor ? tune::motion_guide_find(anchor) : -1;
    if (i >= 0) { u.sel = i; u.scroll_top = true; }
}

// A small "?" next to a setting or page: hover for a one-line hint, click to open the guide at its section.
void HelpButton(const char* anchor, const char* hint) {
    // Several buttons may open the same section: the hint keeps their ImGui ids apart.
    ImGui::PushID(anchor); ImGui::PushID(hint ? hint : ""); ImGui::SameLine();
    if (ImGui::SmallButton("?")) HelpShow(anchor);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s\n(click: Help > Motion guide, section \"%s\")", hint ? hint : "", anchor);
    ImGui::PopID(); ImGui::PopID();
}

void DrawHelpWindow() {
    HelpUi& u = hui();
    if (!u.show) return;
    const std::vector<tune::GuideSection>& secs = tune::motion_guide_sections();
    ImGui::SetNextWindowSize(ImVec2(1100, 820), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Motion guide (Help)", &u.show)) {
        if (secs.empty()) { ImGui::TextUnformatted("The motion guide is not in this build (docs/motion-guide.md)."); ImGui::End(); return; }
        if (u.sel < 0 || u.sel >= int(secs.size())) u.sel = 0;
        ImGui::BeginChild("toc", ImVec2(300, 0), true);
        ImGui::SetNextItemWidth(-1); ImGui::InputTextWithHint("##f", "filter sections", u.filter, sizeof(u.filter));
        std::string f = u.filter; std::transform(f.begin(), f.end(), f.begin(), ::tolower);
        for (size_t i = 0; i < secs.size(); ++i) {
            if (secs[i].level > 2) continue;
            std::string low = secs[i].title; std::transform(low.begin(), low.end(), low.begin(), ::tolower);
            if (!f.empty() && low.find(f) == std::string::npos) continue;
            if (secs[i].level == 2) ImGui::Indent(10);
            if (ImGui::Selectable((secs[i].title + "##s" + std::to_string(i)).c_str(), u.sel == int(i))) { u.sel = int(i); u.scroll_top = true; }
            if (secs[i].level == 2) ImGui::Unindent(10);
        }
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::BeginChild("body", ImVec2(0, 0), true);
        if (u.scroll_top) { ImGui::SetScrollY(0); u.scroll_top = false; }
        const std::string& t = tune::motion_guide_text();
        // The section and everything under it (its ### parts, or for a # the ## below it), up to the next heading at its level.
        const int lv = secs[size_t(u.sel)].level;
        size_t j = size_t(u.sel);
        do {
            const tune::GuideSection& s = secs[j];
            if (s.level == 1) ImGui::SetWindowFontScale(1.35f); else if (s.level == 2) ImGui::SetWindowFontScale(1.18f);
            ImGui::TextColored(ImVec4(0.45f, 0.75f, 1, 1), "%s", plain(s.title).c_str());
            ImGui::SetWindowFontScale(1.0f);
            ImGui::Separator();
            render_body(t.substr(s.begin, s.end - s.begin), int(j));
            ++j;
        } while (j < secs.size() && secs[j].level > lv && (lv > 1 || secs[j].level > 2));
        ImGui::Spacing();
        if (u.sel > 0 && ImGui::Button("< previous")) { --u.sel; u.scroll_top = true; }
        if (u.sel + 1 < int(secs.size())) { ImGui::SameLine(); if (ImGui::Button("next >")) { u.sel = int(j < secs.size() ? j : secs.size() - 1); u.scroll_top = true; } }
        ImGui::EndChild();
    }
    ImGui::End();
}
