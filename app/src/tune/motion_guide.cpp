// The motion guide in the app: the embedded docs/motion-guide.md and its sections. See motion_guide.h.
#include "motion_guide.h"
#include <cstring>

// Generated at build time from docs/motion-guide.md (cmake/embed_text.cmake): the bytes, then a 0.
extern const unsigned char kMotionGuideMd[];
extern const unsigned long kMotionGuideMdSize;

namespace tune {

const char* const kGuideAnchors[] = {
    "top", "chain", "cue", "washout", "tilt", "filters", "soft-limit", "pose-window", "ik", "lanes", "governor",
    "governor-settings", "divergence", "drive", "pn", "wizard", "wizard-rig", "wizard-governor", "wizard-laps",
    "wizard-analyze", "wizard-suggest", "wizard-send", "wizard-esp-cue", "what-you-see", "labels", "numbers",
};
const int kGuideAnchorCount = int(sizeof(kGuideAnchors) / sizeof(kGuideAnchors[0]));

const std::string& motion_guide_text() {
    static const std::string t(reinterpret_cast<const char*>(kMotionGuideMd), size_t(kMotionGuideMdSize));
    return t;
}

const std::vector<GuideSection>& motion_guide_sections() {
    static const std::vector<GuideSection> v = [] {
        std::vector<GuideSection> out;
        const std::string& t = motion_guide_text();
        std::string pending;
        bool fence = false;
        size_t i = 0;
        while (i < t.size()) {
            size_t e = t.find('\n', i); if (e == std::string::npos) e = t.size();
            std::string line = t.substr(i, e - i);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            if (line.compare(0, 3, "```") == 0) fence = !fence;
            if (!fence) {
                const size_t a = line.find("<a id=\"");
                if (a == 0) { const size_t q = line.find('"', 7); if (q != std::string::npos) pending = line.substr(7, q - 7); }
                else if (line.size() > 2 && line[0] == '#') {
                    int lv = 0; while (lv < int(line.size()) && line[size_t(lv)] == '#') ++lv;
                    if (lv <= 3 && size_t(lv) < line.size() && line[size_t(lv)] == ' ') {
                        if (!out.empty()) out.back().end = i;
                        GuideSection s; s.anchor = pending; s.title = line.substr(size_t(lv) + 1); s.level = lv; s.begin = e < t.size() ? e + 1 : e;
                        out.push_back(s); pending.clear();
                    }
                }
            }
            i = e + 1;
        }
        if (!out.empty()) out.back().end = t.size();
        return out;
    }();
    return v;
}

int motion_guide_find(const std::string& anchor) {
    const std::vector<GuideSection>& v = motion_guide_sections();
    for (size_t i = 0; i < v.size(); ++i) if (v[i].anchor == anchor) return int(i);
    return -1;
}

}  // namespace tune
