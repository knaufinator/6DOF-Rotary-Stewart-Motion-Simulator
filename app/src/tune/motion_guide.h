#pragma once
/*
 * The motion guide in the app: docs/motion-guide.md, embedded at build time (cmake/embed_text.cmake), so the
 * Help window and the wizard's info buttons show the same text as the repo's docs. Pure: no ImGui, no port.
 *
 * Sections are the markdown headings (#, ##, ###). An anchor line "<a id="name"></a>" just before a heading names that
 * section; the UI opens the guide at a named section (kGuideAnchors lists every name the UI uses; tune_unit checks each one
 * exists in the embedded text, so the guide and the app cannot drift apart silently).
 */
#include <string>
#include <vector>

namespace tune {

struct GuideSection {
    std::string anchor;     // "" when the heading has no anchor line
    std::string title;      // the heading text
    int level = 1;          // 1 #, 2 ##, 3 ###
    size_t begin = 0, end = 0;   // byte range of the section's body in motion_guide_text() (after the heading line)
};

const std::string& motion_guide_text();                  // the whole markdown
const std::vector<GuideSection>& motion_guide_sections();
int motion_guide_find(const std::string& anchor);         // index into motion_guide_sections(), -1 if absent

// Every anchor the app links to (Help menu, wizard pages, governor settings).
extern const char* const kGuideAnchors[];
extern const int kGuideAnchorCount;

}  // namespace tune
