// Admin > Equipment (APP37, build 37): the rig's admin window for the equipment. Its first panel is Homing (a
// homing test with all six motors, first one at a time to calibrate each). The Hall sensor (NJK-5002D, NPN
// normally closed: no magnet = closed = bit 1, LED on; magnet = OPEN = bit 0, LED off). Default plan: home at the
// sensor, seek UP from the fallen position (offset 0, clock 0); home at 3 / 6 / 12 o'clock with an offset stays possible.
// Every seek is bounded by the motor's stored max steps (the worst-case fall from home down to the lowest
// mechanical position plus margin; Store max). A seek that fails never reverses: it stops in place and the board faults.
// "Seek down" (an arm left ABOVE home) is a separate button with its own confirmation; it is never chosen automatically.
//
// Per motor: the live Hall state (R14:STATUS, polled only while this window is open and the link is up), direction, speed,
// approach, travel with FAR, reps; Seek (measure: COM:SEEK mode 0, returns to the start); the result (edge in counts and
// degrees, spread); Home at sensor / Home at offset (3 or 6 o'clock); Use measured edge (offset = -edge); Store to ESP
// (COM:HOMECAL set, RAM); Reference from sensor (COM:SEEK mode 1: the axis re-zeroed at its home). For the board: Read back
// (COM:HOMECAL?), Save to NVS (COM:HOMECAL SAVE), Load from NVS; and a big STOP (COM:STOP at once, any state).
// Nothing runs on its own: every action is one explicit click, FAR and Reference from sensor ask for a confirmation, and
// every action goes through R14Link (r14.log: EV home ...). The control API has the same verbs (r14_seek, r14_home_ref, ...).
// APP37b (build 37b: after the sensor edge, a final calibration step that slowly ramps to the target location): per motor a "Fine-tune home" section, used after a measure or
// reference seek: the offset in counts (and deg) with -/+ 1, 10, 100 counts, clamped to +-5 deg; "Go to home (slow)" stores it
// (COM:HOMECAL n off dir 0) and runs Reference from sensor (the board finds the edge again, then ramps at the approach speed
// to edge + offset); "... from in the magnet" is the same with DOWN for an arm whose sensor reads OPEN; "Save as home" is
// COM:HOMECAL SAVE with its readback. Each is one click; the two moves ask for a confirmation.
// APP39 (build 39 homing=39: home all six at the same time): "Home all six" runs one
// COM:SEEK6 for the chosen motors at once (each motor's up direction and home offset are its stored HOMECAL; each needs its max
// steps). Mode: measure (back to the start) or reference from sensor (all re-zeroed at their home together). FAR (travel past the
// LIMIT) only with the confirmation. Live per-motor rows while it runs (stage, result, edge, home, count, hall). Any fault on any
// motor stops all at once (the board FAULTs, the reference dropped). The big STOP stays on the left.
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "app.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace {
struct Row {
    int dir = 1;
    bool dir_taken = false;        // the stored calibration's direction was taken as the default once
    float speed = 10.0f, approach = 1.0f, travel = 60.0f;
    bool beyond = false;           // FAR: the travel may go past the LIMIT (not named `far`: <windows.h> defines it empty)
    int reps = 3, timeout = 120;
    int home_kind = 0;             // 0 home at the sensor (offset 0, clock 0: the default plan), 1 home at an offset below the sensor edge
    float offset_deg = 90.0f;      // degrees below the sensor edge (in the "up" direction dir)
    int clock = 3;                 // 3, 6 or 12 o'clock (a label for the owner; the offset is what moves the arm)
    float max_deg = 90.0f;         // the seek bound to store (Store max), degrees from the start
    bool from_edge = false;        // the offset is exactly -edge of the newest good measure seek
    long long edge_used = 0;
    int32_t ft_off = 0;            // APP37b fine-tune offset (counts from the fine edge), clamped to +-5 deg
    bool ft_taken = false;         // the ESP's stored offset was taken as the start once
};
struct Eq {
    bool show = false;
    Row row[6];
    bool poll = true;
    double t_hall = 0;
    std::string msg;
    int ask = 0;                   // 1 confirm FAR seek, 2 confirm reference from sensor, 3 confirm seek down, 4/5 confirm fine-tune go to home (5: DOWN)
    int32_t ask_off = 0;           // the fine-tune offset of ask 4/5
    int ask_axis = -1;
    r14wire::SeekReq ask_req;
    // APP39: Home all six.
    int all_mask = 63, all_mode = 1, all_reps = 1, all_timeout = 300;
    float all_speed = 3.0f, all_approach = 0.5f, all_travel = 110.0f;
    bool all_far = false, all_down = false;
    bool all_below = false;        // APP42 (homing=42 only): "Arms are below home (I checked)": never saved, cleared after each request
    bool all_above = false;        // APP42b (drop=1 only): "Arms are above home (I checked)": never saved, cleared after each request
    bool ask_explicit = true;      // APP42b: the request carries the owner's own BELOW / ABOVE / DOWN (else rig_load decides)
    r14wire::Seek6Req ask6;
};
Eq& eq() { static Eq e; return e; }

const ImVec4 kRed(0.86f, 0.18f, 0.16f, 1), kGreen(0.25f, 0.75f, 0.35f, 1), kAmber(1.0f, 0.7f, 0.25f, 1), kGrey(0.6f, 0.6f, 0.6f, 1);

double now_s() { return R14Link::qpcSeconds(); }
r14wire::SeekReq row_req(int axis, const Row& r, int mode, bool down = false) {
    return r14wire::seek_req_deg(axis, r.dir, mode, r.speed, r.approach, r.travel, r.reps, r.timeout, r.beyond, down);
}
// The offset the row would store (counts at the board's gear): home at the sensor 0; at an offset: -edge (Use measured edge)
// or N degrees below the edge in the seek's "up" direction (home = edge + offset, so below "up" is -dir * N).
int32_t row_offset(const Row& r, int gear) {
    if (r.home_kind == 0) return 0;
    if (r.from_edge) return r14wire::offset_from_edge(r.edge_used);
    return int32_t(-r.dir * r14wire::deg_counts(r.offset_deg, gear ? gear : 2));
}
void act(bool ok, const std::string& what, const std::string& err) { eq().msg = ok ? what + ": requested" : what + ": " + err; }
}  // namespace

void EquipmentShow() { eq().show = true; }
// APP39 needs-home: the main R14 area's "Home all six": the Equipment window opens with its confirmation for the window's settings
// (FAR ticked when the travel is past the LIMIT: the confirmation says so).
void EquipmentAskHomeAll() {
    Eq& u = eq(); u.show = true;
    const R14LinkStatus st = g_app.r14.status();
    const double limit_deg = st.limit_md > 0 ? st.limit_md / 1000.0 : 60.0;
    if (u.all_travel > limit_deg + 1e-6) u.all_far = true;
    u.ask6 = r14wire::seek6_req_deg(u.all_mask, u.all_mode, u.all_speed, u.all_approach, u.all_travel, u.all_reps, u.all_timeout, u.all_far, u.all_down ? u.all_mask : 0);
    if (st.guard42 && u.all_below && !u.all_down) u.ask6.below_mask = u.all_mask;   // APP42: the owner's BELOW (homing=42 boards only)
    if (st.drop42 && u.all_above && !u.all_below) u.ask6.above_mask = u.all_mask;   // APP42b: the owner's ABOVE (drop=1 boards only)
    u.ask_explicit = !st.guard42 || u.all_below || u.all_above || u.all_down;
    u.ask = 6;
}
// APP42 (homing=42 boards): the start guard in words for the panels: the confirmation of the newest homing, the guard's refusal, the
// hints, the loaded-rig rule. Empty against builds 39-41.
std::string HomeGuardText(const R14LinkStatus& st) {
    if (!st.guard42) return "";
    std::string o = "Start guard (homing=" + st.homing_tag + "): confirmation " + st.below_source;
    char b[160];
    if (st.below_mask >= 0) { snprintf(b, sizeof(b), " (BELOW 0x%02x)", st.below_mask); o += b; }
    if (!st.below_note.empty()) o += "; " + st.below_note;
    snprintf(b, sizeof(b), "\nrig_load %s%s (torque-off cross-check %lld ms)%s", r14wire::rig_load_name(st.rig_load),
             st.rig_load == r14wire::RL_UNSET ? " (CHOOSE: unloaded / loaded; CLOSED starts are refused without BELOW / ABOVE)" : "", st.rig_dwell_ms,
             st.drop42 ? "" : "; board without drop=1: no ABOVE, no torque-drop homing");
    o += b;
    if (st.drop42 && (st.drop_ms || st.above_mask)) { snprintf(b, sizeof(b), "; sent ABOVE 0x%02x DROP %d ms", st.above_mask, st.drop_ms); o += b; }
    if (st.drop42 && (st.drop.ok || st.drop_end.ok)) {   // APP42b: the torque-drop homing
        snprintf(b, sizeof(b), "\ntorque-drop homing: %s (phases %s)%s%s", st.drop.ok ? st.drop.state.c_str() : "-", st.drop_phases.empty() ? "-" : st.drop_phases.c_str(),
                 st.drop_end.ok ? " end " : "", st.drop_end.ok ? (st.drop_end.result + (st.drop_end.reason.empty() ? "" : " " + st.drop_end.reason)).c_str() : "");
        o += b;
    }
    if (st.home_state.torque_known()) {
        snprintf(b, sizeof(b), "; torque %s, off %lld ms, last off span %lld ms", st.home_state.torque_off == 1 ? "OFF" : "on", st.home_state.off_ms, st.home_state.last_off_ms);
        o += b;
    }
    if (!st.plan_predicted.empty()) o += "\npredicted start plan " + st.plan_predicted + " (T today, D DOWN, M magnet down, B below confirmed, U hint below: up, A hint above: down)";
    else if (!st.plan_refusal.empty() && st.plan_refusal != "HINT_NOT_READ") o += "\npredicted: the board will refuse " + st.plan_refusal;
    if (!st.guard_reason.empty()) o += "\nREFUSED by the start guard: " + st.guard_reason + ": " + r14wire::guard_words(st.guard_reason) + " [" + st.guard_line + "]";
    if (st.guard.ok && st.guard.need[0] >= 0) {   // APP42b: the down travel each refused axis would need
        o += "\n  down travel needed:";
        for (int i = 0; i < 6; ++i) if ((st.guard.refused >> i) & 1) { snprintf(b, sizeof(b), " M%d %.1f deg", i, r14wire::counts_deg(st.guard.need[i], st.ppd_milli)); o += b; }
    }
    if (st.hint.ok) {
        o += "\nhints:";
        for (int i = 0; i < 6; ++i) {
            snprintf(b, sizeof(b), " M%d %s %.1f deg%s", i, r14home::hint_class_name(st.hint.cls[i]), r14wire::counts_deg(st.hint.e[i], st.ppd_milli), i < 5 ? "," : "");
            o += st.hint.cls[i] == r14home::H_NONE ? std::string(" M") + std::to_string(i) + " NONE" + (i < 5 ? "," : "") : std::string(b);
        }
        o += "  (from the sensor edge; store " + st.hint.store + ", last plan " + st.hint.plan + ")";
    }
    return o;
}
// The "Homing required" banner (both windows): the board's COM:HOME? (lost = what cleared it, homed per motor). Nothing when homed 0x3f.
bool HomingRequiredBanner(const R14LinkStatus& st) {
    if (!st.needs_home()) return false;
    const r14wire::HomeState& h = st.home_state;
    // APP39b: every line wraps and the box grows to fit (a narrow panel cut the fixed-height box); the six homed flags in a 3 x 2 grid.
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.45f, 0.08f, 0.06f, 1));
    ImGui::BeginChild("homing_required", ImVec2(0, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1, 0.85f, 0.3f, 1));
    ImGui::TextWrapped("HOMING REQUIRED: the board refuses every motion but homing until all six are homed (NEEDS_HOME).");
    ImGui::PopStyleColor();
    ImGui::TextWrapped("lost: %s   power events %lld   refused %lld", h.lost.c_str(), h.power_events, h.refused);
    if (ImGui::BeginTable("homed_flags", 3, ImGuiTableFlags_SizingStretchSame)) {
        for (int i = 0; i < 6; ++i) {
            ImGui::TableNextColumn();
            ImGui::TextColored((h.homed >> i) & 1 ? ImVec4(0.3f, 0.9f, 0.4f, 1) : ImVec4(1, 0.4f, 0.35f, 1), "M%d %s", i, (h.homed >> i) & 1 ? "homed" : "NOT homed");
        }
        ImGui::EndTable();
    }
    ImGui::EndChild();
    ImGui::PopStyleColor();
    return true;
}

void DrawEquipmentWindow() {
    Eq& u = eq();
    if (!u.show) return;
    ImGui::SetNextWindowSize(ImVec2(1180, 820), ImGuiCond_FirstUseEver);
    if (!ImGui::Begin("Equipment (admin)", &u.show)) { ImGui::End(); return; }
    R14Link& link = g_app.r14;
    const bool open = link.isOpen();
    const R14LinkStatus& st = R14StatusFrame();   // the frame's shared copy
    const int gear = r14wire::gear_of_ppd(st.ppd_milli);
    const double ppd = st.ppd_milli > 0 ? st.ppd_milli / 1000.0 : 0;
    const double limit_deg = st.limit_md > 0 ? st.limit_md / 1000.0 : 60.0;

    // The big STOP: always there while the link is open.
    {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.08f, 0.06f, 1));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.9f, 0.12f, 0.1f, 1));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(1.0f, 0.2f, 0.15f, 1));
        if (!open) ImGui::BeginDisabled();
        if (ImGui::Button("STOP\n(COM:STOP)", ImVec2(170, 64))) { std::string err; act(link.homeStop(err), "STOP (COM:STOP sent at once)", err); }
        if (!open) ImGui::EndDisabled();
        ImGui::PopStyleColor(3);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("COM:STOP now, from any state: the board stops at once.\nA seek in hand ends FAULT and the reference is dropped (re-reference before streaming).");
    }
    ImGui::SameLine();
    ImGui::BeginGroup();
    ImGui::Text("Homing (build 37: COM:SEEK / COM:HOMECAL). Sensor at 12 o'clock, above the travel; every action is one click.");
    if (!open) ImGui::TextColored(kAmber, "The R14 link is not open (r14_open: COM10, or capture:<file> for the simulated board).");
    else {
        ImGui::Text("link %s%s  port %s  board build %lld  gear %d (%.3f counts/deg)  travel LIMIT %.3f deg = %lld counts", st.state.c_str(),
                    st.simulated ? " (SIMULATED board)" : "", st.port.c_str(), st.board_build, st.gear, ppd, limit_deg, st.limit_counts);
        if (!st.home_caps) ImGui::TextColored(kAmber, "Homing needs a build 37 board that was the build expected at the open: every action is refused, nothing is sent.");
    }
    if (!st.home_op.empty()) {
        const ImVec4 c = st.home_op == "ok" ? kGreen : st.home_op == "busy" ? kAmber : kRed;
        ImGui::TextColored(c, "%s: %s", st.home_op_what.c_str(), st.home_op.c_str());
        ImGui::SameLine(); ImGui::TextWrapped("%s%s%s", st.home_op_msg.c_str(), st.home_step.empty() ? "" : "  [step ", st.home_step.empty() ? "" : (st.home_step + "]").c_str());
    }
    if (!u.msg.empty()) ImGui::TextDisabled("%s", u.msg.c_str());
    ImGui::EndGroup();
    HomingRequiredBanner(st);   // APP39 needs-home

    const bool caps = open && st.home_caps;
    const bool between = st.state == "READY" || st.state == "ENDED";
    const bool busy = st.home_op == "busy";
    const bool can = caps && between && !busy;

    // Hall: polled (R14:STATUS) only while this window is open and the link is up.
    if (caps && u.poll && now_s() - u.t_hall > 0.5 && (between || st.state == "HOMING" || st.state == "FAULT")) {
        std::string err; link.readHall(err); u.t_hall = now_s();
    }
    ImGui::Separator();
    ImGui::Checkbox("Poll the Hall sensors (R14:STATUS, 2 a second, while this window is open)", &u.poll);
    ImGui::SameLine();
    if (!caps) ImGui::BeginDisabled();
    if (ImGui::SmallButton("Read now")) { std::string err; act(link.readHall(err), "R14:STATUS", err); }
    if (!caps) ImGui::EndDisabled();
    if (st.hall.ok) {
        const double age = (now_s() - st.hall_qpc) * 1000.0;
        if (st.hall.field_good != 1) ImGui::TextColored(kRed, "FIELD OFF (field_good_local=0): the Hall sensors are not powered and read 0x00. Seeks are refused: Sensor power ON in the PCB Status panel first.");
        else ImGui::TextColored(kGreen, "field on: sensors powered");
        ImGui::SameLine(); ImGui::TextDisabled("hall_nc=0x%02x alarms=0x%02x (%.0f ms ago)", st.hall.hall_nc, st.hall.alarms, age);
    } else ImGui::TextDisabled("hall: not read yet");

    // The board's calibration (COM:HOMECAL?).
    ImGui::SeparatorText("Home calibration on the ESP (COM:HOMECAL)");
    if (st.homecal.ok)
        ImGui::Text("store %s, RAM %s the store, measured at gear %d, axes set 0x%02x", r14wire::stored_name(st.homecal.stored),
                    st.homecal.saved_equal == 1 ? "equals" : "DIFFERS FROM", st.homecal.gear, st.homecal.set);
    else ImGui::TextDisabled("not read yet: Read back");
    if (!can) ImGui::BeginDisabled();
    if (ImGui::Button("Read back (HOMECAL?)")) { std::string err; act(link.homecalRead(err), "COM:HOMECAL?", err); }
    ImGui::SameLine();
    if (ImGui::Button("Save to NVS (HOMECAL SAVE)")) { std::string err; act(link.homecalSave(err), "COM:HOMECAL SAVE", err); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Writes what the ESP holds in RAM to its flash (kept over a reboot). Disarmed only.");
    ImGui::SameLine();
    if (ImGui::Button("Load from NVS (HOMECAL LOAD)")) { std::string err; act(link.homecalLoad(err), "COM:HOMECAL LOAD", err); }
    if (!can) ImGui::EndDisabled();
    if (!st.homecal_answer.empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", st.homecal_answer.c_str()); }

    // A seek in hand.
    if (st.seek_active || (st.seek.ok && st.seek.running())) {
        ImGui::TextColored(kAmber, "Seeking motor %d: %s, pos %lld counts (%.3f deg), approach %d/%d, hall 0x%02x", st.seek.axis, st.seek.state.c_str(), st.seek.pos,
                           r14wire::counts_deg(st.seek.pos, st.ppd_milli), st.seek.n, st.seek.reps, st.seek.hall < 0 ? 0 : st.seek.hall);
    }

    // APP39: Home all six at the same time (COM:SEEK6, build 39 homing=39).
    ImGui::SeparatorText("Home all six at the same time (COM:SEEK6, build 39)");
    {
        const bool caps6 = open && st.home6_caps;
        if (open && !st.home6_caps) ImGui::TextColored(kAmber, "The board's COM:BUILD? says homing=%s (needs homing=39 or later): Home all six is refused, nothing is sent.", st.homing_tag.empty() ? "none" : st.homing_tag.c_str());
        ImGui::Text("Motors:"); ImGui::SameLine();
        for (int i = 0; i < 6; ++i) {
            bool b = (u.all_mask >> i) & 1; char lb[16]; snprintf(lb, sizeof(lb), "M%d##all", i);
            if (ImGui::Checkbox(lb, &b)) u.all_mask = b ? (u.all_mask | (1 << i)) : (u.all_mask & ~(1 << i));
            ImGui::SameLine();
        }
        ImGui::NewLine();
        ImGui::RadioButton("measure (back to the start)", &u.all_mode, 0); ImGui::SameLine();
        ImGui::RadioButton("reference from sensor (re-zeroed at home, all together)", &u.all_mode, 1);
        ImGui::SetNextItemWidth(110); ImGui::InputFloat("speed deg/s##all", &u.all_speed, 0.5f, 1.0f, "%.2f"); ImGui::SameLine();
        ImGui::SetNextItemWidth(110); ImGui::InputFloat("approach deg/s##all", &u.all_approach, 0.1f, 0.5f, "%.2f"); ImGui::SameLine();
        ImGui::SetNextItemWidth(110); ImGui::InputFloat("travel deg##all", &u.all_travel, 1.0f, 10.0f, "%.1f"); ImGui::SameLine();
        ImGui::SetNextItemWidth(90); ImGui::InputInt("reps##all", &u.all_reps); ImGui::SameLine();
        ImGui::SetNextItemWidth(90); ImGui::InputInt("timeout s##all", &u.all_timeout);
        u.all_reps = std::clamp(u.all_reps, 1, 5); u.all_timeout = std::clamp(u.all_timeout, 5, 900);
        const bool past = u.all_travel > limit_deg + 1e-6;
        ImGui::Checkbox("FAR (travel past the LIMIT; asks for a confirmation)##all", &u.all_far); ImGui::SameLine();
        ImGui::Checkbox("DOWN first (arms left above home)##all", &u.all_down);
        if (past && !u.all_far) ImGui::TextColored(kAmber, "travel %.1f deg is past the %.1f deg LIMIT: tick FAR (the board refuses FAR_REQUIRED otherwise)", u.all_travel, limit_deg);
        // What the ESP holds for the chosen motors (each needs HOMECAL set and max steps).
        int missing = 0;
        for (int i = 0; i < 6; ++i) if ((u.all_mask >> i) & 1) {
            if (!st.homecal.ok || !((st.homecal.set >> i) & 1) || !((st.homecal.max_set >> i) & 1)) missing |= 1 << i;
        }
        if (!st.homecal.ok) ImGui::TextColored(kAmber, "HOMECAL not read yet (Read back): each chosen motor needs its HOMECAL set and max steps.");
        else if (missing) ImGui::TextColored(kAmber, "motors 0x%02x lack HOMECAL set or max steps: Store to ESP / Store max first (the app refuses, nothing moves)", missing);
        r14wire::Seek6Req q6 = r14wire::seek6_req_deg(u.all_mask, u.all_mode, u.all_speed, u.all_approach, u.all_travel, u.all_reps, u.all_timeout, u.all_far, u.all_down ? u.all_mask : 0);
        if (st.guard42 && u.all_below && !u.all_down) q6.below_mask = u.all_mask;   // APP42: the owner's BELOW (homing=42 boards only)
        if (st.drop42 && u.all_above && !u.all_below) q6.above_mask = u.all_mask;    // APP42b: the owner's ABOVE (drop=1 boards only)
        const bool line_ok = u.all_mask && !r14wire::seek6_line(1, 1, q6).empty();
        const bool go = caps6 && between && !busy && line_ok && (!past || u.all_far);
        if (!go) ImGui::BeginDisabled();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.45f, 0.2f, 1));
        if (ImGui::Button("Home all six", ImVec2(200, 40))) { u.ask = 6; u.ask6 = q6; u.ask_explicit = !st.guard42 || u.all_below || u.all_above || u.all_down; }
        ImGui::PopStyleColor();
        if (!go) ImGui::EndDisabled();
        if (st.guard42) {   // APP42: the owner's "arms are below home" confirmation (homing=42 boards only; not saved, cleared after each request)
            ImGui::SameLine();
            if (u.all_down) ImGui::BeginDisabled();
            if (ImGui::Checkbox("Arms are below home (I checked)##all", &u.all_below) && u.all_below) u.all_above = false;
            if (u.all_down) ImGui::EndDisabled();
            if (st.drop42) {   // APP42b: ABOVE (exclusive with BELOW) and the rig-load setting (the one saved choice)
                ImGui::SameLine();
                if (ImGui::Checkbox("Arms are above home (I checked)##all", &u.all_above) && u.all_above) u.all_below = false;
                int rl = st.rig_load;
                ImGui::Text("Rig load:"); ImGui::SameLine();
                bool ch = ImGui::RadioButton("Unset##rl", &rl, r14wire::RL_UNSET); ImGui::SameLine();
                ch |= ImGui::RadioButton("Unloaded##rl", &rl, r14wire::RL_UNLOADED); ImGui::SameLine();
                ch |= ImGui::RadioButton("Loaded (arms fall when torque is off)##rl", &rl, r14wire::RL_LOADED);
                if (ch && rl != st.rig_load) { link.setRigLoad(rl, st.rig_dwell_ms); g_app.saveSettings(); }
            }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("BELOW: the board seeks up from a CLOSED sensor without a position hint.\nOnly when you have looked: an arm above home would run up to its max steps.");
        }
        if (!line_ok) { ImGui::SameLine(); ImGui::TextColored(kAmber, "outside the firmware's bounds (approach <= speed, 0.1..20 deg/s, travel 1..270)"); }
        { const std::string gt = HomeGuardText(st); if (!gt.empty()) ImGui::TextWrapped("%s", gt.c_str()); }   // APP42
        // Live per-motor rows (COM:SEEK6? at 5 Hz while it runs; SEEK6:END at the end).
        const r14wire::Seek6Status& k = st.seek6;
        const r14wire::Seek6End& e = st.seek6_end;
        if (k.ok) {
            if (st.no_lease)   // APP41: homing=41 keep_ms=0: the app sends no heartbeat at all
                ImGui::Text("board: seq %lld %s %s, mask 0x%02x mode %d done 0x%02x homed 0x%02x fault_axis %d (%s)   no heartbeat (homing=%s keep_ms=0)", k.seq, k.state.c_str(), k.result.c_str(),
                            k.mask, k.mode, k.done, k.homed, k.fault_axis, k.reason.c_str(), st.homing_tag.c_str());
            else
            ImGui::Text("board: seq %lld %s %s, mask 0x%02x mode %d done 0x%02x homed 0x%02x fault_axis %d (%s)   heartbeat gap max %.0f ms", k.seq, k.state.c_str(), k.result.c_str(),
                        k.mask, k.mode, k.done, k.homed, k.fault_axis, k.reason.c_str(), st.keep_gap_max_ms);
            if (ImGui::BeginTable("home6", 8, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
                const char* hd[] = {"motor", "stage", "result", "edge", "home", "count now", "hall", "end"};
                for (const char* h : hd) ImGui::TableSetupColumn(h);
                ImGui::TableHeadersRow();
                for (int i = 0; i < 6; ++i) {
                    const bool in = (k.mask >> i) & 1;
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn(); ImGui::Text("%d%s", i, in ? "" : " (not in)");
                    ImGui::TableNextColumn(); ImGui::Text("%s", k.st[i] >= 0 ? r14home::stage_name(k.st[i]) : "-");
                    ImGui::TableNextColumn();
                    const int rr = k.rs[i];
                    const ImVec4 c = rr == r14home::R_OK ? kGreen : rr == r14home::R_START_OPEN || rr == r14home::R_RUNNING ? kAmber : rr < 0 ? kGrey : kRed;
                    ImGui::TextColored(c, "%s", rr >= 0 ? r14home::result_name(rr) : "-");
                    ImGui::TableNextColumn(); ImGui::Text("%lld (%.3f deg)", k.edge[i], r14wire::counts_deg(k.edge[i], st.ppd_milli));
                    ImGui::TableNextColumn(); ImGui::Text("%lld", k.home[i]);
                    ImGui::TableNextColumn(); ImGui::Text("%lld (%.3f deg)", k.pos[i], r14wire::counts_deg(k.pos[i], st.ppd_milli));
                    ImGui::TableNextColumn();
                    if (k.hall >= 0) { if ((k.hall >> i) & 1) ImGui::TextColored(kGrey, "closed"); else ImGui::TextColored(kGreen, "OPEN"); } else ImGui::TextDisabled("?");
                    ImGui::TableNextColumn();
                    if (e.ok && e.seq == k.seq && ((e.mask >> i) & 1))
                        ImGui::Text("%s%s%s", e.rs[i] >= 0 ? r14home::result_name(e.rs[i]) : "-", (e.rebased >> i) & 1 ? " rebased" : "", (e.open >> i) & 1 ? " no motion" : "");
                    else ImGui::TextDisabled("-");
                }
                ImGui::EndTable();
            }
            if (e.ok && e.seq == k.seq)
                ImGui::TextColored(e.good() ? kGreen : kRed, "END %s: rebased 0x%02x open 0x%02x fault_axis %d %s%s", e.result.c_str(), e.rebased, e.open, e.fault_axis, e.reason.c_str(),
                                   e.good() ? "" : "  (every motor stopped at once: board FAULT, the reference dropped)");
        } else ImGui::TextDisabled("no COM:SEEK6? reply yet");
        if (!st.seek6_refused.empty()) ImGui::TextColored(kRed, "%s", st.seek6_refused.c_str());
    }

    ImGui::SeparatorText("Motors (one at a time: store max steps, seek up from the fallen position, choose home, store, save, reference from the sensor)");
    for (int i = 0; i < 6; ++i) {
        Row& r = u.row[i];
        ImGui::PushID(i);
        const bool cal_set = st.homecal.ok && ((st.homecal.set >> i) & 1);
        if (cal_set && !r.dir_taken) { r.dir = st.homecal.dir[i]; r.dir_taken = true; }
        // Line 1: the motor, its Hall state, its stored calibration.
        ImGui::Text("Motor %d", i);
        ImGui::SameLine(90);
        if (st.hall.ok && st.hall.field_good == 1) {
            if (st.hall.closed(i)) ImGui::TextColored(kGrey, "hall closed (no magnet)");
            else ImGui::TextColored(kGreen, "hall OPEN (magnet)");
        } else ImGui::TextDisabled("hall ?");
        ImGui::SameLine(380);
        if (cal_set) ImGui::Text("ESP: offset %ld counts (%.3f deg) dir %+d %s", (long)st.homecal.off[i], r14wire::counts_deg(st.homecal.off[i], st.ppd_milli), st.homecal.dir[i],
                                 st.homecal.clk[i] == 0 ? "home at the sensor" : st.homecal.clk[i] == 6 ? "home at 6 o'clock" : st.homecal.clk[i] == 3 ? "home at 3 o'clock" : "home at 12 o'clock");
        else ImGui::TextDisabled("ESP: no home calibration");
        const bool max_set = st.homecal.ok && ((st.homecal.max_set >> i) & 1);
        ImGui::SameLine();
        if (max_set) ImGui::Text("  max steps %ld counts (%.3f deg)", (long)st.homecal.max[i], r14wire::counts_deg(st.homecal.max[i], st.ppd_milli));
        else ImGui::TextColored(kAmber, "  max steps NOT SET (no seek)");
        // Line 2: the seek's settings.
        ImGui::Indent(20);
        ImGui::RadioButton("up +1", &r.dir, 1); ImGui::SameLine(); ImGui::RadioButton("-1", &r.dir, -1);
        ImGui::SameLine(); ImGui::SetNextItemWidth(80); ImGui::InputFloat("speed deg/s", &r.speed, 0, 0, "%.2f");
        ImGui::SameLine(); ImGui::SetNextItemWidth(80); ImGui::InputFloat("approach deg/s", &r.approach, 0, 0, "%.2f");
        ImGui::SameLine(); ImGui::SetNextItemWidth(80); ImGui::InputFloat("travel deg", &r.travel, 0, 0, "%.1f");
        ImGui::SameLine(); ImGui::Checkbox("FAR (beyond the 60 deg LIMIT)", &r.beyond);
        ImGui::SameLine(); ImGui::SetNextItemWidth(70); ImGui::InputInt("reps", &r.reps);
        ImGui::SameLine(); ImGui::SetNextItemWidth(70); ImGui::InputInt("timeout s", &r.timeout, 0);
        r.speed = std::min(20.0f, std::max(0.1f, r.speed)); r.approach = std::min(std::min(2.0f, r.speed), std::max(0.05f, r.approach));
        r.travel = std::min(270.0f, std::max(1.0f, r.travel)); r.reps = std::min(5, std::max(1, r.reps)); r.timeout = std::min(900, std::max(5, r.timeout));
        const bool past = r.travel > limit_deg + 1e-6;
        // Max steps: entered in degrees, stored in counts at the board's gear, an explicit click.
        ImGui::SetNextItemWidth(80); ImGui::InputFloat("max steps deg", &r.max_deg, 0, 0, "%.1f");
        r.max_deg = std::min(270.0f, std::max(0.0f, r.max_deg));
        const int32_t max_counts = gear ? int32_t(r14wire::deg_counts(r.max_deg, gear)) : 0;
        ImGui::SameLine(); ImGui::TextDisabled("= %ld counts", (long)max_counts);
        ImGui::SameLine();
        if (!can || !gear) ImGui::BeginDisabled();
        if (ImGui::Button("Store max")) { std::string err; act(link.homecalMax(i, max_counts, err), "COM:HOMECAL " + std::to_string(i) + " MAX " + std::to_string((long)max_counts), err); }
        if (!can || !gear) ImGui::EndDisabled();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("The worst-case fall from home (the sensor) down to the lowest mechanical position, plus margin.\n"
                                                      "Every seek of this motor stops and FAULTS there if no edge was found (0 clears). Save to NVS keeps it.");
        // Line 3: Seek and the result.
        const bool seek_ok = can && (!past || r.beyond) && max_set;
        if (!seek_ok) ImGui::BeginDisabled();
        if (ImGui::Button("Seek (measure)")) {
            const r14wire::SeekReq q = row_req(i, r, 0);
            if (r.beyond) { u.ask = 1; u.ask_axis = i; u.ask_req = q; }
            else { std::string err; act(link.seek(q, err), "seek motor " + std::to_string(i), err); }
        }
        if (!seek_ok) ImGui::EndDisabled();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("COM:REF (this motor alone), COM:ARM, COM:SEEK mode 0: finds the closed->open edge moving %s,\nreports it in counts from the start, returns to the start and disarms.", r.dir > 0 ? "up (+1)" : "-1");
        ImGui::SameLine();
        if (!seek_ok) ImGui::BeginDisabled();
        if (ImGui::Button("Seek down (arm above home)")) { u.ask = 3; u.ask_axis = i; u.ask_req = row_req(i, r, 0, true); }
        if (!seek_ok) ImGui::EndDisabled();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Only for an arm left ABOVE home (no weight on it): the first pass goes DOWN through the magnet,\nthen the normal upward passes. Never chosen automatically.");
        if (past && !r.beyond) { ImGui::SameLine(); ImGui::TextColored(kAmber, "travel past the %.0f deg LIMIT: tick FAR", limit_deg); }
        if (!max_set) { ImGui::SameLine(); ImGui::TextColored(kAmber, "store max steps first"); }
        const r14wire::SeekEnd& e = st.seek_end_axis[i];
        ImGui::SameLine();
        if (e.ok) {
            if (e.good()) ImGui::TextColored(kGreen, "edge %lld counts (%.3f deg), spread %lld counts (%.3f deg) over %zu%s", e.edge, r14wire::counts_deg(e.edge, st.ppd_milli),
                                             e.spread, r14wire::counts_deg(e.spread, st.ppd_milli), e.edges.size(), e.rebased == 1 ? ", REFERENCED from the sensor" : "");
            else if (e.faulted() || e.res == r14home::R_FAULT) ImGui::TextColored(kRed, "%s %s: stopped in place, board FAULT, reference dropped", e.result.c_str(), e.reason.c_str());
            else ImGui::TextColored(kAmber, "%s %s (no motion)", e.result.c_str(), e.reason.c_str());
        } else ImGui::TextDisabled("no seek yet");
        // Line 4: where home is, and the actions that use it.
        ImGui::RadioButton("Home at sensor (offset 0, the default plan)", &r.home_kind, 0); ImGui::SameLine();
        ImGui::RadioButton("Home at offset", &r.home_kind, 1);
        if (r.home_kind == 1) {
            ImGui::SameLine(); ImGui::SetNextItemWidth(80);
            if (ImGui::InputFloat("deg below the sensor edge", &r.offset_deg, 0, 0, "%.3f")) r.from_edge = false;
            ImGui::SameLine(); ImGui::RadioButton("3 o'clock", &r.clock, 3); ImGui::SameLine(); ImGui::RadioButton("6 o'clock", &r.clock, 6);
            ImGui::SameLine(); ImGui::RadioButton("12 o'clock", &r.clock, 12);
            ImGui::SameLine();
            if (!e.good() || e.rebased == 1) ImGui::BeginDisabled();
            if (ImGui::Button("Use measured edge")) { r.from_edge = true; r.edge_used = e.edge; r.offset_deg = float(std::fabs(r14wire::counts_deg(e.edge, st.ppd_milli))); }
            if (!e.good() || e.rebased == 1) ImGui::EndDisabled();
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("offset = -edge: the measure seek started at the hand-set home, so home is where it started.");
        }
        const int32_t off = row_offset(r, gear);
        const int clock = r.home_kind == 0 ? 0 : r.clock;
        ImGui::SameLine(); ImGui::TextDisabled("-> offset %ld counts (%.3f deg)%s", (long)off, r14wire::counts_deg(off, st.ppd_milli), r.from_edge && r.home_kind == 1 ? " = -edge" : "");
        if (!can || !gear) ImGui::BeginDisabled();
        if (ImGui::Button("Store to ESP")) { std::string err; act(link.homecalSet(i, off, r.dir, clock, err), "COM:HOMECAL " + std::to_string(i), err); }
        if (!can || !gear) ImGui::EndDisabled();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("COM:HOMECAL %d %ld %+d %d (RAM on the ESP; Save to NVS keeps it).", i, (long)off, r.dir, clock);
        ImGui::SameLine();
        const bool ref_ok = seek_ok && cal_set;
        if (!ref_ok) ImGui::BeginDisabled();
        if (ImGui::Button("Reference from sensor")) { u.ask = 2; u.ask_axis = i; u.ask_req = row_req(i, r, 1); }
        if (!ref_ok) ImGui::EndDisabled();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("COM:SEEK mode 1: the seek, then to edge + the stored offset, and the axis is re-zeroed there.");
        if (!cal_set) { ImGui::SameLine(); ImGui::TextDisabled("(store a calibration first)"); }
        ImGui::SameLine();
        if (!can || !cal_set) ImGui::BeginDisabled();
        if (ImGui::SmallButton("Clear on ESP")) { std::string err; act(link.homecalOff(i, err), "COM:HOMECAL " + std::to_string(i) + " OFF", err); }
        if (!can || !cal_set) ImGui::EndDisabled();
        // Line 5 (APP37b): Fine-tune home. Home = the fine edge + this offset; build 37b ramps the last move at the approach speed.
        {
            const int32_t ftmax = r14wire::finetune_max_counts(gear);
            if (cal_set && !r.ft_taken && ftmax) { r.ft_off = r14wire::finetune_clamp(st.homecal.off[i], gear); r.ft_taken = true; }
            if (ftmax) r.ft_off = r14wire::finetune_clamp(r.ft_off, gear);
            ImGui::TextUnformatted("Fine-tune home:"); ImGui::SameLine();
            ImGui::Text("offset %+ld counts (%+.4f deg)", (long)r.ft_off, r14wire::counts_deg(r.ft_off, st.ppd_milli));
            if (!gear) ImGui::BeginDisabled();
            static const int steps[3] = {1, 10, 100};
            for (int s = 2; s >= 0; --s) { ImGui::SameLine(); char b[16]; snprintf(b, sizeof(b), "-%d##m%d", steps[s], s); if (ImGui::SmallButton(b)) r.ft_off = r14wire::finetune_clamp((long long)r.ft_off - steps[s], gear); }
            for (int s = 0; s < 3; ++s) { ImGui::SameLine(); char b[16]; snprintf(b, sizeof(b), "+%d##p%d", steps[s], s); if (ImGui::SmallButton(b)) r.ft_off = r14wire::finetune_clamp((long long)r.ft_off + steps[s], gear); }
            ImGui::SameLine(); if (ImGui::SmallButton("0##ft0")) r.ft_off = 0;
            if (!gear) ImGui::EndDisabled();
            ImGui::SameLine(); ImGui::TextDisabled("(+-%ld counts = +-5 deg; counts as the board counts: with dir %+d, + is %s)", (long)ftmax, r.dir, r.dir > 0 ? "UP" : "DOWN");
            const bool hall_open = st.hall.ok && st.hall.field_good == 1 && !st.hall.closed(i);
            const bool go_ok = seek_ok && gear && r14wire::finetune_offset_ok(r.ft_off, gear);
            if (!go_ok || hall_open) ImGui::BeginDisabled();
            if (ImGui::Button("Go to home (slow)")) { u.ask = 4; u.ask_axis = i; u.ask_off = r.ft_off; u.ask_req = row_req(i, r, 1); }
            if (!go_ok || hall_open) ImGui::EndDisabled();
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("COM:HOMECAL %d %ld %+d 0 (RAM), then Reference from sensor: the seek finds the edge again (up),\n"
                                                          "then ramps at the approach speed (%.2f deg/s) to edge + %ld counts and re-zeroes the motor there.", i, (long)r.ft_off, r.dir, r.approach, (long)r.ft_off);
            ImGui::SameLine();
            if (!go_ok || !hall_open) ImGui::BeginDisabled();
            if (ImGui::Button("Go to home (slow) from in the magnet")) { u.ask = 5; u.ask_axis = i; u.ask_off = r.ft_off; u.ask_req = row_req(i, r, 1, true); }
            if (!go_ok || !hall_open) ImGui::EndDisabled();
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("The sensor reads OPEN (the arm is in the magnet, e.g. at a home just past the edge): an upward seek would be START_OPEN.\n"
                                                          "This is the same with DOWN: down out of the magnet, 3 deg more, then the upward passes and the slow ramp to home.");
            ImGui::SameLine();
            if (!can) ImGui::BeginDisabled();
            if (ImGui::Button("Save as home (HOMECAL SAVE)")) { std::string err; act(link.homecalSave(err), "COM:HOMECAL SAVE (fine-tuned home of motor " + std::to_string(i) + ")", err); }
            if (!can) ImGui::EndDisabled();
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("Writes the ESP's calibration to NVS, then reads it back: expect stored=ok saved_equal=1.");
            if (st.homecal.ok) {
                ImGui::SameLine();
                const bool good = st.homecal.stored == 1 && st.homecal.saved_equal == 1;
                ImGui::TextColored(good ? kGreen : kAmber, "ESP %s, saved_equal=%d%s", r14wire::stored_name(st.homecal.stored), st.homecal.saved_equal,
                                   cal_set && st.homecal.off[i] == r.ft_off ? "" : " (the offset here is not the ESP's yet)");
            }
            if (e.ok && e.rebased == 1)
                ImGui::TextColored(kGreen, "last reference: edge %lld counts, spread %lld, home %lld counts (edge %+lld), rebased=1: count 0 is here now", e.edge, e.spread, e.home, e.home - e.edge);
            else if (e.ok && e.res == r14home::R_OK) ImGui::TextDisabled("last seek: measure, edge %lld counts, spread %lld (rebased=0)", e.edge, e.spread);
        }
        ImGui::Unindent(20);
        ImGui::Separator();
        ImGui::PopID();
    }

    // Confirmations.
    if (u.ask == 1) { ImGui::OpenPopup("Confirm FAR seek"); u.ask = -1; }
    if (u.ask == 2) { ImGui::OpenPopup("Confirm reference from sensor"); u.ask = -2; }
    if (u.ask == 3) { ImGui::OpenPopup("Confirm seek down"); u.ask = -3; }
    if (u.ask == 4 || u.ask == 5) { ImGui::OpenPopup("Confirm fine-tune go to home"); u.ask = -u.ask; }
    if (u.ask == 6) { ImGui::OpenPopup("Confirm home all six"); u.ask = -6; }
    if (ImGui::BeginPopupModal("Confirm home all six", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        const r14wire::Seek6Req& q6 = u.ask6;
        ImGui::Text("Home motors 0x%02x AT THE SAME TIME: %s.", (int)q6.mask, q6.mode == 1 ? "reference from sensor (each re-zeroed at its home, all together)" : "measure (each back to its start)");
        ImGui::Text("Each moves in its stored up direction (HOMECAL) at %.2f deg/s, approaches at %.2f deg/s, at most %.1f deg and its max steps.", q6.speed / 1000.0,
                    q6.approach / 1000.0, q6.travel / 1000.0);
        if (q6.beyond) ImGui::TextColored(kAmber, "FAR: the travel may go past the %.0f deg LIMIT (the sensors sit above it).", limit_deg);
        if (q6.down_mask) ImGui::TextColored(kAmber, "DOWN first for motors 0x%02x (arms left above home).", (int)q6.down_mask);
        if (st.guard42) {   // APP42: the board's start guard decides each motor's start
            if (q6.below_mask) ImGui::TextColored(kAmber, "You confirm motors 0x%02x are BELOW home (BELOW): they seek up from a CLOSED sensor without a hint.", (int)q6.below_mask);
            ImGui::Text("homing=%s start guard: a motor in the magnet goes down through it by itself; a CLOSED motor needs a position hint or BELOW, else the board refuses (nothing moves).", st.homing_tag.c_str());
            if (q6.above_mask) ImGui::TextColored(kAmber, "You confirm motors 0x%02x are ABOVE home (ABOVE): they may be driven down past the 10 deg cap.", (int)q6.above_mask);
            if (!u.ask_explicit) ImGui::Text("rig_load %s decides this plain Home (loaded: the torque-drop homing unless the arms are plainly below).", r14wire::rig_load_name(st.rig_load));
            ImGui::Text("ANY fault on ANY motor stops all at once (FAULT, the reference dropped).");
        } else
        ImGui::Text("A motor whose sensor already reads OPEN does not move. ANY fault on ANY motor stops all at once (FAULT, the reference dropped).");
        ImGui::Text("STOP is on the left of the window.");
        if (ImGui::Button("Home all six now")) { std::string err; act(link.homeAll(q6, u.ask_explicit, err), "home all six (" + r14wire::seek6_req_text(q6) + ")", err); u.ask = 0; u.all_below = false; u.all_above = false; ImGui::CloseCurrentPopup(); }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) { u.ask = 0; ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopupModal("Confirm fine-tune go to home", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        const int i = u.ask_axis;
        ImGui::Text("Motor %d: store offset %+ld counts (%+.4f deg) from the fine edge (COM:HOMECAL %d %ld %+d 0), then Reference from sensor:", i, (long)u.ask_off,
                    r14wire::counts_deg(u.ask_off, st.ppd_milli), i, (long)u.ask_off, u.ask_req.dir);
        if (u.ask_req.down) ImGui::TextColored(kAmber, "DOWN first: down out of the magnet, 3 deg more, then the upward passes (the sensor reads OPEN now).");
        ImGui::Text("the edge is found again, then the motor ramps SLOWLY (%.2f deg/s) to edge + offset and is RE-ZEROED there.", u.ask_req.approach / 1000.0);
        ImGui::Text("Bounded by the stored max steps and the travel (%.1f deg). STOP is on the left of the window.", u.ask_req.travel / 1000.0);
        if (r14wire::req_far(u.ask_req)) ImGui::TextColored(kAmber, "FAR: the travel may go past the %.0f deg LIMIT.", limit_deg);
        if (ImGui::Button("Go to home (slow)")) { std::string err; act(link.homeFinetune(i, u.ask_off, u.ask_req, err), "fine-tune motor " + std::to_string(i) + " to edge " + std::to_string((long)u.ask_off), err); u.ask = 0; ImGui::CloseCurrentPopup(); }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) { u.ask = 0; ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopupModal("Confirm seek down", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("Motor %d: the arm is ABOVE home? The first pass goes DOWN until the sensor opens, on down through the magnet", u.ask_axis);
        ImGui::Text("until it closes below it, down 3 deg more, then the normal upward passes (the fine edge is taken moving up).");
        ImGui::Text("Bounded by the stored max steps and the travel (%.1f deg). Only for an arm with no weight on it.", u.ask_req.travel / 1000.0);
        if (r14wire::req_far(u.ask_req)) ImGui::TextColored(kAmber, "FAR: the travel may go past the %.0f deg LIMIT.", limit_deg);
        if (ImGui::Button("Seek down")) { std::string err; act(link.seek(u.ask_req, err), "seek down motor " + std::to_string(u.ask_axis), err); u.ask = 0; ImGui::CloseCurrentPopup(); }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) { u.ask = 0; ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopupModal("Confirm FAR seek", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("Motor %d: the seek may travel up to %.1f deg from where it stands,", u.ask_axis, u.ask_req.travel / 1000.0);
        ImGui::Text("past the %.0f deg game LIMIT (FAR), toward the sensor at 12 o'clock.", limit_deg);
        ImGui::Text("Clear the arm's path. STOP is on the left of the window.");
        if (ImGui::Button("Seek past the LIMIT")) { std::string err; act(link.seek(u.ask_req, err), "seek motor " + std::to_string(u.ask_axis) + " FAR", err); u.ask = 0; ImGui::CloseCurrentPopup(); }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) { u.ask = 0; ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
    if (ImGui::BeginPopupModal("Confirm reference from sensor", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        const int i = u.ask_axis;
        const bool cs = i >= 0 && i < 6 && st.homecal.ok && ((st.homecal.set >> i) & 1);
        ImGui::Text("Motor %d: seek the sensor, then move to edge + the stored offset (%ld counts, %.3f deg)", i, cs ? (long)st.homecal.off[i] : 0L,
                    cs ? r14wire::counts_deg(st.homecal.off[i], st.ppd_milli) : 0.0);
        ImGui::Text("and RE-ZERO the motor there: its count 0 becomes the home from the sensor.");
        if (r14wire::req_far(u.ask_req)) ImGui::TextColored(kAmber, "FAR: the travel may go past the %.0f deg LIMIT.", limit_deg);
        if (ImGui::Button("Reference from sensor")) { std::string err; act(link.seek(u.ask_req, err), "reference motor " + std::to_string(i) + " from the sensor", err); u.ask = 0; ImGui::CloseCurrentPopup(); }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) { u.ask = 0; ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
    if (u.ask < 0 && !ImGui::IsPopupOpen("Confirm FAR seek") && !ImGui::IsPopupOpen("Confirm reference from sensor") && !ImGui::IsPopupOpen("Confirm seek down") &&
        !ImGui::IsPopupOpen("Confirm fine-tune go to home") && !ImGui::IsPopupOpen("Confirm home all six")) u.ask = 0;
    ImGui::End();
}
