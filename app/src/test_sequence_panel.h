#pragma once
/*
 * Test Sequences operator panel (Dear ImGui): the "Commissioning" tab of a HIL entity
 * (a six-step wizard) and the dockable "Test Sequences" window (the same content
 * without the step framing). Both draw one shared session on one tseq::Driver.
 *
 *   panelFrame()            once per frame, before any drawing: polls the driver, runs
 *                           the step-by-step advance, Esc = hard stop while an operation
 *                           is active
 *   drawCommissioningTab()  inside the entity's Platform tab bar
 *   drawTestSequencesWindow()
 *
 * The panel never opens a port itself and never talks to an entity's HIL link: connect
 * goes through Driver::connect with the host's port_in_use check. It always sends one
 * step at a time (SequenceConfig::auto_advance false) and starts the next one itself,
 * only after a pass with pad residual 0 and firmware clamp / sat / lim 0.
 *
 * No app.h in here: what the panel needs from the app comes through PanelHost, which
 * ui_panels.cpp fills.
 */

#include <functional>
#include <string>
#include <vector>

#include "test_sequence_app.h"

namespace tseq {

class Driver;

// True once the panel is implemented.
bool panelAvailable();

constexpr int kWizardSteps = 6;
const char* wizardStepName(int step);   // 0..kWizardSteps-1, "?" otherwise

struct PanelHost {
    Driver*     driver = nullptr;       // the app's one link driver
    Machine     machine;                // geometry and 100 % ranges of the entity shown
    std::string entity_name;            // for the export and the header line
    int         entity_id = -1;
    bool        real_ports_allowed = true;   // false in documentation mode: only "sim" connects
    // True when an entity's HIL link holds this port (the driver must not open it).
    std::function<bool(const std::string& port)> port_in_use;
    // One line for the app log.
    std::function<void(const std::string& text)> log;
};

// What the operator has set. One shared copy for the tab and the window.
enum class PanelSource { LapLadder, LapSlices, HeaveRampUp, LargerFaster, CustomSine };
struct PanelSineRow { double amp_deg = 2.0, hz = 0.5, hold_s = 6.0; bool lead = true; };
struct PanelInputs {
    char   port[32] = "";
    bool   motor[6] = {true, false, false, false, false, false};
    bool   operator_present = false;    // "Operator at the machine": needed beyond motor 0
    PanelSource source = PanelSource::LapLadder;
    char   lap_path[512] = "";          // empty: the default lap
    bool   most_active = true;
    double start_s = 0.0;
    double duration_s = kLapMostActiveS;
    double limit_deg = kLapLimitDeg;    // lap slices
    char   ladder[96] = "2, 4, 6, 8";   // lap ladder limits, deg
    std::vector<bool> slice_on;         // lap slices: one flag per lapSliceStarts() entry
    std::vector<PanelSineRow> sine;     // custom table
    bool   ask_each = true;             // ask before each step
    double pause_s = 3.0;               // pause before the next step when not asking
    double dir_deg = 1.0;               // direction check move
    char   export_folder[512] = "testseq_runs";
};
PanelInputs& panelInputs();
int panelMask();                        // from PanelInputs::motor

struct PanelStatus {
    bool connected = false;
    bool precheck_running = false;
    bool have_plan = false, plan_ok = false, plan_current = false;   // current: matches the inputs
    int  plan_rows = 0;
    std::string plan_why;
    bool run_active = false;            // the panel is running or waiting inside a sequence
    bool waiting_confirm = false;       // "ask before each step": waiting for Next step
    bool end_after_step = false;
    int  cursor = 0;                    // row the next Start runs
    std::string note;                   // last outcome of the panel's run logic
    std::string refusal;                // last refused request
    std::string export_note;
};
PanelStatus panelStatus();

// The actions behind the buttons, for a headless test of the panel logic. NOT wired to
// the control server or to ui_set: presentation automation must never start motion.
//   connect_sim, connect, disconnect, preflight, precheck, start, next, repeat,
//   end_after, stop, recover, declare_home, export, clear_results,
//   dir_check:<motor>, dir_answer:<motor>:<rose|dropped|nomove>
bool panelAction(const PanelHost& host, const std::string& action, std::string* why = nullptr);

// Call once per frame inside an ImGui frame, whether or not the panel is visible.
void panelFrame(Driver* driver, const std::function<void(const std::string&)>& log = {});

// Content of the "Commissioning" tab. `step` is the wizard step (0..kWizardSteps-1),
// owned by the caller so ui_set can select it.
void drawCommissioningTab(const PanelHost& host, int& step);

// The dockable "Test Sequences" window. Draws nothing when *open is false.
void drawTestSequencesWindow(const PanelHost& host, bool* open);
bool& panelWindowOpen();                // View menu flag

}  // namespace tseq
