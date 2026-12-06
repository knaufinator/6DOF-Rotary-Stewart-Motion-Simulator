// Explicit, bounded commissioning about a manual reference: finite axis-0 counts and
// host-streamed targets for a referenced axis mask. Normal motion/homing remain locked.
// IK test mode: COM:POSE streams a platform pose through the input filter and the real IK;
// only the referenced axis mask is stepped, the other axes are computed and reported.
// A pose run engages and leaves by a ramp: it eases in at the start, eases home when the
// stream or the host is lost or on COM:PARK, and a stop with torque and power good keeps the
// counts and the reference (HELD) for COM:REARM.
// Rev 11: COM:RAW streams telemetry frames (percent, before motion cueing) through the cue
// engine of stewart-core (R14CueStage.h) in the poll task; each frame becomes one pose packet
// that takes exactly the path of a COM:POSE packet. The cue stage adds no path to the engine.
// Rev 11 build 3: the working maximum of the pose rate is a setting (COM:RATEMAX, R14RateLimit.h),
// COM:STATUS is one sample (state, reason, pos, target and pad of one instant, published as a
// whole), and the pad error of a run is peak-held (COM:PERR?).
// Rev 11 build 5: the two drive-facing stage-1 probes of the 500 kpps plan, both off until asked
// for. COM:WIDTH sets the STEP high time of the engine (2 us, or 1 us; RAM only). COM:BURST
// sends 500 kHz bursts on STEP0 from an RMT channel (R14Burst.h), counted by the pad counter
// and booked only when the count is exact; the way back is the engine's.
// Rev 11 build 13: pad counters on the STEP pins of axes 1-5 as well (COM:PADSEL: the chip has
// four counters, so axis 0 and one set of the others at a time). A counted axis is judged as
// axis 0 is and a mismatch stops the run the same way; the first one is latched as a record
// (COM:PADREC?) until the next reference. COM:PADS? reports all counted axes of one sample.
#include "R14Commission.h"
#include "R14CommissionModel.h"
#include "R14PoseStage.h"
#include "R14CueStage.h"
#include "R14CueAxes.h"
#include "R14CueLive.h"
#include "R14RateLimit.h"
#include "R14Probe.h"
#include "R14Burst.h"
#include "R14StreamEngine.h"
#include "R14Gear.h"
#include "R14Hardware.h"
#include "R14ProfileBoard.h"   // build 43: per-game cue profiles, the handshake and the per-frame tag
#include "R14CueBench.h"       // build 44: COM:CUEBENCH, COM:CPU (board: main/R14CueBench.cpp; the plant links stubs)
#include "R14FixTick.h"        // build 44: the fixed-tick cue (COM:CUEMODE TICK, COM:RAWT, COM:TICK?)
#include "R14AutoHome.h"       // build 46: auto-home as a board feature (COM:AUTOHOME), walk home on silence (COM:HOMEAFTER)
#include "R14EStopPause.h"     // build 47: the E-stop pauses a game run and the board ramps back in after the reset (COM:ESTOP)
#include "R14SimTools.h"       // build 49: SimTools mode (COM:MODE, COM:SIMTOOLS): SimTools drives the board with no PC app
#include "CobsTransport.h"
#include "debug_uart.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_cpu.h"           // build 44: the cue task's cycle counts
#include "esp_idf_version.h"
#include "soc/mcpwm_periph.h"
#include <atomic>
#include <cstring>
#include <cstdlib>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdarg>
#if __has_include("r14_git_commit.h")
#include "r14_git_commit.h"   // written by the build (main/r14_git_commit.cmake)
#endif
#ifndef R14_GIT_COMMIT
#define R14_GIT_COMMIT "unknown"
#endif

namespace {
using Model=r14::CommissionModel;
struct Request { int kind=0; uint32_t token=0,id=0; int count=0; uint32_t mask=1,interval=0; int32_t pose[6]={}; r14::PoseTune tune; int64_t rx=0;
    uint32_t n=0; r14::CueTune cue; int cue_what=0; int op=0; r14m0::Params sp; r14m0::LiveParams lp;
    bool internal=false;   // build 42b: queued by the torque-drop homing itself (taken while it runs; every other request is refused then)
    uint32_t tag=0;     // build 43: COM:RAW's game tag (0 = none given); COM:PROFILE's digest rides in interval, its game in n
    uint32_t iv_us=0;     // build 44: COM:RAWT's dt_us (the source's time since its previous sample); 0 for COM:RAW
    bool live_q=false;     // build 44b: queued by raw_fast (counted in tick_queued until the poll task takes it)
    r14::GovTune gt; int32_t gov_edge_md=0; };   // governor build: COM:GOV (kind 29 op 2)
std::atomic<const R14CommissionOps*> ops{nullptr};
// Burst booking. The engine has no call that sets a count, so the pulses of a counted burst
// (they left STEP0 from the burst source, not from the engine) are booked here: book0 is
// added to the engine's axis-0 count and target wherever this file reads them and taken off
// wherever it sets a target. ops is this wrapped table; raw_ops is the caller's. book0 is 0
// unless a burst run is in hand, and then the table is the caller's in effect. Written by the
// poll task only, with axis 0 at rest; zeroed with the engine's count (reference, end of a run).
const R14CommissionOps* raw_ops=nullptr;
R14CommissionOps booked_ops;
std::atomic<int32_t> book0{0};
// Build 28: the books of lanes 1-5 of a LIVE6 run, as book0 is of axis 0 (index 0 unused). Written
// by the poll task only; 0 unless a LIVE6 run is in hand or ended away from home.
std::atomic<int32_t> bookn[6];
int32_t book_of(int i){return i?bookn[i].load():book0.load();}
int32_t booked_position(int i){return raw_ops->position(i)+book_of(i);}
int32_t booked_target(int i){return raw_ops->target(i)+book_of(i);}
bool booked_set_axis0(int32_t v){return raw_ops->set_axis0(v-book0.load());}
bool booked_set_target(int i,int32_t v){return raw_ops->set_target(i,v-book_of(i));}
void booked_reset_axis0(){raw_ops->reset_axis0();book0.store(0);}
void booked_reset_axis(int i){raw_ops->reset_axis(i);if(!i)book0.store(0);else bookn[i].store(0);}
bool books_zero(){if(book0.load())return false;for(int i=1;i<6;++i)if(bookn[i].load())return false;return true;}
// ---- Build 47: the E-stop pause (R14EStopPause.h, R14CommissionModel.h stream_pause / pause_tick) ----
// es_set: the board settings (NVS es_mode / es_unc / es_npause). es_books: the accumulated bound since the last reference.
// pad_shift[a]: pulses the pads counted that the closed gate held back (the est of every cut since the counter was cleared);
// every pad reading of the model is taken less it, so the pads and the believed counts agree exactly. Zeroed wherever the
// counter is. es_sbase[a]: the booked count of axis a at the open of the engine session in hand (0 for the first session of
// a run, the counts held for a resumed one): the engine books from 0 at every open (under track_lock: the pose task
// subtracts it from the targets it gives the session). es_sim: COM:ESTOP SIM, a simulated E-stop input for the commission
// side (-1 off: the real GPIO21; RAM only, a test hook for the spare board; the engine's own rule and the hardware gate
// always read the real input, so a simulated release can never open a gate the real E-stop holds).
r14pause::Settings es_set;int es_stored=r14pause::ST_NONE;
r14pause::Books es_books;
int32_t pad_shift[6]={};
int32_t es_sbase[6]={};
std::atomic<int> es_sim{-1};
uint32_t es_frames=0,es_frames_run=0;       // game frames taken and ignored while paused: since boot, of the run in hand
r14pause::Cut es_last;bool es_last_pad=false;int32_t es_last_est[6]={},es_last_half[6]={};uint64_t es_last_us=0;
const char* es_last_end="NONE";              // how the last pause ended (RESUMED, REREF, END, FAULT:<reason>)
std::atomic<bool> es_pose_hold{false};       // the pose task starts the stage held (R14PoseStage.h hold_here) at its next reset
portMUX_TYPE es_lock=portMUX_INITIALIZER_UNLOCKED;   // es_sbase (poll task writes at an open, the pose task reads)
int32_t es_sb(int i){portENTER_CRITICAL(&es_lock);const int32_t v=es_sbase[i];portEXIT_CRITICAL(&es_lock);return v;}
r14pause::Release ah_rel;bool ah_es_retry=false;int ah_es_orig=0;   // build 47: an automatic homing the E-stop aborted
bool es_cal_pending=false;                   // build 47b: COM:ESTOP CAL asked: the next re-reference solves D
// Build 47c: the fast re-reference (R14FastRef.h). ef_set: NVS ef_way / ef_spd / ef_acc / ef_dn / ef_unc / ef_reps. fr_*: what the last
// fast re-reference found (per axis: the error the counts held, believed - true, against the bound and the margin), how long it took
// (from the gate armed to the re-zero) and the time from the release to the run resumed. es_prev_pass: the time of the previous poll
// pass (the bound of a press during the fast re-reference).
r14fast::Settings ef_set;int ef_stored=r14fast::ST_NONE;
int32_t fr_err[6]={},fr_acc[6]={},fr_margin[6]={},fr_spread[6]={};int32_t fr_ms=-1,fr_rel_ms=-1,es_rel_ms=-1;const char* fr_result="NONE";
uint64_t es_prev_pass=0;
// Build 47c: the approach speed of the seek that set the reference in force (COM:SEEK / COM:SEEK6 mode 1, the automatic homing, the
// build-47 re-reference): the fast re-reference takes its edge at that same speed, so its edge is the same edge (the Hall bits are
// polled: the edge a seek takes moves with its speed). 0: none since boot (the automatic-homing approach is used).
int32_t ref_approach_mdps=0;
std::atomic<bool> abort_requested{false}, ready{false};
// COM:PRB ENTER granted (phase OFF, engine stopped): the stage-1 probes may run and every
// other request is refused until COM:PRB EXIT. Off at boot; nothing else sets it.
std::atomic<bool> probe_hold{false};
QueueHandle_t requests=nullptr;
pcnt_unit_handle_t counter=nullptr;
Model model;
portMUX_TYPE permission_lock=portMUX_INITIALIZER_UNLOCKED;
std::atomic<int> phase{Model::OFF};
std::atomic<bool> referenced{false};
// Peak hold of the axis-0 pad error while a run tracks or parks, cleared when an arm is accepted
// (COM:ARM, COM:REARM). perr is the figure the model judges against kTrackPadTolerance (engine
// count outside the two bracketing pad reads); diff is pad - pos of the sample with the largest
// |pad - pos|. Each with the sample time of its first maximum; n counts the samples. Both
// samples of a poll tick are held: the one the model judges (tick start) and the one COM:STATUS
// reports (tick end). A sample whose pad counter could not be read is no figure: counted in bad.
struct PadPeak {
    int32_t perr=0,diff=0; int64_t perr_us=0,diff_us=0; uint32_t n=0,bad=0;
    void hold(int32_t error,int32_t pad_minus_pos,int64_t at) {
        if(!n || error>perr){perr=error;perr_us=at;}
        const int32_t a=pad_minus_pos<0?-pad_minus_pos:pad_minus_pos,b=diff<0?-diff:diff;
        if(!n || a>b){diff=pad_minus_pos;diff_us=at;}
        ++n;
    }
} pad_peak;
// What COM:STATUS reports of the poll task: one sample, written and read as a whole under
// status_lock. (Rev 11 build 2 kept these in separate atomics; a status read that met a publish
// took pos and target of one sample and pad, goal and span of the next.) The state and its
// flags are part of it: the atomics phase, referenced, away and exact stay for COM:AXES? only,
// so a status line never pairs a new state with the reason and counts of the tick before.
struct StatusPub {
    uint32_t token=0,arm_id=0; int32_t pos=0,target=0,pad=0,goal=0,span=0,perr=0; int mask=1;
    int phase=Model::OFF; bool ref=false,away=false,exact=false;
    const char* reason="BOOT_LOCKED"; int64_t us=0; PadPeak peak;
    // Burst diagnostic (COM:BURST?): the run in hand or the last one.
    struct Burst { int32_t n=0,last=0,dir=1,book=0; uint32_t reps=0,done=0,bad=0,sym=0,relead=0,hold=0; int stage=0; bool alt=false; } burst;
} status_pub;
portMUX_TYPE status_lock=portMUX_INITIALIZER_UNLOCKED;
// inputs() reads the engine count and the pad counter of axis 0 under sample_lock, so nothing
// of this core (task switch, interrupt) comes between the reads; sample_at is the time of it.
portMUX_TYPE sample_lock=portMUX_INITIALIZER_UNLOCKED;
int64_t sample_at=0;
// Build 13: pad counters of axes 1-5. The chip has four PCNT units and one counter per unit;
// unit 0 is axis 0's for good, so the other three are lent to one set of axes at a time
// (COM:PADSEL): set 1 = axes 1 2 3, set 2 = axes 4 5, set 0 = none (boot; then all of this is
// idle and the firmware behaves as build 12). A set changes only disarmed at rest with every
// count 0, and never under COM:PRB ENTER, whose probes need the same three units.
// Each is made as axis 0's: counts the rising STEP edge, signed by the DIR pad, limits +-30000
// (the reference bounds every count to +-kTrackWindow, so it never wraps), the output loop-back
// flag set and the STEP output put back on its generator. All of it belongs to the poll task.
struct PadSlot { int axis=0; pcnt_unit_handle_t unit=nullptr; pcnt_channel_handle_t channel=nullptr; } pad_slot[3];
int pad_set=0;
constexpr int kStepPad[6]={4,5,6,7,8,9},kDirPad[6]={10,11,12,13,14,17};
// Of the last inputs(): pin count and the booked count read between its two reads (axes 1-5),
// and the peak of the bracket error per axis while a run tracks or parks, with the sample time
// of its first maximum (as pad_peak.perr and perr_us; 0 while the peak is 0).
int32_t pad_pin[6]={},pad_pos[6]={},pads_peak[6]={};
int64_t pads_peak_us[6]={};
// What COM:PADS? reports: the counted axes of the sample COM:STATUS reports (index 0 is axis 0).
struct PadsPub { int set=0,axes=1; int32_t pos[6]={},pin[6]={},diff[6]={},perr[6]={},peak[6]={}; int64_t peak_us[6]={},us=0; } pads_pub;
// The first stop by a pad mismatch since the reference (COM:PADREC?), cleared by a reference
// only: the axis, its booked and pin count and the bracket error of the sample that was
// judged, the time of that sample, the state and the pose stage at it, and the late-tick
// figures of the step engine read right after the stop. axis -1: none.
struct PadRec {
    int axis=-1,phase=0,eng=0,set=0; int32_t pos=0,pin=0,diff=0,perr=0,g=0,b=0; int64_t us=0; uint32_t arm_id=0;
    const char* reason="NONE"; uint32_t late_max=0,late_min=0,skip_max=0,late_ticks=0,resync=0,band_skip=0,unsure=0,isr_max=0;
} pad_rec,pad_rec_pub;
// Working maximum of the pose rate. Owned by the poll task; rate_pub is its copy for the
// command task, under status_lock.
r14::RateLimit rate_limit,rate_pub;
// Streamed-target interpolator: esp_timer task, 2 kHz. Each accepted host target is
// approached linearly over its interval; one tick never adds more than kTrackTickMax.
struct Segment { bool on=false; uint8_t mask=0; int32_t start=0,goal=0,last=0; int64_t t0=0,dur=1; } seg;
portMUX_TYPE track_lock=portMUX_INITIALIZER_UNLOCKED;
esp_timer_handle_t track_timer=nullptr;
std::atomic<bool> track_failed{false};
constexpr uint64_t kTrackTickUs=500;
constexpr int32_t kTrackTickMax=int32_t(int64_t(Model::kTrackRateMax)*kTrackTickUs/1000000);
// IK test mode. The stage belongs to the timer task; everything shared is under track_lock.
r14::PoseStage stage;
r14::PoseInput pose_in;
r14::PoseTune tune,pose_tune;
bool pose_on=false,pose_reset=false;
// Build 25: the pose stage feeds the LIVE run of motor 0 (COM:STREAM LIVE src 1) in place of
// engine 0: its axis-0 count goes to the mailbox of the stream (r14_stream_m0_live_put).
bool pose_live=false;
// Build 28: the LIVE run in hand drives more than axis 0: the pose stage's six counts of one
// evaluation go to the stream as one set (r14_stream_live6_put). Under track_lock, with pose_live.
bool pose_live6=false;
// Build 34b: the LIVE run's acc (LiveParams::acc) for the governor's accel budget, set with pose_live; 0: no LIVE run.
int32_t pose_live_acc=0;
// In a LIVE run the stream engine's service runs in the esp_timer task every 250 us (runner_tick), the
// task that also runs track_tick. The pose stage's filters and IK must not run there: on the spare the
// esp_timer task then held core 0 for 336 ms after the open (no reply, no poll pass; HOST_SILENT). In a
// LIVE run track_tick only wakes this task, on core 1 below the renderer, which runs pose_tick.
TaskHandle_t pose_task_h=nullptr;
std::atomic<bool> pose_live_a{false};
uint8_t pose_mask=0;
struct PosePub {
    float u[6]={}; int32_t want[6]={},last[6]={}; int limited=0; uint32_t clamped=0,saturated=0,evals=0; int32_t ik_us=0,ik_max=0;
    int64_t ik_sum=0;   // build 28: the evaluations' wall time summed, us (preemption included), for the CPU figures
    // Engagement: gain and held-count weight in thousandths, state, at rest on the reference.
    int32_t g=0,b=0; int eng=0; bool parked=false; uint32_t gaps=0,jumps=0,rejoins=0;
    // Build 46: the silence phase (R14PoseStage.h Silence) and its counters; home_after_ms in force for this run.
    uint8_t sil=0; uint32_t walks=0,walks_home=0,back_walk=0,back_home=0; int32_t home_after=0;
} pose_pub;
// Build 46: since boot, every run (pose_pub restarts with each run): walks started / reached home, the last phase change.
std::atomic<uint32_t> sil_walks_total{0};
// home_after_a: the silence walk time of the pose stage (R14PoseStage.h home_after_ms), NVS home_aft, default 3000 ms, 0 = never.
std::atomic<int32_t> home_after_a{r14::PoseStage::kHomeAfterDefaultMs};
// Build 49: while the SimTools runner owns the run in hand, its walk home on silence is SimTools mode's own (st_walk_ms, default 0 =
// hold forever: SimTools homes the rig itself); -1 = not SimTools' run (native: home_after_a as build 48).
std::atomic<int32_t> st_run_home_after{-1};
// Counts of the six axes when a stage starts (under track_lock), and the pose sequence number.
int32_t pose_base[6]={};
uint32_t pose_seq=0;
// Cue stage (rev 11). cue and stream belong to the poll task; cue_tune, cue_set and cue_pub
// are shared with the command task under track_lock; cue_dry belongs to the command task.
// stream: what the present arm streams, fixed by its first accepted frame (0 none, 8 COM:POSE,
// 11 COM:RAW).
r14::CueStage cue,cue_dry;
r14::CueTune cue_tune,cue_dry_tune;
bool cue_set=false,cue_dry_on=false;
// Build 35, COM:CUEAX: what the settings store held at boot or after the last COM:CUEAX SAVE
// (r14::cueax::NONE / OK / BAD) and those values; the poll task writes them, under track_lock.
int cueax_stored=r14::cueax::NONE;
r14::CueAxes cueax_saved;
// Build 36, COM:CUEENV (R14CueLive.h): the envelope of live changes in force (RAM, loaded at boot), what the
// store held at boot or after the last COM:CUEENV SAVE, and those values. The poll task writes them (request
// kind 12, cue_what 6 / 7, between runs); the console reads them; under track_lock.
r14::cuelive::Env cue_env,cueenv_saved;
int cueenv_stored=r14::cueax::NONE;
int stream=0;
// clip: the times a cued run was ended by the firmware because the pose stage clamped an arm at
// the window or the IK met a servo limit (it eases home as on COM:PARK).
struct CuePub { bool run=false; uint32_t n=0,frames=0,primes=0,skips=0,soft=0,bound=0,bad=0,dups=0,held=0,clip=0; float peak[6]={}; int32_t cue_us=0; int64_t cue_sum=0; uint32_t cue_n=0;
    // Build 36: the live values of the cue stage (COM:CUELIVE): set at all, now (arm values when not), still gliding,
    // the console's slot taken last (seq) and at which frame index (n).
    bool live_on=false,live_slew=false; r14::CueLiveValues live_now; uint32_t live_applied=0,live_at_n=0; } cue_pub;
// Stop bookkeeping, owned by the poll task: the counts latched at the last stop, how far each
// may be off, and the positions at the last two ticks that still had pulse permission.
int32_t now_pos[6]={},now_tgt[6]={},stop_pos[6]={},unc[6]={},snap[2][6]={};
int snaps=0;
// The engine's count of booked steps at the same instants: it grows in both directions, so a
// move out and back since the snapshot is seen. doubt is what the last engine-first stop would
// have added as a hard one; it is added after all if an input is bad within doubt_ticks ticks.
uint32_t now_trv[6]={},trv_snap[2][6]={};
int32_t doubt[6]={};
int doubt_ticks=0;
std::atomic<int32_t> pub_pos[6],pub_tgt[6],pub_stop[6],pub_unc[6];
// Build 37: homing (R14Homing.h). home_cal is the calibration in RAM (the poll task's), home_nvs what
// the store held at boot or after the last SAVE / LOAD, home_stored its state (r14home::Stored).
// homed: the axes whose reference this session came from a sensor-reference seek (cleared with the
// reference). The seek line (COM:SEEK?) and the calibration line (COM:HOMECAL?) are published
// under status_lock, only once a seek ran or the calibration changed (the build 36 publish is unchanged).
r14home::Cal home_cal,home_nvs;
int home_stored=r14home::NONE;
uint8_t homed=0;
struct SeekPub {
    uint32_t seq=0; int stage=0,result=0,axis=-1,dir=1,mode=0,reps=0,n=0; bool beyond=false,down=false;
    int32_t coarse=0,edge=0,spread=0,home=0,pos=0,target=0,peak=0,travel=0,max_steps=0,bound=0,speed=0,approach=0;
    int32_t edges[r14home::kRepsMax]={}; const char* reason="NONE";
} seek_pub;
struct CalPub { r14home::Cal cal,nvs; int stored=r14home::NONE; } cal_pub;
bool cal_dirty=true;
uint32_t seek_end_said=0;
// Build 39: the six-axis seek in hand or the last one (COM:SEEK6?), published as seek_pub is: only while
// it runs and once at its end, so a game run without homing publishes what build 37 does.
struct Seek6Pub {
    uint32_t seq=0; int state=0,result=0,mode=0,reps=0,fault_axis=-1; uint8_t mask=0,down=0,done=0; bool beyond=false;
    int32_t speed=0,approach=0; int st[6]={},res[6]={},n[6]={};
    int32_t bound[6]={},edge[6]={},spread[6]={},home[6]={},pos[6]={},peak[6]={}; const char* reason="NONE";
} seek6_pub;
uint32_t seek6_end_said=0;
// Build 39 (owner 2026-11-29 16:55): homing is required after a power-off of the drives and at boot. homed
// is 0 at boot (NEEDS_HOME). It is cleared, every bit, with the reference (every fault, a power, alarm, IO
// or torque loss at rest) and on any power event seen while the PCB stays on (field / power not good, any
// drive alarm: all six alarms = the drives' supply off), whether referenced or not. A sensor-reference
// seek (COM:SEEK or COM:SEEK6 mode 1) sets the bits of the axes it re-zeroed. Motion other than homing
// (COM:MOVE, TRACK, POSE, RAW at the start of an arm, REARM, BURST, STREAM, STREAM LIVE / LIVE6 on the motors)
// is refused with HOME:REFUSED reason=NEEDS_HOME unless all six are homed. r14_home_gate is the host
// tests' switch (the plant sets it off for the scenarios of builds before 39); nothing on the board or the
// console changes it.
std::atomic<bool> r14_home_gate{true};
std::atomic<const char*> home_lost{"BOOT"};
std::atomic<uint32_t> home_events{0},home_refusals{0};
bool power_bad=false;
void home_clear(const char* why){if(homed){homed=0;home_lost.store(why);}}
bool home_gated(const Request& r) {
    if(!r14_home_gate.load() || (homed&0x3f)==0x3f)return false;
    switch(r.kind) {
    case 4: case 10: case 18: case 20: case 23: return true;
    case 5: case 8: case 11: return model.phase==Model::ARMED;   // the first of a run only
    default: return false;
    }
}
std::atomic<uint8_t> hall_pub{0},homed_pub{0};
// Build 42 (owner 2026-12-01): the position hint of every axis (R14Homing.h HintKeeper), owned by the poll task.
// hint_before: the hints when the seek in hand started; hint_homed0: the axes homed then (their hint follows the
// count all along); hint_seek: a seek runs whose end is still to be taken into the hints. last_plan: the row of
// the decision table each axis took at the last seek start ('-' none); last_refusal / last_refused: the last start
// refused by the guard. Published as HintPub under status_lock for COM:HINT?.
r14home::HintKeeper hints;
r14home::Hint hint_before[6];
uint8_t hint_homed0=0;
bool hint_seek=false,hint_six=false;
// Build 42 (owner idea 2026-12-01, the app's loaded-rig rule): torque enable off continuously since torque_off_since
// (boot counts as off), and the length of the last off span that ended at a torque-on. COM:HINT? / COM:HOME? report them.
bool torque_off=true,torque_ever_on=false;
uint64_t torque_off_since=0,torque_last_off_us=0;
char last_plan[6]={'-','-','-','-','-','-'};
const char* last_refusal="NONE";
uint8_t last_refused=0;
struct HintPub {
    r14home::Hint ram[6],nvs[6]; bool moving=false; int stored=r14home::NONE; uint32_t writes=0,fails=0,saves=0,marks=0;
    int32_t off[6]={}; int32_t gear=0; char plan[6]={'-','-','-','-','-','-'}; const char* refusal="NONE"; uint8_t refused=0;
    bool torque_off=true,torque_ever_on=false; uint64_t torque_off_us=0,torque_last_off_us=0;
} hint_pub;
std::atomic<bool> away{false},exact{false};
// Capture of the lowest driven axis at the stage rate, for the host's timing analysis.
// Build 31: want, last and pos are int32 (int16 wrapped at 32767 pulses: 23.6 degrees at gear 1, 47.2 at
// gear 2). COM:CAP? sends them as 8 hex digits each (w=32 in the reply). 2048 x 20 bytes = 40 kB, lent
// as before to the stream transport (more of its blocks stand on it, fewer on the heap).
struct CapSample { int32_t raw; int32_t want,last,pos; uint16_t us; };
constexpr int kCapN=2048;
CapSample cap[kCapN];
std::atomic<int> cap_count{0};
std::atomic<bool> cap_on{false};
std::atomic<int> cap_decim{1},cap_axis{2};
std::atomic<int64_t> cap_t0{0};

// ---- Build 21: the stream engine on motor 0 alone (COM:STREAM; R14StreamEngine.h) ----
// While that engine has STEP0 and DIR0, engine 0 stands stopped with its own count of axis 0
// where it was, and the pulses the stream has linked are booked in book0 (as a counted
// burst is): the booked position is one and the same for both engines and for the reference.
// kM0Window: the soft limit of engine 0 on axis 0 for the way home from wherever a stream
// was ended (its own count goes to -book0); the model bounds the stream itself (limit, never
// above r14m0::kLimitCeiling). It is set back when the run is over (phase OFF or FAULT).
constexpr int32_t kM0Window=41000;   // build 29 (as build 27): the ceiling, 59.04 degrees; every driven lane of a LIVE6 run
static_assert(kM0Window>=r14m0::kLimitCeiling,"engine 0 must reach home from every allowed stream position");
// Build 30: applied as r14gear::scaled(kM0Window), the same 59.04 degrees at the gear in force (gear 1: 82000).
static_assert(r14gear::at(kM0Window,1)>=r14gear::at(r14m0::kLimitCeiling,1),"and at gear 1");
// Build 31: applied as r14limit::now_counts(), the arm travel limit (COM:LIMIT, default 60 degrees) at the
// gear in force: the same number as the stream ceiling, so engine 0 reaches home from every allowed
// position (41000 at gear 2 / 59.04 degrees as build 29; 41666 / 83333 at 60 degrees, gear 2 / 1).
inline int32_t m0_window_now(){return r14limit::now_counts();}
static_assert(r14limit::kStaticMax>=r14limit::counts(r14limit::kMaxMilli,1),"the window at every setting");
// Build 31: 0 when this image has no WiFi and no Ethernet (R14_NET_OFF, owner msg 89), COM:BUILD? net=.
#if defined(R14_NET_OFF)
constexpr int kR14NetOn=0;
#else
constexpr int kR14NetOn=1;
#endif
// Build 31opt (owner msg 96): the optimisation-pass test image (R14_TEST_OPT: BLE off, 240 MHz pinned, flash DIO)
// adds " opt=1 ble=0" at the end of the COM:BUILD? line; every other image prints the build 31 line unchanged.
#if defined(R14_TEST_OPT)
constexpr const char* kR14OptTag=" opt=1 ble=0";
#else
constexpr const char* kR14OptTag="";
#endif
// Build 31: the store key of the arm travel limit (milli-degrees) and whether the boot value came from it.
constexpr const char* kLimitKey="arm_lim_md";
// Build 31css: the coherent speed scale of a six-axis LIVE run (r14m0::LiveParams::css, COM:LIVE6CFG css
// 0|1). RAM only: every boot starts at r14m0::kCssDefault. Read at the open of a run of all six (axes 63).
std::atomic<int> live6_css{r14m0::kCssDefault};
void live6cfg_reply() {
    serial_printf("LIVE6CFG:css=%d default=%d open=%d\r\n",live6_css.load(),int(r14m0::kCssDefault),r14_stream_m0_state()!=0?1:0);
}
// Build 33 (owner msg 107): the ceilings of a LIVE run's w20 / acc / w100 (r14m0::LiveCaps, COM:LIVECFG).
// RAM only: every boot starts at build 32's bounds. Read by the console check of COM:STREAM LIVE and again
// when the open is taken (the commissioning task); written there too, only with no stream open.
// The slot is r14m0::live_cap_slots(): the model's and the engine's own bound checks read it too.
using r14m0::live_caps_now;
void livecfg_reply() {
    const r14m0::LiveCaps c=live_caps_now(),d;
    serial_printf("LIVECFG:w20=%ld acc=%ld w100=%ld default=%ld,%ld,%ld hard=%ld,%ld,%ld is_default=%d open=%d\r\n",
        (long)c.w20,(long)c.acc,(long)c.w100,(long)d.w20,(long)d.acc,(long)d.w100,
        (long)r14m0::kLiveW20Hard,(long)r14m0::kLiveAccHard,(long)r14m0::kLiveW100Hard,c.is_default()?1:0,r14_stream_m0_state()!=0?1:0);
}
// Governor build (owner msgs 111/113/115): the pose governor (R14PoseGovernor.h) between the pose stage's
// led pose and the IK. COM:GOV sets it (RAM only, off at every boot, so the stage is build 33's until it is
// sent), taken only with no stream open; the pose task arms it when a run's stage starts (fresh), from
// the setting then in force: travel = the stage window - edge, geometry and pulses per degree of the gear in
// force (R14CommissionOps::geometry). gov_tune / gov_edge_md are written under track_lock by the commission
// task and copied under it by the pose task; the governor itself is the pose task's alone.
r14::PoseGovernor gov;
// Build 34 (GOV-2): the evaluation period the governor plans to, us (GovTune::per). Default: the MEASURED
// period with the governor on (sGOVa + sGATE, 4,714 windows of ~250 ms: median 6.01 ms, 5th percentile 5.58,
// 1st 5.40), rounded down to 5.5 ms; 0 = the nominal div x 500 us (the governor build as it was).
constexpr int32_t kGovPerDefaultUs=5500,kGovPerMinUs=4000,kGovPerMaxUs=8000;
// Build 34b (GATE_FEAT D1): the share of the LIVE run's acc the governor plans to, per mille (GovTune::acc_use).
// 950 (SIMULATION, FIX34B.md: at 1000 the lanes still clip on the accel rule a few hundred times a lap, float
// against whole pulses; at 950 none, on 12 laps at gains 0.45-1.5, acc 5000 and 10000); 0 = off (build 34).
constexpr int32_t kGovAccUseDefaultPm=950,kGovAccUseMinPm=100;
r14::GovTune gov_default(){r14::GovTune t;t.per=float(kGovPerDefaultUs)*1e-6f;t.acc_use=float(kGovAccUseDefaultPm)*1e-3f;return t;}
r14::GovTune gov_tune=gov_default();
int32_t gov_edge_md=500;
constexpr int32_t kGovEdgeMaxMd=5000;
std::atomic<int> gov_armed{0};
void wide_printf(const char* format,...);   // below (replies longer than serial_printf carries)
void gov_reply() {
    portENTER_CRITICAL(&track_lock);const r14::GovTune t=gov_tune;const int32_t edge=gov_edge_md;portEXIT_CRITICAL(&track_lock);
    const r14::PoseGovernor& g=gov;
    const uint32_t ev=g.evals;
    // Build 34b: ause_pm (the setting), acc (the LIVE acc the last run's governor planned to; 0: not applied), acc_bind
    // (evaluations the accel budget narrowed), acc_inf (leg-evaluations with no step inside it). At most 442 characters.
    wide_printf("GOV:on=%d use_pm=%ld rise=%ld tau_ms=%ld groups=%d%d%d%d%d%d edge_md=%ld vmax=%ld per_us=%ld ause_pm=%ld dt_us=%ld armed=%d travel=%ld evals=%lu cut=%lu,%lu,%lu held=%lu edge_n=%lu"
                " s_min_pm=%ld,%ld,%ld us_last=%lu us_max=%lu us_mean=%lu iv_min=%lu iv_max=%lu iv_short=%lu iv_n=%lu acc=%ld acc_bind=%lu acc_inf=%lu open=%d\r\n",
        t.on?1:0,lroundf(t.use*1000.0f),lroundf(t.rise),lroundf(t.ret_tau*1000.0f),t.group[0],t.group[1],t.group[2],t.group[3],t.group[4],t.group[5],
        (long)edge,lroundf(t.vmax),lroundf(t.per*1e6f),lroundf(t.acc_use*1000.0f),lroundf(g.dt_used*1e6f),gov_armed.load(),(long)g.t.travel,(unsigned long)ev,(unsigned long)g.cut[0],(unsigned long)g.cut[1],(unsigned long)g.cut[2],
        (unsigned long)g.held,(unsigned long)g.edge,lroundf(g.s_min[0]*1000.0f),lroundf(g.s_min[1]*1000.0f),lroundf(g.s_min[2]*1000.0f),
        (unsigned long)g.us_last,(unsigned long)g.us_max,(unsigned long)(ev?g.us_sum/ev:0),
        (unsigned long)g.iv_min,(unsigned long)g.iv_max,(unsigned long)g.iv_short,(unsigned long)g.iv_n,
        lroundf(g.t.acc_on()?g.t.acc:0.0f),(unsigned long)g.acc_bind,(unsigned long)g.acc_inf,r14_stream_m0_state()!=0?1:0);
}
int64_t gov_clock(){return esp_timer_get_time();}
bool limit_stored=false;
void limit_reply() {
    const int32_t md=r14limit::milli();char deg[12];r14limit::text(md,deg);
    const int g=r14gear::now();const R14CommissionOps* o=ops.load();
    serial_printf("LIMIT:deg=%s milli=%ld min_milli=%ld max_milli=%ld default_milli=%ld stored=%d nvs=%d gear=%d counts=%ld counts_g1=%ld counts_g2=%ld\r\n",
        deg,(long)md,(long)r14limit::kMinMilli,(long)r14limit::kMaxMilli,(long)r14limit::kDefaultMilli,limit_stored?1:0,o && o->setting_set?1:0,
        g,(long)r14limit::now_counts(),(long)r14limit::counts(md,1),(long)r14limit::counts(md,2));
}
struct M0Pub {
    uint32_t seq=0; bool dry=false,have=false,live=false; r14m0::Params p; r14m0::LiveParams lp; int start=0;
    R14StreamM0Result r; const char* end="NONE"; int32_t pos_before=0,pin_before=0,pin_other[6]={}; int pad_axes=0;
} m0_pub;
bool m0_wide=false,m0_dry_wanted=false;
uint8_t m0_wide_mask=1;     // build 28: the axes whose soft limit the run widened
// Build 28: the books of the last LIVE run (R14Live6Result), a copy for each reader: the poll task
// (tick6) and the console (con6). Static, so no stack grows; never shared between the two.
R14Live6Result tick6,con6;
// Build 25: the first COM:RAW of a LIVE run starts the cue stage (poll task); mailbox writes
// by COM:LT and by the pose stage (refused ones too), for COM:LIVE?.
bool live_first=false;
std::atomic<uint32_t> live_lt_puts{0},live_lt_refused{0},live_pose_puts{0},live_pose_refused{0};
// Build 26: the cue stage of a LIVE COM:RAW run runs in the pose task (core 1), not in the poll
// task on core 0. There, next to the stream service, it left the USB console's read task no CPU:
// the driver's RX ring filled and whole frames were dropped (spare, build 25). The poll task still
// checks and takes each frame (model.stream_feed), then queues it here. cue_live belongs to the
// pose task (the poll task keeps cue for the cued runs outside LIVE). live_run numbers the LIVE run
// in hand, new at its start and at its end: a job of another run is dropped, and the pose stage is
// published to only under track_lock with pose_live set and the run still in hand. The values the
// first frame starts the stages with are the poll task's: they go in live_setup under track_lock
// before that frame's job is queued. An invalid cue output on the first frame comes back to the
// poll task by live_bad_first, which ends the run (CUE_OUTPUT_INVALID) as before.
struct CueJob { uint32_t run=0; bool first=false; uint32_t n=0,interval=0; int64_t rx=0; float pct[6]={}; };
struct LiveSetup { uint32_t run=0; r14::CueTune ct; float scale[6]={}; int32_t gap_ms=0; r14::PoseTune tune; uint8_t mask=0; int32_t base[6]={}; } live_setup;
// Build 29: the pose-stage window of the LIVE run in hand (r14m0::LiveParams::win); 0: the COM:TUNE window.
std::atomic<int32_t> live_win{0};
r14::CueStage cue_live;
// Build 36, COM:CUELIVE: one slot, newest wins. The console writes the whole target set of the run in hand
// (run, seq); the pose task takes it once, before the next frame's step (live_cue); a slot of another run is
// never taken. Never in the request queue, so no COM:RAW waits behind it. Under track_lock.
struct LiveSlot { uint32_t run=0,seq=0; r14::CueLiveValues v; } live_slot;
// The console's own: the targets of the run in hand (want, for run), the last seq given, refusals, slots
// replaced before the pose task took them (merged), the last refusal named; the dry shadow's targets.
struct LiveCon { uint32_t run=0,seq=0,refused=0,merged=0; r14::cuelive::Want want; const char* last="NONE"; } live_con;
r14::cuelive::Want cue_dry_want;
// COM:LIVEM?: the console's window bookkeeping (the cue counters at the last read, its time, the read count).
struct LivemCon { uint32_t run=0,seq=0,frames=0,soft=0,held=0; int64_t last_us=0; } livem_con;
QueueHandle_t cue_q=nullptr;
std::atomic<uint32_t> live_run{0},live_bad_first{0};
// Build 26: COM:RAW of the LIVE run taken in one poll pass at most (one request per pass could not
// keep up with 100 frames a second once the read task does).
constexpr int kLiveDrain=4,kLiveBacklog=2;
void live_cue(const CueJob& j);
// ---- Build 44: the fixed-tick cue of a LIVE game run in COM:CUEMODE TICK (R14FixTick.h) ----
// The poll task takes each COM:RAWT frame of the run (live_raw: profile tag, model.stream_feed, the index rule) and puts it
// in tick_ring with its arrival time (r.rx). The cue task "r14cue" (core 1, priority 4: above the pose task, below the
// stream engine's service and renderer) is woken by its own esp_timer at tick_hz and runs every tick due (fixtick::Ticker);
// it publishes the pose input as live_cue does, with seq / t0 changed only by a new real sample. The pose task is woken by
// a second esp_timer every 4 ms (250 Hz, div 8) and evaluates at every wake; track_tick does not wake it in a TICK run.
// Shared under track_lock: tick_ring, tick_setup, tick_pub. tick_run_a: a TICK run is in hand (its timers run).
TaskHandle_t cue_task_h=nullptr;
esp_timer_handle_t cue_timer=nullptr,pose_timer=nullptr;
std::atomic<bool> tick_run_a{false};
r14::fixtick::Ring tick_ring;
LiveSetup tick_setup;                 // the run's start values (live_setup's shape; ct mode TICK)
r14::fixtick::Ticker tick_cue;        // the cue task's own
r14::fixtick::PlayOut tick_play;      // build 46: the play-out of a PLAY run (cue mode 2); under track_lock
bool tick_play_on=false;              // build 46: the run in hand is a PLAY run (ring times are play times)
struct TickPub {
    uint32_t run=0; int tick_hz=0; r14::fixtick::Stats st;
    uint32_t frames_rx=0,dups=0,refused_raw=0;    // poll side: frames put in the ring, index-not-advancing drops, COM:RAW in a TICK run
    uint32_t direct=0;                            // build 44b: of frames_rx, taken by the console's direct intake
    int64_t gap_max=0;                            // largest arrival gap between two frames of the run, us
    int64_t first_rx=0,last_rx=0;
    uint32_t cyc_max=0; uint64_t cyc_sum=0; uint32_t cyc_n=0;   // the cue task's compute per wake in cycles (ticks of the wake)
    uint32_t tick_cyc_max=0;                      // largest single-tick wake (one tick), cycles
    uint32_t pose_evals=0,pose_late=0; int64_t pose_dt_max=0,pose_t0=0,pose_tlast=0;   // pose task: evaluations, intervals > 6 ms
    uint32_t pose_wakes_lost=0;
} tick_pub;
uint32_t tick_poll_last_n=0; int64_t tick_poll_last_rx=0; bool tick_poll_have=false;   // the index rule (C3); under track_lock since 44b
// Build 44b: the DIRECT intake of a TICK run (MEASURED, b44\spare\diag: every COM:RAW(T) cost about 1 ms on the console and
// again on the poll task R14IO through the request queue, on a core 0 the stream engine's service already holds at 35-55 %; the
// console starved and the USB ring overflowed above 80-130 frames/s). Once the poll task has taken a TICK run's first frame (its
// start values, the bind, the tag), the console puts every further frame of that run straight into tick_ring: same token, arm,
// tag and index rule; anything else (or while frames of the run still wait in the queue) takes the general path as before.
// The poll task books the direct frames into the model (stream_feed) at its next pass. Under track_lock.
struct TickIntake { bool ready=false; uint32_t token=0,arm=0,tag=0; int64_t gap_us=0; uint32_t fed=0; int64_t fed_rx=0; };
TickIntake tick_in;
std::atomic<int32_t> tick_queued{0};   // COM:RAW(T) frames in the request queue not yet taken by the poll task
std::atomic<bool> tick_first_wait{false};   // the console waited for this run's first frame already (reset at the run's open)
uint32_t tick_fed_applied=0;           // poll task: tick_in.fed already booked into the model
inline bool tick_mode_now(){portENTER_CRITICAL(&track_lock);const bool t=cue_tune.ticked();portEXIT_CRITICAL(&track_lock);return t;}
void tick_stop();

void inhibit() {
    portENTER_CRITICAL(&permission_lock);
    gpio_set_level(GPIO_NUM_47,1);gpio_set_level(GPIO_NUM_48,0);
    portEXIT_CRITICAL(&permission_lock);
}
int32_t count() {int n=0;if(!counter || pcnt_unit_get_count(counter,&n)!=ESP_OK)return INT32_MAX;return n;}
int32_t count(pcnt_unit_handle_t unit) {int n=0;if(pcnt_unit_get_count(unit,&n)!=ESP_OK)return INT32_MAX;return n;}
// The sign the pad counter gives a STEP0 edge now: its level input, the DIR0 pad (high counts up).
int32_t dir0() {return gpio_get_level(GPIO_NUM_10)?1:-1;}
// Replies longer than the 255 characters serial_printf carries.
void wide_printf(const char* format,...) {
    char line[448];va_list args;va_start(args,format);
    int n=vsnprintf(line,sizeof(line),format,args);va_end(args);
    if(n>=int(sizeof(line)))n=int(sizeof(line))-1;
    while(n>0 && (line[n-1]=='\n' || line[n-1]=='\r'))--n;
    if(n>0)cobs_send(COBS_CH_RESP,reinterpret_cast<const uint8_t*>(line),n);
}
// Ease value in thousandths; 0 and 1000 only when it rests exactly on that end.
int32_t milli(const r14::Ease& e) {
    if(e.x<=0)return 0;
    if(e.r<=0)return 1000;
    const long m=lroundf(e.x*1000.0f);return int32_t(m<1?1:m>999?999:m);
}
void pose_tick(const R14CommissionOps* p) {
    static uint32_t n=0,evals=0;
    static int64_t prev=0,cap_prev=0;
    static int32_t ik_max=0;
    static int64_t ik_sum=0;
    portENTER_CRITICAL(&track_lock);
    const bool on=pose_on,fresh=pose_reset,live=pose_live;pose_reset=false;
    r14::GovTune gt;int32_t gedge=0,gacc=0;if(fresh){gt=gov_tune;gedge=gov_edge_md;gacc=pose_live_acc;}   // governor build (34b: + the LIVE acc)
    const r14::PoseInput in=pose_in;const r14::PoseTune t=pose_tune;const uint8_t mask=pose_mask;
    int32_t base[6]={};if(fresh)std::memcpy(base,pose_base,sizeof(base));
    portEXIT_CRITICAL(&track_lock);
    if(!on)return;
    const int64_t now=esp_timer_get_time();
    // Build 47: the base of the engine session in hand (the counts held at a resume; 0 for a run's first session).
    int32_t sb[6];for(int i=0;i<6;++i)sb[i]=es_sb(i);
    // A run starts at the counts the axes hold: the reference, or the counts of a held stop.
    if(fresh){stage.start(t,base,mask);n=evals=0;ik_max=0;ik_sum=0;prev=now-int64_t(kTrackTickUs);cap_prev=now;
        // Governor build: armed from the setting in force at the start of the run (off: the stage as build 33).
        stage.gov=nullptr;gov_armed.store(0);
        const StewartConfig* geo=gt.on && p->geometry?p->geometry():nullptr;
        if(geo) {
            gov.init(geo,geo->steps_per_degree);
            gt.travel=t.window-int32_t(lroundf(float(gedge)*1e-3f*geo->steps_per_degree));
            if(gt.travel<1)gt.travel=1;
            gt.acc=float(gacc);   // build 34b: the accel budget plans to this run's LIVE acc (0: no LIVE run, not applied)
            gov.clock=gov_clock;gov.start(gt);stage.gov=&gov;gov_armed.store(1);
        }
        if(es_pose_hold.exchange(false))stage.hold_here(now);}   // build 47: a resumed session starts held
    stage.live=live;   // build 31css2: LIVE books want as issued (rejoin from the counts given, review R2)
    {const int32_t sw=st_run_home_after.load(std::memory_order_relaxed);   // build 49: a SimTools run's own (st_walk_ms)
     stage.home_after_ms=sw>=0?sw:home_after_a.load(std::memory_order_relaxed);}   // build 46: walk home on silence (0 = hold forever)
    int32_t cost=-1;
    // Build 44: in a TICK run the pose task is woken by its own 4 ms timer and evaluates at every wake (div 8 = 4 ms is
    // the period its filters are computed for); otherwise every div-th 500 us tick as before.
    const bool tick_run=live && tick_run_a.load();
    if(tick_run || n++%stage.tune.div==0) {
        stage.evaluate(in,now,p->ik,mask);
        cost=int32_t(esp_timer_get_time()-now);if(cost>ik_max)ik_max=cost;++evals;ik_sum+=cost;
        if(tick_run) {
            portENTER_CRITICAL(&track_lock);
            TickPub& q=tick_pub;
            if(q.pose_evals==0)q.pose_t0=now;
            else {const int64_t d=now-q.pose_tlast;if(d>q.pose_dt_max)q.pose_dt_max=d;if(d>6000){++q.pose_late;q.pose_wakes_lost+=uint32_t((d-2000)/4000);}}
            q.pose_tlast=now;++q.pose_evals;
            portEXIT_CRITICAL(&track_lock);
        }
    }
    int lowest=0;while(lowest<5 && !((mask>>lowest)&1))++lowest;
    int32_t live_want=0;bool live_put=false,live_six=false;int32_t want6[6]={};
    portENTER_CRITICAL(&track_lock);
    if(pose_on && !pose_reset) {
        // LIVE: the stream of motor 0 takes the axis-0 count of each evaluation (it shapes the
        // rate itself); engine 0 is stopped and gets no target.
        if(pose_live){if(cost>=0){live_want=stage.want[0];live_put=true;if(pose_live6){live_six=true;for(int i=0;i<6;++i)want6[i]=stage.want[i]-sb[i];}}}
        else
        for(int i=0;i<6;++i) if((mask>>i)&1) if(!p->set_target(i,stage.step(i,now-prev))) {pose_on=false;track_failed.store(true);break;}
        for(int i=0;i<6;++i){pose_pub.u[i]=stage.u[i];pose_pub.want[i]=stage.want[i];pose_pub.last[i]=stage.last[i];}
        pose_pub.limited=stage.limited;pose_pub.clamped=stage.clamped;pose_pub.saturated=stage.saturated;
        pose_pub.evals=evals;pose_pub.ik_max=ik_max;pose_pub.ik_sum=ik_sum;if(cost>=0)pose_pub.ik_us=cost;
        if(cost>=0) {
            pose_pub.g=milli(stage.g);pose_pub.b=milli(stage.b);pose_pub.eng=stage.eng;
            pose_pub.gaps=stage.gaps;pose_pub.jumps=stage.jumps;pose_pub.rejoins=stage.rejoins;
            if(stage.walks>pose_pub.walks)sil_walks_total.fetch_add(stage.walks-pose_pub.walks);
            pose_pub.sil=stage.silence();pose_pub.walks=stage.walks;pose_pub.walks_home=stage.walks_home;
            pose_pub.back_walk=stage.back_walk;pose_pub.back_home=stage.back_home;pose_pub.home_after=stage.home_after_ms;
        }
        pose_pub.parked=stage.parked(mask);
    }
    portEXIT_CRITICAL(&track_lock);
    if(live_put){if(live_six?r14_stream_live6_put(want6):r14_stream_m0_live_put(live_want))live_pose_puts.fetch_add(1); else live_pose_refused.fetch_add(1);}
    const int count=cap_count.load();
    if(cost>=0 && cap_on.load() && count<kCapN && evals%uint32_t(cap_decim.load())==0) {
        if(!count){cap_t0.store(now);cap_prev=now;}
        const int axis=cap_axis.load();
        const float scale=axis<3?1000.0f:1000000.0f;
        const int64_t gap=now-cap_prev;
        cap[count]={int32_t(lroundf(in.in[axis]*scale)),int32_t(stage.want[lowest]),int32_t(stage.last[lowest]),
                    int32_t(p->position(lowest)),uint16_t(gap>65535?65535:gap)};
        cap_prev=now;cap_count.store(count+1);
    }
    prev=now;
}
void pose_task(void*) {
    static CueJob j;
    for(;;) {
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        while(cue_q && uxQueueMessagesWaiting(cue_q) && xQueueReceive(cue_q,&j,0)==pdTRUE)live_cue(j);   // build 26
        auto p=ops.load();
        if(p && pose_live_a.load())pose_tick(p);
    }
}
void track_tick(void*) {
    auto p=ops.load();if(!p)return;
    if(pose_live_a.load()){if(pose_task_h && !tick_run_a.load())xTaskNotifyGive(pose_task_h);}   // build 44: a TICK run's pose task has its own timer
    else pose_tick(p);
    portENTER_CRITICAL(&track_lock);
    if(seg.on) {
        const int64_t t=esp_timer_get_time()-seg.t0;
        const int32_t want=t>=seg.dur?seg.goal:t<=0?seg.start:
            seg.start+int32_t(int64_t(seg.goal-seg.start)*t/seg.dur);
        int32_t d=want-seg.last;
        if(d>kTrackTickMax)d=kTrackTickMax; else if(d < -kTrackTickMax)d=-kTrackTickMax;
        if(d) {
            seg.last+=d;
            for(int i=0;i<6;++i) if((seg.mask>>i)&1) if(!p->set_target(i,seg.last)) {seg.on=false;track_failed.store(true);break;}
        }
    }
    portEXIT_CRITICAL(&track_lock);
}
void track_off() {
    portENTER_CRITICAL(&track_lock);seg.on=false;pose_on=false;pose_live=false;pose_live6=false;pose_live_acc=0;portEXIT_CRITICAL(&track_lock);
    pose_live_a.store(false);
    tick_stop();   // build 44: a TICK run's two timers end with the stage
}
// Build 44: the timers of a TICK run. Start: both periodic (cue at tick_hz, pose every 4 ms). Stop: both, and the run is over.
bool tick_start(int tick_hz) {
    if(!cue_timer || !pose_timer || !cue_task_h || !pose_task_h || !r14::CueTune::tick_ok(tick_hz))return false;
    esp_timer_stop(cue_timer);esp_timer_stop(pose_timer);
    tick_run_a.store(true);
    // Build 44b: the console reads at the poll task's priority (4, time-sliced with it) during a TICK run; 2 again at its end.
    // MEASURED (b44\spare\diag): at 2 the console starved behind the poll task; at 6 the poll task starved behind the console.
    r14_console_prio(4);
    // Build 44b: the pose task above the cue task (5 > 4) in a TICK run: the cue catches up late ticks on their own samples
    // (C4), the pose stage has no catch-up (MEASURED: at 3, below the cue, 4 ms evaluations were lost at 333-500 frames/s).
    r14_task_prio(pose_task_h,5);
    return esp_timer_start_periodic(cue_timer,uint64_t(1000000/tick_hz))==ESP_OK &&
           esp_timer_start_periodic(pose_timer,uint64_t(r14::fixtick::kPosePeriodUs))==ESP_OK;
}
void tick_stop() {
    portENTER_CRITICAL(&track_lock);tick_in=TickIntake{};portEXIT_CRITICAL(&track_lock);   // build 44b: no direct intake from here on
    if(!tick_run_a.exchange(false))return;
    if(cue_timer)esp_timer_stop(cue_timer);
    if(pose_timer)esp_timer_stop(pose_timer);
    r14_console_prio(2);r14_task_prio(pose_task_h,3);
}
void cue_tick_cb(void*){if(tick_run_a.load() && cue_task_h)xTaskNotifyGive(cue_task_h);}
void pose_tick_cb(void*){if(tick_run_a.load() && pose_task_h)xTaskNotifyGive(pose_task_h);}
// Inhibit first: for a stop the firmware did not choose (COM:STOP, E-stop, lost permission).
void halt() {
    inhibit();track_off();
    auto p=ops.load();if(p){p->stop();p->clear_targets();}
}
// Engine first: the step engine drains its pulse (at most 1 ms) before the gate closes, so
// every booked step has left the board.
void halt_ordered() {
    track_off();
    auto p=ops.load();if(p)p->stop();
    inhibit();
    if(p)p->clear_targets();
}
void report_stop();
void add_doubt(int i,int64_t steps) {
    const int64_t sum=int64_t(unc[i])+steps;
    unc[i]=sum>INT32_MAX?INT32_MAX:int32_t(sum);
}
// Every stop ends here. hard: the gate may have closed while the engine still booked steps,
// so each count is in doubt by the steps booked since the older snapshot. Latches the stop counts.
void stopped(bool hard) {
    auto p=ops.load();
    if(r14_stream_m0_state()!=0) {
        // The stream of motor 0 is ended by the hard stop of its engine (inhibit first, then
        // the revoke); what it has linked by then is the booked count.
        hard=true;inhibit();
        int32_t linked=0;
        if(r14_stream_m0_stop(linked))book0.store(es_sb(0)+linked);   // build 47: + the session's base
        int32_t v6[6]={};
        if(m0_pub.live && m0_pub.lp.axes!=1 && r14_stream_live6_linked(v6))for(int i=1;i<6;++i)bookn[i].store(es_sb(i)+v6[i]);
        // Build 22: the gate closed before the revoke, so booked and counted pulses may not have
        // reached the drive, by a number nothing here can bound. The model has dropped the
        // reference on every way that leads here; should one have kept it, it goes now.
        if(model.referenced)model.fault("STREAM_HARD_STOP_REFERENCE_DROPPED");
    }
    if(hard)halt();
    else {
        halt_ordered();
        // An abort or the E-stop that landed during the drain closed the gate first after all.
        if(abort_requested.load() || gpio_get_level(GPIO_NUM_21)!=0)hard=true;
        if(p && !p->ready()){model.fault("ENGINE_STOP_FAULT");hard=true;}
    }
    doubt_ticks=0;
    for(int i=0;i<6;++i) {
        const int32_t at=p?p->position(i):0;
        if(snaps) {
            // The larger of the engine's own step count and the change of position.
            const int64_t d=int64_t(at)-snap[0][i],t=p?int64_t(int32_t(p->travel(i)-trv_snap[0][i])):0;
            const int64_t far=d<0?-d:d,run=t<0?-t:t,steps=far>run?far:run;
            if(hard)add_doubt(i,steps);
            else {doubt[i]=steps>INT32_MAX?INT32_MAX:int32_t(steps);doubt_ticks=2;}
        }
        stop_pos[i]=at;
    }
    snaps=0;
    report_stop();
}
void report_stop() {
    serial_printf("COM:HELD phase=%d ref=%d reason=%s pos=%ld,%ld,%ld,%ld,%ld,%ld unc=%ld,%ld,%ld,%ld,%ld,%ld\r\n",
        int(model.phase),model.referenced?1:0,model.reason,
        (long)stop_pos[0],(long)stop_pos[1],(long)stop_pos[2],(long)stop_pos[3],(long)stop_pos[4],(long)stop_pos[5],
        (long)unc[0],(long)unc[1],(long)unc[2],(long)unc[3],(long)unc[4],(long)unc[5]);
}
// Build 29 (build 27's change, on every unit that counts a lane): the driver adds +-30000 to its
// own sum at every limit event (accum_count and the two watch points at the limits, ESP-IDF
// pcnt.rst "compensate overflow loss"), so count() gives the true count past +-30000. The register
// itself still returns to zero there: the stream engine folds its raw reads at 30000 (fold_at).
bool pin_watch(pcnt_unit_handle_t unit) {
    return pcnt_unit_add_watch_point(unit,r14m0::kPinCountLimit)==ESP_OK && pcnt_unit_add_watch_point(unit,-r14m0::kPinCountLimit)==ESP_OK;
}
bool setup_counter() {
    pcnt_unit_config_t unit={};unit.high_limit=r14m0::kPinCountLimit;unit.low_limit=-r14m0::kPinCountLimit;unit.flags.accum_count=1;
    if(pcnt_new_unit(&unit,&counter)!=ESP_OK)return false;
    if(!pin_watch(counter))return false;
    pcnt_chan_config_t cfg={};cfg.edge_gpio_num=4;cfg.level_gpio_num=10;cfg.flags.io_loop_back=1;
    pcnt_channel_handle_t channel=nullptr;
    const auto result=pcnt_new_channel(counter,&cfg,&channel);
    // PCNT input setup can disconnect the output matrix. Restore the existing engine.
    esp_rom_gpio_connect_out_signal(4,mcpwm_periph_signals.groups[0].operators[0].generators[0].pwm_sig,false,false);
    if(result!=ESP_OK)return false;
    return pcnt_channel_set_edge_action(channel,PCNT_CHANNEL_EDGE_ACTION_INCREASE,PCNT_CHANNEL_EDGE_ACTION_HOLD)==ESP_OK &&
           pcnt_channel_set_level_action(channel,PCNT_CHANNEL_LEVEL_ACTION_KEEP,PCNT_CHANNEL_LEVEL_ACTION_INVERSE)==ESP_OK &&
           pcnt_unit_enable(counter)==ESP_OK && pcnt_unit_clear_count(counter)==ESP_OK && pcnt_unit_start(counter)==ESP_OK;
}
// Build 29b (gate item G7, PROOF29 N1): pcnt_new_unit with accum_count allocates the PCNT group's
// shared interrupt on the core of the CALLER (IDF 5.5.2 pulse_cnt.c 252-263, esp_intr_alloc). Build 29
// made axis 0's unit from r14_commission_init, which runs on core 1, so PCNT (source 41) sat on a core-1
// line and every limit event of any unit interrupted core 1. Here the unit is made by a short task
// pinned to core 0, and the caller waits for it; COM:PADSEL's units are made in R14IO (core 0) as before.
// Nothing else on core 1 changes: no task, no line, no priority (COM:PRB ENG TASKS? / ENG:LINES shows it).
struct CounterCall { SemaphoreHandle_t done=nullptr; bool ok=false; int core=-1; };
void counter_task(void* arg) {
    CounterCall* c=static_cast<CounterCall*>(arg);
    c->core=int(xPortGetCoreID());c->ok=setup_counter();
    xSemaphoreGive(c->done);vTaskDelete(nullptr);
}
int counter_core=-1;   // the core setup_counter() ran on
bool setup_counter_core0() {
    if(xPortGetCoreID()==0){counter_core=0;return setup_counter();}
    static CounterCall c;   // static: the task never outlives what it points at
    c.done=xSemaphoreCreateBinary();c.ok=false;c.core=-1;
    if(!c.done)return false;
    bool ok=xTaskCreatePinnedToCore(counter_task,"r14pcnt0",3072,&c,5,nullptr,0)==pdPASS;
    if(ok){xSemaphoreTake(c.done,portMAX_DELAY);ok=c.ok;counter_core=c.core;}
    vSemaphoreDelete(c.done);c.done=nullptr;
    return ok && counter_core==0;
}
// pads_close() counts on pcnt_del_channel leaving the output of a pad alone: it does from
// ESP-IDF 5.4 on (read there and in 5.5); an older one may reset the pad, which would take STEP
// and DIR of a counted axis off their drivers.
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5,4,0)
#error "COM:PADSEL needs ESP-IDF 5.4 or later (pcnt_del_channel must not reset the STEP and DIR pads)"
#endif
void pads_close() {
    for(auto& s:pad_slot) {
        if(s.unit){pcnt_unit_stop(s.unit);pcnt_unit_disable(s.unit);}
        if(s.channel)pcnt_del_channel(s.channel);
        if(s.unit)pcnt_del_unit(s.unit);
        s=PadSlot{};
    }
    pad_set=0;
}
// All of a set or none of it. The engine is stopped and every count is 0 (the caller's rule).
bool pads_open(int set) {
    // Build 28: set 3 = axes 3 4 5. With set 1 (1 2 3) two runs count every lane, and 0 and 3 in both.
    static const int8_t kPadSet[4][3]={{0,0,0},{1,2,3},{4,5,0},{3,4,5}};
    pads_close();
    uint32_t stats[32]={};ops.load()->engine_stats(stats,false);
    for(int k=0;k<3;++k) {
        const int axis=kPadSet[set][k];if(!axis)continue;
        PadSlot& s=pad_slot[k];s.axis=axis;
        // Build 29: accumulated past +-30000 as axis 0's unit (setup_counter, pin_watch).
        pcnt_unit_config_t unit={};unit.high_limit=r14m0::kPinCountLimit;unit.low_limit=-r14m0::kPinCountLimit;unit.flags.accum_count=1;
        pcnt_chan_config_t cfg={};cfg.edge_gpio_num=kStepPad[axis];cfg.level_gpio_num=kDirPad[axis];cfg.flags.io_loop_back=1;
        // A motor the engine drives inverted has its DIR pad low for a step up (stats[15]).
        const bool inv=(stats[15]>>axis)&1;
        bool ok=pcnt_new_unit(&unit,&s.unit)==ESP_OK && pin_watch(s.unit) && pcnt_new_channel(s.unit,&cfg,&s.channel)==ESP_OK;
        // As setup_counter(): the input setup can disconnect the output matrix (generator axis%2 of
        // operator axis/2 drives the STEP pad). It also pulls both pads up; they are driven outputs.
        esp_rom_gpio_connect_out_signal(kStepPad[axis],mcpwm_periph_signals.groups[0].operators[axis/2].generators[axis%2].pwm_sig,false,false);
        if(ok){gpio_pullup_dis(gpio_num_t(kStepPad[axis]));gpio_pullup_dis(gpio_num_t(kDirPad[axis]));}
        ok=ok && pcnt_channel_set_edge_action(s.channel,PCNT_CHANNEL_EDGE_ACTION_INCREASE,PCNT_CHANNEL_EDGE_ACTION_HOLD)==ESP_OK &&
           pcnt_channel_set_level_action(s.channel,inv?PCNT_CHANNEL_LEVEL_ACTION_INVERSE:PCNT_CHANNEL_LEVEL_ACTION_KEEP,
               inv?PCNT_CHANNEL_LEVEL_ACTION_KEEP:PCNT_CHANNEL_LEVEL_ACTION_INVERSE)==ESP_OK &&
           pcnt_unit_enable(s.unit)==ESP_OK && pcnt_unit_clear_count(s.unit)==ESP_OK && pcnt_unit_start(s.unit)==ESP_OK;
        if(!ok){pads_close();return false;}
    }
    pad_set=set;return true;
}
int pads_axes() {int m=1;for(const auto& s:pad_slot)if(s.unit)m|=1<<s.axis;return m;}
// Build 28, design review change 4: a dry board without a reference has no position to keep. Every
// axis (engine 0's count, its book, the stop count) and every counted unit (axis 0's and the
// COM:PADSEL set's) goes to 0, so a dry run that ended away on any lane leaves neither a dry
// re-entry nor a new COM:PADSEL refused. The caller has checked the dry rule and that no reference stands.
bool dry_zero(const R14CommissionOps* p) {
    p->stop();p->clear_targets();
    for(int i=0;i<6;++i){p->reset_axis(i);stop_pos[i]=0;}
    p->reset_axis0();
    bool ok=pcnt_unit_clear_count(counter)==ESP_OK;
    for(const auto& s:pad_slot)if(s.unit && pcnt_unit_clear_count(s.unit)!=ESP_OK)ok=false;
    for(int i=0;i<6;++i)pad_shift[i]=0;   // build 47
    return ok;
}
Model::Inputs inputs(r14::BoardInputs& board,uint64_t now,uint32_t mask) {
    Model::Inputs in;auto p=ops.load();
    bool snapshot=r14_hardware_snapshot(board);
    // The parts of healthy, kept apart so a stop can tell an E-stop from a lost supply.
    in.io_ok=ready.load() && p && p->ready() && snapshot && board.fresh(now,50000);
    in.alarm=board.alarm_mask!=0;
    in.power_ok=board.field_good && !board.field_fault &&
        board.driver_5v_mv>=4750 && board.driver_5v_mv<=5250;
    {const int sim=es_sim.load();in.estop=sim>=0?sim!=0:gpio_get_level(GPIO_NUM_21)!=0;}   // build 47: COM:ESTOP SIM
    in.torque=board.torque_q_all;in.pulse=board.pulse_enable;
    in.hall_closed=board.hall_closed_mask;   // build 37: read by a seek only
    in.dry=m0_dry_wanted && r14_stream_m0_dry();
    in.exact=true;in.moved=!p;bool pads_read=true;
    for(int i=0;i<6;++i)if(unc[i])in.exact=false;
    if(p) {
        // Bracket the engine count with two pad reads; a moving axis is not sampled atomically.
        // The reads are one sample: nothing of this core runs between them (the engine, on
        // its own core, moves on by what it steps in those few reads, which the bracket bounds).
        portENTER_CRITICAL(&sample_lock);
        // Build 47: the pad counts less what the gate held back (pad_shift): what the drive is believed to have received.
        int32_t before=count();
        in.position=p->position(0);in.target=p->target(0);in.pad_count=count();in.dir0=dir0();
        if(before!=INT32_MAX)before-=pad_shift[0];
        if(in.pad_count!=INT32_MAX)in.pad_count-=pad_shift[0];
        sample_at=esp_timer_get_time();
        // The counted axes of 1-5, each bracketed the same way, in the same sample.
        int32_t pa[3]={},pb[3]={},pc[3]={};
        for(int k=0;k<3;++k) if(pad_slot[k].unit) {pa[k]=count(pad_slot[k].unit);pc[k]=p->position(pad_slot[k].axis);pb[k]=count(pad_slot[k].unit);}
        portEXIT_CRITICAL(&sample_lock);
        for(int k=0;k<3;++k) if(pad_slot[k].unit) {
            const int i=pad_slot[k].axis;
            in.pad_axes|=uint8_t(1<<i);pad_pos[i]=pc[k];pad_pin[i]=pb[k];
            // A counter that could not be read is an input fault, as axis 0's is.
            if(pa[k]==INT32_MAX || pb[k]==INT32_MAX){pad_pin[i]=INT32_MAX;pads_read=false;continue;}
            pa[k]-=pad_shift[i];pb[k]-=pad_shift[i];pad_pin[i]=pb[k];   // build 47
            const int32_t l=pa[k]<pb[k]?pa[k]:pb[k],h=pa[k]<pb[k]?pb[k]:pa[k];
            in.pad_diff[i]=pb[k]-pc[k];in.pad_err[i]=pc[k]<l?l-pc[k]:pc[k]>h?pc[k]-h:0;
        }
        const int32_t lo=before<in.pad_count?before:in.pad_count,hi=before<in.pad_count?in.pad_count:before;
        in.pad_error=in.position<lo?lo-in.position:in.position>hi?in.position-hi:0;
        if(before==INT32_MAX)in.pad_count=INT32_MAX;
        for(int i=0;i<6;++i) {
            now_trv[i]=p->travel(i);
            const int32_t a=p->position(i),b=p->target(i);
            now_pos[i]=a;now_tgt[i]=b;in.pos6[i]=a;in.tgt6[i]=b;
            if(a!=stop_pos[i] || b!=stop_pos[i])in.moved=true;
            if((mask>>i)&1) {
                const int32_t m=std::abs(a)>std::abs(b)?std::abs(a):std::abs(b);
                if(m>in.span)in.span=m;
            } else if(i && (a!=0 || b!=0))in.other_axes_zero=false;
        }
    }
    in.io_ok=in.io_ok && in.pad_count!=INT32_MAX && pads_read;
    in.healthy=in.io_ok && in.power_ok && !in.alarm && !in.estop;
    portENTER_CRITICAL(&track_lock);
    in.parked=pose_on && !pose_reset && pose_pub.parked;
    portEXIT_CRITICAL(&track_lock);
    return in;
}
// Build 37: the seek in hand or the last one, and once at its end the SEEK:END line.
void edges_text(const int32_t* e,int n,char* out,size_t size) {
    size_t u=0;out[0]=0;
    if(!n){snprintf(out,size,"-");return;}
    for(int i=0;i<n;++i)u+=size_t(snprintf(out+u,size-u,"%s%ld",i?",":"",(long)e[i]));
}
void publish_seek(const Model::Inputs& in) {
    const r14home::Seeker& k=model.seek;const int a=model.seek_axis;
    SeekPub q;q.seq=model.seek_seq;q.stage=k.stage;q.result=k.result;q.axis=a;q.dir=k.p.dir;q.mode=k.p.mode;q.reps=k.p.reps;q.n=k.n;
    q.beyond=k.p.beyond;q.down=k.p.down;q.coarse=k.coarse;q.edge=k.edge;q.spread=k.spread;q.home=k.home;
    q.pos=a>=0?in.pos6[a]:0;q.target=a>=0?in.tgt6[a]:0;q.peak=k.peak;q.travel=k.p.travel;q.max_steps=k.p.max_steps;q.bound=k.p.bound;
    q.speed=k.p.speed;q.approach=k.p.approach;for(int i=0;i<r14home::kRepsMax;++i)q.edges[i]=k.edges[i];q.reason=model.seek_reason;
    portENTER_CRITICAL(&status_lock);seek_pub=q;portEXIT_CRITICAL(&status_lock);
    if(k.stage==r14home::DONE && seek_end_said!=model.seek_seq) {
        seek_end_said=model.seek_seq;
        char e[80];edges_text(k.edges,k.n,e,sizeof(e));
        serial_printf("SEEK:END seq=%lu result=%s axis=%d edge=%ld spread=%ld edges=%s home=%ld rebased=%d peak=%ld reason=%s\r\n",
            (unsigned long)model.seek_seq,r14home::result_name(k.result),a,(long)k.edge,(long)k.spread,e,(long)k.home,
            a>=0 && ((homed>>a)&1) && k.p.mode==1 && k.result==r14home::R_OK?1:0,(long)k.peak,model.seek_reason);
    }
}
// Build 39: per-axis lists of a six-axis seek, "-" (names) or 0 (numbers) outside the mask.
void list6(const int32_t* v,uint8_t m,char* out,size_t size) {
    size_t u=0;out[0]=0;
    for(int i=0;i<6;++i)u+=size_t(snprintf(out+u,size-u,"%s%ld",i?",":"",(long)(((m>>i)&1)?v[i]:0)));
}
void names6(const int* v,uint8_t m,bool stage,char* out,size_t size) {
    size_t u=0;out[0]=0;
    for(int i=0;i<6;++i)u+=size_t(snprintf(out+u,size-u,"%s%s",i?",":"",((m>>i)&1)?(stage?r14home::stage_name(v[i]):r14home::result_name(v[i])):"-"));
}
void publish_seek6(const Model::Inputs& in) {
    Seek6Pub q;q.seq=model.seek6_seq;q.mask=model.seek6_mask;q.mode=model.seek6_mode;q.done=model.seek6_done;
    q.state=model.phase==Model::SEEK6?1:2;q.result=model.seek6_result();q.fault_axis=model.seek6_fault_axis;q.reason=model.seek6_reason;
    for(int a=0;a<6;++a) {
        const r14home::Seeker& k=model.seek6[a];
        if(!((q.mask>>a)&1))continue;
        if(k.p.down)q.down|=uint8_t(1u<<a);
        q.beyond=k.p.beyond;q.speed=k.p.speed;q.approach=k.p.approach;q.reps=k.p.reps;
        q.st[a]=k.stage;q.res[a]=k.result;q.n[a]=k.n;q.bound[a]=k.p.bound;q.edge[a]=k.edge;q.spread[a]=k.spread;q.home[a]=k.home;
        q.pos[a]=in.pos6[a];q.peak[a]=k.peak;
    }
    portENTER_CRITICAL(&status_lock);seek6_pub=q;portEXIT_CRITICAL(&status_lock);
    if(q.state==2 && seek6_end_said!=model.seek6_seq) {
        seek6_end_said=model.seek6_seq;
        uint8_t rb=0,open=0;
        for(int a=0;a<6;++a)if((q.mask>>a)&1) {
            if(q.res[a]==r14home::R_START_OPEN)open|=uint8_t(1u<<a);
            else if(q.mode==1 && q.res[a]==r14home::R_OK && ((homed>>a)&1))rb|=uint8_t(1u<<a);
        }
        char r[72],e[80],sp[56],h[80],pk[80];
        names6(q.res,q.mask,false,r,sizeof(r));list6(q.edge,q.mask,e,sizeof(e));list6(q.spread,q.mask,sp,sizeof(sp));
        list6(q.home,q.mask,h,sizeof(h));list6(q.peak,q.mask,pk,sizeof(pk));
        wide_printf("SEEK6:END seq=%lu result=%s mask=0x%02x mode=%d rebased=0x%02x open=0x%02x fault_axis=%d res=%s edge=%s spread=%s home=%s peak=%s reason=%s\r\n",
            (unsigned long)q.seq,r14home::result_name(q.result),(unsigned)q.mask,q.mode,(unsigned)rb,(unsigned)open,q.fault_axis,r,e,sp,h,pk,q.reason);
    }
}
// ---- Build 42b: torque-drop homing (owner 2026-12-01: "if you can unlock torque this would drop it, then re energise and home") ----
// COM:SEEK6 ... DROP <dwell_ms> from ARMED at the untouched six-axis reference, at rest (Model::seek6_can). The R14 has ONE
// torque latch for all six (MCP23017 GPA7 clear / GPB7 clock, readback torque_q_all): the drop is all six or nothing.
//   DROP      the run is ended as a fault (HOMING_DROP_TORQUE_RELEASED: gate closed, engine stopped, the reference and every
//             homed mark dropped), then torque clear is asserted (r14_hardware_torque_release). Every hint is void.
//   DWELL     torque_q_all must read off within kDropReleaseUs (else DROP_TORQUE_NOT_RELEASED), then dwell_ms with torque off.
//             E-stop, field / power, alarm or an input fault end it (DROP_ESTOP ...); COM:STOP ends it (DROP_STOPPED).
//   CHECK     every axis must read CLOSED (fell below its magnet); any OPEN: DROP_AXIS_STILL_OPEN (open=mask), torque stays off.
//   ENERGISE  COM:REF 63 and COM:ARM through the normal request path (all their checks, the 300 ms supervisor wait) to ARMED.
//   SETTLE    kDropSettleUs more with torque on, every axis still CLOSED.
//   SEEK      COM:SEEK6 63 as BELOW (hints ignored): the normal upward seek bounded by each axis' max steps.
// DONE (result HOMED) or FAIL (the named reason). Torque is never released again by a failure; nothing reverses on its own.
constexpr uint64_t kDropReleaseUs=500000,kDropEnergiseUs=3000000,kDropSettleUs=300000,kDropSeekStartUs=300000;
enum DropState : int { D_IDLE=0, D_DROP, D_DWELL, D_CHECK, D_ENERGISE, D_SETTLE, D_SEEK, D_DONE, D_FAIL };
const char* drop_state_name(int s){static const char* const n[]={"IDLE","DROP","DWELL","CHECK","ENERGISE","SETTLE","SEEK","DONE","FAIL"};return s>=0 && s<=D_FAIL?n[s]:"?";}
struct DropRun {
    int state=D_IDLE; uint32_t seq=0,token=0,seek_seq0=0; uint64_t t0=0,t1=0,off_t=0,off_us=0,dwell_us=0; bool off_seen=false,saw_off=false;
    uint8_t closed=0,open=0; const char* result="NONE"; r14home::Request6 req;
} drop;
struct DropPub { uint32_t seq=0; int state=D_IDLE; const char* result="NONE"; const char* reason="NONE"; int32_t dwell_ms=0; uint32_t off_ms=0;
    uint8_t closed=0,open=0; bool torque=false; } drop_pub;
bool drop_busy(){return drop.state>=D_DROP && drop.state<=D_SETTLE;}
void drop_to(int s,uint64_t now){drop.state=s;drop.t1=now;serial_printf("DROP:PHASE seq=%lu state=%s\r\n",(unsigned long)drop.seq,drop_state_name(s));}
void drop_fail(const char* why,uint64_t now) {
    drop.result=why;drop.state=D_FAIL;drop.t1=now;
    serial_printf("DROP:END seq=%lu result=FAIL reason=%s closed=0x%02x open=0x%02x\r\n",(unsigned long)drop.seq,why,(unsigned)drop.closed,(unsigned)drop.open);
}
void drop_begin(const r14home::Request6& q,uint32_t token,uint64_t now,const R14CommissionOps* p) {
    const uint32_t seq=drop.seq+1;drop=DropRun{};drop.seq=seq;
    drop.req=q;drop.dwell_us=uint64_t(q.drop_ms)*1000;drop.req.drop_ms=0;drop.req.below_mask=63;drop.req.down_mask=0;drop.req.above_mask=0;
    drop.token=token;drop.t0=now;drop.result="RUNNING";drop.seek_seq0=model.seek6_seq;
    drop_to(D_DROP,now);
    model.fault("HOMING_DROP_TORQUE_RELEASED");stopped(true);
    for(auto& h:hints.ram)h=r14home::Hint{};   // the arms are expected to move: every hint is void
    (void)p;
    if(!r14_hardware_torque_release()){drop_fail("DROP_RELEASE_WRITE_FAILED",now);return;}
    drop_to(D_DWELL,now);
}
void drop_pass(uint64_t now,const Model::Inputs& in,const R14CommissionOps* p) {
    (void)p;
    const char* bad=!in.healthy?(in.estop?"DROP_ESTOP":!in.power_ok?"DROP_FIELD_OR_POWER_LOST":in.alarm?"DROP_DRIVE_ALARM":"DROP_INPUT_FAULT"):nullptr;
    switch(drop.state) {
    case D_DWELL:
        if(bad){drop_fail(bad,now);break;}
        if(in.torque){if(now-drop.t0>kDropReleaseUs)drop_fail("DROP_TORQUE_NOT_RELEASED",now);break;}
        if(!drop.off_seen){drop.off_seen=true;drop.off_t=now;}
        drop.off_us=now-drop.off_t;
        if(drop.off_us>=drop.dwell_us)drop_to(D_CHECK,now);
        break;
    case D_CHECK: {
        if(bad){drop_fail(bad,now);break;}
        drop.closed=uint8_t(in.hall_closed&0x3f);drop.open=uint8_t(~in.hall_closed&0x3f);
        if(drop.open){drop_fail("DROP_AXIS_STILL_OPEN",now);break;}
        Request a;a.kind=1;a.token=drop.token;a.mask=63;a.internal=true;a.rx=int64_t(now);
        Request b;b.kind=2;b.token=drop.token;b.internal=true;b.rx=int64_t(now);
        if(xQueueSend(requests,&a,0)!=pdTRUE || xQueueSend(requests,&b,0)!=pdTRUE){drop_fail("DROP_QUEUE_FULL",now);break;}
        drop.saw_off=false;drop_to(D_ENERGISE,now);
        break;
    }
    case D_ENERGISE:
        if(model.phase!=Model::FAULT)drop.saw_off=true;
        if(model.phase==Model::ARMED && in.torque && in.pulse){drop_to(D_SETTLE,now);break;}
        if((drop.saw_off && model.phase==Model::FAULT) || now-drop.t1>kDropEnergiseUs)drop_fail("DROP_ENERGISE_FAILED",now);
        break;
    case D_SETTLE:
        if(bad || model.phase!=Model::ARMED || !in.torque){drop_fail(bad?bad:"DROP_ENERGISE_LOST",now);break;}
        if(now-drop.t1>=kDropSettleUs) {
            drop.closed=uint8_t(in.hall_closed&0x3f);drop.open=uint8_t(~in.hall_closed&0x3f);
            if(drop.open){drop_fail("DROP_AXIS_OPEN_AFTER_ENERGISE",now);break;}
            const r14home::Request6& q=drop.req;
            Request c;c.kind=33;c.token=drop.token;c.id=model.arm_id;c.count=63;c.op=0;c.cue_what=q.mode;
            c.pose[0]=q.speed;c.pose[1]=q.approach;c.pose[2]=q.travel;c.pose[3]=q.reps;c.pose[4]=q.timeout_s;
            c.pose[5]=(q.beyond?1:0)|(63<<8);c.mask=0;c.interval=0;c.internal=true;c.rx=int64_t(now);
            if(xQueueSend(requests,&c,0)!=pdTRUE){drop_fail("DROP_QUEUE_FULL",now);break;}
            drop.seek_seq0=model.seek6_seq;drop_to(D_SEEK,now);
        }
        break;
    case D_SEEK:
        if(model.seek6_seq!=drop.seek_seq0) {
            if(model.phase!=Model::SEEK6) {
                if(model.seek6_result()==r14home::R_OK) {
                    drop.result="HOMED";drop.state=D_DONE;drop.t1=now;
                    serial_printf("DROP:END seq=%lu result=HOMED closed=0x%02x open=0x00\r\n",(unsigned long)drop.seq,(unsigned)drop.closed);
                } else drop_fail(model.seek6_reason,now);
            }
        } else if(now-drop.t1>kDropSeekStartUs)drop_fail("DROP_SEEK_REFUSED",now);
        break;
    default:break;
    }
}
// ---- Build 46: walk home on silence (owner A66) and auto-home as a board feature (owner A44-A49) ----
bool home_after_stored=false;
// The auto-home (R14AutoHome.h). Poll task only, except ah_pub (status_lock).
r14auto::Settings ah_set;
int ah_stored=r14auto::ST_NONE;
r14auto::PowerWatch ah_pw;
const char* ah_guard=nullptr;          // the boot guard's refusal computed at boot (boot trigger only)
bool ah_live_nvs=false,ah_boot_nvs=false,ah_live_clear=false,ah_poweron=false,ah_cf_stored=false;
int32_t ah_gear_cf=0;                  // the persistent gear confirmation as stored
uint64_t ah_boot_us=0;
bool ah_sim_on=false;uint8_t ah_sim_mask=0x3f;   // COM:AUTOHOME SIMPOWER: the alarm mask fed to the power watch ONLY
bool ah_dry=false;                     // COM:AUTOHOME DRY 1: every check and the decision, then stop before anything is armed
constexpr uint32_t kAutoToken=11;      // the board's own COM:REF token for an automatic homing (the app's token_auto default)
constexpr uint64_t kAhFieldWaitUs=3000000,kAhFieldSettleUs=300000,kAhArmUs=3000000,kAhSeekStartUs=500000;
enum AhState : int { AH_IDLE=0, AH_FIELD, AH_ARMING, AH_SEEK, AH_DONE, AH_FAIL };
const char* ah_state_name(int s){static const char* const n[]={"IDLE","FIELD","ARMING","SEEK","DONE","FAIL"};return s>=0 && s<=AH_FAIL?n[s]:"?";}
struct AutoRun {
    int state=AH_IDLE,trig=r14auto::T_NONE,action=r14auto::A_NONE,axis=-1; uint32_t seq=0; uint64_t t0=0,t1=0,good_since=0;
    const char* result="NONE"; uint8_t below=0; int32_t drop_ms=0; uint32_t seek_seq0=0,drop_seq0=0,refused0=0; bool field_asked=false,dry=false;
} ah;
struct AhPub {
    r14auto::Settings s; int stored=0; int state=AH_IDLE,trig=0,action=0,axis=-1; uint32_t seq=0; const char* result="NONE";
    int power=0,last_event=0; uint8_t lines=0x3f,alarms=0x3f; bool sim=false,dry=false,armed_watch=false,live_nvs=false,boot_nvs=false,poweron=false;
    const char* guard=nullptr; uint32_t attempts=0,refusals=0,homed_n=0,skipped=0,ignored=0,triggers=0,partials=0; int32_t gear_cf=0;
} ah_pub;
uint32_t ah_attempts=0,ah_refusals=0,ah_homed_n=0,ah_skipped=0,ah_ignored=0;
// Build 46: the newest COM:SEEK6 refusal of the request path (the automatic homing reads it when its seek did not start).
const char* seek6_refused_why="NONE";uint32_t seek6_refused_n=0;
bool ah_busy(){return ah.state>=AH_FIELD && ah.state<=AH_SEEK;}
bool ah_rest(const R14CommissionOps* p){return p && !model.active() && !probe_hold.load() && r14_stream_m0_state()==0 && !drop_busy();}
void ah_end(const char* result,int axis,uint64_t now,const R14CommissionOps* p) {
    const bool homed6=!std::strcmp(result,"HOMED");
    // Build 47 (owner A67 item 4): an attempt in hand that the E-stop aborted starts once more after the reset (T_RETRY, when
    // its trigger's setting is still on); a retry itself is not retried. A refusal before the attempt began is no abort.
    if(ah.state>=AH_FIELD && ah.state<=AH_SEEK && ah.trig!=r14auto::T_RETRY &&
       (!std::strcmp(result,"ESTOP") || !std::strcmp(result,"SEEK_ESTOP") || !std::strcmp(result,"DROP_ESTOP"))) {
        ah_es_retry=true;ah_es_orig=ah.trig;ah_rel.hold();
        serial_printf("AUTOHOME:RETRY_ARMED seq=%lu trig=%s (after the E-stop is reset)\r\n",(unsigned long)ah.seq,r14auto::trigger_name(ah.trig));
    }
    const bool skip=!std::strcmp(result,"SETTING_OFF");
    ah.result=result;ah.axis=axis;ah.state=homed6?AH_DONE:AH_FAIL;ah.t1=now;
    if(homed6)++ah_homed_n; else if(skip)++ah_skipped; else if(std::strncmp(result,"DRY_",4))++ah_refusals;
    // The attempt is over: ah_live back to 0 (now if the store takes it, else at the next rest).
    if(ah_live_nvs){if(ah_rest(p) && p->setting_set && p->setting_set(r14auto::kKeyLive,0))ah_live_nvs=false; else ah_live_clear=true;}
    serial_printf("AUTOHOME:END seq=%lu trig=%s result=%s action=%s axis=%d homed=0x%02x needs_home=%d\r\n",(unsigned long)ah.seq,r14auto::trigger_name(ah.trig),
        result,r14auto::action_name(ah.action),axis,(unsigned)homed,(homed&0x3f)==0x3f?0:1);
}
// One trigger: one attempt (no retry). A trigger while an attempt is in hand is counted and ignored.
void ah_trigger(int trig,uint64_t now,const Model::Inputs& in,const r14::BoardInputs& board,const R14CommissionOps* p) {
    if(ah_busy()){++ah_ignored;serial_printf("AUTOHOME:IGNORED trig=%s state=%s\r\n",r14auto::trigger_name(trig),ah_state_name(ah.state));return;}
    const uint32_t seq=ah.seq+1;ah=AutoRun{};ah.seq=seq;ah.trig=trig;ah.t0=ah.t1=now;ah.dry=ah_dry;
    r14auto::Pre q;q.trigger=trig;q.orig=trig==r14auto::T_RETRY?ah_es_orig:trig;q.s=ah_set;q.guard=trig==r14auto::T_BOOT?ah_guard:nullptr;q.gear=r14gear::now();q.gear_cf=r14gear::confirmed().load();
    q.estop=in.estop;q.alarms=board.alarm_mask;q.homed=homed;
    // 48-gov-b (rig, 2026-12-06): a selected pad set is not "busy". Every game run selects one (COM:PADSEL, the pulse count check)
    // and nothing clears it, so after the first run since boot every power-on trigger ended BOARD_BUSY. The seek and the drop do
    // not use the pad counters (the app's COM:SEEK6 runs with a set selected); only the probes do (COM:PRB ENTER refuses).
    q.idle=(model.phase==Model::OFF || model.phase==Model::FAULT) && ah_rest(p);
    // The trigger's switch off (a blank board, and every board that never set it): recorded quietly (COM:AUTOHOME? result
    // SETTING_OFF, skipped), nothing printed, nothing switched on, nothing stored.
    {const char* w=r14auto::pre_refusal(q);if(w && !std::strcmp(w,"SETTING_OFF")){ah.result="SETTING_OFF";ah.state=AH_FAIL;++ah_skipped;return;}}
    serial_printf("AUTOHOME:TRIGGER seq=%lu trig=%s on_power=%d at_boot=%d rig_load=%s alarms=0x%02x estop=%d phase=%d\r\n",(unsigned long)seq,r14auto::trigger_name(trig),
        ah_set.on_power?1:0,ah_set.at_boot?1:0,r14auto::rig_load_name(ah_set.rig_load),(unsigned)board.alarm_mask,in.estop?1:0,int(model.phase));
    if(const char* why=r14auto::pre_refusal(q)){ah_end(why,-1,now,p);return;}
    ++ah_attempts;
    if(!ah.dry) {
        // Before anything is switched on: the attempt is marked (a restart in it is seen at the next boot: BOOT_GUARD_UNFINISHED),
        // and a boot attempt is marked recent (BOOT_GUARD_RESET for a non-power-on restart within kBootGuardClearUs).
        bool ok=p && p->setting_set && p->setting_set(r14auto::kKeyLive,1);
        if(ok)ah_live_nvs=true;
        if(ok && trig==r14auto::T_BOOT){ok=p->setting_set(r14auto::kKeyBoot,1);if(ok)ah_boot_nvs=true;}
        if(!ok){ah_end("NVS_WRITE",-1,now,p);return;}
    }
    if(!in.power_ok){r14_hardware_field_request(true);ah.field_asked=true;}
    ah.state=AH_FIELD;ah.t1=now;
}
void ah_queue_disarm() {
    if(model.phase!=Model::ARMED)return;
    Request d;d.kind=6;d.token=kAutoToken;d.id=model.arm_id;d.internal=true;d.rx=int64_t(esp_timer_get_time());xQueueSend(requests,&d,0);
}
void autohome_pass(uint64_t now,const Model::Inputs& in,const r14::BoardInputs& board,const R14CommissionOps* p) {
    // Drive power from the alarm lines (or the test hook's mask: the power watch only; every check below reads the real lines).
    const uint8_t lines=ah_sim_on?ah_sim_mask:board.alarm_mask;
    const int ev=ah_pw.step(now,lines);
    // Build 47: the retry of an automatic homing the E-stop aborted, once the E-stop is reset (debounced and settled).
    if(ah_es_retry && !ah_busy()) {
        ah_rel.step(now,in.estop);
        if(ah_rel.settled(now)){ah_es_retry=false;ah_rel.hold();ah_trigger(r14auto::T_RETRY,now,in,board,p);}
    }
    if(ev==r14auto::E_PARTIAL && (ah_set.on_power || ah_set.at_boot))serial_printf("AUTOHOME:POWER event=PARTIAL lines=0x%02x (only some drives on: no automatic homing)\r\n",(unsigned)lines);
    if(ev==r14auto::E_BOOT_ON || ev==r14auto::E_POWER_ON) {
        if(ev==r14auto::E_BOOT_ON?ah_set.at_boot:ah_set.on_power)serial_printf("AUTOHOME:POWER event=%s lines=0x%02x\r\n",r14auto::event_name(ev),(unsigned)lines);
        ah_trigger(ev==r14auto::E_BOOT_ON?r14auto::T_BOOT:r14auto::T_POWER,now,in,board,p);
    }
    // The stores the attempt left to clear: ah_live at its end, ah_boot after kBootGuardClearUs up (both only at rest).
    if(!ah_busy() && ah_rest(p) && p->setting_set) {
        if(ah_live_clear && p->setting_set(r14auto::kKeyLive,0)){ah_live_clear=false;ah_live_nvs=false;}
        if(ah_boot_nvs && now-ah_boot_us>=r14auto::kBootGuardClearUs && p->setting_set(r14auto::kKeyBoot,0))ah_boot_nvs=false;
    }
    switch(ah.state) {
    case AH_FIELD: {
        if(in.estop){ah_end("ESTOP",-1,now,p);break;}
        if(board.alarm_mask&0x3f){ah_end((board.alarm_mask&0x3f)==0x3f?"DRIVES_OFF":"DRIVE_ALARM",-1,now,p);break;}
        if(!in.power_ok || !in.io_ok){ah.good_since=0;if(now-ah.t1>kAhFieldWaitUs)ah_end(in.io_ok?"FIELD_NOT_GOOD":"INPUT_FAULT",-1,now,p);break;}
        if(!ah.good_since)ah.good_since=now;
        if(now-ah.good_since<kAhFieldSettleUs)break;
        // The field is on and good: the sensors read. The board's own checks of the plain request (as COM:SEEK6 63 mode 1 runs
        // them), the 42b start guard of the plain request, the torque history: the decision of the app's decide42.
        r14home::Request6 q;q.mask=63;q.mode=1;q.speed=ah_set.p.speed;q.approach=ah_set.p.approach;q.travel=ah_set.p.travel;
        q.reps=ah_set.p.reps;q.timeout_s=ah_set.p.timeout_s;q.beyond=ah_set.p.far;
        r14auto::Post po;po.rig_load=ah_set.rig_load;po.hall_closed=in.hall_closed;po.torque_off=torque_off;po.off_us=torque_off && now>torque_off_since?now-torque_off_since:0;
        r14home::Params sp[6];int bad=-1;
        po.params_refusal=r14home::make_params6(q,r14gear::now(),r14limit::now_counts(),home_cal,sp,&bad);po.params_axis=bad;
        if(!po.params_refusal) {
            uint8_t refused=0;int32_t need[6]={};int pb=-1;
            po.plan_refusal=r14home::plan_start6(sp,63,in.hall_closed,hints.ram,r14gear::now(),home_cal,&pb,&refused,need);po.plan_axis=pb;
            po.plain_all_u=!po.plan_refusal;
            if(po.plan_refusal) {   // 48-gov-c: which arms, and whether only because their position is not known (the power-on rule)
                po.refused=refused;
                for(int a=0;a<6;++a) {
                    if(!((refused>>a)&1))continue;
                    r14home::Params t=sp[a];
                    if(r14auto::unknown_position(r14home::plan_start(t,((in.hall_closed>>a)&1)!=0,hints.ram[a],r14gear::now(),home_cal.ax[a].set?home_cal.ax[a].offset:0)))po.unknown|=uint8_t(1u<<a);
                }
                po.power_rule=ah.trig==r14auto::T_POWER || (ah.trig==r14auto::T_RETRY && ah_es_orig==r14auto::T_POWER);
            }
            for(int a=0;a<6 && po.plain_all_u;++a)po.plain_all_u=r14home::plan_code(sp[a].plan)=='U';
        }
        const r14auto::Decision d=r14auto::post_decide(po);
        ah.action=d.action;ah.below=d.below;ah.drop_ms=d.drop_ms;
        if(d.rule)serial_printf("AUTOHOME:RULE seq=%lu power_on below=0x%02x travel_md=%ld (position not known: up, bounded by the stored travel)\r\n",(unsigned long)ah.seq,(unsigned)d.below,(long)ah_set.p.travel);
        serial_printf("AUTOHOME:DECIDE seq=%lu action=%s why=%s axis=%d hall=0x%02x torque_off=%d off_ms=%lu plain_u=%d\r\n",(unsigned long)ah.seq,
            r14auto::action_name(d.action),d.why?d.why:"NONE",d.axis,(unsigned)in.hall_closed,po.torque_off?1:0,(unsigned long)(po.off_us/1000),po.plain_all_u?1:0);
        if(d.why){ah_end(d.why,d.axis,now,p);break;}
        if(ah.dry){ah_end(d.action==r14auto::A_PLAIN?"DRY_PLAIN":d.action==r14auto::A_BELOW?"DRY_BELOW":"DRY_DROP",-1,now,p);break;}
        Request a;a.kind=1;a.token=kAutoToken;a.mask=63;a.internal=true;a.rx=int64_t(now);
        Request b;b.kind=2;b.token=kAutoToken;b.internal=true;b.rx=int64_t(now);
        if(xQueueSend(requests,&a,0)!=pdTRUE || xQueueSend(requests,&b,0)!=pdTRUE){ah_end("QUEUE_FULL",-1,now,p);break;}
        ah.state=AH_ARMING;ah.t1=now;
        break;
    }
    case AH_ARMING:
        if(model.phase==Model::ARMED && in.torque && in.pulse) {
            Request c;c.kind=33;c.token=kAutoToken;c.id=model.arm_id;c.count=63;c.op=0;c.cue_what=1;
            c.pose[0]=ah_set.p.speed;c.pose[1]=ah_set.p.approach;c.pose[2]=ah_set.p.travel;c.pose[3]=ah_set.p.reps;c.pose[4]=ah_set.p.timeout_s;
            c.pose[5]=(ah_set.p.far?1:0)|(int32_t(ah.below)<<8);c.mask=0;c.interval=uint32_t(ah.drop_ms);c.internal=true;c.rx=int64_t(now);
            ah.seek_seq0=model.seek6_seq;ah.drop_seq0=drop.seq;ah.refused0=seek6_refused_n;
            if(xQueueSend(requests,&c,0)!=pdTRUE){ah_queue_disarm();ah_end("QUEUE_FULL",-1,now,p);break;}
            ah.state=AH_SEEK;ah.t1=now;
            break;
        }
        if(in.estop){ah_end("ESTOP",-1,now,p);break;}
        if(now-ah.t1>kAhArmUs || (model.phase==Model::FAULT && now-ah.t1>100000)){ah_queue_disarm();ah_end(model.phase==Model::FAULT?model.reason:"ARM_FAILED",-1,now,p);}
        break;
    case AH_SEEK:
        if(ah.action==r14auto::A_DROP) {
            if(drop.seq!=ah.drop_seq0) {
                if(drop.state==D_DONE)ah_end("HOMED",-1,now,p);
                else if(drop.state==D_FAIL)ah_end(drop.result,-1,now,p);
            } else if(seek6_refused_n!=ah.refused0 || now-ah.t1>kAhSeekStartUs){ah_queue_disarm();ah_end(seek6_refused_n!=ah.refused0?seek6_refused_why:"SEEK_NOT_STARTED",-1,now,p);}
            break;
        }
        if(model.seek6_seq!=ah.seek_seq0) {
            if(model.phase!=Model::SEEK6) {
                if(model.seek6_result()==r14home::R_OK && (homed&0x3f)==0x3f)ah_end("HOMED",-1,now,p);
                else ah_end(model.seek6_reason,model.seek6_fault_axis,now,p);
            }
        } else if(seek6_refused_n!=ah.refused0 || now-ah.t1>kAhSeekStartUs){ah_queue_disarm();ah_end(seek6_refused_n!=ah.refused0?seek6_refused_why:"SEEK_NOT_STARTED",-1,now,p);}
        break;
    default:break;
    }
}
void ah_publish(const r14::BoardInputs& board) {
    AhPub q;q.s=ah_set;q.stored=ah_stored;q.state=ah.state;q.trig=ah.trig;q.action=ah.action;q.axis=ah.axis;q.seq=ah.seq;q.result=ah.result;
    q.power=ah_pw.state;q.last_event=ah_pw.last_event;q.lines=ah_sim_on?ah_sim_mask:board.alarm_mask;q.alarms=board.alarm_mask;q.sim=ah_sim_on;q.dry=ah_dry;
    q.armed_watch=ah_pw.armed;q.live_nvs=ah_live_nvs;q.boot_nvs=ah_boot_nvs;q.poweron=ah_poweron;q.guard=ah_guard;
    q.attempts=ah_attempts;q.refusals=ah_refusals;q.homed_n=ah_homed_n;q.skipped=ah_skipped;q.ignored=ah_ignored;q.triggers=ah_pw.triggers;q.partials=ah_pw.partials;q.gear_cf=ah_gear_cf;
    portENTER_CRITICAL(&status_lock);ah_pub=q;portEXIT_CRITICAL(&status_lock);
}
// ---- Build 49: SimTools mode (R14SimTools.h) ----
// st_mode: native (0, the default and every board that never stored st_mode) or simtools (1), NVS st_mode. Native: nothing below
// runs (r14_simtools_rx returns at once, the poll task publishes nothing extra), so a native board is build 48 bit for bit.
// st_recipe: the recipe in force (as read at boot or after COM:SIMTOOLS SAVE); st_stage: the one the app is writing.
// The parser and the runner belong to the console task; st_pub (status_lock) is the poll task's sample the runner reads;
// st_ans (status_lock) the answers (COM:ACCEPT / COM:REJECT) of the requests, newest last, so the runner waits for its own.
std::atomic<int> st_mode{r14st::M_NATIVE};
r14st::Settings st_set;int st_stored=r14st::ST_NONE;
r14st::Recipe st_recipe,st_stage;int st_rstored=r14st::ST_NONE;
r14st::Parser st_parser;r14st::Runner st_runner;
bool st_injecting=false;   // the runner's own command is in hand (not the app's)
struct StPub { int phase=0; bool active=false,ref=false,run_live=false,engine_busy=false,estop=false; uint32_t token=0,arm_id=0; const char* reason="BOOT_LOCKED"; } st_pub;
constexpr int kStAns=16;
r14st::Answer st_ans[kStAns];
std::atomic<uint32_t> st_ans_seq{0};
void st_answer(int kind,bool accepted) {
    portENTER_CRITICAL(&status_lock);
    const uint32_t q=st_ans_seq.load()+1;r14st::Answer& a=st_ans[q%kStAns];a.seq=q;a.kind=kind;a.accepted=accepted;st_ans_seq.store(q);
    portEXIT_CRITICAL(&status_lock);
}
bool st_answer_of(int kind,uint32_t after,bool* accepted) {
    bool found=false;
    portENTER_CRITICAL(&status_lock);
    const uint32_t last=st_ans_seq.load();
    for(uint32_t q=after+1;q<=last && !found;++q){const r14st::Answer& a=st_ans[q%kStAns];if(a.seq==q && a.kind==kind){found=true;*accepted=a.accepted;}}
    portEXIT_CRITICAL(&status_lock);
    return found;
}
void publish(const Model::Inputs& in) {
    phase.store(model.phase);referenced.store(model.referenced);
    StatusPub s;
    s.token=model.token;s.arm_id=model.arm_id;s.pos=in.position;s.target=in.target;s.pad=in.pad_count;
    s.goal=model.track_goal;s.span=in.span;s.perr=in.pad_error;s.mask=model.mask;s.reason=model.reason;
    s.phase=model.phase;s.ref=model.referenced;s.away=model.away;s.exact=in.exact && !model.inexact;
    s.us=sample_at;s.peak=pad_peak;
    s.burst.n=model.burst_n;s.burst.last=model.burst_last;s.burst.dir=model.burst_dir;s.burst.book=book0.load();
    s.burst.reps=model.burst_reps;s.burst.done=model.burst_done;s.burst.bad=model.burst_bad;s.burst.sym=model.burst_sym;
    s.burst.stage=model.burst_stage;s.burst.alt=model.burst_alt;s.burst.relead=model.burst_relead;s.burst.hold=model.burst_hold_ms;
    PadsPub q;q.set=pad_set;q.axes=in.pad_axes|1;q.us=sample_at;
    q.pos[0]=in.position;q.pin[0]=in.pad_count;q.perr[0]=in.pad_error;q.peak[0]=pad_peak.perr;q.peak_us[0]=pad_peak.perr?pad_peak.perr_us:0;
    q.diff[0]=in.pad_count==INT32_MAX?0:int32_t(int64_t(in.pad_count)-in.position);
    for(int i=1;i<6;++i) if((in.pad_axes>>i)&1) {q.pos[i]=pad_pos[i];q.pin[i]=pad_pin[i];q.diff[i]=in.pad_diff[i];q.perr[i]=in.pad_err[i];q.peak[i]=pads_peak[i];q.peak_us[i]=pads_peak_us[i];}
    portENTER_CRITICAL(&status_lock);status_pub=s;rate_pub=rate_limit;pads_pub=q;pad_rec_pub=pad_rec;portEXIT_CRITICAL(&status_lock);
    hall_pub.store(in.hall_closed);homed_pub.store(homed);
    // Only while a seek runs and once at its end: a game run after homing publishes what build 36 does.
    if(model.seek_seq && (model.phase==Model::SEEK || seek_end_said!=model.seek_seq))publish_seek(in);
    // Build 39: the same for a six-axis seek.
    if(model.seek6_seq && (model.phase==Model::SEEK6 || seek6_end_said!=model.seek6_seq))publish_seek6(in);
    if(cal_dirty){CalPub c;c.cal=home_cal;c.nvs=home_nvs;c.stored=home_stored;portENTER_CRITICAL(&status_lock);cal_pub=c;portEXIT_CRITICAL(&status_lock);cal_dirty=false;}
    for(int i=0;i<6;++i){pub_pos[i].store(now_pos[i]);pub_tgt[i].store(now_tgt[i]);pub_stop[i].store(stop_pos[i]);pub_unc[i].store(unc[i]);}
    away.store(model.away);exact.store(in.exact && !model.inexact);
    // Build 42: the hints and the torque-off dwell for COM:HINT? / COM:HOME?.
    {
        HintPub h;const uint64_t t=esp_timer_get_time();
        for(int i=0;i<6;++i){h.ram[i]=hints.ram[i];h.nvs[i]=hints.nvs[i];h.off[i]=home_cal.ax[i].set?home_cal.ax[i].offset:0;h.plan[i]=last_plan[i];}
        h.moving=hints.moving;h.stored=hints.stored;h.writes=hints.writes;h.fails=hints.fails;h.saves=hints.saves;h.marks=hints.marks;
        h.gear=r14gear::now();h.refusal=last_refusal;h.refused=last_refused;
        h.torque_off=torque_off;h.torque_ever_on=torque_ever_on;h.torque_off_us=torque_off&&t>torque_off_since?t-torque_off_since:0;h.torque_last_off_us=torque_last_off_us;
        portENTER_CRITICAL(&status_lock);hint_pub=h;portEXIT_CRITICAL(&status_lock);
    }
    // Build 42b: the torque-drop homing.
    {
        DropPub d;d.seq=drop.seq;d.state=drop.state;d.result=drop.result;d.reason=model.reason;d.dwell_ms=int32_t(drop.dwell_us/1000);
        d.off_ms=uint32_t(drop.off_us/1000);d.closed=drop.closed;d.open=drop.open;d.torque=in.torque;
        portENTER_CRITICAL(&status_lock);drop_pub=d;portEXIT_CRITICAL(&status_lock);
    }
    // Build 49: the SimTools runner's sample of the board (SimTools mode only).
    if(st_mode.load()==r14st::M_SIMTOOLS) {
        StPub q;q.phase=model.phase;q.active=model.active();q.ref=model.referenced;q.token=model.token;q.arm_id=model.arm_id;q.reason=model.reason;
        q.run_live=model.phase==Model::STREAM && model.stream_live;q.estop=in.estop;
        q.engine_busy=r14_stream_m0_state()!=0 || probe_hold.load() || drop_busy();
        portENTER_CRITICAL(&status_lock);st_pub=q;portEXIT_CRITICAL(&status_lock);
    }
}
// Peak hold of the pad error on one sample of a run (tracking or parking).
void hold_peak(const Model::Inputs& in) {
    if(model.phase!=Model::TRACKING && model.phase!=Model::PARKING)return;
    if(in.pad_count==INT32_MAX){++pad_peak.bad;return;}
    const int64_t d=int64_t(in.pad_count)-in.position;
    pad_peak.hold(in.pad_error,d>INT32_MAX?INT32_MAX:d<-INT32_MAX?-INT32_MAX:int32_t(d),sample_at);
    for(int i=1;i<6;++i) if(((in.pad_axes>>i)&1) && in.pad_err[i]>pads_peak[i]){pads_peak[i]=in.pad_err[i];pads_peak_us[i]=sample_at;}
}
// The record of a stop by a pad mismatch: taken after the stop (the gate closes first), from
// the sample the model judged. Only the first since the reference is kept.
// Axis 0: its pad reasons, a count mismatch at rest, and the count mismatches of a burst run
// (BURST_COUNT_MISMATCH: the sample predates the burst, so the pin count recorded is that
// sample's plus what the burst counted; nothing of it was booked).
void pad_record(const Model::Inputs& in,int before,int64_t at) {
    if(pad_rec.axis>=0)return;
    const bool fired=!std::strcmp(model.reason,"BURST_COUNT_MISMATCH");
    const int64_t d0=int64_t(in.pad_count)+(fired?model.burst_last:0)-in.position;
    const int axis=model.pad_axis>0?model.pad_axis:
        (std::strstr(model.reason,"PAD") || (!std::strcmp(model.reason,"COUNT_OR_TARGET_MISMATCH") && (d0>1 || d0 < -1)) ||
         (!std::strncmp(model.reason,"BURST_",6) && std::strstr(model.reason,"MISMATCH")))?0:-1;
    if(axis<0)return;
    PadRec r;r.axis=axis;r.phase=before;r.set=pad_set;r.us=at;r.arm_id=model.arm_id;r.reason=model.reason;
    if(axis){r.pos=pad_pos[axis];r.pin=pad_pin[axis];r.diff=in.pad_diff[axis];r.perr=in.pad_err[axis];}
    else {r.pos=in.position;r.pin=fired?in.pad_count+model.burst_last:in.pad_count;r.diff=d0>INT32_MAX?INT32_MAX:d0<-INT32_MAX?-INT32_MAX:int32_t(d0);r.perr=in.pad_error;}
    portENTER_CRITICAL(&track_lock);r.eng=pose_pub.eng;r.g=pose_pub.g;r.b=pose_pub.b;portEXIT_CRITICAL(&track_lock);
    auto p=ops.load();
    uint32_t s[32]={};p->engine_stats(s,false);
    r.isr_max=s[2];r.resync=s[11];r.skip_max=s[12];r.band_skip=s[13];r.late_max=s[20];r.late_min=s[21];r.unsure=s[29];
    // Ticks that came one or more periods late (COM:ENGL? late1..late7).
    for(uint32_t i=1;i<8;++i)r.late_ticks+=p->engine_hist(3,i,0);
    pad_rec=r;
}
// Build 28: STREAM:END6, the books of a LIVE6 run that ended, after STREAM:END (which stays for
// axis 0). x: a lane not pin-counted in this run (no pin, no diff). From tick6 (poll task).
// Longest line (REASONED): counts within +-29000 and diffs within +-58000 are 6 to 7 characters
// each, about 330 characters in all; the line buffer is 448 (wide_printf), so nothing is cut.
void live6_end_line(uint32_t seq,const char* end) {
    const R14Live6Result& t=tick6;
    char pin[96],diff[96],booked[96];size_t a=0,b=0,c=0;
    for(int i=0;i<6;++i) {
        const char* sep=i?",":"";
        c+=size_t(snprintf(booked+c,sizeof(booked)-c,"%s%ld",sep,(long)t.linked[i]));
        if((t.counted>>i)&1) {
            a+=size_t(snprintf(pin+a,sizeof(pin)-a,"%s%ld",sep,(long)t.pin[i]));
            b+=size_t(snprintf(diff+b,sizeof(diff)-b,"%s%ld",sep,(long)(t.linked[i]-t.pin[i])));
        } else {
            a+=size_t(snprintf(pin+a,sizeof(pin)-a,"%sx",sep));
            b+=size_t(snprintf(diff+b,sizeof(diff)-b,"%sx",sep));
        }
    }
    wide_printf("STREAM:END6 seq=%lu axes=%lu counted=0x%02lx booked=%s pin=%s diff=%s end=%s reason=%s open=%d,%d fault_axis=%d"
        " div=%ld,%lu,%lu,%d gen_max_us=%lu hold_max_us=%lu canary=%d,%d,%d,%d,%lu css=%d,%lu,%lu,%lu,%lu,%ld\r\n",
        (unsigned long)seq,(unsigned long)t.axes,(unsigned long)t.counted,booked,pin,diff,end,model.reason,t.open_step,t.open_detail,t.fault_axis,
        (long)t.div_peak,(unsigned long)t.div_over,(unsigned long)t.div_hits,t.div_end?1:0,(unsigned long)t.gen_max_us,(unsigned long)t.hold_max_us,
        t.can_lane,t.can_mode,t.can_done?1:0,t.can_sign,(unsigned long)t.can_block,
        // build 31css: css on, blocks under it, of them scaled (s < 1), held (s = 0), forced (a lane off the line), smallest s permille
        t.css,(unsigned long)t.css_blocks,(unsigned long)t.css_scaled,(unsigned long)t.css_hold,(unsigned long)t.css_forced,(long)t.css_min_pm);
}
// ---- Build 47: the E-stop pause on the board (the model: R14CommissionModel.h stream_pause / pause_tick / reref_tick) ----
struct EsPub {
    int phase=0,stage=0,sub=0,next=0;bool paused=false,booked=false;const char* wait="NONE";const char* last_end="NONE";const char* reason="NONE";
    uint32_t pauses=0,resumes=0,rerefs=0,frames=0,frames_run=0,events=0,pauses_ref=0;
    int32_t acc[6]={},est_sum[6]={},last_est[6]={},last_half[6]={},sbase[6]={},shift[6]={};int32_t acc_md=0;
    uint32_t amb_blocks=0,tail_blocks=0;int64_t last_t_ok=0,last_t_stop=0,last_lead=0;bool last_pad=false,last_have=false;uint64_t last_us=0;
    r14pause::Settings set;int stored=0;int sim=-1;const char* rr_reason="NONE";uint32_t rr_seq=0;int rr_fault_axis=-1;bool retry=false;
    // Build 47c: the fast re-reference.
    r14fast::Settings ef;int ef_stored=0;const char* fr_phase="NONE";const char* ff_reason="NONE";const char* fr_result="NONE";int ff_fault_axis=-1;
    uint32_t fastrefs=0,falls=0,presses=0,ff_seq=0;int32_t fr_err[6]={},fr_acc[6]={},fr_margin[6]={};int32_t fr_ms=-1,fr_rel_ms=-1,rel_ms=-1;
} es_pub;
// Build 47c: the phase of the fast re-reference in hand (the arm furthest behind): PLAN, MOVE (to the approach start, through the zone
// when it was met on the way down), CHECK (at the approach start: no magnet), APPROACH (slow, up across the lower edge), END, STOPPING
// (an arm failed: every arm decelerates, then the build-47 path); NONE out of it.
const char* fr_phase_now() {
    if(!(model.phase==Model::STREAM && model.stream_stage==Model::S_FAST))return "NONE";
    if(!model.ff_on)return "PLAN";
    if(model.ff_failing)return "STOPPING";
    int lo=99;
    for(int a=0;a<6;++a) {
        if(!((model.stream_axes>>a)&1))continue;
        const int s=model.ff[a].stage;
        const int r=s==r14fast::IDLE?0:(s==r14fast::DOWN || s==r14fast::UP_TO_P)?1:s==r14fast::CHECK?2:(s==r14fast::APPROACH || s==r14fast::STOPN || s==r14fast::BACK)?3:4;
        if(r<lo)lo=r;
    }
    static const char* const n[5]={"PLAN","MOVE","CHECK","APPROACH","END"};
    return lo<5?n[lo]:"END";
}
int32_t es_acc_md(){return es_books.max_md(r14pause::ppd_milli(r14gear::now()));}
void es_publish() {
    EsPub q;q.phase=int(model.phase);q.stage=int(model.stream_stage);q.paused=model.stream_paused();q.booked=model.es_booked;
    q.sub=model.es_sub();q.next=model.es_next;q.wait=model.es_wait;q.last_end=es_last_end;q.reason=model.reason;
    q.pauses=model.es_pauses;q.resumes=model.es_resumes;q.rerefs=model.es_rerefs;q.frames=es_frames;q.frames_run=es_frames_run;
    q.events=es_books.events;q.pauses_ref=es_books.pauses_ref;q.acc_md=es_acc_md();
    for(int a=0;a<6;++a){q.acc[a]=es_books.acc[a];q.est_sum[a]=es_books.est_sum[a];q.last_est[a]=es_last_est[a];q.last_half[a]=es_last_half[a];
                         q.sbase[a]=es_sb(a);q.shift[a]=pad_shift[a];}
    q.amb_blocks=es_last.blocks_amb;q.tail_blocks=es_last.blocks_tail;q.last_t_ok=es_last.t_ok;q.last_t_stop=es_last.t_stop;q.last_lead=es_last.lead;
    q.last_pad=es_last_pad;q.last_have=es_last.have;q.last_us=es_last_us;
    q.set=es_set;q.stored=es_stored;q.sim=es_sim.load();q.rr_reason=model.rr_reason;q.rr_seq=model.rr_seq;q.rr_fault_axis=model.rr_fault_axis;q.retry=ah_es_retry;
    q.ef=ef_set;q.ef_stored=ef_stored;q.fr_phase=fr_phase_now();q.ff_reason=model.ff_reason;q.fr_result=fr_result;q.ff_fault_axis=model.ff_fault_axis;   // build 47c
    q.fastrefs=model.es_fastrefs;q.falls=model.es_fast_falls;q.presses=model.es_fast_presses;q.ff_seq=model.ff_seq;q.fr_ms=fr_ms;q.fr_rel_ms=fr_rel_ms;q.rel_ms=es_rel_ms;
    for(int a=0;a<6;++a){q.fr_err[a]=fr_err[a];q.fr_acc[a]=fr_acc[a];q.fr_margin[a]=fr_margin[a];}
    portENTER_CRITICAL(&status_lock);es_pub=q;portEXIT_CRITICAL(&status_lock);
}
// The pause begins (ESTOP_PAUSE): the gate inhibited, the stream's permission off (its service makes the hard stop within
// 250 us, if its own rule has not already), the pose and cue stages of the session off; frames of the run are ignored from
// here (counted). The run, its arm, its reference and its profile binding stand.
void es_enter_pause() {
    inhibit();r14_stream_m0_permit(false);
    track_off();stream=0;live_first=false;live_run.fetch_add(1);
    if(r14_stream_m0_state()!=0){model.es_booked=false;model.es_at=uint64_t(esp_timer_get_time());}
    serial_printf("ESTOP:PAUSE pauses=%lu stage=%d wait=%s engine=%d mode=%s\r\n",(unsigned long)model.es_pauses,int(model.stream_stage),model.es_wait,
        r14_stream_m0_state(),r14pause::mode_name(es_set.mode));
}
// The engine's end of a paused session is booked: the counts it linked (book0 / bookn hold es_sbase + linked), less what the
// closed gate held back (the cut's est per axis, also taken off the pads: pad_shift), the bound added to the books.
void es_book(uint64_t now) {
    auto p=ops.load();
    // Build 47b: worked backward from the engine's schedule, with D (es_gate_us) as calibrated.
    const r14pause::Cut c=r14pause::cut_of(tick6.es,es_set.gate);
    int32_t est[6]={},half[6]={};
    if(c.have)for(int a=0;a<6;++a)if((model.stream_axes>>a)&1){est[a]=c.est(a);half[a]=c.half(a);}
    for(int a=0;a<6;++a) {
        if(!est[a])continue;
        if(a==0)book0.fetch_sub(est[0]); else bookn[a].fetch_sub(est[a]);
        pad_shift[a]+=est[a];
    }
    if(c.have)es_books.add(c); else {++es_books.pauses_ref;++es_books.events;}
    for(int i=0;i<6;++i){stop_pos[i]=p?p->position(i):0;es_last_est[i]=est[i];es_last_half[i]=half[i];}
    es_last=c;es_last_pad=tick6.es_pad;es_last_us=now;
    model.stream_pause_booked();
    wide_printf("ESTOP:CUT pauses=%lu have=%d pad=%d edge=%d gate_us=%ld edge_to_stop_us=%ld lead_us=%ld window_us=%ld split=%lu amb_blocks=%lu tail_blocks=%lu est=%ld,%ld,%ld,%ld,%ld,%ld half=%ld,%ld,%ld,%ld,%ld,%ld"
        " pos=%ld,%ld,%ld,%ld,%ld,%ld acc_md=%ld pauses_ref=%lu\r\n",(unsigned long)model.es_pauses,c.have?1:0,tick6.es_pad?1:0,c.have_edge?1:0,(long)(c.gate==r14pause::kGateUnset?-99999:c.gate),
        (long)(c.have_edge?c.t_stop-c.t_edge:-1),(long)c.lead,(long)(c.hi()-c.lo()),(unsigned long)c.blocks_split,
        (unsigned long)c.blocks_amb,(unsigned long)c.blocks_tail,(long)est[0],(long)est[1],(long)est[2],(long)est[3],(long)est[4],(long)est[5],
        (long)half[0],(long)half[1],(long)half[2],(long)half[3],(long)half[4],(long)half[5],
        (long)stop_pos[0],(long)stop_pos[1],(long)stop_pos[2],(long)stop_pos[3],(long)stop_pos[4],(long)stop_pos[5],(long)es_acc_md(),(unsigned long)es_books.pauses_ref);
}
// STREAM_REOPEN: a new engine session of the run at the counts held (the engine books from 0 at every open: es_sbase is
// added to what it links and taken off what it is given). The pose stage restarts there, held (HOLD at the counts, silence
// from now); the first good frames of the game ramp it in by the stage's own ease (in_ms, as a rejoin). The cue stage starts
// again with the next frame (as at a run's first frame). False: the session did not start (the caller returns to the pause).
bool es_reopen(uint64_t now) {
    auto p=ops.load();if(!p)return false;
    const r14m0::LiveParams lp=m0_pub.lp;const bool dry=model.stream_dry;
    p->stop();
    int32_t sb[6];for(int i=0;i<6;++i)sb[i]=p->position(i);
    portENTER_CRITICAL(&es_lock);std::memcpy(es_sbase,sb,sizeof(sb));portEXIT_CRITICAL(&es_lock);
    track_off();cap_on.store(false);cap_count.store(0);
    r14_stream_m0_lend(cap,sizeof(cap));
    r14_stream_m0_permit(true);
    uint32_t st[32]={};p->engine_stats(st,false);
    M0Pub m=m0_pub;m.have=false;m.r=R14StreamM0Result();m.end="RUNNING";
    m.start=r14_stream_live6_start(lp,dry,model.stream_counted,st[15]);
    bool up=m.start==0;
    if(up) {
        live_lt_puts.store(0);live_lt_refused.store(0);live_pose_puts.store(0);live_pose_refused.store(0);
        live_win.store(lp.win);
        live_first=lp.src==1;
        live_run.fetch_add(1);xQueueReset(cue_q);
        portENTER_CRITICAL(&track_lock);const r14::CueTune ctn=cue_tune;portEXIT_CRITICAL(&track_lock);
        const bool tick=lp.src==1 && ctn.ticked();
        if(tick) {
            portENTER_CRITICAL(&track_lock);tick_ring.clear();tick_play.start();tick_play_on=ctn.mode==r14::CueTune::kModePlay;tick_pub=TickPub{};tick_pub.run=live_run.load();tick_pub.tick_hz=ctn.tick_hz;tick_setup.run=0;portEXIT_CRITICAL(&track_lock);
            portENTER_CRITICAL(&track_lock);tick_poll_have=false;tick_poll_last_n=0;tick_poll_last_rx=0;tick_in=TickIntake{};portEXIT_CRITICAL(&track_lock);tick_fed_applied=0;tick_queued.store(0);tick_first_wait.store(false);
        }
        r14::PoseTune t=tune;if(const int32_t w=lp.win)t.window=w;
        if(tick){t.interp=false;t.div=r14::fixtick::kPoseDiv;}
        portENTER_CRITICAL(&track_lock);
        pose_live=lp.src==1;pose_live6=lp.src==1;
        pose_tune=t;pose_mask=model.mask;pose_reset=true;pose_pub=PosePub{};std::memcpy(pose_base,sb,sizeof(pose_base));pose_on=lp.src==1;
        portEXIT_CRITICAL(&track_lock);
        es_pose_hold.store(lp.src==1);
        pose_live_a.store(lp.src==1 && pose_task_h!=nullptr);
        if(tick && !tick_start(ctn.tick_hz))up=false;
    }
    portENTER_CRITICAL(&status_lock);m0_pub=m;portEXIT_CRITICAL(&status_lock);
    serial_printf("ESTOP:REOPEN ok=%d start=%d base=%ld,%ld,%ld,%ld,%ld,%ld next=%s\r\n",up?1:0,m.start,(long)sb[0],(long)sb[1],(long)sb[2],(long)sb[3],(long)sb[4],(long)sb[5],
        r14pause::next_name(model.es_next));
    if(!up){r14_stream_m0_permit(false);track_off();}
    (void)now;
    return up;
}
// REREF_PLAN: the re-reference seek of all six from home (after the walk home), as an automatic homing plans its plain
// seek: mode 1 with the board's homing parameters (COM:AUTOHOME PARAMS; none stored: the owner's defaults), the build-42b
// start guard (Hall bits, hints, calibration: never down by more than 10 deg). Refused: a fault (the reference dropped).
void es_reref_plan(uint64_t now,const Model::Inputs& in) {
    r14home::Request6 q;q.mask=model.stream_axes;q.mode=1;
    const r14auto::Params hp=ah_set.have_params?ah_set.p:r14auto::Params{};
    q.speed=hp.speed;q.approach=hp.approach;q.travel=hp.travel;q.reps=hp.reps;q.timeout_s=hp.timeout_s;q.beyond=hp.far;
    r14home::Params sp[6];int bad=-1;uint8_t refused=0;int32_t need[6]={};
    const char* why=r14home::make_params6(q,r14gear::now(),r14limit::now_counts(),home_cal,sp,&bad);
    if(!why)why=r14home::plan_start6(sp,uint8_t(q.mask),in.hall_closed,hints.ram,r14gear::now(),home_cal,&bad,&refused,need);
    if(!why && !model.stream_reref_start(sp,now))why="REREF_START_REFUSED";
    if(!why)ref_approach_mdps=q.approach;   // build 47c
    char plan[8]={};for(int a=0;a<6;++a)plan[a]=((q.mask>>a)&1)?r14home::plan_code(sp[a].plan):'-';
    serial_printf("ESTOP:REREF start ok=%d why=%s axis=%d plan=%s hall=0x%02x acc_md=%ld pauses_ref=%lu\r\n",why?0:1,why?why:"NONE",bad,plan,
        (unsigned)in.hall_closed,(long)es_acc_md(),(unsigned long)es_books.pauses_ref);
    if(why){model.stream_reref_refused(why);stopped(true);es_last_end="REREF_REFUSED";}
}
// REREF_DONE: every axis at its edge + offset, exact against its pads: re-zeroed there as a SEEK6 rebase (homed, nothing
// held back, the bound and the count of pauses cleared), then a new session at home.
void es_reref_rebase(uint64_t now) {
    auto p=ops.load();
    bool ok=p && model.phase==Model::STREAM && model.stream_stage==Model::S_REREF;
    if(ok)p->stop();
    const uint8_t m=model.stream_axes;
    // Build 47b: what the re-reference found: the believed count of every axis at the true home (edge + offset) is the error the
    // pauses since the reference left (believed - true), against their accumulated bound. COM:ESTOP CAL solves D from it.
    if(ok) {
        int32_t err[6]={};for(int a=0;a<6;++a)if((m>>a)&1)err[a]=p->position(a);
        wide_printf("ESTOP:REREF err=%ld,%ld,%ld,%ld,%ld,%ld acc=%ld,%ld,%ld,%ld,%ld,%ld pauses_ref=%lu edges=%lu gate_us=%ld\r\n",
            (long)err[0],(long)err[1],(long)err[2],(long)err[3],(long)err[4],(long)err[5],(long)es_books.acc[0],(long)es_books.acc[1],(long)es_books.acc[2],
            (long)es_books.acc[3],(long)es_books.acc[4],(long)es_books.acc[5],(unsigned long)es_books.pauses_ref,(unsigned long)es_books.edges,
            (long)(es_set.gate==r14pause::kGateUnset?-99999:es_set.gate));
        if(es_cal_pending) {
            es_cal_pending=false;
            const r14pause::Cal r=r14pause::calibrate(es_books,err);
            bool stored=false;
            if(r.ok){r14pause::Settings s=es_set;s.gate=int32_t(r.d);if(r14pause::save(p->setting_set,s)){es_set=s;es_stored=r14pause::ST_OK;stored=true;}}
            serial_printf("ESTOP:CAL ok=%d why=%s d_us=%ld spread_us=%ld axes=%d s2=%lld stored=%d gate_us=%ld\r\n",r.ok?1:0,r.why,(long)r.d,(long)r.spread,r.axes,
                (long long)r.s2,stored?1:0,(long)(es_set.gate==r14pause::kGateUnset?-99999:es_set.gate));
        }
    }
    for(int a=0;a<6 && ok;++a) {
        if(!((m>>a)&1))continue;
        p->reset_axis(a);if(a==0)p->reset_axis0();
        if(a==0)ok=pcnt_unit_clear_count(counter)==ESP_OK;
        for(const auto& sl:pad_slot)if(sl.unit && sl.axis==a && pcnt_unit_clear_count(sl.unit)!=ESP_OK)ok=false;
        ok=ok && p->position(a)==0 && p->target(a)==0;
        stop_pos[a]=0;unc[a]=0;doubt[a]=0;pad_shift[a]=0;es_books.clear_axis(a);
    }
    if(ok && (m&0x3f)==0x3f)es_books.edges=0;
    if(!ok){model.fault("REREF_REBASE_FAILED");stopped(true);es_last_end="REREF_FAILED";return;}
    if((m&0x3f)==0x3f)es_books.pauses_ref=0;
    homed|=m;
    model.stream_reref_rebased(now);
    es_last_end="REREF";
    serial_printf("ESTOP:REREF done homed=0x%02x\r\n",(unsigned)homed);
    if(!es_reopen(now)){model.es_back(now,"OPEN_FAILED");es_enter_pause();}
}
// ---- Build 47c: the fast re-reference (R14FastRef.h; the model: stream_fast_start / fast_tick / stream_fast_rebased) ----
void apply(Model::Action action,bool hard=false);
// FAST_PLAN: all six arms planned from the counts held, the calibration, the accumulated bound and the settings; engine 0 started.
// Any refusal: the build-47 path (walk home, the 42b-guarded seek) with its own rules, the reason printed.
void es_fast_plan(uint64_t now,const Model::Inputs& in) {
    auto p=ops.load();
    const uint8_t m=model.stream_axes;
    const r14auto::Params hp=ah_set.have_params?ah_set.p:r14auto::Params{};
    const int32_t appr=ref_approach_mdps>0?ref_approach_mdps:hp.approach;   // the edge at the speed the reference was taken with
    r14fast::Plan pl[6];const char* why=nullptr;int bad=-1;bool running=false;
    if(!p)why="FAST_NO_ENGINE";
    else if((m&0x3f)!=0x3f)why="FAST_NOT_SIX";
    for(int a=0;a<6 && !why;++a){why=r14fast::plan_axis(pl[a],a,in.pos6[a],home_cal,r14gear::now(),es_books.acc[a],ef_set,appr);if(why)bad=a;}
    if(!why) {
        hints.before_motion(p->setting_set);   // build 42: the axes leave a saved rest (the engine still stopped)
        if(!p->resume())why="FAST_ENGINE";
        else if(!model.stream_fast_start(pl,now)){why="FAST_START_REFUSED";running=true;}
    }
    wide_printf("ESTOP:FASTREF start ok=%d why=%s axis=%d acc=%ld,%ld,%ld,%ld,%ld,%ld margin=%ld,%ld,%ld,%ld,%ld,%ld start=%ld,%ld,%ld,%ld,%ld,%ld dn_worst=%ld,%ld,%ld,%ld,%ld,%ld"
        " hall=0x%02x way=%s appr=%ld\r\n",why?0:1,why?why:"NONE",bad,(long)es_books.acc[0],(long)es_books.acc[1],(long)es_books.acc[2],(long)es_books.acc[3],(long)es_books.acc[4],(long)es_books.acc[5],
        (long)pl[0].margin,(long)pl[1].margin,(long)pl[2].margin,(long)pl[3].margin,(long)pl[4].margin,(long)pl[5].margin,
        (long)in.pos6[0],(long)in.pos6[1],(long)in.pos6[2],(long)in.pos6[3],(long)in.pos6[4],(long)in.pos6[5],
        (long)pl[0].dn_worst,(long)pl[1].dn_worst,(long)pl[2].dn_worst,(long)pl[3].dn_worst,(long)pl[4].dn_worst,(long)pl[5].dn_worst,(unsigned)in.hall_closed,r14fast::way_name(ef_set.way),(long)appr);
    if(why) {
        fr_result=why;
        serial_printf("ESTOP:FASTREF fallback why=%s axis=%d to=REREF\r\n",why,bad);
        apply(model.stream_fast_fallback(now,in,why,running),false);
    }
}
// FAST_DONE: every arm took its lower edge from below and rests at the end of its approach: its count becomes (pos - edge) - offset
// (home = lower edge + offset), exact against its pads (the engine's raw count 0 and the book the new count, as at the end of a
// stream session; the pads cleared and pad_shift = -count). Homed, the bound and the pauses cleared, a new session there.
void es_fast_rebase(uint64_t now) {
    auto p=ops.load();
    bool ok=p && model.phase==Model::STREAM && model.stream_stage==Model::S_FAST;
    if(ok)p->stop();
    const uint8_t m=model.stream_axes;int32_t v[6]={};
    if(ok) {
        for(int a=0;a<6;++a) {
            if(!((m>>a)&1)){fr_err[a]=fr_acc[a]=fr_margin[a]=fr_spread[a]=0;continue;}
            v[a]=model.ff[a].rebased(p->position(a));fr_err[a]=model.ff[a].err();fr_acc[a]=es_books.acc[a];fr_margin[a]=model.ff[a].p.margin;fr_spread[a]=model.ff[a].spread;
        }
        fr_ms=int32_t((model.ff_t_done-model.ff_t0)/1000);
        wide_printf("ESTOP:FASTREF err=%ld,%ld,%ld,%ld,%ld,%ld acc=%ld,%ld,%ld,%ld,%ld,%ld margin=%ld,%ld,%ld,%ld,%ld,%ld count=%ld,%ld,%ld,%ld,%ld,%ld ms=%ld pauses_ref=%lu\r\n",
            (long)fr_err[0],(long)fr_err[1],(long)fr_err[2],(long)fr_err[3],(long)fr_err[4],(long)fr_err[5],(long)fr_acc[0],(long)fr_acc[1],(long)fr_acc[2],(long)fr_acc[3],(long)fr_acc[4],(long)fr_acc[5],
            (long)fr_margin[0],(long)fr_margin[1],(long)fr_margin[2],(long)fr_margin[3],(long)fr_margin[4],(long)fr_margin[5],
            (long)v[0],(long)v[1],(long)v[2],(long)v[3],(long)v[4],(long)v[5],(long)fr_ms,(unsigned long)es_books.pauses_ref);
    }
    for(int a=0;a<6 && ok;++a) {
        if(!((m>>a)&1))continue;
        p->reset_axis(a);if(a==0)p->reset_axis0();
        if(a==0)book0.store(v[0]); else bookn[a].store(v[a]);
        if(a==0)ok=pcnt_unit_clear_count(counter)==ESP_OK;
        for(const auto& sl:pad_slot)if(sl.unit && sl.axis==a && pcnt_unit_clear_count(sl.unit)!=ESP_OK)ok=false;
        pad_shift[a]=-v[a];
        ok=ok && p->position(a)==v[a] && p->target(a)==v[a];
        stop_pos[a]=v[a];unc[a]=0;doubt[a]=0;es_books.clear_axis(a);
    }
    if(ok && (m&0x3f)==0x3f){es_books.edges=0;es_books.pauses_ref=0;es_books.nrec=0;}
    if(!ok){model.fault("FASTREF_REBASE_FAILED");stopped(true);es_last_end="FASTREF_FAILED";fr_result="REBASE_FAILED";return;}
    homed|=m;
    model.stream_fast_rebased(now,v);
    es_last_end="FASTREF";fr_result="OK";
    serial_printf("ESTOP:FASTREF done homed=0x%02x ms=%ld\r\n",(unsigned)homed,(long)fr_ms);
    if(!es_reopen(now)){model.es_back(now,"OPEN_FAILED");es_enter_pause();}
}
// FAST_PAUSE: the E-stop pressed during the fast re-reference. The gate is shut by hardware; the board inhibits too, stops engine 0
// and books, per arm, the pulses the gate may have held back: its speed x (the gate's lead + two poll passes + 1 ms). The counts
// hold (the pause rules watch them); after the next reset the re-reference starts again from them, its margin grown by that bound.
void es_fast_paused(uint64_t now) {
    auto p=ops.load();
    inhibit();r14_stream_m0_permit(false);
    if(p)p->stop();
    const uint64_t pass=es_prev_pass && now>es_prev_pass?now-es_prev_pass:5000;
    const uint64_t window=uint64_t(r14pause::kGateLeadUs)+2*(pass<1000?1000:pass)+1000;
    int32_t half[6]={};
    for(int a=0;a<6;++a) {
        if(!((model.stream_axes>>a)&1))continue;
        half[a]=r14fast::press_bound(model.ff[a].speed_cps(),window);
        const int64_t s=int64_t(es_books.acc[a])+half[a];es_books.acc[a]=s>INT32_MAX?INT32_MAX:int32_t(s);
    }
    ++es_books.pauses_ref;++es_books.events;
    for(int i=0;i<6;++i){stop_pos[i]=p?p->position(i):0;es_last_est[i]=0;es_last_half[i]=half[i];}
    es_last=r14pause::Cut{};es_last_pad=false;es_last_us=now;fr_result="ESTOP_PRESSED";
    model.stream_pause_booked();
    wide_printf("ESTOP:FASTREF paused half=%ld,%ld,%ld,%ld,%ld,%ld window_us=%lu pos=%ld,%ld,%ld,%ld,%ld,%ld acc_md=%ld\r\n",(long)half[0],(long)half[1],(long)half[2],
        (long)half[3],(long)half[4],(long)half[5],(unsigned long)window,(long)stop_pos[0],(long)stop_pos[1],(long)stop_pos[2],(long)stop_pos[3],(long)stop_pos[4],(long)stop_pos[5],(long)es_acc_md());
}
// hard: how a STOP action is carried out (see stopped()).
void apply(Model::Action action,bool hard) {
    auto p=ops.load();if(!p)return;
    bool ok=true;
    switch(action) {
    case Model::TORQUE:ok=r14_hardware_torque_clock();break;
    case Model::INHIBIT_RELEASE:
        portENTER_CRITICAL(&permission_lock);
        if(!abort_requested.load())gpio_set_level(GPIO_NUM_47,0);
        portEXIT_CRITICAL(&permission_lock);break;
    case Model::ARM_EDGE:
        portENTER_CRITICAL(&permission_lock);
        if(!abort_requested.load()) {
            gpio_set_level(GPIO_NUM_48,1);esp_rom_delay_us(50);gpio_set_level(GPIO_NUM_48,0);
        }
        portEXIT_CRITICAL(&permission_lock);break;
    case Model::RESUME:
        // Build 42: the axes leave a saved rest: hn_mv = 1 first (one write, the engine still stopped).
        hints.before_motion(p->setting_set);
        ok=p->resume();break;
    case Model::STEP:ok=p->set_axis0(model.issued);break;
    case Model::STOP:stopped(hard);break;
    case Model::STREAM_HALT:r14_stream_m0_halt();break;
    case Model::STEP6:
        // Build 28: the way home of a LIVE6 run, every driven axis to its issued count.
        for(int i=0;i<6;++i)if((model.stream_axes>>i)&1)ok=p->set_target(i,model.issued6[i]) && ok;
        break;
    case Model::SEEK_STEP:ok=model.seek_axis>=0 && p->set_target(model.seek_axis,model.seek_target);break;   // build 37
    case Model::SEEK6_STEP:   // build 39: every axis of the six-axis seek, in this one pass
        for(int i=0;i<6;++i)if((model.seek6_mask>>i)&1)ok=p->set_target(i,model.seek6_target[i]) && ok;
        break;
    // Build 47: the E-stop pause (es_* above).
    case Model::ESTOP_PAUSE:es_enter_pause();break;
    case Model::STREAM_REOPEN:
        if(!es_reopen(uint64_t(esp_timer_get_time()))){model.es_back(uint64_t(esp_timer_get_time()),"OPEN_FAILED");es_enter_pause();}
        break;
    case Model::REREF_STEP:   // every axis of the re-reference seek, in this one pass
        for(int i=0;i<6;++i)if((model.stream_axes>>i)&1)ok=p->set_target(i,model.rr_target[i]) && ok;
        break;
    case Model::REREF_DONE:es_reref_rebase(uint64_t(esp_timer_get_time()));break;
    // Build 47c: the fast re-reference.
    case Model::FAST_STEP:
        for(int i=0;i<6;++i)if((model.stream_axes>>i)&1)ok=p->set_target(i,model.ff_target[i]) && ok;
        break;
    case Model::FAST_DONE:es_fast_rebase(uint64_t(esp_timer_get_time()));break;
    case Model::FAST_PAUSE:es_fast_paused(uint64_t(esp_timer_get_time()));break;
    default:break;
    }
    if(!ok){model.fault("HARDWARE_OPERATION_FAILED");stopped(true);}
    // An abort during an arming or move action faults: a permission may be half given. With no
    // such action in hand the poll tick takes the abort as it takes any other (aborted()).
    const bool acting=action==Model::TORQUE || action==Model::INHIBIT_RELEASE || action==Model::ARM_EDGE ||
        action==Model::RESUME || action==Model::STEP || action==Model::STEP6 || action==Model::SEEK_STEP || action==Model::SEEK6_STEP || action==Model::REREF_STEP || action==Model::FAST_STEP;
    if(acting && abort_requested.load() && model.phase!=Model::OFF && model.phase!=Model::HELD && model.phase!=Model::FAULT) {
        model.fault("STOP_DURING_ACTION");stopped(true);
    }
}
// Model::FIRE: one burst on STEP0 from the burst source, with axis 0 at rest at the lead count
// and the engine idle (its gate low, no target ahead). The pad counter is read before and
// after; only a count of exactly the pulses sent, in the direction set, is booked. Anything
// else is a fault that books nothing and reports the count.
void fire() {
    // DIR0 once more, right at the burst: the other way, nothing is sent.
    const int32_t dir=dir0();
    const int32_t before=count();
    const bool sent=before!=INT32_MAX && dir==model.burst_dir && r14_burst_fire(uint32_t(model.burst_n),model.burst_sym);
    const int32_t after=count();
    const bool read=before!=INT32_MAX && after!=INT32_MAX;
    const int32_t counted=read?after-before:0;
    if(model.burst_result(counted,sent && read,esp_timer_get_time())==Model::STOP) {
        stopped(true);
        serial_printf("BURST:FAULT reason=%s rep=%lu want=%ld counted=%ld sent=%d read=%d booked=0 dir=%ld dir_after=%ld relead=%lu\r\n",model.reason,
            (unsigned long)(model.burst_done+1),(long)(model.burst_dir*model.burst_n),(long)counted,sent?1:0,read?1:0,
            (long)dir,(long)dir0(),(unsigned long)model.burst_relead);
    } else book0.fetch_add(counted);
}
// COM:STOP, ESTOP:FULL or the E-stop monitor; the gate is already closed. Idle, held or
// faulted there is nothing to stop. Otherwise the model keeps the counts and the
// reference (HELD) if torque and power stand, and faults if not.
void aborted(const Model::Inputs& in) {
    if(model.abort(in)==Model::STOP)stopped(true); else inhibit();
    xQueueReset(requests);tick_queued.store(0);   // build 44b: nothing of a frame waits any more
}
// One accepted pose packet to the stage (COM:POSE, or the cue output of a COM:RAW frame). The
// first packet of an arm starts the stage, at the reference or at held counts.
// -> the arrival time the stage judges this packet on.
int64_t publish_pose(bool first,const float next[6],const Request& r) {
    portENTER_CRITICAL(&track_lock);
    if(first) {
        pose_tune=tune;pose_mask=model.mask;pose_reset=true;pose_pub=PosePub{};
        std::memcpy(pose_base,now_pos,sizeof(pose_base));
    }
    for(int i=0;i<6;++i){pose_in.from[i]=pose_pub.u[i];pose_in.in[i]=next[i];}
    // The interval runs from arrival: the wait in the request queue does not stretch it.
    pose_in.t0=esp_timer_get_time();pose_in.dur=int64_t(r.interval)*1000-(pose_in.t0-r.rx);
    if(pose_in.dur<int64_t(kTrackTickUs))pose_in.dur=int64_t(kTrackTickUs);
    // The stage tells packets apart by seq; 0 means none yet.
    if(!++pose_seq)++pose_seq;
    pose_in.seq=pose_seq;pose_in.park=model.phase==Model::PARKING;
    pose_on=true;
    const int64_t t0=pose_in.t0;
    portEXIT_CRITICAL(&track_lock);
    return t0;
}
void cue_publish(const r14::CueStage& c,bool run,int32_t cost) {
    // Build 36: the live values worked out before the lock (int64 divisions stay out of the critical section). Only the
    // pose task's cue_live has live_on (the poll task's cue never does), so the static has one writer.
    static r14::CueLiveValues now;bool slew=false;
    if(c.live_on){now=c.live_now();slew=c.live_slewing();}
    portENTER_CRITICAL(&track_lock);
    cue_pub.run=run;cue_pub.n=c.last_n;cue_pub.frames=c.frames;cue_pub.primes=c.primes;cue_pub.skips=c.skips;
    cue_pub.soft=c.soft;cue_pub.bound=c.bound;cue_pub.bad=c.bad;cue_pub.dups=c.dups;cue_pub.held=c.held;
    for(int i=0;i<6;++i)cue_pub.peak[i]=c.peak_pct[i];
    if(cost>cue_pub.cue_us)cue_pub.cue_us=cost;
    if(cost>0){cue_pub.cue_sum+=cost;++cue_pub.cue_n;}   // build 28: for the CPU figures
    cue_pub.live_on=c.live_on;
    if(c.live_on){cue_pub.live_now=now;cue_pub.live_slew=slew;}   // build 36
    portEXIT_CRITICAL(&track_lock);
}
// Build 26, pose task: the cue stage of one COM:RAW of the LIVE run in hand, then (FORWARD) its pose
// to the stage as publish_pose does for a cued run. Jobs of a run that is no longer in hand, of a run
// whose first frame was not started here, or of a run whose first output was invalid are dropped.
void live_cue(const CueJob& j) {
    static uint32_t started=0,bad=0;
    if(j.run!=live_run.load())return;
    if(j.first) {
        portENTER_CRITICAL(&track_lock);const LiveSetup s=live_setup;portEXIT_CRITICAL(&track_lock);
        if(s.run!=j.run)return;
        started=j.run;
        cue_live.start(s.ct,s.scale,s.gap_ms);
        portENTER_CRITICAL(&track_lock);cue_pub=CuePub{};portEXIT_CRITICAL(&track_lock);
    } else if(j.run!=started)return;
    if(j.run==bad)return;
    {
        // Build 36: the console's newest COM:CUELIVE slot of this run, taken once, before this frame's step;
        // the frame index it is taken at is published (a replay applies it at the same frame).
        static uint32_t applied=0;static r14::CueLiveValues v;   // static: the pose task's stack does not grow
        bool take=false;uint32_t seq=0;
        portENTER_CRITICAL(&track_lock);
        if(live_slot.run==j.run && live_slot.seq!=applied){v=live_slot.v;seq=live_slot.seq;take=true;}
        portEXIT_CRITICAL(&track_lock);
        if(take) {
            cue_live.live_set(v);applied=seq;
            portENTER_CRITICAL(&track_lock);cue_pub.live_applied=seq;cue_pub.live_at_n=j.n;portEXIT_CRITICAL(&track_lock);
        }
    }
    float next[6];
    const int64_t t0=esp_timer_get_time();
    const bool ok=cue_live.feed(j.n,j.pct,t0,next);
    cue_publish(cue_live,true,int32_t(esp_timer_get_time()-t0));
    if(!ok){if(j.first){bad=j.run;live_bad_first.store(j.run);}return;}
    if(cue_live.got!=r14::CueStage::FORWARD)return;
    portENTER_CRITICAL(&track_lock);
    if(!pose_live || j.run!=live_run.load() || live_setup.run!=j.run){portEXIT_CRITICAL(&track_lock);return;}
    if(j.first) {
        pose_tune=live_setup.tune;pose_mask=live_setup.mask;pose_reset=true;pose_pub=PosePub{};
        std::memcpy(pose_base,live_setup.base,sizeof(pose_base));
    }
    for(int i=0;i<6;++i){pose_in.from[i]=pose_pub.u[i];pose_in.in[i]=next[i];}
    // The interval runs from arrival: the waits in the request queue and the job queue do not stretch it.
    pose_in.t0=esp_timer_get_time();pose_in.dur=int64_t(j.interval)*1000-(pose_in.t0-j.rx);
    if(pose_in.dur<int64_t(kTrackTickUs))pose_in.dur=int64_t(kTrackTickUs);
    if(!++pose_seq)++pose_seq;
    pose_in.seq=pose_seq;pose_in.park=false;
    pose_on=true;
    const int64_t t1=pose_in.t0;
    portEXIT_CRITICAL(&track_lock);
    cue_live.forwarded(t1);
}
// Build 44: the cue task of a TICK run (R14FixTick.h). Each wake: the run's start values once, the console's COM:CUELIVE
// slot (as live_cue), every tick due on the ring's samples, then the pose input of the wake's last FORWARD tick.
void cue_task(void*) {
    static r14::fixtick::Ring ring;   // static: the task's stack does not grow
    static uint32_t started=0,applied=0,dead=0;
    static bool need_reset=false;
    static r14::CueLiveValues lv;
    for(;;) {
        ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
        if(!tick_run_a.load())continue;
        const uint32_t run=live_run.load();
        portENTER_CRITICAL(&track_lock);
        ring=tick_ring;const bool have_setup=tick_setup.run==run;
        bool take=false;uint32_t seq=0;
        if(have_setup && started==run && live_slot.run==run && live_slot.seq!=applied){lv=live_slot.v;seq=live_slot.seq;take=true;}
        portEXIT_CRITICAL(&track_lock);
        if(!have_setup || !ring.w || dead==run)continue;   // no frame of this run yet (or its first output was invalid)
        const int64_t now=esp_timer_get_time();
        const uint32_t c0=uint32_t(esp_cpu_get_cycle_count());
        if(started!=run) {
            portENTER_CRITICAL(&track_lock);const LiveSetup s=tick_setup;portEXIT_CRITICAL(&track_lock);
            // The grid starts at this wake (the first after the run's first frame is in the ring): its first tick takes that frame.
            tick_cue.start(s.ct,s.scale,s.gap_ms,now);
            started=run;applied=0;need_reset=true;
            portENTER_CRITICAL(&track_lock);cue_pub=CuePub{};portEXIT_CRITICAL(&track_lock);
        }
        if(take){tick_cue.cue.live_set(lv);applied=seq;portENTER_CRITICAL(&track_lock);cue_pub.live_applied=seq;cue_pub.live_at_n=tick_cue.n;portEXIT_CRITICAL(&track_lock);}
        const int ticks=tick_cue.wake(now,ring);
        const uint32_t cyc=uint32_t(esp_cpu_get_cycle_count())-c0;
        cue_publish(tick_cue.cue,true,-1);
        if(tick_cue.bad){live_bad_first.store(run);dead=run;continue;}   // the first output invalid: the poll task ends the run CUE_OUTPUT_INVALID
        portENTER_CRITICAL(&track_lock);
        TickPub& q=tick_pub;   // reset by the poll task at the run's open
        q.st=tick_cue.st;
        if(ticks>0){if(cyc>q.cyc_max)q.cyc_max=cyc;q.cyc_sum+=cyc;q.cyc_n+=uint32_t(ticks);if(ticks==1 && cyc>q.tick_cyc_max)q.tick_cyc_max=cyc;}
        if(tick_cue.out_set && pose_live && tick_setup.run==run) {
            if(need_reset) {
                need_reset=false;
                pose_tune=tick_setup.tune;pose_mask=tick_setup.mask;pose_reset=true;pose_pub=PosePub{};
                std::memcpy(pose_base,tick_setup.base,sizeof(pose_base));
            }
            for(int i=0;i<6;++i){pose_in.from[i]=pose_in.in[i];pose_in.in[i]=tick_cue.out[i];}
            if(tick_cue.out_new){pose_in.t0=tick_cue.out_rx;pose_in.dur=1;if(!++pose_seq)++pose_seq;pose_in.seq=pose_seq;}
            pose_in.park=false;pose_on=true;
        }
        portEXIT_CRITICAL(&track_lock);
    }
}
// ---- Build 43: per-game cue profiles (R14Profile.h) ----
// The binding lives in the poll task (prof); the console reads the copy published under track_lock (prof_pub). The rule is
// on at boot (r14_profile_gate); the host tests that predate build 43 switch it off (r14_commission_profile_gate).
std::atomic<bool> r14_profile_gate{true};
r14::profile::Binding prof;
r14::profile::Binding prof_pub;
int prof_phase_prev=Model::OFF;
// The board's own digest of what it holds now (cue_tune and the COM:TUNE tune), for a game id. Poll task (tune is its own).
uint32_t prof_board_digest(uint32_t game) {
    portENTER_CRITICAL(&track_lock);const r14::CueTune t=cue_tune;portEXIT_CRITICAL(&track_lock);
    return r14::profile::board_digest(game,t,tune);
}
void prof_publish(){portENTER_CRITICAL(&track_lock);prof_pub=prof;portEXIT_CRITICAL(&track_lock);}
void prof_clear(const char* why){if(prof.bound){prof.clear(why);prof_publish();serial_printf("PROFILE:cleared why=%s\r\n",why);}}
// nullptr: a game stream (or a cued COM:RAW arm) may start now; else its refusal, printed and counted.
const char* prof_start_refusal(uint32_t token) {
    if(!r14_profile_gate.load())return nullptr;
    const uint32_t board=prof.bound?prof_board_digest(prof.game):0;
    const char* why=prof.stream_refusal(token,board);
    if(why) {
        prof.refuse(why);prof_publish();
        char d[9],b[9];r14::profile::hex8(prof.digest,d);r14::profile::hex8(board,b);
        serial_printf("PROFILE:REFUSED reason=%s bound=%d game=%lu digest=%s board=%s cleared=%s\r\n",why,prof.bound?1:0,
            (unsigned long)prof.game,d,b,prof.cleared);
    }
    return why;
}
// A binding ends when the board leaves the run it was made for: back in phase OFF (a disarm, the walk home of an ended run,
// a park), a fault, a held stop or a seek. ARMED, STREAM, TRACKING, PARKING keep it. Poll task, every tick.
void prof_watch() {
    const int ph=int(model.phase);
    if(ph==prof_phase_prev)return;
    prof_phase_prev=ph;
    if(!prof.bound)return;
    if(ph==Model::OFF)prof_clear("DISARM");
    else if(ph==Model::FAULT)prof_clear("FAULT");
    else if(ph==Model::HELD)prof_clear("HELD");
    else if(ph==Model::SEEK || ph==Model::SEEK6)prof_clear("SEEK");
}
// One game frame: true = it may be cued. With the rule off every frame is taken as before build 43 (tag ignored).
bool prof_frame(const Request& r) {
    if(!r14_profile_gate.load())return true;
    const bool ok=prof.frame(r.tag);
    prof_publish();   // a copy of a few dozen bytes under track_lock per frame (the console's COM:PROFILE? reads it)
    return ok;
}

// Build 26: one COM:RAW into the LIVE run in hand (src 1), poll task. Checked and taken
// (model.stream_feed) as in build 25, then queued for the cue stage in the pose task (live_cue).
// The first frame of the run carries the values the cue and pose stages start with (live_setup);
// it stays the first until its job is queued.
// Build 43: a frame whose tag is not the bound game is dropped here before anything takes it (no stream_feed: the
// board sees missing data and holds, build 41), counted in COM:PROFILE? rej, and answered with nothing (true: taken).
bool live_raw(const Request& r,uint64_t now,const R14CommissionOps* p) {
    if(!prof_frame(r))return true;
    if(tick_run_a.load()) {
        // Build 44, a TICK run: COM:RAWT only (dt_us 1000..20000 = 1000..50 frames/s; the old interval x hz == 1000 rule
        // is gone), into the ring with its arrival time. Index rule (C3): an index that does not advance within gap_ms of
        // the frame before is dropped and counted (taken, no reply); after a longer silence any index starts again.
        if(!r.iv_us){portENTER_CRITICAL(&track_lock);++tick_pub.refused_raw;portEXIT_CRITICAL(&track_lock);return false;}
        // Build 46: a PLAY run takes at most 500 samples per source second (dt_us >= 2000): the ring must hold the play delay.
        {portENTER_CRITICAL(&track_lock);const bool fast=tick_play_on && r.iv_us<r14::fixtick::kPlayIvMinUs;if(fast)++tick_pub.refused_raw;portEXIT_CRITICAL(&track_lock);if(fast)return false;}
        if(!(cue_set && p->axis_scales && model.stream_feed(r.token,r.id,1,now)))return false;
        const int64_t gap_us=int64_t(tune.gap_ms)*1000;
        {
            portENTER_CRITICAL(&track_lock);
            const bool dup=tick_poll_have && r.n<=tick_poll_last_n && r.rx-tick_poll_last_rx<=gap_us;
            if(dup)++tick_pub.dups;
            portEXIT_CRITICAL(&track_lock);
            if(dup)return true;
        }
        float pct[6];for(int i=0;i<6;++i)pct[i]=float(r.pose[i])*1e-3f;
        const bool first=live_first;
        LiveSetup s;
        if(first) {
            s.run=live_run.load();s.ct=cue_tune;p->axis_scales(s.scale);s.gap_ms=tune.gap_ms;s.tune=tune;s.mask=uint8_t(model.mask);
            if(const int32_t w=live_win.load())s.tune.window=w;
            // The study's variant B: the pose stage holds the newest pose (no straight line across a frame) and runs every 4 ms.
            s.tune.interp=false;s.tune.div=r14::fixtick::kPoseDiv;
            std::memcpy(s.base,now_pos,sizeof(s.base));
        }
        portENTER_CRITICAL(&track_lock);
        if(first)tick_setup=s;
        tick_ring.put(tick_play_on?tick_play.play(r.rx,r.iv_us):r.rx,pct);   // build 46: a PLAY run's ring time is the play time
        TickPub& q=tick_pub;++q.frames_rx;
        if(q.frames_rx==1)q.first_rx=r.rx; else if(r.rx-q.last_rx>q.gap_max)q.gap_max=r.rx-q.last_rx;
        q.last_rx=r.rx;
        tick_poll_have=true;tick_poll_last_n=r.n;tick_poll_last_rx=r.rx;
        // Build 44b: the first frame opens the direct intake for this run (its token, arm, tag; the index rule's gap).
        if(first){tick_in.ready=true;tick_in.token=r.token;tick_in.arm=r.id;tick_in.tag=r.tag;tick_in.gap_us=gap_us;tick_in.fed=0;tick_in.fed_rx=0;tick_fed_applied=0;}
        portEXIT_CRITICAL(&track_lock);
        if(first){stream=11;live_first=false;}
        return true;
    }
    if(r.iv_us)return false;   // build 44: COM:RAWT only in a TICK run
    if(!(cue_set && p->axis_scales && cue_tune.interval_ok(r.interval) && model.stream_feed(r.token,r.id,1,now)))return false;
    CueJob j;j.run=live_run.load();j.first=live_first;j.n=r.n;j.interval=r.interval;j.rx=r.rx;
    for(int i=0;i<6;++i)j.pct[i]=float(r.pose[i])*1e-3f;
    if(j.first) {
        LiveSetup s;s.run=j.run;s.ct=cue_tune;p->axis_scales(s.scale);s.gap_ms=tune.gap_ms;s.tune=tune;s.mask=uint8_t(model.mask);
        if(const int32_t w=live_win.load())s.tune.window=w;   // build 29: the run's own window (win), else COM:TUNE's
        std::memcpy(s.base,now_pos,sizeof(s.base));
        portENTER_CRITICAL(&track_lock);live_setup=s;portEXIT_CRITICAL(&track_lock);
    }
    if(xQueueSend(cue_q,&j,0)!=pdTRUE)return false;   // job queue full: the cue stage skips this index
    if(j.first){stream=11;live_first=false;}
    return true;
}
const char* const kCuePresets[MCA_PRESET_COUNT]={"off","gentle","moderate","aggressive","race_pro"};
bool unsigned_value(const char*& p,uint32_t& value) {
    while(*p==' ')++p;
    if(*p<'0'||*p>'9')return false;
    errno=0;char* end=nullptr;unsigned long long n=strtoull(p,&end,10);
    if(errno || n>UINT32_MAX || (*end && *end!=' '))return false;
    value=uint32_t(n);p=end;return true;
}
bool signed_value(const char*& p,int32_t& value,int32_t lo,int32_t hi) {
    while(*p==' ')++p;
    errno=0;char* end=nullptr;long n=strtol(p,&end,10);
    if(end==p || errno || n<lo || n>hi || (*end && *end!=' '))return false;
    value=int32_t(n);p=end;return true;
}
bool ending(const char* p) {while(*p==' ')++p;return !*p;}
// Build 44: the game frames' fast path (COM:RAW / COM:RAWT). MEASURED on the spare (b44\spare\diag, FreeRTOS run-time stats):
// a COM:RAW took 1.5 ms of console CPU in a dry LIVE run (walking the console's long command chain through the flash cache
// that core 1's renderer and cue share), so the console took about 130 frames a second and the USB ring overflowed above
// that. Here a frame is recognised by its first bytes and parsed with no library call; the request and every bound and
// reply are those of the general path below (which still parses them identically for the host tests' direct calls).
// The same values unsigned_value / signed_value accept (digits, a sign for the signed ones, nothing but a space after).
bool fast_u(const char*& p,uint32_t& v) {
    while(*p==' ')++p;
    if(*p<'0'||*p>'9')return false;
    uint64_t n=0;
    while(*p>='0'&&*p<='9'){n=n*10u+uint64_t(*p-'0');++p;if(n>UINT32_MAX)return false;}
    if(n>UINT32_MAX || (*p && *p!=' '))return false;
    v=uint32_t(n);return true;
}
bool fast_s(const char*& p,int32_t& v,int32_t lo,int32_t hi) {
    while(*p==' ')++p;
    bool neg=false;if(*p=='-'||*p=='+'){neg=*p=='-';++p;}
    if(*p<'0'||*p>'9')return false;
    int64_t n=0;
    while(*p>='0'&&*p<='9'){n=n*10+int64_t(*p-'0');++p;if(n>int64_t(INT32_MAX)+1)return false;}
    if(neg)n=-n;
    if(n<lo || n>hi || (*p && *p!=' '))return false;
    v=int32_t(n);return true;
}
// true: handled (queued, or answered COM:ERR as the general path does).
bool raw_fast(const char* command) {
    Request r;r.rx=esp_timer_get_time();r.kind=11;
    const char* p=command+8;
    if(command[7]=='T'){r.iv_us=1;p=command+9;}
    bool valid=fast_u(p,r.token) && r.token && fast_u(p,r.id) && r.id;
    if(valid && r.iv_us)valid=fast_u(p,r.iv_us) && r.iv_us>=r14::fixtick::kIvMinUs && r.iv_us<=r14::fixtick::kIvMaxUs && fast_u(p,r.n) && r.n;
    else if(valid)valid=fast_u(p,r.interval) && fast_u(p,r.n) && r.n;
    for(int i=0;i<6 && valid;++i)valid=fast_s(p,r.pose[i],-100000,100000);
    if(valid && !ending(p))valid=fast_u(p,r.tag) && r14::profile::tag_ok(r.tag);
    valid=valid && ending(p);
    if(!valid){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
    // Build 44b: the direct intake of a TICK run (TickIntake above), from the poll task's first frame of the run on. A frame the
    // direct rules do not take (token, arm, tag, index) goes the general way. Frames of the run queued before the first one was
    // taken are older than the direct ones: the index rule drops them there (counted dups; MEASURED: a queue-empty condition
    // here kept a 1000/s stream on the slow queue path for the whole run).
    if(r.iv_us && tick_run_a.load()) {
        float pct[6];for(int i=0;i<6;++i)pct[i]=float(r.pose[i])*1e-3f;
        portENTER_CRITICAL(&track_lock);
        // The profile rule (build 43) as prof_frame applies it: bound, and the frame's tag is the bound game (prof_pub, the poll
        // task's copy); a cleared binding sends every later frame the general way, where it is refused and counted.
        const bool prof_ok=!r14_profile_gate.load() || (prof_pub.bound && r.tag && r.tag==prof_pub.game);
        const bool take=prof_ok && tick_in.ready && (!tick_play_on || r.iv_us>=r14::fixtick::kPlayIvMinUs) && r.token==tick_in.token && r.id==tick_in.arm && r.tag==tick_in.tag &&
                        (!tick_poll_have || r.n>tick_poll_last_n || r.rx-tick_poll_last_rx>tick_in.gap_us);
        if(take) {
            tick_ring.put(tick_play_on?tick_play.play(r.rx,r.iv_us):r.rx,pct);   // build 46: a PLAY run's ring time is the play time
            TickPub& q=tick_pub;++q.frames_rx;
            if(q.frames_rx==1)q.first_rx=r.rx; else if(r.rx-q.last_rx>q.gap_max)q.gap_max=r.rx-q.last_rx;
            q.last_rx=r.rx;++q.direct;
            tick_poll_have=true;tick_poll_last_n=r.n;tick_poll_last_rx=r.rx;
            ++tick_in.fed;tick_in.fed_rx=r.rx;
        }
        portEXIT_CRITICAL(&track_lock);
        if(take)return true;
    }
    r.live_q=true;tick_queued.fetch_add(1);
    if(xQueueSend(requests,&r,0)!=pdTRUE){tick_queued.fetch_sub(1);serial_printf("COM:ERR request queue full\r\n");return true;}
    // Build 44b: the first COM:RAWT of a TICK run waits (once per run, at most 20 ms) until the poll task has taken it and opened
    // the direct intake, so no later frame of the run can overtake an earlier one still in the queue (MEASURED on the spare
    // without this: one frame per run dropped as a duplicate, the second, at 333..1000/s). The USB ring (16 kB) holds what
    // arrives meanwhile.
    if(r.iv_us && tick_run_a.load() && !tick_first_wait.exchange(true)) {
        for(int i=0;i<20;++i) {
            portENTER_CRITICAL(&track_lock);const bool rd=tick_in.ready;portEXIT_CRITICAL(&track_lock);
            if(rd || tick_queued.load()<=0)break;
            r14_console_yield();
        }
    }
    return true;
}
}

namespace {
// ---- Build 49: SimTools mode, the console side (COM:MODE, COM:SIMTOOLS; R14SimTools.h) ----
// A pure query never means "the app took over" (an app or a tool may read the board while SimTools streams).
bool st_is_query(const char* c){return std::strchr(c,'?')!=nullptr || !std::strcmp(c,"COM:STATUS");}
// The stored rig setup a SimTools run needs (the app sets all of it once): nullptr = in order.
const char* st_setup_refusal() {
    if(!st_recipe.ok)return "NO_RECIPE";
    if(r14gear::arm_refusal())return "GEAR_NOT_CONFIRMED";
    if(!limit_stored)return "LIMIT_NOT_STORED";
    if(home_stored!=r14home::OK)return "HOMECAL_NOT_STORED";
    if(ah_set.rig_load==r14auto::RL_UNSET)return "RIG_LOAD_UNSET";
    return nullptr;
}
// Switching to SimTools mode also needs the automatic homing at drive power-on (with no PC nothing else homes the rig).
const char* st_mode_refusal() {
    if(const char* w=st_setup_refusal())return w;
    if(!ah_set.on_power)return "AUTOHOME_OFF";
    if(phase.load()!=Model::OFF || r14_stream_m0_state()!=0)return "NOT_AT_REST";
    return nullptr;
}
void st_mode_reply(const char* why,int stored) {
    const char* setup=st_setup_refusal();
    serial_printf("MODE:mode=%s st=%d why=%s stored=%d nvs=%s setup=%s autohome=%d\r\n",r14st::mode_name(st_mode.load()),r14st::kSimToolsVersion,why,stored,
        st_stored==r14st::ST_OK?r14st::mode_name(st_set.mode):st_stored==r14st::ST_BAD?"bad":"none",setup?setup:"OK",ah_set.on_power?1:0);
}
// COM:MODE? | COM:MODE native | COM:MODE simtools. Native is taken in every phase (a run of the runner ends in order at its next
// pass); simtools only at rest with the stored rig setup complete. The setting is stored before the mode changes (simtools), so a
// board never runs SimTools mode it would not boot into; a failed store of native still leaves SimTools mode now (stored=0).
void st_mode_cmd(const char* command) {
    if(command[8]=='?'){if(command[9]){serial_printf("COM:ERR invalid command or bounds\r\n");return;}st_mode_reply("NONE",-1);return;}
    const int m=r14st::mode_of(command+9);
    if(m<0){serial_printf("COM:ERR invalid command or bounds\r\n");return;}
    const R14CommissionOps* o=ops.load();
    const char* why=m==r14st::M_SIMTOOLS?st_mode_refusal():nullptr;
    int stored=0;
    if(!why){stored=o && r14st::save_mode(o->setting_set,m)?1:0;if(!stored)why="NVS_WRITE";}
    if(stored){st_set.mode=m;st_stored=r14st::ST_OK;}
    if(m==r14st::M_NATIVE)st_mode.store(r14st::M_NATIVE);
    else if(stored){st_parser.reset();st_mode.store(r14st::M_SIMTOOLS);}
    st_mode_reply(why?why:"NONE",stored);
}
bool st_run_in_hand(){const int s=st_runner.state;return s>=r14st::S_SETUP && s<=r14st::S_STOP;}
void st_status_reply() {
    const r14st::Runner& r=st_runner;const uint64_t now=esp_timer_get_time();
    const char* setup=st_setup_refusal();
    const long age=r.n_frame?long((now-r.last_frame)/1000):-1;
    wide_printf("SIMTOOLS:mode=%s state=%s why=%s setup=%s data=%d age_ms=%ld bits=%d map=%d,%d,%d,%d,%d,%d walk_ms=%ld end_ms=%ld recipe=%s lines=%d sum=%08lx"
        " frames=%lu bad=%lu clamped=%lu sent=%lu runs=%lu ends_board=%lu ends_silence=%lu ends_app=%lu fails=%lu last_end=%s natives=%lu\r\n",
        r14st::mode_name(st_mode.load()),r14st::state_name(r.state),r.why,setup?setup:"OK",r.flowing(now)?1:0,age,st_set.bits,
        st_set.map[0],st_set.map[1],st_set.map[2],st_set.map[3],st_set.map[4],st_set.map[5],(long)st_set.walk_ms,(long)st_set.end_ms,
        st_recipe.ok?"ok":st_rstored==r14st::ST_BAD?"bad":"none",st_recipe.ok?st_recipe.lines:0,(unsigned long)(st_recipe.ok?st_recipe.sum():0u),
        (unsigned long)st_parser.frames,(unsigned long)st_parser.bad,(unsigned long)r.clamped,(unsigned long)r.sent,(unsigned long)r.runs,
        (unsigned long)r.ends_board,(unsigned long)r.ends_silence,(unsigned long)r.ends_app,(unsigned long)r.fails,r.last_end,(unsigned long)r.natives);
}
// COM:SIMTOOLS? | CFG <bits> <m0..m5> <walk_ms> <end_ms> | DEFAULT | CLEAR | ADD <line> | SAVE | ERASE | LINE? <i>
// The recipe store: the length key to 0 first, the blob, the sum, the length (a cut-short store is no recipe).
bool st_store_recipe(const R14CommissionOps* o,const r14st::Recipe& r) {
    return o && o->blob_set && o->setting_set && o->setting_set(r14st::kKeyRLen,0) &&
           o->blob_set(r14st::kKeyRecipe,reinterpret_cast<const uint8_t*>(r.text),uint32_t(r.len)) &&
           o->setting_set(r14st::kKeyRSum,int32_t(r.sum())) && o->setting_set(r14st::kKeyRLen,r.len);
}
void st_simtools_cmd(const char* command) {
    auto err=[](){serial_printf("COM:ERR invalid command or bounds\r\n");};
    if(!std::strcmp(command,"COM:SIMTOOLS?")){st_status_reply();return;}
    const char* q=command+13;const R14CommissionOps* o=ops.load();
    if(!std::strncmp(q,"LINE? ",6)) {
        const char* p=q+6;int32_t i=0;
        if(!signed_value(p,i,0,r14st::kLinesMax-1) || !ending(p)){err();return;}
        char l[r14st::kLineMax+1]={};const bool have=st_recipe.ok && i<st_recipe.lines;if(have)st_recipe.line(i,l);
        wide_printf("SIMTOOLS:line=%ld of=%d text=%s\r\n",(long)i,st_recipe.ok?st_recipe.lines:0,have?l:"-");return;
    }
    if(st_run_in_hand()){serial_printf("SIMTOOLS:refused why=RUN_IN_HAND state=%s\r\n",r14st::state_name(st_runner.state));return;}
    if(!std::strncmp(q,"CFG ",4)) {
        const char* p=q+4;int32_t bits=0,m[6]={},walk=0,end=0;
        bool ok=signed_value(p,bits,r14st::kBitsMin,r14st::kBitsMax);
        for(int j=0;j<6 && ok;++j)ok=signed_value(p,m[j],-6,6);
        ok=ok && signed_value(p,walk,0,r14st::kWalkMaxMs) && signed_value(p,end,0,r14st::kEndMaxMs) && ending(p);
        if(!ok){err();return;}
        r14st::Settings s=st_set;s.bits=int(bits);for(int j=0;j<6;++j)s.map[j]=int8_t(m[j]);s.walk_ms=walk;s.end_ms=end;
        if(!s.valid()){err();return;}
        const bool stored=o && r14st::save_cfg(o->setting_set,s);
        if(stored){st_set=s;st_stored=r14st::ST_OK;}
        serial_printf("SIMTOOLS:cfg ok=%d bits=%d map=%d,%d,%d,%d,%d,%d walk_ms=%ld end_ms=%ld why=%s\r\n",stored?1:0,st_set.bits,st_set.map[0],st_set.map[1],st_set.map[2],
            st_set.map[3],st_set.map[4],st_set.map[5],(long)st_set.walk_ms,(long)st_set.end_ms,stored?"NONE":"NVS_WRITE");
        return;
    }
    if(!std::strcmp(q,"DEFAULT")) {
        // The built-in SimTools run settings (R14SimTools.h default_recipe): no cue, no filter, every limit; the lane limit is the
        // stored travel limit or kDefaultWindowDeg at the gear in force, the smaller.
        const int g=r14gear::now();
        int32_t limit=r14limit::counts(int32_t(r14st::kDefaultWindowDeg)*1000,g>0?g:2);
        if(limit>r14limit::now_counts())limit=r14limit::now_counts();
        r14st::Recipe d;const bool built=g>0 && r14st::default_recipe(d,limit);
        const bool stored=built && st_store_recipe(o,d);
        if(stored){st_recipe=d;st_rstored=r14st::ST_OK;}
        else if(built){st_recipe.clear();st_rstored=r14st::ST_BAD;}
        serial_printf("SIMTOOLS:saved=%d why=%s default=1 limit=%ld lines=%d sum=%08lx\r\n",stored?1:0,!built?"BUILD":stored?"NONE":"NVS_WRITE",(long)limit,
            d.lines,(unsigned long)(stored?d.sum():0u));
        return;
    }
    if(!std::strcmp(q,"CLEAR")){st_stage.clear();serial_printf("SIMTOOLS:stage lines=0\r\n");return;}
    if(!std::strncmp(q,"ADD ",4)) {
        const bool ok=st_stage.add(q+4);
        serial_printf("SIMTOOLS:stage lines=%d ok=%d kind=%d\r\n",st_stage.lines,ok?1:0,r14st::line_kind(q+4));
        return;
    }
    if(!std::strcmp(q,"SAVE")) {
        const char* why=st_stage.validate();
        bool stored=false;
        if(!why) {
            stored=st_store_recipe(o,st_stage);
            if(!stored)why="NVS_WRITE";
        }
        if(stored){st_recipe=st_stage;st_rstored=r14st::ST_OK;}
        else if(why && !std::strcmp(why,"NVS_WRITE")){st_recipe.clear();st_rstored=r14st::ST_BAD;}   // the length key went to 0 first
        serial_printf("SIMTOOLS:saved=%d why=%s line=%d lines=%d sum=%08lx\r\n",stored?1:0,why?why:"NONE",st_stage.bad_line,st_stage.lines,
            (unsigned long)(stored?st_recipe.sum():0u));
        return;
    }
    if(!std::strcmp(q,"ERASE")) {
        const bool stored=o && o->setting_set && o->setting_set(r14st::kKeyRLen,0);
        if(stored){st_recipe.clear();st_rstored=r14st::ST_NONE;}
        serial_printf("SIMTOOLS:erased=%d\r\n",stored?1:0);
        return;
    }
    err();
}
}

void r14_commission_init(const R14CommissionOps* callbacks) {
    inhibit();
    if(!callbacks || !callbacks->ready())return;
    callbacks->stop();callbacks->clear_targets();
    raw_ops=callbacks;booked_ops=*callbacks;
    booked_ops.position=booked_position;booked_ops.target=booked_target;booked_ops.set_axis0=booked_set_axis0;
    booked_ops.set_target=booked_set_target;booked_ops.reset_axis0=booked_reset_axis0;booked_ops.reset_axis=booked_reset_axis;
    requests=xQueueCreate(24,sizeof(Request));   // build 44: 24 (was 8): game frames at up to 1000/s, iRacing's six at once
    cue_q=xQueueCreate(16,sizeof(CueJob));   // build 26: COM:RAW of a LIVE run to the cue stage in the pose task
    if(!requests || !cue_q || !setup_counter_core0())return;   // build 29b: on core 0 (G7)
    if(xTaskCreatePinnedToCore(pose_task,"r14pose",4096,nullptr,3,&pose_task_h,1)!=pdPASS)pose_task_h=nullptr;
    // Build 44: the cue task of a TICK run (core 1, priority 4: above the pose task, below the engine's service and renderer;
    // input1k review C5) and the two timers of a TICK run (started at a TICK run's open, stopped at its end).
    if(xTaskCreatePinnedToCore(cue_task,"r14cue",4096,nullptr,4,&cue_task_h,1)!=pdPASS)cue_task_h=nullptr;
    {esp_timer_create_args_t a={};a.callback=cue_tick_cb;a.name="r14cuetick";a.skip_unhandled_events=true;if(esp_timer_create(&a,&cue_timer)!=ESP_OK)cue_timer=nullptr;}
    {esp_timer_create_args_t a={};a.callback=pose_tick_cb;a.name="r14posetick";a.skip_unhandled_events=true;if(esp_timer_create(&a,&pose_timer)!=ESP_OK)pose_timer=nullptr;}
    esp_timer_create_args_t timer={};timer.callback=track_tick;timer.name="r14track";timer.skip_unhandled_events=true;
    if(esp_timer_create(&timer,&track_timer)!=ESP_OK || esp_timer_start_periodic(track_timer,kTrackTickUs)!=ESP_OK)return;
    // Build 35: the per-axis cue settings (COM:CUEAX SAVE), read once; nothing or a cut-short store = unset (33b).
    {r14::CueAxes a;const int st=r14::cueax::load(callbacks->setting_get,a);
     portENTER_CRITICAL(&track_lock);cue_tune.ax=a;cueax_stored=st;cueax_saved=a;portEXIT_CRITICAL(&track_lock);}
    // Build 36: the envelope of live changes (COM:CUEENV SAVE), read once; nothing or a cut-short store = none
    // (every live change refused).
    {r14::cuelive::Env e;const int st=r14::cuelive::env_load(callbacks->setting_get,e);
     portENTER_CRITICAL(&track_lock);cue_env=e;cueenv_stored=st;cueenv_saved=e;portEXIT_CRITICAL(&track_lock);}
    // The saved working maximum of the pose rate, read once; the tune stands under it.
    rate_limit.load(callbacks->setting_get);tune.rate=rate_limit.bound(tune.rate);rate_pub=rate_limit;
    // Build 31: the arm travel limit, read once (out of 1..60 degrees or none: the default, 60).
    {int32_t md=0;limit_stored=callbacks->setting_get && callbacks->setting_get(kLimitKey,&md) && r14limit::in_range(md);
     r14limit::slot().store(limit_stored?md:r14limit::kDefaultMilli);}
    // Build 37: the home calibration and max steps (R14Homing.h), RAM = store at boot.
    home_stored=r14home::load(callbacks->setting_get,home_cal);home_nvs=home_cal;cal_dirty=true;
    // Build 42: the position hints of the last rest save (none without the keys; STALE when the axes moved after it).
    hints.boot(callbacks->setting_get);hint_seek=false;torque_off=true;torque_ever_on=false;torque_off_since=esp_timer_get_time();torque_last_off_us=0;hint_homed0=0;last_refusal="NONE";last_refused=0;
    for(int i=0;i<6;++i)last_plan[i]='-';
    // Build 46: the silence walk time (NVS home_aft; none or out of range: 3000 ms), the auto-home settings (none: all off),
    // the persistent gear confirmation (taken only when it equals the stored gear), the reboot guard of the boot trigger.
    {int32_t v=0;home_after_stored=callbacks->setting_get && callbacks->setting_get(r14auto::kKeyHomeAfter,&v) && r14::PoseStage::home_after_ok(v);
     home_after_a.store(home_after_stored?v:r14::PoseStage::kHomeAfterDefaultMs);}
    ah_stored=r14auto::load(callbacks->setting_get,ah_set);
    es_stored=r14pause::load(callbacks->setting_get,es_set);   // build 47: the E-stop pause settings (none: ramp, 0.5 deg, 20)
    ef_stored=r14fast::load(callbacks->setting_get,ef_set);    // build 47c: the fast re-reference settings (none: fast, the defaults)
    // Build 49: the SimTools mode and its recipe (none: native, no recipe; a cut-short or changed blob: no recipe, ST_BAD).
    st_stored=r14st::load(callbacks->setting_get,st_set);st_mode.store(st_set.mode);
    {
        st_recipe.clear();st_rstored=r14st::ST_NONE;int32_t n=0,sum=0;
        if(callbacks->setting_get && callbacks->setting_get(r14st::kKeyRLen,&n) && n>0) {
            static char buf[r14st::kRecipeMax+1];uint32_t len=r14st::kRecipeMax;
            const bool got=n<=r14st::kRecipeMax && callbacks->setting_get(r14st::kKeyRSum,&sum) && callbacks->blob_get &&
                           callbacks->blob_get(r14st::kKeyRecipe,reinterpret_cast<uint8_t*>(buf),&len) && int32_t(len)==n;
            st_rstored=r14st::ST_BAD;
            if(got && st_recipe.set(buf,n) && st_recipe.sum()==uint32_t(sum) && !st_recipe.validate())st_rstored=r14st::ST_OK;
            else st_recipe.clear();
        }
    }
    {int32_t v=0;ah_cf_stored=callbacks->setting_get && callbacks->setting_get(r14auto::kKeyGearCf,&v);ah_gear_cf=ah_cf_stored?v:0;
     if(ah_gear_cf!=0 && ah_gear_cf==r14gear::now())r14gear::confirmed().store(ah_gear_cf);}
    {int32_t l=0,b=0;ah_live_nvs=callbacks->setting_get && callbacks->setting_get(r14auto::kKeyLive,&l) && l==1;
     ah_boot_nvs=callbacks->setting_get && callbacks->setting_get(r14auto::kKeyBoot,&b) && b==1;
     ah_poweron=r14_hardware_power_on_reset();
     ah_guard=r14auto::boot_guard(ah_live_nvs,ah_boot_nvs,ah_poweron);
     if(ah_live_nvs)ah_live_clear=true;   // reported once (the boot trigger's refusal); cleared at the first rest
     ah_boot_us=esp_timer_get_time();ah_pw=r14auto::PowerWatch{};ah=AutoRun{};}
    ops.store(&booked_ops);ready.store(true);
}
// Build 39: the host tests' switch of the needs-home gate (on at boot; nothing on the board calls this).
void r14_commission_home_gate(bool on){r14_home_gate.store(on);}
// Build 43: the host tests' switch of the profile rule (on at boot; nothing on the board calls this).
void r14_commission_profile_gate(bool on){r14_profile_gate.store(on);}
bool r14_commission_busy() {
    if(!ready.load() || !requests)return false;
    // Build 37: a seek runs at the 1 ms pass (edge resolution, the follow bound).
    if(model.phase==Model::SEEK || model.phase==Model::SEEK6)return true;   // build 39: SEEK6 too
    if(model.phase==Model::STREAM && model.stream_stage==Model::S_REREF)return true;   // build 47: the re-reference seek, as a seek
    if(model.phase==Model::STREAM && model.stream_stage==Model::S_FAST)return true;    // build 47c: the fast re-reference, as a seek
    return model.phase==Model::STREAM && model.stream_live && model.stream_stage==Model::S_RUN && uxQueueMessagesWaiting(requests)>0;
}
void r14_commission_abort() {
    // Immediate electrical inhibition, regardless of the poll task's scheduling.
    portENTER_CRITICAL(&permission_lock);
    abort_requested.store(true);gpio_set_level(GPIO_NUM_47,1);gpio_set_level(GPIO_NUM_48,0);
    portEXIT_CRITICAL(&permission_lock);
    r14_stream_m0_permit(false);       // the stream of motor 0: its service makes the hard stop within 250 us
    track_off();
}
void r14_commission_tick() {
    if(!ready.load())return;
    prof_watch();   // build 43: a phase change since the last tick (an early return of the last tick included)
    const uint64_t now=esp_timer_get_time();r14::BoardInputs board;
    // Build 44b: the frames the console took directly since the last pass are booked into the model (stream_feed: last_keep,
    // live_feeds), as the general path books each one.
    if(tick_run_a.load()) {
        portENTER_CRITICAL(&track_lock);const TickIntake ti=tick_in;portEXIT_CRITICAL(&track_lock);
        if(ti.ready && ti.fed!=tick_fed_applied) {
            if(model.stream_feed(ti.token,ti.arm,1,now))model.live_feeds+=ti.fed-tick_fed_applied-1;
            // and into the binding's count of tagged frames taken (COM:PROFILE? frames), as prof_frame counts each one
            if(r14_profile_gate.load() && prof.bound){prof.frames+=ti.fed-tick_fed_applied;prof_publish();}
            tick_fed_applied=ti.fed;
        }
    }
    // The stream of motor 0: what it has linked is the booked count of axis 0. Its result
    // (the engine has given the pads back) is taken before the sample of this tick.
    R14StreamM0Result m0r;bool m0_ended=false;
    {
        const int st=r14_stream_m0_state();
        if(st==4) {
            m0_ended=r14_stream_m0_take(m0r);
            if(m0_ended && !m0r.open_step)book0.store(es_sb(0)+m0r.linked);   // build 47: + the session's base
            // Build 28: the books of lanes 1-5 of a LIVE6 run that ended.
            if(m0_ended && m0_pub.live && m0_pub.lp.axes!=1) {
                r14_stream_live6_last(tick6);
                if(!m0r.open_step && tick6.have)for(int i=1;i<6;++i)bookn[i].store(es_sb(i)+tick6.linked[i]);
            }
        }
        else if(st) {
            int32_t l=0;if(r14_stream_m0_linked(l))book0.store(es_sb(0)+l);
            // Build 28: only in a LIVE6 run. The axis-0 run takes the engine lock once a tick, as in 26c (a second
            // take on core 0 waits for the renderer's hold of core 1 with interrupts masked: spare session a).
            int32_t v6[6]={};if(m0_pub.live && m0_pub.lp.axes!=1 && r14_stream_live6_linked(v6))for(int i=1;i<6;++i)bookn[i].store(es_sb(i)+v6[i]);
        }
    }
    m0_dry_wanted=model.phase==Model::STREAM && model.stream_dry;
    auto in=inputs(board,now,model.mask);auto p=ops.load();
    // Build 42: the hint of every homed axis follows its count (homed as the last pass left it, so the pass that
    // drops the reference still has the counts of the pass before it); the rest timer of the saves.
    hints.track(now,homed,now_pos,now_tgt,in.hall_closed,home_cal,r14gear::now());
    if(m0_ended) {
        const bool opened=!m0r.open_step;
        // An underrun is silence with exact books; every other fault of the engine, a block
        // refused, or a chain that did not come to rest is a fault of the run.
        const bool ok=!opened || ((m0r.fault==0 || m0r.fault==1) && !m0r.dead && !m0r.refused && m0r.quiet);
        const char* how=!opened?"OPEN_FAILED":m0r.fault==1?"UNDERRUN":"PATTERN_DONE";
        const bool six=m0_pub.live && m0_pub.lp.axes!=1;
        int mis=-1;                    // build 28: the first counted lane whose booked and pin counts disagree
        if(opened && six && tick6.have){for(int i=0;i<6 && mis<0;++i)if(((tick6.counted>>i)&1) && tick6.linked[i]!=tick6.pin[i])mis=i;}
        // Build 47: a session that ends into the E-stop pause (or was stopped by it in S_RUN before the model saw the input) is
        // booked as a pause, not as the end of the run.
        const bool es_cut=opened && six && tick6.have && tick6.es.have && tick6.es_pad;
        const bool es_here=model.phase==Model::STREAM && (model.stream_paused() || (model.stream_stage==Model::S_RUN && es_cut && model.can_pause()));
        if(es_here) {
            if(model.stream_stage==Model::S_RUN){model.stream_pause(now);es_enter_pause();}
            else if(model.stream_stage!=Model::S_PAUSE){model.es_back(now,opened?nullptr:"OPEN_FAILED");es_enter_pause();}
            static const char* const kMis6[6]={"STREAM_COUNT_MISMATCH_AXIS0","STREAM_COUNT_MISMATCH_AXIS1","STREAM_COUNT_MISMATCH_AXIS2",
                "STREAM_COUNT_MISMATCH_AXIS3","STREAM_COUNT_MISMATCH_AXIS4","STREAM_COUNT_MISMATCH_AXIS5"};
            if(!opened)model.stream_pause_booked();                       // nothing was linked: the counts held stand
            else if(!tick6.have){model.fault("STREAM_ENGINE_FAULT");stopped(true);}
            else if(mis>=0){model.fault(kMis6[mis]);stopped(true);}
            else if(!m0r.quiet || m0r.refused){model.fault("STREAM_ENGINE_FAULT");stopped(true);}
            else es_book(now);
        } else if(model.phase==Model::STREAM && model.stream_stage==Model::S_RUN && es_cut && !model.stream_dry) {
            // Build 47, es_mode stop (or a run that does not pause): the engine stopped by its own E-stop rule before this pass
            // read the input: the build-46 end, named as the model names it.
            model.fault("STREAM_ESTOP_REFERENCE_DROPPED");stopped(true);
        } else if(model.phase==Model::STREAM) {
            static const int32_t zero6[6]={};
            // Build 47: the books of a resumed session are relative to its open: the counts held there (es_sbase) are added to
            // both its booked and its pin counts (the comparison stays per session; the walk home starts from the absolute count).
            int32_t lk6[6]={},pn6[6]={};
            if(opened && tick6.have)for(int i=0;i<6;++i){const int32_t b=es_sb(i);lk6[i]=tick6.linked[i]+b;pn6[i]=tick6.pin[i]+(((tick6.counted>>i)&1)?b:0);}
            const Model::Action a=six?model.stream_result6(opened && tick6.have?lk6:zero6,opened && tick6.have?pn6:zero6,
                                                          opened && tick6.have?tick6.counted:1u,ok && (!opened || tick6.have),how,now):
                                      model.stream_result(opened?m0r.linked:0,opened?m0r.pin:0,ok,how,now);
            if(a==Model::RESUME)apply(a);
            else if(a==Model::STOP)stopped(true);
        } else if(opened && (six?mis>=0:m0r.linked!=m0r.pin) && model.phase!=Model::OFF) {
            // After a hard stop: the pin counter and the booked count disagree.
            static const char* const kMis[6]={"STREAM_COUNT_MISMATCH_AXIS0","STREAM_COUNT_MISMATCH_AXIS1","STREAM_COUNT_MISMATCH_AXIS2",
                "STREAM_COUNT_MISMATCH_AXIS3","STREAM_COUNT_MISMATCH_AXIS4","STREAM_COUNT_MISMATCH_AXIS5"};
            model.fault(six?kMis[mis]:"STREAM_COUNT_MISMATCH");stopped(true);
        } else if(opened && p) {
            stop_pos[0]=p->position(0);      // the count the engine ended on
            if(six)for(int i=1;i<6;++i)stop_pos[i]=p->position(i);
        }
        if(m0r.live){track_off();stream=0;live_first=false;live_run.fetch_add(1);}   // build 26: its queued cue jobs are void
        if(m0r.live && !es_here)prof_clear("RUN_END");   // build 43: a run's binding ends with it (build 47: a pause is no end)
        M0Pub m=m0_pub;m.r=m0r;m.have=!es_here;m.end=es_here?"ESTOP_PAUSED":model.phase==Model::STREAM || model.phase==Model::HELD?model.stream_end:model.reason;   // build 47: a pause is no end
        m.pad_axes=in.pad_axes;for(int i=0;i<6;++i)m.pin_other[i]=pad_pin[i];
        portENTER_CRITICAL(&status_lock);m0_pub=m;portEXIT_CRITICAL(&status_lock);
        if(es_here)wide_printf("STREAM:PAUSE_END seq=%lu booked=%ld pin=%ld fault=%d dead=%d quiet=%d phase=%d stage=%d\r\n",(unsigned long)m.seq,(long)m0r.linked,(long)m0r.pin,
            m0r.fault,m0r.dead?1:0,m0r.quiet?1:0,int(model.phase),int(model.stream_stage));
        else wide_printf("STREAM:END seq=%lu dry=%d open_step=%d detail=%d end=%s phase=%d booked=%ld pin=%ld diff=%ld fault=%d dead=%d quiet=%d done=%d cycles=%lu pulses=%llu underruns=%lu refused=%lu live=%d n500=%lu\r\n",
            (unsigned long)m.seq,m.dry?1:0,m0r.open_step,m0r.detail,m.end,int(model.phase),(long)m0r.linked,(long)m0r.pin,(long)(m0r.linked-m0r.pin),
            m0r.fault,m0r.dead?1:0,m0r.quiet?1:0,m0r.done?1:0,(unsigned long)m0r.cycles,(unsigned long long)m0r.pulses,(unsigned long)m0r.underruns,(unsigned long)m0r.refused,
            m0r.live?1:0,(unsigned long)m0r.n500);
        if(six && !es_here)live6_end_line(m.seq,m.end);
        in=inputs(board,esp_timer_get_time(),model.mask);
    }
    if(doubt_ticks) {
        // The board is read once per tick: a gate that closed on the hardware side while an
        // engine-first stop drained shows only now. Then that stop was a hard one after all.
        --doubt_ticks;
        if(!in.healthy || !in.torque) {
            bool any=false;
            for(int i=0;i<6;++i){if(doubt[i])any=true;add_doubt(i,doubt[i]);doubt[i]=0;}
            doubt_ticks=0;
            if(any) {
                // Only held counts may stand in doubt; a reference at rest is dropped.
                if(model.referenced && !model.away){model.fault("STOP_COUNT_IN_DOUBT");stopped(true);}
                else report_stop();
                in=inputs(board,now,model.mask);
            }
        }
    }
    if(abort_requested.exchange(false)) {
        aborted(in);
        if(drop_busy())drop_fail("DROP_STOPPED",now);   // build 42b: COM:STOP / E-stop ends a torque-drop homing (torque stays off)
        if(ah_busy())ah_end("STOPPED",-1,now,p);         // build 46: COM:STOP / E-stop ends an automatic homing (no retry)
        prof_clear("STOP");   // build 43: COM:STOP ends a binding in every phase
        in=inputs(board,esp_timer_get_time(),model.mask);publish(in);return;
    }
    if(track_failed.exchange(false)) {
        model.fault("TRACK_TARGET_REJECTED");stopped(true);
        in=inputs(board,esp_timer_get_time(),model.mask);publish(in);return;
    }
    if(in.pulse && !in.estop) {
        // snap[0] is the older one: the positions one tick before the last good tick.
        std::memcpy(snap[0],snaps?snap[1]:now_pos,sizeof(snap[0]));
        std::memcpy(snap[1],now_pos,sizeof(snap[1]));
        std::memcpy(trv_snap[0],snaps?trv_snap[1]:now_trv,sizeof(trv_snap[0]));
        std::memcpy(trv_snap[1],now_trv,sizeof(trv_snap[1]));
        snaps=snaps?2:1;
    }
    if(model.pose_mode && (model.phase==Model::TRACKING || model.phase==Model::PARKING)) {
        // The pose stage owns the targets; report the largest driven one as the goal.
        int32_t goal=0;
        portENTER_CRITICAL(&track_lock);
        for(int i=0;i<6;++i) if(((model.mask>>i)&1) && std::abs(pose_pub.want[i])>std::abs(goal))goal=pose_pub.want[i];
        portEXIT_CRITICAL(&track_lock);
        model.pose_goal(goal);
    }
    // Build 26: the cue stage (pose task) found the first output of this LIVE run invalid: the run
    // ends as it did when the cue stage ran here.
    if(const uint32_t bad=live_bad_first.exchange(0)) {
        if(bad==live_run.load() && model.phase==Model::STREAM && model.stream_live && model.stream_stage==Model::S_RUN) {
            bool taken=false;const Model::Action a=model.stream_stop(model.token,model.arm_id,now,taken,"CUE_OUTPUT_INVALID");if(taken)apply(a);
        }
    }
    Request r;
    bool took_live=false;   // build 26: this pass took a COM:RAW of the LIVE run
    if(xQueueReceive(requests,&r,0)==pdTRUE) {
        if(r.kind==11 && r.live_q)tick_queued.fetch_sub(1);   // build 44b
        bool accepted=false;
        if(drop_busy() && !r.internal) {
            // Build 42b: nothing but the torque-drop homing's own requests while it runs (COM:STOP still ends it).
            serial_printf("DROP:BUSY kind=%d state=%s\r\n",r.kind,drop_state_name(drop.state));
        }
        else if(ah_busy() && !r.internal) {
            // Build 46: nothing but the automatic homing's own requests while it runs (COM:STOP still ends it).
            serial_printf("AUTOHOME:BUSY kind=%d state=%s\r\n",r.kind,ah_state_name(ah.state));
        }
        else if(r.kind==14) {
            // COM:PRB ENTER: only disarmed with nothing in flight (phase OFF). Gate closed,
            // engine stopped; it stays so, because no other request is taken under the hold.
            // Not with a pad set selected: the probes need the three counters it holds.
            accepted=!probe_hold.load() && model.phase==Model::OFF && !model.active() && !pad_set;
            if(accepted){halt();probe_hold.store(true);}
        } else if(r.kind==15) {
            // COM:PRB EXIT: only with the stream closed and no test running.
            // The release and the start of a test exclude each other (r14probe::claim_release).
            accepted=r14_probe_release(probe_hold);
        } else if(probe_hold.load()) {
            // Refused: the probes own the board until COM:PRB EXIT.
        } else if(r14_stream_m0_state()!=0 && r.kind!=3 && r.kind!=22 && r.kind!=48 &&   // build 47b: COM:ESTOP CAL / RESUME in a run
                  !(model.phase==Model::STREAM && model.stream_live && (r.kind==11 || r.kind==25 || r.kind==26))) {
            // Refused: the stream of motor 0 is in hand (or its engine has not given the pads
            // back yet). Only COM:KEEP and COM:STREAM STOP are taken; COM:STOP is no request.
        } else if((r.kind==2 || r.kind==10 || r.kind==20 || r.kind==21 || r.kind==23 || r.kind==24 || r.kind==31) && r14gear::arm_refusal()) {
            // Build 30: no arm and no stream unless the gear is 2 with nothing confirmed (build 29), or the
            // stored gear is the one the owner confirmed this boot.
            serial_printf("GEAR:REFUSED reason=%s gear=%d confirmed=%d kind=%d\r\n",r14gear::arm_refusal(),r14gear::now(),r14gear::confirmed().load(),r.kind);
        } else if(home_gated(r)) {
            // Build 39: no motion but homing until all six are homed since boot and the last power event.
            home_refusals.fetch_add(1);
            serial_printf("HOME:REFUSED reason=NEEDS_HOME homed=0x%02x kind=%d lost=%s\r\n",(unsigned)homed,r.kind,home_lost.load());
        } else if(r.kind==27) {
            // Build 30, COM:GEAR (op 0) / COM:GEAR CONFIRM (op 1): disarmed and still, nothing booked.
            accepted=model.phase==Model::OFF && !model.active() && books_zero() && r14gear::valid(int(r.n));
            for(int i=0;i<6 && accepted;++i)accepted=now_pos[i]==0 && now_tgt[i]==0;
            if(accepted && r.op==0) {
                accepted=p->set_gear!=nullptr && p->set_gear(int(r.n)) && r14gear::now()==int(r.n);
                if(accepted)r14gear::confirmed().store(0);
                // Build 46: a new stored gear voids the persistent confirmation (written only when one was stored).
                if(accepted && ah_gear_cf!=0 && p->setting_set && p->setting_set(r14auto::kKeyGearCf,0)){ah_gear_cf=0;ah_cf_stored=true;}
            } else if(accepted) {
                // Build 46 (owner A47: the board confirms the gear itself): the confirmation is kept in NVS (gear_cf) and taken
                // again at boot when it equals the stored gear. A store that fails keeps it for this boot only (as build 30).
                r14gear::confirmed().store(int(r.n));
                if(ah_gear_cf!=int32_t(r.n) && p->setting_set && p->setting_set(r14auto::kKeyGearCf,int32_t(r.n))){ah_gear_cf=int32_t(r.n);ah_cf_stored=true;}
            }
            const int g=r14gear::now(),cf=r14gear::confirmed().load();const char* why=r14gear::arm_refusal(g,cf);
            serial_printf("GEAR:gear=%d confirmed=%d arm_ok=%d why=%s\r\n",g,cf,why?0:1,why?why:"NONE");
        } else if(r.kind==28) {
            // Build 31, COM:LIMIT <deg>: the arm travel limit, the same rule as COM:GEAR (disarmed and
            // still, nothing booked, every count and target 0). The store first (a flash write: phase OFF,
            // the engine stopped), then the setting in RAM; a failed store changes nothing.
            accepted=model.phase==Model::OFF && !model.active() && books_zero() && r14limit::in_range(r.count);
            for(int i=0;i<6 && accepted;++i)accepted=now_pos[i]==0 && now_tgt[i]==0;
            if(accepted)accepted=p->setting_set!=nullptr && p->setting_set(kLimitKey,r.count);
            if(accepted){r14limit::slot().store(r.count);limit_stored=true;}
            limit_reply();
        } else if(r.kind==46) {
            // Build 46, COM:HOMEAFTER <ms>: the silence walk time (R14PoseStage.h home_after_ms), 0 or 500..600000. Between runs
            // only (phase OFF / FAULT, nothing active: a flash write); the store first, then the setting; a failed store changes nothing.
            accepted=(model.phase==Model::OFF || model.phase==Model::FAULT) && ah_rest(p) && r14::PoseStage::home_after_ok(r.count);
            if(accepted)accepted=p->setting_set!=nullptr && p->setting_set(r14auto::kKeyHomeAfter,r.count);
            if(accepted){home_after_a.store(r.count);home_after_stored=true;}
            serial_printf("HOMEAFTER:ok=%d ms=%ld stored=%d\r\n",accepted?1:0,(long)home_after_a.load(),home_after_stored?1:0);
        } else if(r.kind==47) {
            // Build 46, COM:AUTOHOME <op>: op 0 POWER, 1 BOOT (n 0|1), 2 LOAD (n rig_load), 3 PARAMS (pose[0..4], pose[5] FAR),
            // 4 CLEAR (all off / unset, no parameters), 5 SIMPOWER (n mask, count 1 on / 0 off: RAM, the power watch only),
            // 6 DRY (n 0|1, RAM). The stored settings: between runs only (phase OFF / FAULT, nothing active, no automatic homing
            // in hand); the store first, then RAM.
            r14auto::Settings s=ah_set;const char* why=nullptr;
            if(r.op==5){ah_sim_on=r.count!=0;ah_sim_mask=uint8_t(r.n&0x3f);accepted=true;}
            else if(r.op==6){ah_dry=r.n!=0;accepted=true;}
            else {
                if(r.op==0)s.on_power=r.n!=0;
                else if(r.op==1)s.at_boot=r.n!=0;
                else if(r.op==2)s.rig_load=int(r.n);
                else if(r.op==3){r14auto::Params q;q.speed=r.pose[0];q.approach=r.pose[1];q.travel=r.pose[2];q.reps=r.pose[3];q.timeout_s=r.pose[4];q.far=r.pose[5]!=0;
                                 if(!q.valid())why="PARAMS_RANGE"; else {s.p=q;s.have_params=true;}}
                else if(r.op==4)s=r14auto::Settings{};
                else why="BAD_OP";
                if(!why && !((model.phase==Model::OFF || model.phase==Model::FAULT) && ah_rest(p) && !ah_busy()))why="STATE";
                if(!why && !r14auto::save(p->setting_set,s))why="NVS_WRITE";
                if(!why){ah_set=s;ah_stored=r14auto::ST_OK;}
                accepted=!why;
            }
            serial_printf("AUTOHOME:set ok=%d op=%d why=%s on_power=%d at_boot=%d rig_load=%s params=%d sim=%d sim_mask=0x%02x dry=%d\r\n",accepted?1:0,r.op,why?why:"NONE",
                ah_set.on_power?1:0,ah_set.at_boot?1:0,r14auto::rig_load_name(ah_set.rig_load),ah_set.have_params?1:0,ah_sim_on?1:0,(unsigned)ah_sim_mask,ah_dry?1:0);
        } else if(r.kind==29 && r.op==1) {
            // Build 33, COM:LIVECFG (kind 29 op 1, so no new kind is compared on the way to COM:KEEP): the
            // ceilings of w20 / acc / w100, the same rule as COM:LIVE6CFG (no stream open). All three or none.
            r14m0::LiveCaps c;c.w20=r.lp.w20;c.acc=r.lp.acc;c.w100=r.lp.w100;
            accepted=model.phase!=Model::STREAM && r14_stream_m0_state()==0 && !r14m0::live_caps_refusal(c);
            if(accepted)accepted=r14m0::live_caps_set(c);
            livecfg_reply();
        } else if(r.kind==29 && r.op==2) {
            // Governor build, COM:GOV (kind 29 op 2, no new kind on the way to COM:KEEP): the pose governor's
            // setting, the same rule as COM:LIVECFG (no stream open). The next run's stage takes it at its start.
            accepted=model.phase!=Model::STREAM && r14_stream_m0_state()==0 && r.gt.valid() && r.gov_edge_md>=0 && r.gov_edge_md<=kGovEdgeMaxMd;
            if(accepted){portENTER_CRITICAL(&track_lock);gov_tune=r.gt;gov_edge_md=r.gov_edge_md;portEXIT_CRITICAL(&track_lock);}
            gov_reply();
        } else if(r.kind==29) {
            // Build 31css, COM:LIVE6CFG css 0|1: only with no stream open (while one is in hand the filter
            // above refuses every other request already). The next run of all six takes it at its open.
            accepted=model.phase!=Model::STREAM && r14_stream_m0_state()==0 && (r.count==0 || r.count==1);
            if(accepted)live6_css.store(r.count);
            live6cfg_reply();
        } else if(r.kind==20 || r.kind==21 || r.kind==23 || r.kind==24) {
            // Build 25: COM:STREAM LIVE (23) / COM:STREAM LIVE DRY (24): the same way in, with the
            // LIVE generator (r14m0::LiveGen) in place of the pattern.
            // COM:STREAM / COM:STREAM DRY: the pattern on motor 0 by the stream engine.
            // Motor: Model::stream (armed on axis 0 alone, referenced, at the untouched
            // reference). Dry: Model::stream_dry_start (no reference, the dry rule), with the
            // pin counter of axis 0 zeroed first: on a dry board it has no reference to keep.
            const bool dry=r.kind==21 || r.kind==24,live=r.kind==23 || r.kind==24;
            // Build 28: a LIVE run of more than axis 0 (r.lp.axes != 1, LiveGen6).
            const bool six=live && r.lp.axes!=1;
            // Build 31css: the shared speed scale of a run of all six, as COM:LIVE6CFG left it (0: build 31).
            r.lp.css=six && r.lp.axes==63?live6_css.load():0;
            bool ok=r14_stream_m0_can() && (dry || (six?books_zero():book0.load()==0));  // the dry way zeroes its own count below
            if(ok && dry) {
                m0_dry_wanted=true;
                // A dry board (no field supply, the inhibit asserted) without a reference has no
                // position to keep: the count a stopped dry stream left is zeroed with the counter.
                ok=!model.referenced && (model.phase==Model::OFF || model.phase==Model::FAULT) && r14_stream_m0_dry();
                // Build 28: after a LIVE6 dry run that ended away (books of lanes 1-5 standing), the axis-0
                // dry way zeroes every axis too; otherwise it is the build 26c line exactly.
                if(ok && !six && !books_zero() && bookn[1].load()|bookn[2].load()|bookn[3].load()|bookn[4].load()|bookn[5].load())ok=dry_zero(p);
                if(ok && !six){p->stop();p->clear_targets();p->reset_axis0();stop_pos[0]=0;ok=pcnt_unit_clear_count(counter)==ESP_OK;pad_shift[0]=0;}
                if(ok && six)ok=dry_zero(p);   // build 28: every axis and every counted unit
                if(ok)in=inputs(board,now,six?uint32_t(r.lp.axes):1u);
            }
            // Build 28, design review change 9: a run of one lane k > 0 is taken only with lane k
            // counted (the COM:PADSEL set in force holds it), so it always pin-counts its lane.
            const uint32_t expect=six?(1u|(uint32_t(pads_axes())&uint32_t(r.lp.axes))):1u;
            if(ok && six && r.lp.axes!=63 && !(expect&uint32_t(r.lp.axes))) {
                serial_printf("STREAM:REFUSED reason=LANE_NOT_COUNTED axes=%ld padsel=%d\r\n",(long)r.lp.axes,pad_set);ok=false;
            }
            // Build 33: the LIVE bounds again against the ceilings in force now (COM:LIVECFG is taken only
            // with no stream open, so they are the ones this run keeps). With the build 32 ceilings this
            // never refuses: the console check before it was the same.
            if(ok && live) {
                if(const char* why=r14m0::live_refusal(r.lp,live_caps_now())) {
                    serial_printf("STREAM:REFUSED reason=%s live=1 at=open w20=%ld acc=%ld w100=%ld\r\n",why,(long)r.lp.w20,(long)r.lp.acc,(long)r.lp.w100);ok=false;
                }
            }
            if(live && r.lp.src==1 && !pose_task_h)ok=false;   // no task for the pose stage: no COM:RAW run
            // Build 44: a TICK run needs the cue task and both timers.
            if(ok && live && r.lp.src==1 && tick_mode_now() && (!cue_task_h || !cue_timer || !pose_timer)){serial_printf("STREAM:REFUSED reason=TICK_NOT_READY\r\n");ok=false;}
            // Build 43: a game stream (COM:RAW, src 1) only on a bound profile whose digest the board holds now (PROFILE:REFUSED).
            if(ok && live && r.lp.src==1 && prof_start_refusal(r.token))ok=false;
            if(live)ok=ok && (dry?model.stream_live_dry_start(r.token,r.lp,now,in):model.stream_live_start(r.token,r.id,r.lp,now,in));
            else ok=ok && (dry?model.stream_dry_start(r.token,r.sp,now,in):model.stream(r.token,r.id,r.sp,now,in));
            if(ok && six)model.stream_counted=uint8_t(expect);
            if(ok) {
                M0Pub m=m0_pub;++m.seq;m.dry=dry;m.live=live;m.lp=r.lp;m.have=false;m.p=r.sp;m.r=R14StreamM0Result();m.end="RUNNING";
                // Build 47: a run's first session books from the counts it opens at (0); no frame of it ignored yet.
                portENTER_CRITICAL(&es_lock);for(int i=0;i<6;++i)es_sbase[i]=0;portEXIT_CRITICAL(&es_lock);es_frames_run=0;
                m.pos_before=in.position;m.pin_before=in.pad_count;
                // Engine 0 off the pads: stopped (its gate low, its poll loop parked), then its
                // soft limit of axis 0 wide enough for the way home.
                p->stop();
                // The transport of the stream stands on the memory of the pose capture (24 kB:
                // the heap alone does not hold it). The capture is ended and empty from here.
                track_off();cap_on.store(false);cap_count.store(0);
                r14_stream_m0_lend(cap,sizeof(cap));
                // Build 28: the soft limit of every driven axis, for its way home.
                const uint8_t wide=six?uint8_t(r.lp.axes):uint8_t(1);
                bool up=p->ready();
                const int32_t m0w=m0_window_now();   // build 31: the travel limit at the gear (41666 / 83333 at 60 degrees)
                for(int i=0;i<6 && up;++i)if((wide>>i)&1)up=p->set_limits(i,-m0w,m0w);
                if(up) {
                    m0_wide=true;m0_wide_mask=wide;
                    r14_stream_m0_permit(true);
                    uint32_t st[32]={};if(six)p->engine_stats(st,false);
                    m.start=six?r14_stream_live6_start(r.lp,dry,expect,st[15]):live?r14_stream_m0_start_live(r.lp,dry):r14_stream_m0_start(r.sp,dry);
                    up=m.start==0;
                }
                if(up && live) {
                    live_lt_puts.store(0);live_lt_refused.store(0);live_pose_puts.store(0);live_pose_refused.store(0);
                    live_win.store(r.lp.win);   // build 29, before the first COM:RAW of the run (live_raw)
                    live_first=r.lp.src==1;
                    live_run.fetch_add(1);xQueueReset(cue_q);   // build 26: a new run, before pose_live is set
                    // Build 44: a game run in COM:CUEMODE TICK: an empty ring, fresh counters, both timers from the open on.
                    portENTER_CRITICAL(&track_lock);const r14::CueTune ctn=cue_tune;portEXIT_CRITICAL(&track_lock);
                    const bool tick=r.lp.src==1 && ctn.ticked();   // build 46: TICK or PLAY
                    if(tick) {
                        portENTER_CRITICAL(&track_lock);tick_ring.clear();tick_play.start();tick_play_on=ctn.mode==r14::CueTune::kModePlay;tick_pub=TickPub{};tick_pub.run=live_run.load();tick_pub.tick_hz=ctn.tick_hz;tick_setup.run=0;portEXIT_CRITICAL(&track_lock);
                        portENTER_CRITICAL(&track_lock);tick_poll_have=false;tick_poll_last_n=0;tick_poll_last_rx=0;tick_in=TickIntake{};portEXIT_CRITICAL(&track_lock);tick_fed_applied=0;tick_queued.store(0);tick_first_wait.store(false);   // 44b: under the lock (the console reads them)
                    }
                    portENTER_CRITICAL(&track_lock);pose_live=r.lp.src==1;pose_live6=r.lp.src==1 && six;pose_live_acc=r.lp.src==1?r.lp.acc:0;portEXIT_CRITICAL(&track_lock);
                    pose_live_a.store(r.lp.src==1 && pose_task_h!=nullptr);
                    if(tick && !tick_start(ctn.tick_hz))up=false;
                }
                portENTER_CRITICAL(&status_lock);m0_pub=m;portEXIT_CRITICAL(&status_lock);
                if(!up){r14_stream_m0_permit(false);model.fault("STREAM_OPEN_FAILED");stopped(true);}
                accepted=up;
            }
            if(!accepted)m0_dry_wanted=model.phase==Model::STREAM && model.stream_dry;
        } else if(r.kind==22) {
            // COM:STREAM STOP: the ordered end. What is linked plays out; engine 0 walks home.
            bool taken=false;
            const Model::Action a=model.stream_stop(r.token,r.id,now,taken);
            accepted=taken;
            if(taken)apply(a);
        } else if(r.kind==25) {
            // COM:LT: a count target for the LIVE run in hand (src 0). Test drivers only.
            accepted=model.stream_feed(r.token,r.id,0,now) && r14_stream_m0_live_put(int32_t(r.count));
            if(accepted)live_lt_puts.fetch_add(1); else live_lt_refused.fetch_add(1);
        } else if(r.kind==26) {
            // Build 28, COM:LT6: six count targets, one set, for the LIVE6 run in hand (src 0). Test
            // drivers on the dry board only for more than one lane (the model refuses src 0 there on
            // the motors); one lane k on the bench ladder.
            accepted=model.stream_feed(r.token,r.id,0,now) && r14_stream_live6_put(r.pose);
            if(accepted)live_lt_puts.fetch_add(1); else live_lt_refused.fetch_add(1);
        } else if(r.kind==11 && model.phase==Model::STREAM && model.stream_live && (model.stream_paused() || model.stream_stage==Model::S_REREF || model.stream_stage==Model::S_FAST ||
                  ((model.stream_stage==Model::S_HOME || model.stream_stage==Model::S_SETTLE) && model.es_after!=0))) {
            // Build 47: a game frame while the run is paused (or resuming, or re-referencing): taken, ignored, counted (no reply).
            ++es_frames;++es_frames_run;accepted=true;
        } else if(r.kind==48) {
            // Build 47, COM:ESTOP <op>: 0 MODE (n), 1 UNC (count md), 2 NPAUSE (count), 3 RESUME. The settings: between runs only
            // (phase OFF / FAULT, nothing active: a flash write); the store first, then RAM. RESUME: in the pause, released.
            const char* why=nullptr;r14pause::Settings s=es_set;
            if(r.op==4) {
                // Build 47b: COM:ESTOP CAL: the next reset re-references; the error it finds calibrates D (stored when it agrees).
                es_cal_pending=true;model.es_force_reref=true;
            } else if(r.op==3) {
                if(r.token!=model.token || r.id!=model.arm_id)why="TOKEN";
                else if(!model.es_resume(in.estop))why=model.stream_paused()?"NOT_RELEASED":"NOT_PAUSED";
            } else if(r.op==5 || r.op==6) {
                // Build 47c: COM:ESTOP FAST fast|full (op 5), COM:ESTOP FASTCFG <spd_mdps> <acc_mdps2> <dn_md> <unc_md> <reps> (op 6): NVS
                // ef_*, between runs only (a flash write), the store first, then RAM.
                r14fast::Settings f=ef_set;
                if(r.op==5)f.way=int(r.n); else {f.spd=r.pose[0];f.acc=r.pose[1];f.dn=r.pose[2];f.unc=r.pose[3];f.reps=r.pose[4];}
                if(!f.valid())why="RANGE";
                if(!why && !((model.phase==Model::OFF || model.phase==Model::FAULT) && ah_rest(p)))why="STATE";
                if(!why && !r14fast::save(p->setting_set,f))why="NVS_WRITE";
                if(!why){ef_set=f;ef_stored=r14fast::ST_OK;}
            } else {
                if(r.op==0)s.mode=int(r.n); else if(r.op==1)s.unc_md=r.count; else if(r.op==2)s.npause=r.count; else why="BAD_OP";
                if(!why && !s.valid())why="RANGE";
                if(!why && !((model.phase==Model::OFF || model.phase==Model::FAULT) && ah_rest(p)))why="STATE";
                if(!why && !r14pause::save(p->setting_set,s))why="NVS_WRITE";
                if(!why){es_set=s;es_stored=r14pause::ST_OK;}
            }
            accepted=!why;
            serial_printf("ESTOP:set ok=%d op=%d why=%s mode=%s unc_md=%ld npause=%ld stored=%d way=%s ef=%ld,%ld,%ld,%ld,%ld ef_stored=%d\r\n",accepted?1:0,r.op,why?why:"NONE",
                r14pause::mode_name(es_set.mode),(long)es_set.unc_md,(long)es_set.npause,es_stored,r14fast::way_name(ef_set.way),(long)ef_set.spd,(long)ef_set.acc,
                (long)ef_set.dn,(long)ef_set.unc,(long)ef_set.reps,ef_stored);
        } else if(r.kind==11 && model.phase==Model::STREAM && model.stream_live) {
            // COM:RAW into the LIVE run in hand (src 1): the cue stage (pose task, build 26) and the
            // pose stage as for a cued run; the stage's axis-0 count goes to the stream (pose_tick).
            accepted=live_raw(r,now,p);
            took_live=accepted;
        } else if(r.kind==1) {
            in=inputs(board,now,r.mask);
            // A counted axis outside the mask is not declared home by this reference: its pin
            // count must stand at 0 as its booked count does (other_axes_zero), or the reference
            // is refused and the count stays to be looked at.
            const int off=Model::pad_off(in,0,false,uint8_t(~r.mask));
            if(off)serial_printf("PADREF:refused axis=%d pin=%ld\r\n",off,(long)pad_pin[off]);
            else if(model.reference(r.token,now,in,r.mask)) {
                // Build 37: a sensor-referenced axis stays so only if this reference re-zeroes it where it is 0 exactly.
                for(int i=0;i<6;++i)if(((r.mask>>i)&1) && (p->position(i)!=0 || p->target(i)!=0 || unc[i]!=0) && ((homed>>i)&1)){homed&=uint8_t(~(1u<<i));home_lost.store("REF_AWAY_FROM_HOME");}
                // Engine stopped: zero axis 0 and the masked axes, then bound every axis.
                halt();p->reset_axis0();
                bool limits=true;
                for(int i=0;i<6;++i) {
                    const bool on=(r.mask>>i)&1;
                    if(on)p->reset_axis(i);
                    const int32_t window=on?Model::kTrackWindow:0;
                    limits=p->set_limits(i,-window,window) && limits;
                }
                portENTER_CRITICAL(&track_lock);seg=Segment{};portEXIT_CRITICAL(&track_lock);
                // The counters of the masked axes are zeroed with their counts; those of the
                // others read 0 already (checked above) and are left alone.
                for(const auto& s:pad_slot)if(s.unit && ((r.mask>>s.axis)&1) && pcnt_unit_clear_count(s.unit)!=ESP_OK)limits=false;
                pad_rec=PadRec{};
                if(limits && pcnt_unit_clear_count(counter)==ESP_OK)accepted=true;
                else {model.fault("REFERENCE_SETUP_FAILED");halt();}
                // Build 47: the counters of the masked axes (and axis 0's) are zeroed: nothing is held back any more; a new
                // reference clears the bound of those axes (and the count of pauses when it is all six).
                if(accepted) {
                    pad_shift[0]=0;for(int i=0;i<6;++i)if((r.mask>>i)&1){pad_shift[i]=0;es_books.clear_axis(i);}
                    if((r.mask&0x3f)==0x3f)es_books.pauses_ref=0;
                }
                // A new reference is the only thing that clears the count uncertainty.
                for(int i=0;i<6;++i){stop_pos[i]=p->position(i);unc[i]=0;}
                snaps=0;doubt_ticks=0;
            }
            in=inputs(board,esp_timer_get_time(),model.mask);
        } else if(r.kind==2) {
            accepted=model.arm(r.token,now,in);
            if(accepted){pad_peak=PadPeak{};std::memset(pads_peak,0,sizeof(pads_peak));std::memset(pads_peak_us,0,sizeof(pads_peak_us));apply(Model::TORQUE);}
        } else if(r.kind==3)accepted=model.keep(r.token,r.id,now);
        else if(r.kind==4)accepted=model.move(r.token,r.id,r.count,now,in);
        else if(r.kind==5) {
            const bool first=model.phase!=Model::TRACKING;
            accepted=model.track(r.token,r.id,r.count,r.interval,now,in);
            if(accepted) {
                portENTER_CRITICAL(&track_lock);
                if(first)seg.last=0;
                seg.mask=model.mask;seg.start=seg.last;seg.goal=r.count;
                seg.t0=esp_timer_get_time();seg.dur=int64_t(r.interval)*1000;seg.on=true;
                portEXIT_CRITICAL(&track_lock);
            }
        } else if(r.kind==6) {
            accepted=model.disarm(r.token,r.id,in);
            if(accepted){stopped(false);in=inputs(board,esp_timer_get_time(),model.mask);}
        } else if(r.kind==7) {
            // Filter, rate and ramp settings change only between runs. At a held stop the new
            // window must still contain every held count: the stage clamps its targets to it.
            // The rate is taken against the working maximum (COM:RATEMAX), not the hard limit.
            accepted=!model.active() && r.tune.valid() && r.tune.rate<=rate_limit.cur;
            for(int i=0;i<6 && model.away;++i)
                if(((model.mask>>i)&1) && (stop_pos[i]>r.tune.window || stop_pos[i] < -r.tune.window))accepted=false;
            if(accepted){tune=r.tune;model.in_ms=uint32_t(tune.in_ms);model.out_ms=uint32_t(tune.out_ms);prof_clear("CHANGED_AFTER_BIND");}   // build 43
        } else if(r.kind==8) {
            // The first pose of an arm starts the stage, at the reference or at held counts.
            // An arm that streams COM:RAW takes no COM:POSE.
            const bool first=model.phase==Model::ARMED;
            accepted=(first || stream!=11) && model.pose(r.token,r.id,r.interval,now,in);
            if(accepted) {
                float next[6];
                for(int i=0;i<6;++i)next[i]=float(r.pose[i])*(i<3?1e-3f:1e-6f);
                if(first || stream!=8){stream=8;portENTER_CRITICAL(&track_lock);cue_pub.run=false;portEXIT_CRITICAL(&track_lock);}
                (void)publish_pose(first,next,r);
            }
        } else if(r.kind==11) {
            // COM:RAW: one telemetry frame through the cue engine, then the pose path of COM:POSE.
            // The first frame of an arm restarts the cue filters at their steady state for that
            // frame; after that only the frame index and a stream gap decide (R14CueStage.h).
            // The frame interval must be the period the cue filters are computed for. Only a
            // frame the stage marks FORWARD becomes a pose packet: a repeated index is dropped,
            // and after a prime inside a run the frames are withheld until the pose stage has
            // seen a stream gap, so it eases out and rejoins at gain 0.
            const bool first=model.phase==Model::ARMED;
            // Build 43: the first frame of a cued arm needs the bound, verified profile; every frame the bound game's tag.
            const bool prof_ok=(!first || !prof_start_refusal(r.token)) && prof_frame(r);
            // Build 44: the cued engine-0 arm steps per frame only (COM:CUEMODE FRAME, COM:RAW); a TICK setting is for LIVE runs.
            accepted=prof_ok && cue_set && p->axis_scales && (first || stream!=8) && cue_tune.interval_ok(r.interval) &&
                     cue_tune.mode==r14::CueTune::kModeFrame && !r.iv_us &&
                     model.pose(r.token,r.id,r.interval,now,in);
            if(accepted) {
                if(first || stream!=11) {
                    float scale[6];p->axis_scales(scale);
                    cue.start(cue_tune,scale,tune.gap_ms);stream=11;
                    portENTER_CRITICAL(&track_lock);cue_pub=CuePub{};portEXIT_CRITICAL(&track_lock);
                }
                float pct[6],next[6];
                for(int i=0;i<6;++i)pct[i]=float(r.pose[i])*1e-3f;
                const int64_t t0=esp_timer_get_time();
                const bool ok=cue.feed(r.n,pct,t0,next);
                cue_publish(cue,stream==11,int32_t(esp_timer_get_time()-t0));
                if(ok) {
                    // The first frame of an arm is always FORWARD (start() precedes it).
                    if(cue.got==r14::CueStage::FORWARD)cue.forwarded(publish_pose(first,next,r));
                } else {
                    // Not finite: never forwarded. In a run the stage sees silence (its gap path);
                    // on the first frame of an arm there is no stage yet, so the arm ends in a fault.
                    accepted=false;
                    if(first){model.fault("CUE_OUTPUT_INVALID");stopped(true);in=inputs(board,esp_timer_get_time(),model.mask);}
                }
            }
        } else if(r.kind==12 && (r.cue_what==6 || r.cue_what==7)) {
            // Build 36, COM:CUEENV: one field of the envelope (6: op r14::cuelive::EnvOp, axis in count, values in
            // pose[0..2]) or SAVE (7, a flash write: phase OFF, as COM:CUEAX SAVE). Between runs only.
            static r14::cuelive::Env e;   // static: the poll task's stack does not grow
            portENTER_CRITICAL(&track_lock);e=cue_env;portEXIT_CRITICAL(&track_lock);
            accepted=!model.active();
            if(r.cue_what==6) {
                r14::cuelive::EnvReq q;q.op=r.op;q.axis=r.count;for(int i=0;i<3;++i)q.v[i]=r.pose[i];
                accepted=accepted && r14::cuelive::apply_env(e,q);
                if(accepted){portENTER_CRITICAL(&track_lock);cue_env=e;portEXIT_CRITICAL(&track_lock);}
            } else {
                const bool tried=accepted && model.phase==Model::OFF && p->setting_set!=nullptr;
                accepted=tried && r14::cuelive::env_save(p->setting_set,e);
                portENTER_CRITICAL(&track_lock);
                if(accepted){cueenv_stored=e.set?r14::cueax::OK:r14::cueax::NONE;cueenv_saved=e;}
                else if(tried)cueenv_stored=r14::cueax::BAD;   // a write was tried: the store may be cut short
                portEXIT_CRITICAL(&track_lock);
                serial_printf("CUEENV:saved=%d stored=%s\r\n",accepted?1:0,r14::cueax::stored_name(cueenv_stored));
            }
        } else if(r.kind==12) {
            // Cue settings change only between runs, as the tune does (kind 7).
            r14::CueTune t=cue_tune;
            if(r.cue_what==1){t.preset=r.cue.preset;t.wo=r14::CueWash{};}   // build 43: a preset drops a COM:CUEWASH override
            else if(r.cue_what==8) {
                // Build 43, COM:CUEWASH (R14CueWash.h): op 0 an axis (count), 1 TILT, 2 PRESET; values in pose[0..4]. RAM only.
                r14::cuewash::Req q;q.op=r.op;q.axis=r.count;for(int i=0;i<5;++i)q.v[i]=r.pose[i];
                r14::cuewash::take(t.preset,t.wo,q);
            }
            else if(r.cue_what==3)t.tilt=r.cue.tilt;   // COM:TILT (build 26d); does not set cue_set
            else if(r.cue_what==9){t.mode=r.op;t.tick_hz=r.count;}   // build 44: COM:CUEMODE; does not set cue_set
            else if(r.cue_what==4) {
                // Build 35, COM:CUEAX <axis> g lp (op = axis) or RESET (op 6); does not set cue_set.
                if(r.op>=0 && r.op<6){t.ax.gain_milli[r.op]=r.cue.ax.gain_milli[r.op];t.ax.lp_mhz[r.op]=r.cue.ax.lp_mhz[r.op];}
                else t.ax=r14::CueAxes{};
            }
            else if(r.cue_what!=5){t.gain=r.cue.gain;t.lim_pct=r.cue.lim_pct;t.in_lp_hz=r.cue.in_lp_hz;t.hz=r.cue.hz;}
            accepted=!model.active() && t.valid();
            if(accepted && r.cue_what==5) {
                // Build 35, COM:CUEAX SAVE: the values in force to the store (a flash write: disarmed, as
                // COM:LIMIT; the store call itself refuses while the engine runs). The tune is unchanged.
                accepted=model.phase==Model::OFF && p->setting_set!=nullptr && r14::cueax::save(p->setting_set,t.ax);
                portENTER_CRITICAL(&track_lock);
                if(accepted){cueax_stored=r14::cueax::OK;cueax_saved=t.ax;}
                else if(model.phase==Model::OFF && p->setting_set)cueax_stored=r14::cueax::BAD;   // a write was tried: the store may be cut short
                portEXIT_CRITICAL(&track_lock);
                serial_printf("CUEAX:saved=%d stored=%s\r\n",accepted?1:0,r14::cueax::stored_name(cueax_stored));
            } else if(accepted) {
                portENTER_CRITICAL(&track_lock);cue_tune=t;if(r.cue_what==2)cue_set=true;portEXIT_CRITICAL(&track_lock);
                if(r.cue_what==1)serial_printf("MCA:preset=%s\r\n",kCuePresets[t.preset]);
                prof_clear("CHANGED_AFTER_BIND");   // build 43: a digested value was set after the bind
            }
        } else if(r.kind==43) {
            // Build 43, COM:PROFILE <token> <game> <digest> (op 0) / COM:PROFILE CLEAR (op 1). A bind is taken disarmed only
            // (phase OFF, nothing active, no stream open), after the setup lines before it in this queue: the board's own digest
            // of what it holds then is reported beside the one bound (match=1 when equal). It binds either way; a game stream
            // starts only on match (prof_start_refusal), so the host's refusal and the board's are the same comparison.
            if(r.op==1){accepted=true;prof_clear("CLEAR");}
            else {
                accepted=model.phase==Model::OFF && !model.active() && r14_stream_m0_state()==0 && r.token && r14::profile::game_ok(r.n);
                const uint32_t board=prof_board_digest(r.n);
                if(accepted){prof.bind(r.token,r.n,r.interval,board);prof_phase_prev=model.phase;prof_publish();}
                char d[9],b[9];r14::profile::hex8(r.interval,d);r14::profile::hex8(board,b);
                serial_printf("PROFILE:bind ok=%d token=%lu game=%lu digest=%s board=%s match=%d phase=%d\r\n",accepted?1:0,(unsigned long)r.token,
                    (unsigned long)r.n,d,b,accepted && board==r.interval?1:0,int(model.phase));
            }
        } else if(r.kind==9) {
            // COM:PARK: ease home and stay. Armed with no run yet, the stage starts at the
            // present counts with no pose, so it only returns the held counts to the reference.
            const bool first=model.phase==Model::ARMED;
            accepted=model.park(r.token,r.id,now,in);
            if(accepted) {
                portENTER_CRITICAL(&track_lock);
                if(first) {
                    pose_tune=tune;pose_mask=model.mask;pose_reset=true;pose_pub=PosePub{};
                    std::memcpy(pose_base,now_pos,sizeof(pose_base));
                    pose_in=r14::PoseInput{};pose_in.t0=esp_timer_get_time();pose_on=true;
                    stream=0;cue_pub.run=false;
                }
                pose_in.park=true;
                portEXIT_CRITICAL(&track_lock);
            }
        } else if(r.kind==10) {
            // COM:REARM: arm again at the held counts; then only a pose or a park may follow.
            accepted=model.rearm(r.token,now,in);
            if(accepted){pad_peak=PadPeak{};std::memset(pads_peak,0,sizeof(pads_peak));std::memset(pads_peak_us,0,sizeof(pads_peak_us));snaps=0;apply(Model::TORQUE);}
        } else if(r.kind==13) {
            // COM:RATEMAX: the working maximum of the pose rate changes only between runs, as
            // the tune does (kind 7). op 0 sets it, 1 saves it (boot value or preset), 2 takes
            // a saved one. The save is a flash write that holds this task up: it is taken only
            // disarmed (phase OFF: engine stopped, no arm held by its drive away from the
            // reference), not at a held stop and not in a fault.
            // A tune rate above the new maximum comes down to it.
            accepted=!model.active() && (r.op!=1 || model.phase==Model::OFF);
            if(accepted) {
                if(r.op==0)accepted=rate_limit.set(r.count);
                else if(r.op==1)accepted=rate_limit.save(r.count,p->setting_set);
                else accepted=rate_limit.recall(r.count);
            }
            if(accepted) {
                const int32_t rate_was=tune.rate;
                tune.rate=rate_limit.bound(tune.rate);
                if(tune.rate!=rate_was)prof_clear("CHANGED_AFTER_BIND");   // build 43: the digested COM:TUNE rate came down
                serial_printf("RATEMAX:cur=%ld hard=%ld tune_rate=%ld\r\n",(long)rate_limit.cur,(long)r14::PoseTune::kRateCeiling,(long)tune.rate);
            }
        } else if(r.kind==16) {
            // COM:WIDTH: the STEP high time of the engine, 2 us (as built) or 1 us. Only
            // disarmed (phase OFF: gate closed, engine stopped) with all six counts and targets
            // 0; the engine itself takes it only stopped, with every gate latched LOW for its
            // counted latch events (never before the first arm since boot). RAM only: a boot
            // brings 2 us back. The three operators share it: all six motors together.
            accepted=model.phase==Model::OFF && p->engine_width!=nullptr;
            for(int i=0;i<6 && accepted;++i)accepted=now_pos[i]==0 && now_tgt[i]==0;
            if(accepted)accepted=p->engine_width(r.n)==r.n;
            if(p->engine_width)serial_printf("WIDTH:us=%lu\r\n",(unsigned long)p->engine_width(0));
        } else if(r.kind==17) {
            // COM:BURST OPEN: the burst source is made (one RMT transmit channel; it stays for
            // this boot). Only disarmed: making it re-points STEP0 for a moment.
            accepted=model.phase==Model::OFF && r14_burst_open();
        } else if(r.kind==18) {
            // COM:BURST: a run of 500 kHz bursts on axis 0 (Model::burst). Its first lead step is this tick's action.
            accepted=r14_burst_ready() && book0.load()==0 &&
                model.burst(r.token,r.id,r.count,r.n,r.interval,uint32_t(r.op),r.cue_what!=0,now,in,r.mask);
        } else if(r.kind==19) {
            // COM:PADSEL: which axes of 1-5 are counted on their STEP pins. Only disarmed (phase
            // OFF: gate closed, engine stopped) with all six counts and targets 0, so every
            // counter starts at the count of its axis. All of the set or none: on a failure no
            // set is selected. The record of a stop stands (a reference clears it). Not while a
            // counter in hand reads a pulse its axis never booked: that count would be lost.
            // Build 28: on a dry board without a reference, the counts a dry run left (STREAM_DRY_ENDED_AWAY)
            // are zeroed first, as the dry way in zeroes them: a dry board has no position to keep.
            if(model.phase==Model::OFF && !model.referenced && r14_stream_m0_state()==0 && r14_stream_m0_dry() && dry_zero(p))
                in=inputs(board,esp_timer_get_time(),model.mask);
            accepted=model.phase==Model::OFF && !Model::pad_off(in,0,false);
            for(int i=0;i<6 && accepted;++i)accepted=now_pos[i]==0 && now_tgt[i]==0;
            if(accepted){accepted=pads_open(int(r.n));in=inputs(board,esp_timer_get_time(),model.mask);}
            serial_printf("PADSEL:set=%d axes=%d\r\n",pad_set,pads_axes());
        }
        else if(r.kind==31) {
            // Build 37, COM:SEEK: the homing seek of one axis (R14Homing.h, Model::seek_start). The request is
            // in the fields of Request: count axis, op dir, cue_what mode, pose speed approach travel reps
            // timeout flags (1 FAR, 2 DOWN).
            r14home::Request q;q.axis=r.count;q.dir=r.op;q.mode=r.cue_what;q.speed=r.pose[0];q.approach=r.pose[1];q.travel=r.pose[2];
            q.reps=r.pose[3];q.timeout_s=r.pose[4];q.beyond=(r.pose[5]&1)!=0;q.down=(r.pose[5]&2)!=0;q.below=(r.pose[5]&4)!=0;q.above=(r.pose[5]&8)!=0;
            r14home::Params sp;const char* why=nullptr;const char* guard=nullptr;
            if(!books_zero() || m0_wide)why="BOOKS";
            else if(!(why=r14home::make_params(q,r14gear::now(),r14limit::now_counts(),home_cal,sp))) {
                // Build 42: the start guard on the sensor now and the axis' hint (R14Homing.h plan_start).
                const int a=sp.axis;
                guard=why=r14home::plan_start(sp,((in.hall_closed>>a)&1)!=0,hints.ram[a],r14gear::now(),home_cal.ax[a].set?home_cal.ax[a].offset:0);
                if(guard){last_refusal=guard;last_refused=uint8_t(1u<<a);}
                else if(!model.seek_start(r.token,r.id,sp,now,in))why="STATE";
                else {
                    for(int i=0;i<6;++i){hint_before[i]=hints.ram[i];last_plan[i]=i==a?r14home::plan_code(sp.plan):'-';}
                    hint_homed0=homed;hint_seek=true;hint_six=false;last_refusal="NONE";last_refused=0;
                }
            }
            if(!why) {
                // The engine stops for the soft limit of the axis (the search bound and a margin), then
                // goes on; the end of the run brings the limit back (m0_wide, as after a stream).
                // Build 42: the limit is the plan's (up / down about the start; symmetric before build 42).
                const int32_t wu=sp.up_bound+64,wd=sp.dn_bound+64;
                p->stop();
                bool up=p->ready() && (sp.dir>0?p->set_limits(sp.axis,-wd,wu):p->set_limits(sp.axis,-wu,wd));
                if(up){m0_wide=true;m0_wide_mask=uint8_t(1u<<sp.axis);}
                hints.before_motion(p->setting_set);   // build 42: the engine is stopped here
                up=up && p->resume();
                if(!up){model.fault("SEEK_SETUP_FAILED");stopped(true);}
                else {accepted=true;pad_peak=PadPeak{};if(q.mode==1)ref_approach_mdps=q.approach;}   // build 47c
            }
            if(why)serial_printf("SEEK:REFUSED reason=%s\r\n",why);
            if(guard)serial_printf("SEEK:GUARD axis=%d hall=0x%02x hint=%s need=%ld\r\n",(int)q.axis,(unsigned)in.hall_closed,r14home::hint_class_name(hints.ram[q.axis].cls),(long)sp.need_dn);
        } else if(r.kind==33) {
            // Build 39, COM:SEEK6: the homing seek of every axis of a mask at the same time (R14Homing.h,
            // Model::seek6_start). Fields: count mask, op down mask, cue_what mode, pose speed approach travel
            // reps timeout far. Each axis's dir and offset come from its calibration.
            r14home::Request6 q;q.mask=r.count;q.down_mask=r.op;q.mode=r.cue_what;q.speed=r.pose[0];q.approach=r.pose[1];q.travel=r.pose[2];
            // Build 42: pose[5] bit 0 FAR, bits 8-13 the BELOW mask.
            q.reps=r.pose[3];q.timeout_s=r.pose[4];q.beyond=(r.pose[5]&1)!=0;q.below_mask=(r.pose[5]>>8)&0x3f;
            // Build 42b: the ABOVE mask in mask (bits 0-5), the DROP dwell in interval (ms, 0 none).
            q.above_mask=int32_t(r.mask&0x3f);q.drop_ms=int32_t(r.interval);
            r14home::Params sp[6];const char* why=nullptr;int bad=-1;uint8_t refused=0;int32_t need[6]={};bool dropped=false;
            if(q.drop_ms)q.below_mask=q.mask;   // the drop: every axis seeks up as BELOW once it fell
            if(!books_zero() || m0_wide)why="BOOKS";
            else if(!(why=r14home::make_params6(q,r14gear::now(),r14limit::now_counts(),home_cal,sp,&bad))) {
                if(q.drop_ms) {
                    // Build 42b: torque-drop homing. The R14 has ONE torque latch for all six (torque_q_all): mask 63 only.
                    if(q.mask!=63){why="DROP_NEEDS_ALL_SIX";bad=-1;}
                    else if(!model.seek6_can(r.token,r.id,63,in))why="STATE";
                    else {drop_begin(q,r.token,now,p);dropped=true;accepted=true;}
                } else {
                // Build 42: the start guard of every axis of the mask; all or nothing.
                why=r14home::plan_start6(sp,uint8_t(q.mask),in.hall_closed,hints.ram,r14gear::now(),home_cal,&bad,&refused,need);
                if(why){last_refusal=why;last_refused=refused;}
                else if(!model.seek6_start(r.token,r.id,uint8_t(q.mask),sp,now,in))why="STATE";
                else {
                    for(int i=0;i<6;++i){hint_before[i]=hints.ram[i];last_plan[i]=((q.mask>>i)&1)?r14home::plan_code(sp[i].plan):'-';}
                    hint_homed0=homed;hint_seek=true;hint_six=true;last_refusal="NONE";last_refused=0;
                }
                }
            }
            if(!why && !dropped) {
                // The engine stops for the soft limit of every axis of the mask (its own search bound and a
                // margin), then goes on; the end of the run brings every one back (m0_wide_mask).
                // Build 42: each the plan's bounds (up / down about the start).
                p->stop();
                bool up=p->ready();
                for(int i=0;i<6 && up;++i)if((q.mask>>i)&1) {
                    const int32_t wu=sp[i].up_bound+64,wd=sp[i].dn_bound+64;
                    up=sp[i].dir>0?p->set_limits(i,-wd,wu):p->set_limits(i,-wu,wd);
                }
                m0_wide=true;m0_wide_mask=uint8_t(q.mask);
                hints.before_motion(p->setting_set);   // build 42: the engine is stopped here
                up=up && p->resume();
                if(!up){model.fault("SEEK_SETUP_FAILED");stopped(true);}
                else {accepted=true;pad_peak=PadPeak{};if(q.mode==1)ref_approach_mdps=q.approach;}   // build 47c
            }
            if(why){serial_printf("SEEK6:REFUSED reason=%s axis=%d\r\n",why,bad);seek6_refused_why=why;++seek6_refused_n;}   // build 46: read by the automatic homing
            if(refused)serial_printf("SEEK6:GUARD refused=0x%02x hall=0x%02x need=%ld,%ld,%ld,%ld,%ld,%ld\r\n",(unsigned)refused,(unsigned)in.hall_closed,
                (long)need[0],(long)need[1],(long)need[2],(long)need[3],(long)need[4],(long)need[5]);
        } else if(r.kind==32) {
            // Build 37, COM:HOMECAL: the home calibration and max steps (count axis, op, pose offset dir clock max).
            // Set / off / max between runs only (not active); SAVE and LOAD disarmed (phase OFF: a flash access).
            r14home::CalCmd c;c.op=r.op;c.axis=r.count;c.offset=r.pose[0];c.dir=r.pose[1];c.clock=r.pose[2];c.max=r.pose[3];
            static const char* const kOp[5]={"set","off","save","load","max"};
            const char* why=nullptr;
            if(c.op==0 || c.op==1 || c.op==4)why=model.active()?"STATE":r14home::apply_cal(home_cal,c,r14gear::now());
            else if(model.phase!=Model::OFF || model.active())why="STATE";
            else if(c.op==2) {
                if(!p->setting_set || !r14home::save(p->setting_set,home_cal))why="NVS_WRITE";
                else {home_nvs=home_cal;home_stored=home_cal.any()?r14home::OK:r14home::NONE;}
            } else {
                r14home::Cal l;const int st=r14home::load(p->setting_get,l);
                if(st==r14home::BAD){why="STORE_BAD";home_stored=st;}
                else {home_cal=l;home_nvs=l;home_stored=st;}
            }
            cal_dirty=true;accepted=!why;
            serial_printf("HOMECAL:op=%s ok=%d why=%s\r\n",kOp[c.op>=0 && c.op<5?c.op:0],accepted?1:0,why?why:"NONE");
        }
        if(st_mode.load()==r14st::M_SIMTOOLS)st_answer(r.kind,accepted);   // build 49: the SimTools runner waits for its own answers
        // Accepted stream targets are not echoed; the host reads COM:STATUS.
        if((r.kind!=5 && r.kind!=8 && r.kind!=11 && r.kind!=25 && r.kind!=26) || !accepted)
        serial_printf("COM:%s kind=%d token=%lu arm_id=%lu\r\n",accepted?"ACCEPT":"REJECT",r.kind,
                      (unsigned long)r.token,(unsigned long)model.arm_id);
    }
    // Build 26: after a COM:RAW of the LIVE run, up to kLiveDrain-1 more of them in this pass, each
    // judged on this pass's board sample; any other request waits for the next pass. Only on a backlog
    // (kLiveBacklog or more requests waiting); otherwise one per pass with 1 ms passes as in build 25.
    // Taking every waiting frame at once changed the motion on the spare: about 13 % more blocks at
    // 500k on the full lap than build 25 and the simulation (peaks and pulses unchanged).
    // Build 44: a TICK run takes up to 4x as many (frames at up to 1000/s; the cue steps on the board clock, not per frame).
    const int drain=tick_run_a.load()?4*kLiveDrain:kLiveDrain;
    for(int k=1;took_live && k<drain;++k) {
        if(uxQueueMessagesWaiting(requests)<unsigned(kLiveBacklog))break;
        if(probe_hold.load() || abort_requested.load() || r14_stream_m0_state()==0 ||
           !(model.phase==Model::STREAM && model.stream_live && model.stream_stage==Model::S_RUN))break;
        if(xQueuePeek(requests,&r,0)!=pdTRUE || r.kind!=11 || xQueueReceive(requests,&r,0)!=pdTRUE)break;
        if(r.live_q)tick_queued.fetch_sub(1);   // build 44b
        if(!live_raw(r,now,p))
            serial_printf("COM:REJECT kind=%d token=%lu arm_id=%lu\r\n",r.kind,(unsigned long)r.token,(unsigned long)model.arm_id);
    }
    // A stop the firmware decides with the hardware sound and the gate open is taken engine
    // first. Not a fault: whatever went wrong there, the gate closes before anything else.
    // Peak hold of the pad error, on the sample the model judges in this tick.
    hold_peak(in);
    const int before=model.phase;const int64_t judged_at=sample_at;
    // Build 47: the board's books the pause decides on at the reset, its settings, the test hook.
    model.es_set=es_set;model.es_acc_md=es_acc_md();model.es_pauses_ref=es_books.pauses_ref;model.es_dry_ok=es_sim.load()>=0;
    model.es_fast_ok=ef_set.way==r14fast::W_FAST && es_acc_md()<=ef_set.unc;   // build 47c
    const int es_ph=int(model.phase),es_st=int(model.stream_stage);
    const Model::Action action=model.tick(now,in);
    if(action==Model::FIRE)fire();
    else if(action==Model::REREF_PLAN)es_reref_plan(now,in);   // build 47
    else if(action==Model::FAST_PLAN)es_fast_plan(now,in);     // build 47c
    else apply(action,!in.healthy || !in.pulse || model.phase==Model::FAULT);
    // Build 47c: a fast attempt given up in motion (an arm failed; all six at rest): the build-47 path from here.
    if(es_ph==Model::STREAM && es_st==Model::S_FAST && model.phase==Model::STREAM && model.stream_stage==Model::S_HOME) {
        fr_result=model.ff_reason;
        serial_printf("ESTOP:FASTREF fallback why=%s axis=%d to=REREF\r\n",model.ff_reason,model.ff_fault_axis);
    }
    // Build 47: the session reopened at a resume runs: the run goes on (frames are taken again).
    if(model.phase==Model::STREAM && model.stream_stage==Model::S_REOPEN && r14_stream_m0_state()==2 && model.stream_reopened(now)) {
        es_last_end="RESUMED";
        // Build 47c: since_release_ms: from the release of the input (the start of its debounce) to the run going on.
        es_rel_ms=model.es_rel.released_at && now>model.es_rel.released_at?int32_t((now-model.es_rel.released_at)/1000):-1;
        if(!std::strcmp(fr_result,"OK") && model.ff_t_done>model.es_rel.released_at)fr_rel_ms=es_rel_ms;
        serial_printf("ESTOP:RESUMED pauses=%lu resumes=%lu acc_md=%ld since_release_ms=%ld\r\n",(unsigned long)model.es_pauses,(unsigned long)model.es_resumes,(long)es_acc_md(),(long)es_rel_ms);
    }
    es_prev_pass=now;   // build 47c: the bound of a press during the fast re-reference counts the pass length
    // Paused: the inhibit stays asserted (the arm edge of a resume comes only from S_REARM).
    if(model.phase==Model::STREAM && model.stream_stage==Model::S_PAUSE)inhibit();
    // A pause that ended in a fault (a real loss of position) or a run that ended from the pause.
    if(es_ph==Model::STREAM && es_st>=Model::S_PAUSE && model.phase!=Model::STREAM) {
        es_last_end=model.phase==Model::FAULT?"FAULT":"END";
        serial_printf("ESTOP:PAUSE_END how=%s reason=%s phase=%d\r\n",es_last_end,model.reason,int(model.phase));
    }
    if(before!=Model::FAULT && model.phase==Model::FAULT)pad_record(in,before,judged_at);
    // Build 37: the end of a sensor-reference seek. The engine is stopped (STOP), the axis at rest at
    // edge + offset with its count exact against its pad: that count and its pad become 0 there, as
    // COM:REF does for a masked axis. The reference (mask 1<<axis) stands; the axis is marked homed.
    if(model.seek_rebase) {
        model.seek_rebase=false;
        const int a=model.seek_axis;
        bool ok=a>=0 && a<6 && model.phase==Model::OFF && model.referenced && r14_stream_m0_state()==0;
        if(ok) {
            p->reset_axis(a);if(a==0)p->reset_axis0();
            if(a==0)ok=pcnt_unit_clear_count(counter)==ESP_OK;
            for(const auto& sl:pad_slot)if(sl.unit && sl.axis==a && pcnt_unit_clear_count(sl.unit)!=ESP_OK)ok=false;
            ok=ok && p->position(a)==0 && p->target(a)==0;
            stop_pos[a]=0;unc[a]=0;doubt[a]=0;pad_shift[a]=0;es_books.clear_axis(a);   // build 47
        }
        if(ok)homed|=uint8_t(1u<<a);
        else {model.fault("SEEK_REBASE_FAILED");stopped(true);}
    }
    // Build 39: the end of a six-axis sensor-reference seek. The engine is stopped (STOP) and every axis
    // of the mask is at rest, exact against its pad: each axis that found its edge is re-zeroed there and
    // marked homed, all in this one pass (an axis that started in the magnet did not move and keeps 0).
    if(model.seek6_rebase_mask) {
        const uint8_t m=model.seek6_rebase_mask;model.seek6_rebase_mask=0;
        bool ok=model.phase==Model::OFF && model.referenced && r14_stream_m0_state()==0;
        for(int a=0;a<6 && ok;++a) {
            if(!((m>>a)&1))continue;
            p->reset_axis(a);if(a==0)p->reset_axis0();
            if(a==0)ok=pcnt_unit_clear_count(counter)==ESP_OK;
            for(const auto& sl:pad_slot)if(sl.unit && sl.axis==a && pcnt_unit_clear_count(sl.unit)!=ESP_OK)ok=false;
            ok=ok && p->position(a)==0 && p->target(a)==0;
            stop_pos[a]=0;unc[a]=0;doubt[a]=0;pad_shift[a]=0;es_books.clear_axis(a);   // build 47
        }
        if(ok && (m&0x3f)==0x3f)es_books.pauses_ref=0;
        if(ok)homed|=m;
        else {model.fault("SEEK_REBASE_FAILED");stopped(true);}
    }
    // A burst run that ended at the reference: the engine is stopped with its own count off by
    // what was booked. Both are zeroed together, so the next arm starts as after a reference.
    if(model.phase==Model::OFF && book0.load()!=0 && p->position(0)==0 && p->target(0)==0)p->reset_axis0();
    // Build 28: the same for every lane of a LIVE6 run that came home.
    for(int i=1;i<6;++i)if(model.phase==Model::OFF && bookn[i].load()!=0 && p->position(i)==0 && p->target(i)==0)p->reset_axis(i);
    // The stream of motor 0 keeps its permission only while the model is in the stream and
    // the engine has the pads (S_RUN, S_END).
    r14_stream_m0_permit(model.phase==Model::STREAM && (model.stream_stage==Model::S_RUN || model.stream_stage==Model::S_END || model.stream_stage==Model::S_REOPEN));   // build 47: S_REOPEN
    // The soft limit of axis 0 back to what it was, once the run is over and engine 0 stands stopped.
    if(m0_wide && r14_stream_m0_state()==0 && (model.phase==Model::OFF || model.phase==Model::FAULT)) {
        // Build 28: every axis the run widened, back as the reference (or the boot) left it.
        bool back=true;
        for(int i=0;i<6;++i) {
            if(!((m0_wide_mask>>i)&1))continue;
            const int32_t w=i==0?(model.referenced?Model::kTrackWindow:500):(model.referenced && ((model.mask>>i)&1)?Model::kTrackWindow:0);
            back=p->set_limits(i,-w,w) && back;
        }
        if(back){m0_wide=false;m0_wide_mask=1;}
    }
    // An abort that arrived while this tick ran is taken now, not a tick later.
    if(abort_requested.exchange(false)){in=inputs(board,esp_timer_get_time(),model.mask);aborted(in);}
    if(!model.referenced)home_clear(model.reason);   // build 37; build 39 keeps the reason
    // Build 39: a power event while the PCB stays on: every homed bit goes, referenced or not.
    {
        const bool bad=!in.power_ok || in.alarm;
        if(bad && !power_bad) {
            power_bad=true;home_events.fetch_add(1);
            const char* why=!in.power_ok?"FIELD_OR_POWER_LOST":board.alarm_mask==0x3f?"DRIVE_POWER_LOST_ALARMS_3F":"DRIVE_ALARM";
            homed=0;home_lost.store(why);
            hints.power_event();   // build 42: a loaded arm may fall from here on: the RAM hints become POWER
        } else if(!bad)power_bad=false;
    }
    // Build 42: torque enable off (continuously) since when; the length of the last off span that ended.
    if(!in.torque){if(!torque_off)torque_off_since=now;torque_off=true;}
    else if(torque_off){torque_last_off_us=now-torque_off_since;torque_off=false;torque_ever_on=true;}
    // Build 42: the end of a seek taken into the hints. An axis homed at the start had its hint follow its count;
    // an axis re-zeroed now is homed and follows from the next pass; every other axis of the mask: hint_after_seek.
    if(hint_seek && model.phase!=Model::SEEK && model.phase!=Model::SEEK6) {
        hint_seek=false;
        const int g=r14gear::now();
        for(int a=0;a<6;++a) {
            if(last_plan[a]=='-' || ((hint_homed0>>a)&1) || ((homed>>a)&1))continue;
            const r14home::Seeker& k=hint_six?model.seek6[a]:model.seek;
            hints.ram[a]=r14home::hint_after_seek(hint_before[a],k,p?p->position(a):0,((in.hall_closed>>a)&1)!=0,g);
        }
    }
    // Build 42b: the torque-drop homing's stages (one step a pass).
    drop_pass(now,in,p);
    // Build 46: the drive power watch and the automatic homing (one step a pass).
    autohome_pass(now,in,board,p);ah_publish(board);
    // Build 42: a rest save of the hints (R14Homing.h HintKeeper): only outside a run (not active: OFF, FAULT, HELD - a
    // COM:STOP pause where the arms stand), every count still for kHintRestUs, at most one save per kHintGapUs, only when a
    // hint moved by more than kHintSaveMd or the store says the axes moved since the last save. The store refuses a write
    // while the step engine runs (StepDirRuntime.cpp: a flash write would stop it); a refused write counts in fails and
    // is tried again after kHintGapUs.
    if(p && !model.active() && !probe_hold.load() && r14_stream_m0_state()==0 && !drop_busy())
        hints.maybe_save(now,p->setting_set,true);
    // A cued run that reaches the arm window or an IK servo limit is ended by the firmware: it
    // eases home as on COM:PARK and stays there. The cue output is checked per axis only, so
    // this is the firmware's own guard against a gain the arms cannot follow.
    if(stream==11 && model.phase==Model::TRACKING && model.pose_mode) {
        portENTER_CRITICAL(&track_lock);
        const bool clip=pose_on && !pose_reset && (pose_pub.clamped || pose_pub.limited);
        portEXIT_CRITICAL(&track_lock);
        if(clip && model.park(model.token,model.arm_id,now,in)) {
            portENTER_CRITICAL(&track_lock);++cue_pub.clip;portEXIT_CRITICAL(&track_lock);
        }
    }
    // The same guard for a cued LIVE run (build 25): engine 0 cannot park while the stream has
    // the pads, so the run is ended in order (what is linked plays out, engine 0 walks home).
    if(stream==11 && model.phase==Model::STREAM && model.stream_live && model.stream_stage==Model::S_RUN) {
        portENTER_CRITICAL(&track_lock);
        const bool clip=pose_live && pose_on && !pose_reset && (pose_pub.clamped || pose_pub.limited);
        portEXIT_CRITICAL(&track_lock);
        if(clip) {
            bool taken=false;const Model::Action a=model.stream_stop(model.token,model.arm_id,now,taken,"CUE_CLIP");
            if(taken){apply(a);portENTER_CRITICAL(&track_lock);++cue_pub.clip;portEXIT_CRITICAL(&track_lock);}
        }
    }
    // Build 28: a LIVE6 run whose legs left one another by more than its divergence ceiling holds
    // (LiveGen6) and is ended in order here: what is linked plays out, engine 0 walks home.
    if(model.phase==Model::STREAM && model.stream_live && model.stream_axes!=1 && model.stream_stage==Model::S_RUN && r14_stream_live6_div_end()) {
        bool taken=false;const Model::Action a=model.stream_stop(model.token,model.arm_id,now,taken,"LIVE_DIVERGENCE");if(taken)apply(a);
    }
    // The stage eases home for as long as the model is parking.
    portENTER_CRITICAL(&track_lock);pose_in.park=model.phase==Model::PARKING;portEXIT_CRITICAL(&track_lock);
    // The sample COM:STATUS reports is held as well, so no published perr is above the peak.
    in=inputs(board,esp_timer_get_time(),model.mask);hold_peak(in);publish(in);
    es_publish();   // build 47
    prof_watch();   // build 43
}

bool r14_commission_command(const char* command,int source) {
    const bool mca=!std::strncmp(command,"MCA",3);
    if(std::strncmp(command,"COM:",4) && !mca)return false;
    // Build 49: in SimTools mode a command from the port that is not a pure query means the app is on the port: the runner ends a
    // run of its own in order and starts nothing for r14st::kNativeQuietUs.
    if(!st_injecting && st_mode.load()==r14st::M_SIMTOOLS && !st_is_query(command))st_runner.on_native(uint64_t(esp_timer_get_time()));
    // A running probe test ends as well (its pads go low; the hold stands until COM:PRB EXIT).
    if(!std::strcmp(command,"COM:STOP")) {r14_commission_abort();r14_probe_abort();serial_printf("COM:STOP requested; pulse inhibit asserted\r\n");return true;}
    if(source!=COBS_SRC_SERIAL){serial_printf("COM:ERR USB console only\r\n");return true;}
    // Build 44: game frames first (raw_fast: measured 1.5 ms per frame through the chain below).
    if(command[4]=='R' && command[5]=='A' && command[6]=='W' && (command[7]==' ' || (command[7]=='T' && command[8]==' ')))return raw_fast(command);
    if(!std::strcmp(command,"COM:STATUS")) {
        portENTER_CRITICAL(&track_lock);const PosePub s=pose_pub;portEXIT_CRITICAL(&track_lock);
        // state, ref, reason, away, exact, pos, target, pad, goal, span and perr are one sample
        // of the poll task, taken at sample_us.
        portENTER_CRITICAL(&status_lock);const StatusPub c=status_pub;portEXIT_CRITICAL(&status_lock);
        wide_printf("COM:state=%d ready=%d ref=%d token=%lu arm_id=%lu pos=%ld target=%ld pad=%ld mask=%d goal=%ld span=%ld perr=%ld raw_estop=%d reason=%s sample_us=%lld time_us=%lld"
            " eng=%d g=%ld b=%ld parked=%d gaps=%lu jumps=%lu rejoins=%lu away=%d exact=%d gear=%d limit_md=%ld\r\n",
            c.phase,ready.load(),c.ref,(unsigned long)c.token,(unsigned long)c.arm_id,
            (long)c.pos,(long)c.target,(long)c.pad,c.mask,(long)c.goal,
            (long)c.span,(long)c.perr,gpio_get_level(GPIO_NUM_21),c.reason,
            (long long)c.us,(long long)esp_timer_get_time(),
            s.eng,(long)s.g,(long)s.b,s.parked?1:0,(unsigned long)s.gaps,(unsigned long)s.jumps,(unsigned long)s.rejoins,
            c.away?1:0,c.exact?1:0,r14gear::now(),(long)r14limit::milli());
        return true;
    }
    if(!std::strcmp(command,"COM:AXES?")) {
        // Read-only, any phase: the six counts and targets, the counts latched at the last stop
        // and how far each may be off (0 = exact), as the poll task last published them.
        long v[24];
        for(int i=0;i<6;++i){v[i]=pub_pos[i].load();v[6+i]=pub_tgt[i].load();v[12+i]=pub_stop[i].load();v[18+i]=pub_unc[i].load();}
        wide_printf("AXES:phase=%d ref=%d away=%d exact=%d pos=%ld,%ld,%ld,%ld,%ld,%ld tgt=%ld,%ld,%ld,%ld,%ld,%ld stop=%ld,%ld,%ld,%ld,%ld,%ld unc=%ld,%ld,%ld,%ld,%ld,%ld\r\n",
            phase.load(),referenced.load()?1:0,away.load()?1:0,exact.load()?1:0,
            v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10],v[11],
            v[12],v[13],v[14],v[15],v[16],v[17],v[18],v[19],v[20],v[21],v[22],v[23]);
        return true;
    }
    if(!std::strcmp(command,"COM:GEAR?")) {
        // Build 30, read-only, any phase: the drive gear the board scales by (stored, NVS drv_gear
        // through stewartConfig), the owner's confirmation of this boot (0 none), whether an arm
        // would be taken for it, pulses a degree of the arm (milli), and the position bounds of the
        // stream path at that gear. ppd_milli is the one figure the tools convert by.
        const int g=r14gear::now(),cf=r14gear::confirmed().load();const char* why=r14gear::arm_refusal(g,cf);
        // Build 31: limit_md, the arm travel limit every bound above is made from (COM:LIMIT?).
        serial_printf("GEAR:gear=%d confirmed=%d arm_ok=%d why=%s ppd_milli=%ld live_max=%ld ceiling=%ld default=%ld m0_window=%ld div_default=%ld div_max=%ld limit_md=%ld\r\n",
            g,cf,why?0:1,why?why:"NONE",long(lround(r14gear::pulses_per_deg(r14gear::valid(g)?g:r14gear::kDefault)*1000.0)),
            (long)r14m0::live_max_now(),(long)r14m0::ceiling_now(),(long)r14m0::default_now(),(long)m0_window_now(),
            (long)r14m0::div_default_now(),(long)r14m0::div_max_now(),(long)r14limit::milli());
        return true;
    }
    if(!std::strncmp(command,"COM:GEAR ",9)) {
        // Build 30. COM:GEAR <1|2>: the drive gear (Pn098/Pn102 as the owner set them at the drives) is
        // stored (NVS drv_gear, the IK's steps_per_degree) and the confirmation of this boot is cleared.
        // COM:GEAR CONFIRM <1|2>: the owner's confirmation for this boot (RAM). A request (kind 27),
        // taken only disarmed (phase OFF, nothing active), no stream, every count, target and book 0.
        const char* q=command+9;Request c;c.kind=27;c.op=0;
        if(!std::strncmp(q,"CONFIRM ",8)){q+=8;c.op=1;}
        if(!unsigned_value(q,c.n) || !ending(q) || !r14gear::valid(int(c.n))){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:LIVE6CFG?")) {
        // Build 31css, read-only, any phase: the coherent speed scale setting (css), its boot default,
        // and whether a stream is open (the setting is taken only with none).
        live6cfg_reply();
        return true;
    }
    if(!std::strncmp(command,"COM:LIVE6CFG css ",17)) {
        // Build 31css. COM:LIVE6CFG css <0|1>: 1 one speed scale for all six lanes of a six-axis LIVE run
        // (r14m0::LiveGen6::css_steps), 0 build 31's per-lane shaping. A request (kind 29), taken only
        // with no stream open; RAM only. Answered LIVE6CFG:... and COM:ACCEPT / COM:REJECT.
        const char* q=command+17;uint32_t v=0;
        if(!unsigned_value(q,v) || !ending(q) || v>1){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        Request c;c.kind=29;c.count=int(v);
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:GOV?")) {
        // Governor build, read-only, any phase: the setting in force and what the governor of the last
        // (or current) run did: evaluations, cuts per group, all-held evaluations, evaluations near the
        // travel edge, the smallest fraction per group (per mille) and the time of one run() in us.
        gov_reply();
        return true;
    }
    if(!std::strncmp(command,"COM:GOV on ",11)) {
        // Governor build. COM:GOV on <0|1> use <100..1000 per mille> rise <1..1000 /s> tau <20..10000 ms>
        // groups <six digits 0..2: give-up order of x y z roll pitch yaw, 0 first> edge <0..5000 milli-deg>
        // vmax <2000..500000 pulses/s> [per <0 | 4000..8000 us>] [ause <0 | 100..1000 per mille>]: all fields, in this
        // order; per may be left off (build 34: then the measured default kGovPerDefaultUs; 0 = the nominal div x 500
        // us); ause may be left off (build 34b: then kGovAccUseDefaultPm; 0 = no accel budget, build 34). A request
        // (kind 29 op 2), taken only with no stream open; RAM only (boot: off). Answered GOV:... and
        // COM:ACCEPT / COM:REJECT.
        const char* q=command+11;int32_t on=0,use=0,rise=0,tau=0,edge=0,vmax=0,per=kGovPerDefaultUs,ause=kGovAccUseDefaultPm;r14::GovTune gt;
        bool ok=signed_value(q,on,0,1);
        while(ok && *q==' ')++q;
        ok=ok && !std::strncmp(q,"use ",4);if(ok)q+=4;
        ok=ok && signed_value(q,use,100,1000);
        while(ok && *q==' ')++q;
        ok=ok && !std::strncmp(q,"rise ",5);if(ok)q+=5;
        ok=ok && signed_value(q,rise,1,1000);
        while(ok && *q==' ')++q;
        ok=ok && !std::strncmp(q,"tau ",4);if(ok)q+=4;
        ok=ok && signed_value(q,tau,20,10000);
        while(ok && *q==' ')++q;
        ok=ok && !std::strncmp(q,"groups ",7);if(ok)q+=7;
        for(int i=0;ok && i<6;++i){if(q[i]<'0' || q[i]>'2')ok=false; else gt.group[i]=uint8_t(q[i]-'0');}
        if(ok)q+=6;
        ok=ok && *q==' ';
        while(ok && *q==' ')++q;
        ok=ok && !std::strncmp(q,"edge ",5);if(ok)q+=5;
        ok=ok && signed_value(q,edge,0,kGovEdgeMaxMd);
        while(ok && *q==' ')++q;
        ok=ok && !std::strncmp(q,"vmax ",5);if(ok)q+=5;
        ok=ok && signed_value(q,vmax,2000,r14m0::kRateMax);
        if(ok && !ending(q)) {
            const char* p0=q;while(*p0==' ')++p0;
            if(!std::strncmp(p0,"per ",4)) {
                q=p0+4;
                ok=signed_value(q,per,0,kGovPerMaxUs) && (per==0 || per>=kGovPerMinUs);
            }
        }
        if(ok && !ending(q)) {   // build 34b
            while(*q==' ')++q;
            ok=!std::strncmp(q,"ause ",5);if(ok)q+=5;
            ok=ok && signed_value(q,ause,0,1000) && (ause==0 || ause>=kGovAccUseMinPm);
        }
        ok=ok && ending(q);
        if(ok){gt.on=on!=0;gt.use=float(use)*1e-3f;gt.rise=float(rise);gt.ret_tau=float(tau)*1e-3f;gt.vmax=float(vmax);gt.per=float(per)*1e-6f;gt.acc_use=float(ause)*1e-3f;ok=gt.valid();}
        if(!ok){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        Request c;c.kind=29;c.op=2;c.gt=gt;c.gov_edge_md=edge;
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:LIVECFG?")) {
        // Build 33, read-only, any phase: the LIVE ceilings in force, the build 32 defaults, the hard maxima.
        livecfg_reply();
        return true;
    }
    if(!std::strncmp(command,"COM:LIVECFG w20 ",16)) {
        // Build 33. COM:LIVECFG w20 <1..10000> acc <1..10000> w100 <1..50000>: the ceilings of the w20, acc
        // and w100 fields of COM:STREAM LIVE (r14m0::LiveCaps), all three, in this order. A request (kind 29
        // op 1), taken only with no stream open; RAM only (boot: build 32's 3900 / 7800 / 3900).
        // Answered LIVECFG:... and COM:ACCEPT / COM:REJECT.
        const char* q=command+16;int32_t w20=0,acc=0,w100=0;
        bool ok=signed_value(q,w20,1,r14m0::kLiveW20Hard);
        while(ok && *q==' ')++q;
        ok=ok && !std::strncmp(q,"acc ",4);if(ok)q+=4;
        ok=ok && signed_value(q,acc,1,r14m0::kLiveAccHard);
        while(ok && *q==' ')++q;
        ok=ok && !std::strncmp(q,"w100 ",5);if(ok)q+=5;
        ok=ok && signed_value(q,w100,1,r14m0::kLiveW100Hard) && ending(q);
        if(!ok){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        Request c;c.kind=29;c.op=1;c.lp.w20=w20;c.lp.acc=acc;c.lp.w100=w100;
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:LIMIT?")) {
        // Build 31, read-only, any phase: the arm travel limit (degrees and milli-degrees from home), its
        // bounds and default, whether it came from the store, and the pulses it is at the gear in force.
        limit_reply();
        return true;
    }
    if(!std::strncmp(command,"COM:LIMIT ",10)) {
        // Build 31. COM:LIMIT <deg>: the arm travel limit in degrees from home ("60", "59.04", "45.5";
        // up to 3 decimals), clamped to 1..60. A request (kind 28), taken only disarmed (phase OFF,
        // nothing active), no stream, every count, target and book 0; stored ("arm_lim_md"). Answered
        // LIMIT:... (clamped=1 when the value given was out of 1..60) and COM:ACCEPT / COM:REJECT.
        const char* q=command+10;int32_t md=0;
        if(!r14limit::parse(q,md) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        Request c;c.kind=28;c.count=r14limit::clamp(md);
        if(c.count!=md)serial_printf("LIMIT:clamped=1 given_md=%ld to_md=%ld\r\n",(long)md,(long)c.count);
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:BUILD?")) {
        // COM_CONFIG has no room left for a build key (FixtureConfig.h).
        // commit: the git commit the image was built from, "-dirty" if the sources were not as committed (r14_git_commit.cmake).
        serial_printf("BUILD:rev=11 build=%d commit=%s mark=%s gear=%d limit_md=%ld net=%d%s%s%s%s%s%s%s%s%s\r\n",kR14CommissionBuild,R14_GIT_COMMIT,kR14CommissionMark,
            r14gear::now(),(long)r14limit::milli(),kR14NetOn,kR14HomingTag,kR14OptTag,kR14ProfileTag,r14m0::kLiveRunCapTag,kR14FixTickTag,r14auto::kR14Build46Tag,r14pause::kR14Build47Tag,r14fast::kTag,kR14GovTag);   // 48-gov: " gov=1" (the pose governor, COM:GOV), last   // build 45: " run_cap=0" (no LIVE run time limit); build 44: " fixtick=1"; build 43: " profile=1"   // build 30: gear; build 31: the travel limit (milli-degrees), net 0 = WiFi/Ethernet left out; 31opt: " opt=1 ble=0"
        return true;
    }
    if(!std::strncmp(command,"COM:MODE",8) && (command[8]=='?' || command[8]==' ') ){st_mode_cmd(command);return true;}            // build 49
    if(!std::strncmp(command,"COM:SIMTOOLS",12) && (command[12]=='?' || command[12]==' ')){st_simtools_cmd(command);return true;}  // build 49
    if(!std::strcmp(command,"COM:LINK?") || !std::strncmp(command,"COM:LINK ",9)) {
        // Any phase, moves nothing: the console link counters from boot (CobsTransport.h) and the
        // rule by which a frame is kept off the USB console (0 = as build 10, 1 = down for 50 ms).
        if(command[8]==' ') {
            const char* q=command+9;int32_t rule=0;
            if(!signed_value(q,rule,0,1) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            cobs_link_set_rule(rule);
        }
        cobs_link_stats_t l;cobs_link_stats(&l);
        serial_printf("LINK:rule=%d rx=%lu rxbad=%lu rxovf=%lu tx=%lu skip=%lu flap=%lu short=%lu down=%lu rxdrop=%lu\r\n",l.rule,
            (unsigned long)l.rx,(unsigned long)l.rxbad,(unsigned long)l.rxovf,(unsigned long)l.tx,(unsigned long)l.skip,
            (unsigned long)l.flap,(unsigned long)l.short_,(unsigned long)l.down,(unsigned long)l.rxdrop);
        return true;
    }
    if(!std::strcmp(command,"COM:PERR?")) {
        // Read-only, any phase: peak hold of the axis-0 pad error over the tracking and parking
        // of the present arm (cleared when an arm is accepted), as the poll task last published
        // it. peak: largest perr, the figure judged against tol; diff: pad - pos of the sample
        // with the largest |pad - pos|; each with the sample time (sample_us) of its first maximum.
        // n: samples held (two per poll tick); bad: samples left out, the pad counter not read.
        portENTER_CRITICAL(&status_lock);const StatusPub c=status_pub;portEXIT_CRITICAL(&status_lock);
        serial_printf("PERR:peak=%ld at_us=%lld diff=%ld diff_at_us=%lld n=%lu tol=%d arm_id=%lu bad=%lu\r\n",
            (long)c.peak.perr,(long long)c.peak.perr_us,(long)c.peak.diff,(long long)c.peak.diff_us,(unsigned long)c.peak.n,
            Model::kTrackPadTolerance,(unsigned long)c.arm_id,(unsigned long)c.peak.bad);
        return true;
    }
    if(!std::strcmp(command,"COM:SILENCE?") || !std::strcmp(command,"COM:HOMEAFTER?")) {
        // Build 46, read-only, any phase: walk home on silence (R14PoseStage.h). phase: NONE (following, ramping, no run) /
        // HOLD / WALKING_HOME / WAITING_HOME of the run in hand; silent_ms: since the newest packet the pose stage took (-1: no
        // run); walks / home / back_walk / back_home: this run; total: walks since boot; home_after_ms: the setting in force.
        portENTER_CRITICAL(&track_lock);const PosePub q=pose_pub;const bool on=pose_on;const int64_t t0=pose_in.t0;portEXIT_CRITICAL(&track_lock);
        const int64_t silent=on && t0>0?(int64_t(esp_timer_get_time())-t0)/1000:-1;
        // park_budget_ms / home_budget_ms: the board's own limits of an ordered stop (COM:PARK: out_ms + in_ms/2 + 2 s of the tune
        // in force; the walk home after a LIVE run's end at the travel limit: ceil(limit / home step) x 12 ms + 2 s), for the host's
        // own waits (build 46, owner: the app never reports a fault while the board still walks home correctly).
        const unsigned long park_ms=(unsigned long)((tune.out_ms>20000?20000:tune.out_ms)+(tune.in_ms>20000?20000:tune.in_ms)/2+2000),home_ms=(unsigned long)(Model::home_budget_us(r14limit::now_counts())/1000);
        serial_printf("SILENCE:phase=%s eng=%d silent_ms=%lld home_after_ms=%ld stored=%d run=%d walks=%lu home=%lu back_walk=%lu back_home=%lu total=%lu run_home_after_ms=%ld"
            " park_budget_ms=%lu home_budget_ms=%lu\r\n",
            r14::PoseStage::silence_name(on?q.sil:0),q.eng,(long long)silent,(long)home_after_a.load(),home_after_stored?1:0,on?1:0,(unsigned long)q.walks,(unsigned long)q.walks_home,
            (unsigned long)q.back_walk,(unsigned long)q.back_home,(unsigned long)sil_walks_total.load(),(long)q.home_after,park_ms,home_ms);
        return true;
    }
    if(!std::strncmp(command,"COM:HOMEAFTER ",14)) {
        // Build 46: COM:HOMEAFTER <ms> (0 = never; 500..600000), request kind 46 (stored in NVS, between runs only).
        const char* q=command+14;uint32_t v=0;
        if(!unsigned_value(q,v) || !ending(q) || !r14::PoseStage::home_after_ok(int32_t(v>600000u?600001u:v))){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        Request c;c.kind=46;c.count=int32_t(v);
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:ESTOP?")) {
        // Build 47, read-only, any phase: the E-stop pause. state: NONE (no pause) / HELD / DEBOUNCE / SETTLE / WAIT (paused),
        // REARM / REOPEN (resuming), REREF_WALK / REREF_SEEK (re-referencing). acc: the accumulated bound per axis (pulses) and
        // its largest in milli-degrees; last: the cut of the newest pause (est booked off, half the bound; window us).
        portENTER_CRITICAL(&status_lock);const EsPub q=es_pub;portEXIT_CRITICAL(&status_lock);
        const char* st="NONE";
        if(q.phase==int(Model::STREAM)) {
            if(q.stage==int(Model::S_PAUSE))st=r14pause::sub_name(q.sub);
            else if(q.stage==int(Model::S_REARM))st="REARM";
            else if(q.stage==int(Model::S_REOPEN))st="REOPEN";
            else if(q.stage==int(Model::S_REREF))st="REREF_SEEK";
            else if(q.stage==int(Model::S_FAST))st="FASTREF";   // build 47c
            else if((q.stage==int(Model::S_HOME) || q.stage==int(Model::S_SETTLE)) && q.next!=r14pause::N_RUN && !std::strncmp(q.reason,"ESTOP_",6))
                st=q.next==r14pause::N_REREF?"REREF_WALK":"END_WALK";
        }
        static const char* const kSt[3]={"NONE","OK","BAD"};
        wide_printf("ESTOP:state=%s raw=%d sim=%d mode=%s unc_md=%ld npause=%ld gate_us=%ld stored=%s paused=%d booked=%d wait=%s next=%s reason=%s pauses=%lu resumes=%lu rerefs=%lu"
            " frames=%lu frames_run=%lu events=%lu pauses_ref=%lu acc_md=%ld acc=%ld,%ld,%ld,%ld,%ld,%ld est_sum=%ld,%ld,%ld,%ld,%ld,%ld last_end=%s retry=%d"
            // build 47c (appended; the rest in COM:ESTOP FAST?): the setting, the phase of the fast re-reference, its counters
            " way=%s fr_phase=%s fastrefs=%lu falls=%lu\r\n",
            st,gpio_get_level(GPIO_NUM_21)!=0?1:0,q.sim,r14pause::mode_name(q.set.mode),(long)q.set.unc_md,(long)q.set.npause,
            (long)(q.set.gate==r14pause::kGateUnset?-99999:q.set.gate),kSt[q.stored>=0 && q.stored<3?q.stored:0],
            q.paused?1:0,q.booked?1:0,q.wait,r14pause::next_name(q.next),q.reason,(unsigned long)q.pauses,(unsigned long)q.resumes,(unsigned long)q.rerefs,
            (unsigned long)q.frames,(unsigned long)q.frames_run,(unsigned long)q.events,(unsigned long)q.pauses_ref,(long)q.acc_md,
            (long)q.acc[0],(long)q.acc[1],(long)q.acc[2],(long)q.acc[3],(long)q.acc[4],(long)q.acc[5],
            (long)q.est_sum[0],(long)q.est_sum[1],(long)q.est_sum[2],(long)q.est_sum[3],(long)q.est_sum[4],(long)q.est_sum[5],q.last_end,q.retry?1:0,
            r14fast::way_name(q.ef.way),q.fr_phase,(unsigned long)q.fastrefs,(unsigned long)q.falls);
        wide_printf("ESTOP:LAST have=%d pad=%d lead_us=%ld t_ok=%lld t_stop=%lld amb_blocks=%lu tail_blocks=%lu est=%ld,%ld,%ld,%ld,%ld,%ld half=%ld,%ld,%ld,%ld,%ld,%ld"
            " base=%ld,%ld,%ld,%ld,%ld,%ld shift=%ld,%ld,%ld,%ld,%ld,%ld rr=%s,%lu,%d at_us=%llu\r\n",q.last_have?1:0,q.last_pad?1:0,(long)q.last_lead,
            (long long)q.last_t_ok,(long long)q.last_t_stop,(unsigned long)q.amb_blocks,(unsigned long)q.tail_blocks,
            (long)q.last_est[0],(long)q.last_est[1],(long)q.last_est[2],(long)q.last_est[3],(long)q.last_est[4],(long)q.last_est[5],
            (long)q.last_half[0],(long)q.last_half[1],(long)q.last_half[2],(long)q.last_half[3],(long)q.last_half[4],(long)q.last_half[5],
            (long)q.sbase[0],(long)q.sbase[1],(long)q.sbase[2],(long)q.sbase[3],(long)q.sbase[4],(long)q.sbase[5],
            (long)q.shift[0],(long)q.shift[1],(long)q.shift[2],(long)q.shift[3],(long)q.shift[4],(long)q.shift[5],q.rr_reason,(unsigned long)q.rr_seq,q.rr_fault_axis,
            (unsigned long long)q.last_us);
        return true;
    }
    if(!std::strncmp(command,"COM:ESTOP ",10)) {
        // Build 47: COM:ESTOP MODE ramp|wait|stop, UNC <md 50..5000>, NPAUSE <0..1000> (NVS, between runs: request kind 48);
        // RESUME <token> <arm_id> (in the pause, released: resume now; the mode wait, or after a failed resume);
        // SIM -1|0|1 (RAM only, TEST HOOK: the commission side reads a simulated E-stop input; -1 the real GPIO21).
        const char* q=command+10;Request c;c.kind=48;
        if(!std::strncmp(q,"MODE ",5)) {
            const int m=r14pause::mode_of(q+5);
            if(m<0){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            c.op=0;c.n=uint32_t(m);
        } else if(!std::strncmp(q,"UNC ",4)) {
            q+=4;int32_t v=0;if(!signed_value(q,v,r14pause::kUncMinMd,r14pause::kUncMaxMd) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            c.op=1;c.count=v;
        } else if(!std::strncmp(q,"NPAUSE ",7)) {
            q+=7;int32_t v=0;if(!signed_value(q,v,0,r14pause::kNPauseMax) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            c.op=2;c.count=v;
        } else if(!std::strncmp(q,"RESUME ",7)) {
            q+=7;if(!unsigned_value(q,c.token) || !unsigned_value(q,c.id) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            c.op=3;
        } else if(!std::strncmp(q,"FAST ",5)) {
            // Build 47c: fast (default) or full (the build-47 re-reference after every pause that needs one).
            const int w=r14fast::way_of(q+5);
            if(w<0){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            c.op=5;c.n=uint32_t(w);
        } else if(!std::strncmp(q,"FASTCFG ",8)) {
            q+=8;int32_t v[5]={};
            static const int32_t lo[5]={r14fast::kSpdMinMdps,r14fast::kAccMinMdps2,r14fast::kDnMinMd,r14fast::kUncMinMd,r14fast::kRepsMin};
            static const int32_t hi[5]={r14fast::kSpdMaxMdps,r14fast::kAccMaxMdps2,r14fast::kDnMaxMd,r14fast::kUncMaxMd,r14fast::kRepsMax};
            for(int i=0;i<5;++i)if(!signed_value(q,v[i],lo[i],hi[i])){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            if(!ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            c.op=6;for(int i=0;i<5;++i)c.pose[i]=v[i];
        } else if(!std::strcmp(q,"CAL")) {
            c.op=4;
        } else if(!std::strcmp(q,"FAST?")) {
            // Build 47c, read-only, any phase: the fast re-reference. way / ef (spd_mdps acc_mdps2 dn_md unc_md reps) / stored; phase (PLAN, MOVE,
            // CHECK, APPROACH, END, STOPPING, NONE); reason of the one in hand or the last; result of the last (OK, a fallback reason,
            // ESTOP_PRESSED); counters of the run; the last one found: err (believed - true at the lower edge, counts) against acc (the
            // accumulated bound) and margin; ms (gate armed -> re-zero); rel_ms (release -> resumed, that pause); last_rel_ms (the newest resume).
            portENTER_CRITICAL(&status_lock);const EsPub e=es_pub;portEXIT_CRITICAL(&status_lock);
            static const char* const kSt[3]={"NONE","OK","BAD"};
            wide_printf("ESTOP:FAST way=%s ef=%ld,%ld,%ld,%ld,%ld stored=%s phase=%s reason=%s axis=%d result=%s fastrefs=%lu falls=%lu presses=%lu seq=%lu"
                " err=%ld,%ld,%ld,%ld,%ld,%ld acc=%ld,%ld,%ld,%ld,%ld,%ld margin=%ld,%ld,%ld,%ld,%ld,%ld ms=%ld rel_ms=%ld last_rel_ms=%ld\r\n",
                r14fast::way_name(e.ef.way),(long)e.ef.spd,(long)e.ef.acc,(long)e.ef.dn,(long)e.ef.unc,(long)e.ef.reps,kSt[e.ef_stored>=0 && e.ef_stored<3?e.ef_stored:0],
                e.fr_phase,e.ff_reason,e.ff_fault_axis,e.fr_result,(unsigned long)e.fastrefs,(unsigned long)e.falls,(unsigned long)e.presses,(unsigned long)e.ff_seq,
                (long)e.fr_err[0],(long)e.fr_err[1],(long)e.fr_err[2],(long)e.fr_err[3],(long)e.fr_err[4],(long)e.fr_err[5],
                (long)e.fr_acc[0],(long)e.fr_acc[1],(long)e.fr_acc[2],(long)e.fr_acc[3],(long)e.fr_acc[4],(long)e.fr_acc[5],
                (long)e.fr_margin[0],(long)e.fr_margin[1],(long)e.fr_margin[2],(long)e.fr_margin[3],(long)e.fr_margin[4],(long)e.fr_margin[5],(long)e.fr_ms,(long)e.fr_rel_ms,(long)e.rel_ms);
            return true;
        } else if(!std::strcmp(q,"EDGES?")) {
            // Build 47b, read-only: the GPIO21 edge interrupt's ring (installs it): the last 16 edges, time and level after the edge.
            int64_t t[16];uint8_t lv[16];uint32_t n=0;const bool on=r14_stream_es_edges(t,lv,n);
            char b[400];size_t u=0;const uint32_t k0=n>16?n-16:0;
            for(uint32_t k=k0;k<n && u<sizeof(b)-40;++k)u+=size_t(snprintf(b+u,sizeof(b)-u,"%s%lld:%d",k==k0?"":",",(long long)t[k&15],int(lv[k&15])));
            if(!u)snprintf(b,sizeof(b),"-");
            wide_printf("ESTOP:EDGES on=%d n=%lu raw=%d edges=%s\r\n",on?1:0,(unsigned long)n,gpio_get_level(GPIO_NUM_21)!=0?1:0,b);
            return true;
        } else if(!std::strncmp(q,"SIM ",4)) {
            q+=4;int32_t v=0;if(!signed_value(q,v,-1,1) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            es_sim.store(v);
            serial_printf("ESTOP:SIM sim=%ld (TEST HOOK, RAM only: -1 = the real input)\r\n",(long)v);
            return true;
        } else {serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:AUTOHOME?")) {
        // Build 46, read-only, any phase: the auto-home settings, the drive power watch and the last automatic attempt.
        portENTER_CRITICAL(&status_lock);const AhPub q=ah_pub;portEXIT_CRITICAL(&status_lock);
        static const char* const kSt[3]={"NONE","OK","BAD"};
        wide_printf("AUTOHOME:on_power=%d at_boot=%d rig_load=%s params=%d speed_mdps=%ld approach_mdps=%ld travel_md=%ld reps=%ld timeout_s=%ld far=%d stored=%s gear_cf=%ld"
            " power=%s lines=0x%02x alarms=0x%02x watch_armed=%d last_event=%s sim=%d dry=%d\r\n",
            q.s.on_power?1:0,q.s.at_boot?1:0,r14auto::rig_load_name(q.s.rig_load),q.s.have_params?1:0,(long)q.s.p.speed,(long)q.s.p.approach,(long)q.s.p.travel,(long)q.s.p.reps,
            (long)q.s.p.timeout_s,q.s.p.far?1:0,kSt[q.stored>=0 && q.stored<3?q.stored:0],(long)q.gear_cf,r14auto::power_name(q.power),(unsigned)q.lines,(unsigned)q.alarms,
            q.armed_watch?1:0,r14auto::event_name(q.last_event),q.sim?1:0,q.dry?1:0);
        // The second line (each under a COBS frame): the last automatic attempt and the counters.
        wide_printf("AUTOHOMEA:state=%s seq=%lu trig=%s action=%s result=%s axis=%d attempts=%lu refusals=%lu homed_n=%lu skipped=%lu ignored=%lu triggers=%lu partials=%lu"
            " guard=%s live_nvs=%d boot_nvs=%d poweron_reset=%d homed=0x%02x\r\n",
            ah_state_name(q.state),(unsigned long)q.seq,r14auto::trigger_name(q.trig),
            r14auto::action_name(q.action),q.result,q.axis,(unsigned long)q.attempts,(unsigned long)q.refusals,(unsigned long)q.homed_n,(unsigned long)q.skipped,
            (unsigned long)q.ignored,(unsigned long)q.triggers,(unsigned long)q.partials,q.guard?q.guard:"NONE",q.live_nvs?1:0,q.boot_nvs?1:0,q.poweron?1:0,(unsigned)homed_pub.load());
        return true;
    }
    if(!std::strncmp(command,"COM:AUTOHOME ",13)) {
        // Build 46: COM:AUTOHOME POWER 0|1 | BOOT 0|1 | LOAD unset|unloaded|loaded | PARAMS <speed_mdps> <approach_mdps> <travel_md>
        // <reps> <timeout_s> [FAR] | CLEAR | SIMPOWER <mask hex 00..3f>|OFF | DRY 0|1   (request kind 47)
        const char* q=command+13;Request c;c.kind=47;
        auto word=[&](const char* w)->bool{const size_t n=std::strlen(w);if(std::strncmp(q,w,n) || (q[n] && q[n]!=' '))return false;q+=n;while(*q==' ')++q;return true;};
        auto bit=[&](uint32_t& v)->bool{return unsigned_value(q,v) && v<=1 && ending(q);};
        bool ok=false;uint32_t v=0;
        if(word("POWER")){c.op=0;ok=bit(v);c.n=v;}
        else if(word("BOOT")){c.op=1;ok=bit(v);c.n=v;}
        else if(word("DRY")){c.op=6;ok=bit(v);c.n=v;}
        else if(word("LOAD")){c.op=2;const int l=r14auto::rig_load_of(q);ok=l>=0;c.n=uint32_t(l);}
        else if(word("CLEAR")){c.op=4;ok=ending(q);}
        else if(word("SIMPOWER")) {
            c.op=5;
            if(word("OFF")){ok=ending(q);c.count=0;c.n=0x3f;}
            else {char* end=nullptr;const unsigned long m=std::strtoul(q,&end,16);ok=end!=q && m<=0x3f && ending(end);c.count=1;c.n=uint32_t(m);}
        } else if(word("PARAMS")) {
            c.op=3;ok=true;
            for(int i=0;i<5 && ok;++i){int32_t x=0;ok=signed_value(q,x,1,1000000);c.pose[i]=x;}
            while(*q==' ')++q;
            if(ok && !std::strncmp(q,"FAR",3) && (!q[3] || q[3]==' ')){c.pose[5]=1;q+=3;}
            ok=ok && ending(q);
        }
        if(!ok){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:PADS?")) {
        // Read-only, any phase: the pad counters, one sample of the poll task (the sample of
        // COM:STATUS). set: COM:PADSEL in force; axes: mask of the counted axes (bit 0 always);
        // per axis 0..5 the booked count, the pin count, pin - pos, the bracket error the model
        // judges and its peak over the tracking and parking of the present arm, with the sample
        // time of the first maximum of that peak (0: the peak is 0). An axis that is not counted
        // reads 0 in all six; a counter that could not be read, pin 2147483647.
        portENTER_CRITICAL(&status_lock);const PadsPub c=pads_pub;portEXIT_CRITICAL(&status_lock);
        wide_printf("PADS:set=%d axes=%d sample_us=%lld tol=%d pos=%ld,%ld,%ld,%ld,%ld,%ld pin=%ld,%ld,%ld,%ld,%ld,%ld diff=%ld,%ld,%ld,%ld,%ld,%ld"
            " perr=%ld,%ld,%ld,%ld,%ld,%ld peak=%ld,%ld,%ld,%ld,%ld,%ld peak_us=%lld,%lld,%lld,%lld,%lld,%lld\r\n",c.set,c.axes,(long long)c.us,Model::kTrackPadTolerance,
            (long)c.pos[0],(long)c.pos[1],(long)c.pos[2],(long)c.pos[3],(long)c.pos[4],(long)c.pos[5],
            (long)c.pin[0],(long)c.pin[1],(long)c.pin[2],(long)c.pin[3],(long)c.pin[4],(long)c.pin[5],
            (long)c.diff[0],(long)c.diff[1],(long)c.diff[2],(long)c.diff[3],(long)c.diff[4],(long)c.diff[5],
            (long)c.perr[0],(long)c.perr[1],(long)c.perr[2],(long)c.perr[3],(long)c.perr[4],(long)c.perr[5],
            (long)c.peak[0],(long)c.peak[1],(long)c.peak[2],(long)c.peak[3],(long)c.peak[4],(long)c.peak[5],
            (long long)c.peak_us[0],(long long)c.peak_us[1],(long long)c.peak_us[2],(long long)c.peak_us[3],(long long)c.peak_us[4],(long long)c.peak_us[5]);
        return true;
    }
    if(!std::strcmp(command,"COM:PADREC?")) {
        // Read-only, any phase: the first stop by a pad mismatch since the reference (axis=-1:
        // none), as the poll task last published it. pos, pin, diff (pin - pos) and perr are
        // of the sample the model judged, taken at at_us; state is the state the run was in;
        // eng, g, b the pose stage; the rest the step engine's late-tick figures read right
        // after the stop (COM:ENG?, COM:ENGF?, COM:ENGL?; late_ticks: ticks one or more periods
        // late). Nothing is corrected: the counts stand as they stopped (COM:AXES?, COM:PADS?).
        portENTER_CRITICAL(&status_lock);const PadRec c=pad_rec_pub;portEXIT_CRITICAL(&status_lock);
        wide_printf("PADREC:axis=%d pos=%ld pin=%ld diff=%ld perr=%ld at_us=%lld state=%d arm_id=%lu reason=%s set=%d eng=%d g=%ld b=%ld"
            " late_max=%lu late_min=%lu skip_max=%lu late_ticks=%lu resync=%lu band_skip=%lu write_unsure=%lu isr_max=%lu\r\n",
            c.axis,(long)c.pos,(long)c.pin,(long)c.diff,(long)c.perr,(long long)c.us,c.phase,(unsigned long)c.arm_id,c.reason,c.set,
            c.eng,(long)c.g,(long)c.b,(unsigned long)c.late_max,(unsigned long)c.late_min,(unsigned long)c.skip_max,
            (unsigned long)c.late_ticks,(unsigned long)c.resync,(unsigned long)c.band_skip,(unsigned long)c.unsure,(unsigned long)c.isr_max);
        return true;
    }
    if(!std::strcmp(command,"COM:RATEMAX?")) {
        // Read-only, any phase: the working maximum of the pose rate (cur), the compile-time
        // hard limit and floor, the tune rate in force, and what the settings store held at
        // boot or was given since (boot value and presets 1..4; -1 = none). nvs=0: this build
        // of the profile has no store.
        portENTER_CRITICAL(&status_lock);const r14::RateLimit l=rate_pub;portEXIT_CRITICAL(&status_lock);
        auto p=ops.load();
        serial_printf("RATEMAX:cur=%ld hard=%ld min=%ld tune_rate=%ld boot=%ld p1=%ld p2=%ld p3=%ld p4=%ld nvs=%d\r\n",
            (long)l.cur,(long)r14::PoseTune::kRateCeiling,(long)r14::PoseTune::kRateMin,(long)tune.rate,
            (long)l.saved[0],(long)l.saved[1],(long)l.saved[2],(long)l.saved[3],(long)l.saved[4],p && p->setting_set?1:0);
        return true;
    }
    if(!ready.load()){serial_printf("COM:ERR commissioning engine not ready\r\n");return true;}
    if(!std::strncmp(command,"COM:PRB",7) && (!command[7] || command[7]==' ' || command[7]=='?')) {
        // Stage-1 probes (R14Probe.h). ENTER and EXIT are requests of the poll task, answered
        // COM:ACCEPT / COM:REJECT kind=14 / 15; everything else goes to the probe, which
        // refuses without the hold.
        Request c;
        if(!std::strcmp(command+7," ENTER"))c.kind=14;
        else if(!std::strcmp(command+7," EXIT"))c.kind=15;
        else {r14_probe_command(command+7,probe_hold);return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:PADSEL ",11)) {
        // COM:PADSEL <0|1|2|3>: a request (kind 19), answered PADSEL:set=<in force> axes=<mask>
        // and COM:ACCEPT / COM:REJECT. 0 none, 1 axes 1 2 3, 2 axes 4 5, 3 axes 3 4 5 (build 28) (axis 0 always).
        const char* q=command+11;Request c;c.kind=19;
        if(!unsigned_value(q,c.n) || !ending(q) || c.n>3){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:WIDTH?")) {
        // Read-only, any phase: the STEP high time in force, us.
        auto p=ops.load();
        serial_printf("WIDTH:us=%lu\r\n",(unsigned long)(p && p->engine_width?p->engine_width(0):0));
        return true;
    }
    if(!std::strncmp(command,"COM:WIDTH ",10)) {
        // COM:WIDTH <1|2>: a request (kind 16), answered WIDTH:us=<in force> and COM:ACCEPT / COM:REJECT.
        const char* q=command+10;Request c;c.kind=16;
        if(!unsigned_value(q,c.n) || !ending(q) || (c.n!=1 && c.n!=2)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:BURST?")) {
        // Read-only, any phase: the burst source, the bounds, and the run in hand or the last
        // one (one sample of the poll task). last: pad count of the last burst, signed.
        portENTER_CRITICAL(&status_lock);const StatusPub c=status_pub;portEXIT_CRITICAL(&status_lock);
        serial_printf("BURST:open=%d state=%d stage=%d n=%ld sym=%lu reps=%lu done=%lu last=%ld bad=%lu alt=%d dir=%ld book=%ld relead=%lu hold=%lu"
            " n_max=%d reps_max=%d sym_max=%d avg_max=%d reason=%s\r\n",
            r14_burst_ready()?1:0,c.phase,c.burst.stage,(long)c.burst.n,(unsigned long)c.burst.sym,(unsigned long)c.burst.reps,
            (unsigned long)c.burst.done,(long)c.burst.last,(unsigned long)c.burst.bad,c.burst.alt?1:0,(long)c.burst.dir,(long)c.burst.book,(unsigned long)c.burst.relead,(unsigned long)c.burst.hold,
            Model::kBurstMax,Model::kBurstRepsMax,Model::kBurstSymMax,Model::kBurstAvgMax,c.reason);
        return true;
    }
    if(!std::strcmp(command,"COM:STREAM?")) {
        // Read-only, any phase: the stream of motor 0 in hand, or the last one.
        portENTER_CRITICAL(&status_lock);const M0Pub m=m0_pub;const StatusPub c=status_pub;portEXIT_CRITICAL(&status_lock);
        const R14StreamM0Result& r=m.r;
        wide_printf("STREAM:state=%d phase=%d stage=%d seq=%lu have=%d dry=%d start=%d rate=%ld n=%ld cycles=%lu centred=%d ramp=%ld limit=%ld end=%s runs=%lu pos=%ld pad=%ld"
            " pos_before=%ld pin_before=%ld default=%ld ceiling=%ld counter_max=%ld rate_back=%ld hold_ms=%ld live_max=%ld win=%ld css=%ld css_cfg=%d\r\n",
            r14_stream_m0_state(),c.phase,int(model.stream_stage),(unsigned long)m.seq,m.have?1:0,m.dry?1:0,m.start,(long)m.p.rate,(long)m.p.n,(unsigned long)m.p.cycles,
            m.p.centred?1:0,(long)m.p.ramp,(long)m.p.limit,m.end,(unsigned long)model.stream_runs,(long)c.pos,(long)c.pad,
            (long)m.pos_before,(long)m.pin_before,(long)r14m0::default_now(),(long)r14m0::ceiling_now(),(long)r14m0::counter_now(),
            (long)m.p.rate_back,(long)m.p.hold_ms,(long)r14m0::live_max_now(),(long)m.lp.win,(long)m.lp.css,live6_css.load());   // build 31css: the run's css, the setting now
        wide_printf("STREAM:RESULT seq=%lu have=%d open_step=%d detail=%d booked=%ld pin=%ld diff=%ld fault=%d dead=%d quiet=%d done=%d halted=%d cycles=%lu pulses=%llu blocks=%llu"
            " underruns=%lu refused=%lu dropped=%lu stops=%lu halts=%lu bracket_bad=%lu addr_bad=%lu doubt=%lu peak_hi=%ld peak_lo=%ld ms=%lu\r\n",
            (unsigned long)m.seq,m.have?1:0,r.open_step,r.detail,(long)r.linked,(long)r.pin,(long)(r.linked-r.pin),r.fault,r.dead?1:0,r.quiet?1:0,r.done?1:0,r.halted?1:0,
            (unsigned long)r.cycles,(unsigned long long)r.pulses,(unsigned long long)r.blocks,(unsigned long)r.underruns,(unsigned long)r.refused,(unsigned long)r.dropped,
            (unsigned long)r.stops,(unsigned long)r.halts,(unsigned long)r.bracket_bad,(unsigned long)r.addr_bad,(unsigned long)r.doubt,(long)r.peak_hi,(long)r.peak_lo,(unsigned long)r.ms);
        uint32_t heap_free=0,heap_largest=0;r14_stream_m0_heap(heap_free,heap_largest);
        wide_printf("STREAM:TIMING seq=%lu renders=%lu render_max_us=%lu r_over=%lu svc_max_us=%lu svc_gap_us=%lu wake_max_us=%lu lead_min=%ld pad_axes=%d pin_other=%ld,%ld,%ld,%ld,%ld heap=%lu,%lu lent=%d\r\n",
            (unsigned long)m.seq,(unsigned long)r.r_n,(unsigned long)r.r_max_us,(unsigned long)r.r_over,(unsigned long)r.svc_max_us,(unsigned long)r.svc_gap_us,(unsigned long)r.wake_max_us,
            (long)r.lead_min,m.pad_axes,(long)m.pin_other[1],(long)m.pin_other[2],(long)m.pin_other[3],(long)m.pin_other[4],(long)m.pin_other[5],(unsigned long)heap_free,(unsigned long)heap_largest,r14_stream_m0_lent());
        return true;
    }
    if(!std::strcmp(command,"COM:LIVE?")) {
        // Build 25, read-only: the LIVE run in hand (its counters now) or the last stream's result.
        portENTER_CRITICAL(&status_lock);const M0Pub m=m0_pub;const StatusPub c=status_pub;portEXIT_CRITICAL(&status_lock);
        R14StreamM0Result r=m.r;const bool now_on=r14_stream_m0_live_peek(r);
        portENTER_CRITICAL(&track_lock);const PosePub pp=pose_pub;portEXIT_CRITICAL(&track_lock);
        wide_printf("LIVE:state=%d phase=%d stage=%d seq=%lu live=%d dry=%d running=%d src=%ld limit=%ld vmax=%ld w20=%ld acc=%ld w100=%ld stale_ms=%ld max_s=%ld"
            " feeds=%lu lt=%lu,%lu pose=%lu,%lu end=%s pos=%ld pad=%ld booked=%ld upd=%lu stale_blocks=%lu stales=%lu n500=%lu nfast=%lu"
            " hit=%lu,%lu,%lu,%lu,%lu clamped_in=%lu err_max=%ld peak=%ld,%ld pulses=%llu underruns=%lu refused=%lu ik_us=%ld ik_max=%ld evals=%lu clamped=%lu limited=%d\r\n",
            r14_stream_m0_state(),c.phase,int(model.stream_stage),(unsigned long)m.seq,m.live?1:0,m.dry?1:0,now_on?1:0,(long)m.lp.src,(long)m.lp.limit,(long)m.lp.vmax,
            (long)m.lp.w20,(long)m.lp.acc,(long)m.lp.w100,(long)m.lp.stale_ms,(long)m.lp.max_s,(unsigned long)model.live_feeds,
            (unsigned long)live_lt_puts.load(),(unsigned long)live_lt_refused.load(),(unsigned long)live_pose_puts.load(),(unsigned long)live_pose_refused.load(),
            m.end,(long)c.pos,(long)c.pad,(long)r.linked,(unsigned long)r.updates,(unsigned long)r.stale_blocks,(unsigned long)r.stales,(unsigned long)r.n500,(unsigned long)r.nfast,
            (unsigned long)r.hit_rate,(unsigned long)r.hit_acc,(unsigned long)r.hit_win,(unsigned long)r.hit_w100,(unsigned long)r.hit_clamp,(unsigned long)r.clamped_in,
            (long)r.err_max,(long)r.peak_hi,(long)r.peak_lo,(unsigned long long)r.pulses,(unsigned long)r.underruns,(unsigned long)r.refused,
            (long)pp.ik_us,(long)pp.ik_max,(unsigned long)pp.evals,(unsigned long)pp.clamped,pp.limited);
        return true;
    }
    if(!std::strcmp(command,"COM:LIVE6?")) {
        // Build 28, read-only: the books of the LIVE run in hand (running=1) or of the last one, all
        // six lanes: booked, pin (x: not counted), the generator's figures per lane, the divergence,
        // the time of LiveGen(6)::step and of the first lock hold of a render, the canary.
        // con6 is the console's own static copy (the poll task has tick6).
        if(!r14_stream_live6_peek(con6))r14_stream_live6_last(con6);
        portENTER_CRITICAL(&track_lock);const PosePub pp=pose_pub;const CuePub cp=cue_pub;portEXIT_CRITICAL(&track_lock);
        const R14Live6Result& t=con6;
        long v[36];
        for(int i=0;i<6;++i){v[i]=t.linked[i];v[6+i]=((t.counted>>i)&1)?t.pin[i]:0;v[12+i]=t.peak_hi[i];v[18+i]=t.peak_lo[i];v[24+i]=t.err_max[i];v[30+i]=long(t.n500[i]);}
        wide_printf("LIVE6:have=%d running=%d open=%d,%d axes=%lu counted=0x%02lx booked=%ld,%ld,%ld,%ld,%ld,%ld pin=%ld,%ld,%ld,%ld,%ld,%ld"
            " upd=%lu stale_blocks=%lu stales=%lu clamped_in=%lu div=%ld,%lu,%lu,%d gen_max_us=%lu hold_max_us=%lu fault_axis=%d bad=%lld,%lld,%lld"
            " canary=%d,%d,%d,%d,%lu,%lu lt=%lu,%lu pose=%lu,%lu evals=%lu ik_max=%ld ik_avg=%ld cue=%lu,%ld cpu=%lu,%lu,%lu,%lu,%lu,%lu\r\n",
            t.have?1:0,t.running?1:0,t.open_step,t.open_detail,(unsigned long)t.axes,(unsigned long)t.counted,
            v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10],v[11],
            (unsigned long)t.updates,(unsigned long)t.stale_blocks,(unsigned long)t.stales,(unsigned long)t.clamped_in,
            (long)t.div_peak,(unsigned long)t.div_over,(unsigned long)t.div_hits,t.div_end?1:0,(unsigned long)t.gen_max_us,(unsigned long)t.hold_max_us,
            t.fault_axis,(long long)t.bad_count,(long long)t.bad_lo,(long long)t.bad_hi,
            t.can_lane,t.can_mode,t.can_done?1:0,t.can_sign,(unsigned long)t.can_block,(unsigned long)t.can_tries,
            (unsigned long)live_lt_puts.load(),(unsigned long)live_lt_refused.load(),(unsigned long)live_pose_puts.load(),(unsigned long)live_pose_refused.load(),
            (unsigned long)pp.evals,(long)pp.ik_max,(long)(pp.evals?pp.ik_sum/int64_t(pp.evals):0),
            (unsigned long)cp.cue_n,(long)(cp.cue_n?cp.cue_sum/int64_t(cp.cue_n):0),
            (unsigned long)t.r_n,(unsigned long)t.r_avg_us,(unsigned long)t.hold_avg_us,(unsigned long)t.svc_n,(unsigned long)t.svc_avg_us,(unsigned long)t.run_ms);
        wide_printf("LIVE6:AXES peak_hi=%ld,%ld,%ld,%ld,%ld,%ld peak_lo=%ld,%ld,%ld,%ld,%ld,%ld err_max=%ld,%ld,%ld,%ld,%ld,%ld n500=%ld,%ld,%ld,%ld,%ld,%ld"
            " hit_rate=%lu,%lu,%lu,%lu,%lu,%lu hit_win=%lu,%lu,%lu,%lu,%lu,%lu hit_clamp=%lu,%lu,%lu,%lu,%lu,%lu\r\n",
            v[12],v[13],v[14],v[15],v[16],v[17],v[18],v[19],v[20],v[21],v[22],v[23],v[24],v[25],v[26],v[27],v[28],v[29],v[30],v[31],v[32],v[33],v[34],v[35],
            (unsigned long)t.hit_rate[0],(unsigned long)t.hit_rate[1],(unsigned long)t.hit_rate[2],(unsigned long)t.hit_rate[3],(unsigned long)t.hit_rate[4],(unsigned long)t.hit_rate[5],
            (unsigned long)t.hit_win[0],(unsigned long)t.hit_win[1],(unsigned long)t.hit_win[2],(unsigned long)t.hit_win[3],(unsigned long)t.hit_win[4],(unsigned long)t.hit_win[5],
            (unsigned long)t.hit_clamp[0],(unsigned long)t.hit_clamp[1],(unsigned long)t.hit_clamp[2],(unsigned long)t.hit_clamp[3],(unsigned long)t.hit_clamp[4],(unsigned long)t.hit_clamp[5]);
        wide_printf("LIVE6:PULSES pulses=%llu,%llu,%llu,%llu,%llu,%llu hit_acc=%lu,%lu,%lu,%lu,%lu,%lu hit_w100=%lu,%lu,%lu,%lu,%lu,%lu n500_k=%lu,%lu,%lu,%lu,%lu,%lu,%lu"
            " css=%d,%lu,%lu,%lu,%lu,%ld\r\n",
            (unsigned long long)t.pulses[0],(unsigned long long)t.pulses[1],(unsigned long long)t.pulses[2],(unsigned long long)t.pulses[3],(unsigned long long)t.pulses[4],(unsigned long long)t.pulses[5],
            (unsigned long)t.hit_acc[0],(unsigned long)t.hit_acc[1],(unsigned long)t.hit_acc[2],(unsigned long)t.hit_acc[3],(unsigned long)t.hit_acc[4],(unsigned long)t.hit_acc[5],
            (unsigned long)t.hit_w100[0],(unsigned long)t.hit_w100[1],(unsigned long)t.hit_w100[2],(unsigned long)t.hit_w100[3],(unsigned long)t.hit_w100[4],(unsigned long)t.hit_w100[5],
            (unsigned long)t.n500_k[0],(unsigned long)t.n500_k[1],(unsigned long)t.n500_k[2],(unsigned long)t.n500_k[3],(unsigned long)t.n500_k[4],(unsigned long)t.n500_k[5],(unsigned long)t.n500_k[6],
            t.css,(unsigned long)t.css_blocks,(unsigned long)t.css_scaled,(unsigned long)t.css_hold,(unsigned long)t.css_forced,(long)t.css_min_pm);   // build 31css
        return true;
    }
    if(!std::strncmp(command,"COM:STREAM LIVE ",16)) {
        // Build 25. COM:STREAM LIVE token arm_id src limit vmax w20 acc w100 stale_ms max_s   motor 0 (kind 23)
        //           COM:STREAM LIVE DRY token src limit vmax w20 acc w100 stale_ms max_s      the dry board (kind 24)
        // src 0: COM:LT token arm_id seq count writes the target (test drivers); src 1: COM:RAW
        // (cue -> pose -> IK on the board). limit: clamp of target and count, pulses (<= 29000);
        // vmax: pulses/s, 2000..500000 in steps of 2000; w20: net pulses in any 20 ms (1..3900);
        // acc: |S40_b - S40_(b-20)| (1..7800); w100: net pulses in any 100 ms (0 off, ..3900);
        // build 33: w20 / acc / w100 up to the COM:LIVECFG ceilings (at boot the three bounds above).
        // stale_ms: 10..250; max_s: build 45 >= 0, 0 = no limit, a positive value is accepted and not applied (builds 25..43:
        // 1..240, the run's TIME_BUDGET). r14m0::live_refusal, named in STREAM:REFUSED.
        const bool dry=!std::strncmp(command+16,"DRY ",4);
        const char* q=command+(dry?20:16);Request c;c.kind=dry?24:23;c.rx=esp_timer_get_time();
        // Build 28: then [axes [div_max [canary]]]: 1 (not given) is build 26c; 63 all six (LiveGen6).
        // Build 29: limit up to 41000 (r14m0::kLiveLimitMax, 59.04 degrees), and then [win]: the pose
        // window of a COM:RAW run of the six (or of one lane k > 0), 0 = the COM:TUNE window; 1..limit.
        int32_t v[12]={};int extra=0;
        bool ok=unsigned_value(q,c.token) && c.token && (dry || (unsigned_value(q,c.id) && c.id));
        for(int i=0;i<8 && ok;++i)ok=signed_value(q,v[i],0,1000000);
        for(;ok && extra<4 && !ending(q);++extra)ok=signed_value(q,v[8+extra],0,1000000);
        ok=ok && ending(q);
        if(!ok){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        c.lp.src=v[0];c.lp.limit=v[1];c.lp.vmax=v[2];c.lp.w20=v[3];c.lp.acc=v[4];c.lp.w100=v[5];c.lp.stale_ms=v[6];c.lp.max_s=v[7];
        if(extra>0)c.lp.axes=v[8];
        c.lp.div_max=r14m0::div_default_now();   // build 30: 2000 at gear 2 (build 29), the same angle at gear 1
        if(extra>1)c.lp.div_max=v[9];
        if(extra>2)c.lp.canary=v[10];
        if(extra>3)c.lp.win=v[11];
        c.sp=r14m0::Params();c.sp.limit=c.lp.limit;
        if(const char* why=r14m0::live_refusal(c.lp,live_caps_now())) {
            serial_printf("STREAM:REFUSED reason=%s live=1 src=%ld limit=%ld vmax=%ld w20=%ld acc=%ld w100=%ld stale_ms=%ld max_s=%ld axes=%ld div_max=%ld canary=%ld win=%ld\r\n",why,
                (long)c.lp.src,(long)c.lp.limit,(long)c.lp.vmax,(long)c.lp.w20,(long)c.lp.acc,(long)c.lp.w100,(long)c.lp.stale_ms,(long)c.lp.max_s,
                (long)c.lp.axes,(long)c.lp.div_max,(long)c.lp.canary,(long)c.lp.win);
            serial_printf("COM:ERR invalid command or bounds\r\n");return true;
        }
        // Build 28: the canary and a six-axis run without its divergence ceiling are for the dry board alone.
        if(!dry && (c.lp.canary || (c.lp.axes!=1 && !c.lp.div_max))) {
            serial_printf("STREAM:REFUSED reason=DRY_ONLY live=1 axes=%ld div_max=%ld canary=%ld\r\n",(long)c.lp.axes,(long)c.lp.div_max,(long)c.lp.canary);
            serial_printf("COM:ERR invalid command or bounds\r\n");return true;
        }
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:STREAM STOP ",16)) {
        // COM:STREAM STOP token arm_id: the ordered end of the stream in hand (kind 22).
        // (COM:STREAM HOME of build 21 is gone: a hard-stopped stream has no reference, build 22.)
        const char* q=command+16;Request c;c.kind=22;c.rx=esp_timer_get_time();
        if(!(unsigned_value(q,c.token) && c.token && unsigned_value(q,c.id) && c.id && ending(q))){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:STREAM ",11)) {
        // COM:STREAM token arm_id rate n cycles [centred [ramp [limit [rate_back [hold_ms]]]]]   motor 0 (kind 20)
        // COM:STREAM DRY token rate n cycles [centred [ramp [limit [rate_back [hold_ms]]]]]      the dry board (kind 21)
        // rate: pulses/s of a leg, 2000..500000 in steps of 2000. n: pulses of a leg, signed
        // (negative: down first). cycles: whole cycles out and back. centred 1: legs about the
        // start (n/2 either side). ramp: 0 constant rate, else pulses per block per block
        // (1..250). limit: furthest from the start, pulses; not given, 13888 (20 degrees);
        // never above 34722 (50 degrees) nor above 29000 (the pin counter). Bounds:
        // Build 24: rate_back, pulses/s of the legs back (0: as rate; else 2000..500000 in steps
        // of 2000); hold_ms, 0..5000, blocks without a pulse at the end of every leg. Neither
        // with centred or ramp; such a pattern plays 60 s at most (TOO_LONG).
        // r14m0::refusal, named in STREAM:REFUSED. Answered COM:ACCEPT / COM:REJECT.
        const bool dry=!std::strncmp(command+11,"DRY ",4);
        const char* q=command+(dry?15:11);Request c;c.kind=dry?21:20;c.rx=esp_timer_get_time();
        uint32_t cycles=0,centred=0;int32_t rate=0,n=0,ramp=0,limit=r14m0::default_now(),rate_back=0,hold_ms=0;
        bool ok=unsigned_value(q,c.token) && c.token && (dry || (unsigned_value(q,c.id) && c.id)) &&
            signed_value(q,rate,0,1000000) && signed_value(q,n,-1000000,1000000) && unsigned_value(q,cycles);
        if(ok && !ending(q))ok=unsigned_value(q,centred) && centred<=1;
        if(ok && !ending(q))ok=signed_value(q,ramp,0,1000000);
        if(ok && !ending(q))ok=signed_value(q,limit,0,1000000);
        if(ok && !ending(q))ok=signed_value(q,rate_back,0,1000000);
        if(ok && !ending(q))ok=signed_value(q,hold_ms,0,1000000);
        ok=ok && ending(q);
        if(!ok){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        c.sp.rate=rate;c.sp.n=n;c.sp.cycles=cycles;c.sp.centred=centred!=0;c.sp.ramp=ramp;c.sp.limit=limit;c.sp.rate_back=rate_back;c.sp.hold_ms=hold_ms;
        if(const char* why=r14m0::refusal(c.sp)) {
            serial_printf("STREAM:REFUSED reason=%s rate=%ld n=%ld cycles=%lu centred=%d ramp=%ld limit=%ld default=%ld ceiling=%ld counter_max=%ld rate_back=%ld hold_ms=%ld\r\n",why,
                (long)rate,(long)n,(unsigned long)cycles,centred?1:0,(long)ramp,(long)limit,(long)r14m0::default_now(),(long)r14m0::ceiling_now(),(long)r14m0::counter_now(),
                (long)rate_back,(long)hold_ms);
            serial_printf("COM:ERR invalid command or bounds\r\n");return true;
        }
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:BURST OPEN")) {
        Request c;c.kind=17;
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:BURST ",10)) {
        // COM:BURST token arm_id n reps period_ms sym [alt [hold_ms]]: reps bursts of n pulses at
        // 500 kHz (1 us high, 1 us low) on STEP0, one every period_ms, each followed by the way
        // back on the engine. sym: pulses of one hardware loop pass (n = sym x loop count, 2..1023
        // passes). alt 1: the direction alternates from repeat to repeat. hold_ms (build 12):
        // the rest at the booked count before the way back, 2..2000; not given, 2. Bounds:
        // Model::burst_bounds. A request (kind 18; hold_ms rides in mask), answered COM:ACCEPT / COM:REJECT.
        const char* q=command+10;Request c;c.kind=18;c.rx=esp_timer_get_time();
        uint32_t n=0,sym=0,alt=0,hold=Model::kBurstHoldMinMs;
        bool ok=unsigned_value(q,c.token) && c.token && unsigned_value(q,c.id) && c.id && unsigned_value(q,n) &&
            unsigned_value(q,c.n) && unsigned_value(q,c.interval) && unsigned_value(q,sym);
        if(ok && !ending(q))ok=unsigned_value(q,alt) && alt<=1;
        if(ok && !ending(q))ok=unsigned_value(q,hold);
        ok=ok && ending(q) && n<=uint32_t(Model::kBurstMax) && Model::burst_bounds(int32_t(n),c.n,c.interval,sym,alt!=0,hold);
        if(!ok){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        c.count=int(n);c.op=int(sym);c.cue_what=int(alt);c.mask=hold;
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:RATEMAX ",12)) {
        // COM:RATEMAX <pps>        working maximum of the pose rate, kRateMin .. kRateCeiling
        // COM:RATEMAX SAVE [slot]  the working maximum to the settings store: no slot or 0 is
        //                          the boot value, 1..4 a preset; disarmed only (state 0)
        // COM:RATEMAX LOAD <slot>  a saved value becomes the working maximum (0 = boot value)
        // A request (kind 13), taken only between runs; answered COM:ACCEPT / COM:REJECT.
        const char* q=command+12;Request c;c.kind=13;int32_t v=0;bool ok=false;
        if(!std::strncmp(q,"SAVE",4) && (q[4]==' ' || !q[4])) {
            q+=4;c.op=1;ok=ending(q) || signed_value(q,v,0,r14::RateLimit::kSlots);
        } else if(!std::strncmp(q,"LOAD ",5)) {
            q+=5;c.op=2;ok=signed_value(q,v,0,r14::RateLimit::kSlots);
        } else ok=signed_value(q,v,r14::PoseTune::kRateMin,r14::PoseTune::kRateCeiling);
        c.count=v;
        if(!ok || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(mca) {
        // The cue engine of this profile: the preset names and reply text of the normal profile.
        // MCA:preset:<name> is a request (kind 12), taken only between runs.
        if(!std::strcmp(command,"MCA?")) {
            portENTER_CRITICAL(&track_lock);const r14::CueTune t=cue_tune;portEXIT_CRITICAL(&track_lock);
            serial_printf("MCA:preset=%s,enabled=%d,sr=%d\r\n",kCuePresets[t.preset],t.preset!=MCA_OFF?1:0,t.hz);
            return true;
        }
        if(!std::strncmp(command,"MCA:preset:",11)) {
            Request c;c.kind=12;c.cue_what=1;c.cue.preset=-1;
            for(int i=0;i<MCA_PRESET_COUNT;++i)if(!std::strcmp(command+11,kCuePresets[i]))c.cue.preset=i;
            if(c.cue.preset<0){serial_printf("MCA:ERR unknown preset '%.40s'\r\n",command+11);return true;}
            if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
            return true;
        }
        serial_printf("MCA:ERR commissioning profile takes MCA? and MCA:preset:<name> only\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:PROFILE?")) {
        // Build 43 (R14Profile.h), read-only, any phase: the binding, the board's own digest of the cue values it holds now
        // (for the bound game, else game 0), whether they match, the counters; then the canonical text that digest is of.
        static r14::profile::Binding b;static r14::CueTune t;static char text[r14::profile::kTextMax+64];   // static: no stack grows
        portENTER_CRITICAL(&track_lock);b=prof_pub;t=cue_tune;portEXIT_CRITICAL(&track_lock);
        const r14::PoseTune pt=tune;
        const uint32_t g=b.bound?b.game:0;const r14::profile::Canon k=r14::profile::canon_of(t,pt);
        const int n=r14::profile::text(g,k,text,sizeof(text));
        const uint32_t board=n<0?0u:r14::profile::fnv1a32(text,size_t(n));
        char d[9],bd[9],ab[9];r14::profile::hex8(b.digest,d);r14::profile::hex8(board,bd);r14::profile::hex8(b.board_at_bind,ab);
        wide_printf("PROFILE:bound=%d token=%lu game=%lu digest=%s board=%s match=%d at_bind=%s cleared=%s gate=%d binds=%lu clears=%lu frames=%lu"
            " rej=%lu untagged=%lu wrong=%lu unbound=%lu last_wrong=%lu refusals=%lu last_refusal=%s\r\n",
            b.bound?1:0,(unsigned long)b.token,(unsigned long)b.game,d,bd,b.bound && b.digest==board?1:0,ab,b.cleared,r14_profile_gate.load()?1:0,
            (unsigned long)b.binds,(unsigned long)b.clears,(unsigned long)b.frames,(unsigned long)b.rej,(unsigned long)b.rej_untagged,
            (unsigned long)b.rej_wrong,(unsigned long)b.rej_unbound,(unsigned long)b.last_wrong_tag,(unsigned long)b.refusals,b.last_refusal);
        // The text in two lines (one COBS frame carries 448 bytes): up to the washout, then from " w=" (joined by one space).
        char* w=n<0?nullptr:std::strstr(text," w=");
        if(w)*w=0;
        wide_printf("PROFILE:CANON %s\r\n",n<0?"TOO_LONG":text);
        wide_printf("PROFILE:CANONW %s\r\n",w?w+1:"NONE");
        return true;
    }
    if(!std::strcmp(command,"COM:CUEWASH?")) {
        // Build 43, read-only, any phase: the washout in force (the override, else the preset's compiled table) and whether
        // an override is set. Lists in app axis order.
        portENTER_CRITICAL(&track_lock);const r14::CueTune t=cue_tune;portEXIT_CRITICAL(&track_lock);
        const r14::CueWash w=r14::cuewash::in_force(t.preset,t.wo);
        auto l6=[](const int32_t* v,char* o,size_t n){std::snprintf(o,n,"%ld,%ld,%ld,%ld,%ld,%ld",(long)v[0],(long)v[1],(long)v[2],(long)v[3],(long)v[4],(long)v[5]);};
        char a[80],b[80],c[80],d[80],e[80];l6(w.hp_mhz,a,80);l6(w.lp_mhz,b,80);l6(w.gain_milli,c,80);l6(w.hp_q_milli,d,80);l6(w.lp_q_milli,e,80);
        wide_printf("WASH:set=%d preset=%s hp=%s lp=%s gain=%s hpq=%s lpq=%s tilt=%ld,%ld,%ld,%ld,%ld\r\n",t.wo.set?1:0,kCuePresets[t.preset],a,b,c,d,e,
            (long)w.tilt[0],(long)w.tilt[1],(long)w.tilt[2],(long)w.tilt[3],(long)w.tilt[4]);
        return true;
    }
    if(!std::strncmp(command,"COM:CUEWASH ",12)) {
        // Build 43. COM:CUEWASH <axis> hp lp gain hpq lpq | TILT on fc q surge sway | PRESET (R14CueWash.h): request kind 12
        // (cue_what 8), between runs only, as COM:CUE; the rate-bound limits are CueTune::valid's at the request.
        r14::cuewash::Req q;
        if(!r14::cuewash::parse(command+12,q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        Request c;c.kind=12;c.cue_what=8;c.op=q.op;c.count=q.axis;for(int i=0;i<5;++i)c.pose[i]=q.v[i];
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:PROFILE ",12)) {
        // Build 43: COM:PROFILE <token> <game 1..65535> <digest 8 hex> | CLEAR: request kind 43 (op 0 bind, op 1 clear).
        Request c;c.kind=43;
        if(!std::strcmp(command+12,"CLEAR"))c.op=1;
        else if(!r14::profile::parse_bind(command+12,c.token,c.n,c.interval)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:CUEMODE ",12)) {
        // Build 44: COM:CUEMODE FRAME | TICK <250|500>: how the next LIVE game run steps the cue (R14CueStage.h CueTune::mode).
        // Between runs only, as COM:CUE; RAM only (boot: FRAME); digested (a change after COM:PROFILE ends the binding).
        const char* q=command+12;Request c;c.kind=12;c.cue_what=9;
        bool ok=false;
        if(!std::strcmp(q,"FRAME")){c.op=r14::CueTune::kModeFrame;c.count=500;ok=true;}
        else if(!std::strncmp(q,"TICK ",5)){q+=5;int32_t h=0;ok=signed_value(q,h,250,500) && ending(q) && r14::CueTune::tick_ok(h);c.op=r14::CueTune::kModeTick;c.count=h;}
        // Build 46: COM:CUEMODE PLAY <250|500>: TICK with the play-out of every sample (R14FixTick.h PlayOut; digested m=2,<hz>).
        else if(!std::strncmp(q,"PLAY ",5)){q+=5;int32_t h=0;ok=signed_value(q,h,250,500) && ending(q) && r14::CueTune::tick_ok(h);c.op=r14::CueTune::kModePlay;c.count=h;}
        if(!ok){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:TICK?") || !std::strcmp(command,"COM:CUEMODE?")) {
        // Build 44: the cue mode in force and the counters of the TICK run in hand or the last one (R14FixTick.h).
        //   frames_rx: frames put in the ring; used: samples a tick took; over: samples no tick took (superseded); dups: index
        //   did not advance; raw_refused: COM:RAW in a TICK run; ticks / idle / late (a period or more late) / overruns
        //   (skipped, more than kCatchMax due) / lag_max_us / lag_mean_us; cue_cyc_max / cue_cyc_mean (per tick, the cue
        //   task's compute of a wake, cycles at 240 MHz), cue1_cyc_max (wakes of one tick); pose_evals / pose_hz_milli /
        //   pose_dt_max_us / pose_late (> 6 ms) / pose_lost (4 ms wakes missed); gap_max_us (largest arrival gap); holds /
        //   rejoins (the pose stage's gaps and rejoins); in_hz_milli: mean frame rate received; cpu0_pm / cpu1_pm (COM:CPU).
        portENTER_CRITICAL(&track_lock);const r14::CueTune t=cue_tune;const TickPub q=tick_pub;const PosePub ps=pose_pub;const TickIntake tin=tick_in;const r14::fixtick::PlayOut pl=tick_play;const bool plon=tick_play_on;portEXIT_CRITICAL(&track_lock);
        int32_t cpu[2];int64_t span=0;r14_cpu_meter_read(cpu,&span);
        const int64_t in_span=q.last_rx-q.first_rx,pose_span=q.pose_tlast-q.pose_t0;
        const long in_hz=q.frames_rx>1 && in_span>0?long(int64_t(q.frames_rx-1)*1000000000LL/in_span):0;
        const long pose_hz=q.pose_evals>1 && pose_span>0?long(int64_t(q.pose_evals-1)*1000000000LL/pose_span):0;
        wide_printf("TICK:mode=%d tick_hz=%d pose_hz=%d fixtick=1 run=%lu on=%d frames_rx=%lu used=%lu over=%lu dups=%lu raw_refused=%lu ticks=%lu idle=%lu late=%lu overruns=%lu"
            " lag_max_us=%ld lag_mean_us=%ld gap_max_us=%ld in_hz_milli=%ld direct=%lu queued=%ld ready=%d\r\n",
            t.mode,t.tick_hz,r14::fixtick::kPoseHz,(unsigned long)q.run,tick_run_a.load()?1:0,(unsigned long)q.frames_rx,(unsigned long)q.st.used,(unsigned long)q.st.overwritten,
            (unsigned long)q.dups,(unsigned long)q.refused_raw,(unsigned long)q.st.ticks,(unsigned long)q.st.idle,(unsigned long)q.st.late,(unsigned long)q.st.overruns,
            (long)q.st.lag_max,(long)(q.st.ticks+q.st.idle?int64_t(q.st.lag_sum/uint64_t(q.st.ticks+q.st.idle)):0),(long)q.gap_max,in_hz,(unsigned long)q.direct,(long)tick_queued.load(),tin.ready?1:0);
        wide_printf("TICKP:cue_cyc_max=%lu cue_cyc_mean=%lu cue1_cyc_max=%lu primes=%lu held=%lu bad=%lu pose_evals=%lu pose_hz_milli=%ld pose_dt_max_us=%ld pose_late=%lu pose_lost=%lu"
            " holds=%lu rejoins=%lu eng=%d cpu0_pm=%ld cpu1_pm=%ld play=%d play_n=%lu play_late=%lu play_resync=%lu play_lag_max_us=%ld play_lag_mean_us=%ld\r\n",
            (unsigned long)q.cyc_max,(unsigned long)(q.cyc_n?q.cyc_sum/q.cyc_n:0),(unsigned long)q.tick_cyc_max,(unsigned long)q.st.primes,(unsigned long)q.st.held,(unsigned long)q.st.bad,
            (unsigned long)q.pose_evals,pose_hz,(long)q.pose_dt_max,(unsigned long)q.pose_late,(unsigned long)q.pose_wakes_lost,
            (unsigned long)ps.gaps,(unsigned long)ps.rejoins,ps.eng,(long)cpu[0],(long)cpu[1],plon?1:0,(unsigned long)pl.n,(unsigned long)pl.late,(unsigned long)pl.resyncs,(long)pl.lag_max,(long)(pl.n?pl.lag_sum/int64_t(pl.n):0));
        return true;
    }
    if(!std::strcmp(command,"COM:CUE?")) {
        portENTER_CRITICAL(&track_lock);const r14::CueTune t=cue_tune;const CuePub c=cue_pub;const bool set=cue_set;portEXIT_CRITICAL(&track_lock);
        float scale[6]={};if(ops.load()->axis_scales)ops.load()->axis_scales(scale);
        wide_printf("CUE:set=%d run=%d preset=%s id=%d gain_milli=%ld lim_mpct=%ld knee_milli=800 in_lp_mhz=%ld hz=%d lin_um=%ld ang_urad=%ld"
            " n=%lu frames=%lu primes=%lu skips=%lu soft=%lu bound=%lu bad=%lu peak_mpct=%ld,%ld,%ld,%ld,%ld,%ld cue_us=%ld dups=%lu held=%lu clip=%lu\r\n",
            set?1:0,c.run?1:0,kCuePresets[t.preset],t.preset,lroundf(t.gain*1000),lroundf(t.lim_pct*1000),lroundf(t.in_lp_hz*1000),t.hz,
            lroundf(scale[0]*1000),lroundf(scale[3]*0.017453292519943295f*1000000),
            (unsigned long)c.n,(unsigned long)c.frames,(unsigned long)c.primes,(unsigned long)c.skips,(unsigned long)c.soft,
            (unsigned long)c.bound,(unsigned long)c.bad,lroundf(c.peak[0]*1000),lroundf(c.peak[1]*1000),lroundf(c.peak[2]*1000),
            lroundf(c.peak[3]*1000),lroundf(c.peak[4]*1000),lroundf(c.peak[5]*1000),(long)c.cue_us,
            (unsigned long)c.dups,(unsigned long)c.held,(unsigned long)c.clip);
        return true;
    }
    if(!std::strncmp(command,"COM:CUE ",8)) {
        // COM:CUE gain_milli lim_mpct in_lp_mhz [hz]: overall gain, soft limit (milli-percent of
        // the axis scale), input low-pass (0 = off) and the frame rate of the stream.
        // Build 33b (owner msg 109): lim_mpct 0 = no soft limit (pure heave to the travel limit);
        // otherwise 10000..100000 as before.
        const char* q=command+8;int32_t g=0,lim=0,lp=0,hz=100;
        bool ok=signed_value(q,g,0,2000) && signed_value(q,lim,0,100000) && (lim==0 || lim>=10000) && signed_value(q,lp,0,80000);
        if(ok && !ending(q))ok=signed_value(q,hz,50,200);
        Request c;c.kind=12;c.cue_what=2;
        c.cue.gain=float(g)/1000.0f;c.cue.lim_pct=lim>=100000?100.0f:float(lim)/1000.0f;c.cue.in_lp_hz=float(lp)/1000.0f;c.cue.hz=hz;   // divided: 100000 gives exactly 100
        if(!ok || !ending(q) || lp>400*hz || !c.cue.valid()){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:CUELIVE",11)) {
        // Build 36 (R14CueLive.h). COM:CUELIVE GAIN|LIM|LP|AX|TILT|REVERT ...: a live target of the LIVE COM:RAW run
        // in hand, inside the stored envelope; COM:CUELIVE?: what is in force. Handled here in the console task:
        // the newest target set goes in one slot that the pose task takes before the next frame's step. Nothing
        // that bounds motion (LIMIT, win, div_max, LIVECFG, css, stale, max_s, the clamps) is reachable from here.
        const bool query=!std::strcmp(command+11,"?");
        r14::cuelive::Req q;
        if(!query && (command[11]!=' ' || !r14::cuelive::parse(command+12,q))){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        // The console's own static copies (no stack grows: the 26b lesson).
        static r14::CueTune at;static r14::cuelive::Env env;static r14::CueLiveValues lnow;static r14::cuelive::Arm arm;
        static r14::cuelive::Want nw,shown;
        portENTER_CRITICAL(&track_lock);
        const bool pl=pose_live;const uint32_t srun=live_setup.run;at=live_setup.ct;env=cue_env;
        const bool lon=cue_pub.live_on,lslew=cue_pub.live_slew;lnow=cue_pub.live_now;
        const uint32_t applied=cue_pub.live_applied,at_n=cue_pub.live_at_n;
        portEXIT_CRITICAL(&track_lock);
        portENTER_CRITICAL(&status_lock);const int32_t canary=m0_pub.lp.canary;portEXIT_CRITICAL(&status_lock);
        const uint32_t run=live_run.load();
        const bool on=pl && srun==run && r14_stream_m0_state()==2;
        if(!on){portENTER_CRITICAL(&track_lock);at=cue_tune;portEXIT_CRITICAL(&track_lock);}   // not streaming: the next arm's values
        arm=r14::cuelive::arm_of(at);
        if(on && live_con.run!=run){live_con.run=run;live_con.want=r14::cuelive::want_of(arm);}
        if(query) {
            shown=on?live_con.want:r14::cuelive::want_of(arm);const r14::cuelive::Want& w=shown;
            const r14::CueLiveValues& n=on && lon?lnow:arm.v;
            wide_printf("CUELIVE:run=%d live_run=%lu seq=%lu merged=%lu applied=%lu@%lu slewing=%d gain_milli=%ld/%ld/%ld lim_mpct=%ld/%ld/%ld"
                " in_lp_mhz=%ld/%ld/%ld tilt_k_milli=%ld,%ld/%ld,%ld/%ld,%ld refused=%lu last=%s\r\n",
                on?1:0,(unsigned long)run,(unsigned long)live_con.seq,(unsigned long)live_con.merged,(unsigned long)(on?applied:0),(unsigned long)(on?at_n:0),on && lslew?1:0,
                (long)n.gain_milli,(long)w.v.gain_milli,(long)arm.v.gain_milli,(long)n.lim_mpct,(long)w.v.lim_mpct,(long)arm.v.lim_mpct,
                (long)n.in_lp_mhz,(long)w.v.in_lp_mhz,(long)arm.v.in_lp_mhz,(long)n.k_surge_milli,(long)n.k_sway_milli,(long)w.v.k_surge_milli,(long)w.v.k_sway_milli,
                (long)arm.v.k_surge_milli,(long)arm.v.k_sway_milli,(unsigned long)live_con.refused,live_con.last);
            const int32_t* g0=n.ax_gain_milli;const int32_t* g1=w.v.ax_gain_milli;const int32_t* l0=n.ax_lp_mhz;const int32_t* l1=w.v.ax_lp_mhz;
            const int32_t* g2=arm.v.ax_gain_milli;const int32_t* l2=arm.v.ax_lp_mhz;
            wide_printf("CUELIVE:AX gain_milli=%ld,%ld,%ld,%ld,%ld,%ld/%ld,%ld,%ld,%ld,%ld,%ld eff_lp_mhz=%ld,%ld,%ld,%ld,%ld,%ld/%ld,%ld,%ld,%ld,%ld,%ld"
                " arm_gain_milli=%ld,%ld,%ld,%ld,%ld,%ld arm_eff_lp_mhz=%ld,%ld,%ld,%ld,%ld,%ld follow=%d%d%d%d%d%d\r\n",
                (long)g0[0],(long)g0[1],(long)g0[2],(long)g0[3],(long)g0[4],(long)g0[5],(long)g1[0],(long)g1[1],(long)g1[2],(long)g1[3],(long)g1[4],(long)g1[5],
                (long)l0[0],(long)l0[1],(long)l0[2],(long)l0[3],(long)l0[4],(long)l0[5],(long)l1[0],(long)l1[1],(long)l1[2],(long)l1[3],(long)l1[4],(long)l1[5],
                (long)g2[0],(long)g2[1],(long)g2[2],(long)g2[3],(long)g2[4],(long)g2[5],(long)l2[0],(long)l2[1],(long)l2[2],(long)l2[3],(long)l2[4],(long)l2[5],
                w.follow[0]?1:0,w.follow[1]?1:0,w.follow[2]?1:0,w.follow[3]?1:0,w.follow[4]?1:0,w.follow[5]?1:0);
            return true;
        }
        const char* why=nullptr;
        if(!on)why="NOT_STREAMING";
        else if(canary)why="CANARY";
        else why=r14::cuelive::refusal(env,arm,live_con.want,q,nw);
        if(why){++live_con.refused;live_con.last=why;serial_printf("CUELIVE:refused why=%s seq=%lu\r\n",why,(unsigned long)live_con.seq);return true;}
        live_con.want=nw;
        if(!++live_con.seq)++live_con.seq;   // 0 is "none taken"
        portENTER_CRITICAL(&track_lock);
        if(live_slot.run==run && live_slot.seq!=cue_pub.live_applied)++live_con.merged;   // replaced before the pose task took it
        live_slot.run=run;live_slot.seq=live_con.seq;live_slot.v=nw.v;
        portEXIT_CRITICAL(&track_lock);
        serial_printf("CUELIVE:ok seq=%lu\r\n",(unsigned long)live_con.seq);
        return true;
    }
    if(!std::strcmp(command,"COM:CUEENV?")) {
        // Build 36: the envelope in force, what the store holds, and whether they are the same.
        static r14::cuelive::Env e;   // static: no stack grows
        portENTER_CRITICAL(&track_lock);e=cue_env;const int st=cueenv_stored;const bool eq=cue_env==cueenv_saved;portEXIT_CRITICAL(&track_lock);
        wide_printf("CUEENV:set=%d stored=%s gain=%ld,%ld lim=%ld,%ld ax_gain_max=%ld,%ld,%ld,%ld,%ld,%ld ax_lp_min=%ld,%ld,%ld,%ld,%ld,%ld ax_lp_max=%ld,%ld,%ld,%ld,%ld,%ld"
            " tilt_k_max=%ld saved_equal=%d\r\n",e.set?1:0,r14::cueax::stored_name(st),(long)e.gain_min,(long)e.gain_max,(long)e.lim_min,(long)e.lim_max,
            (long)e.ax_gain_max[0],(long)e.ax_gain_max[1],(long)e.ax_gain_max[2],(long)e.ax_gain_max[3],(long)e.ax_gain_max[4],(long)e.ax_gain_max[5],
            (long)e.ax_lp_min[0],(long)e.ax_lp_min[1],(long)e.ax_lp_min[2],(long)e.ax_lp_min[3],(long)e.ax_lp_min[4],(long)e.ax_lp_min[5],
            (long)e.ax_lp_max[0],(long)e.ax_lp_max[1],(long)e.ax_lp_max[2],(long)e.ax_lp_max[3],(long)e.ax_lp_max[4],(long)e.ax_lp_max[5],
            (long)e.tilt_k_max,eq?1:0);
        return true;
    }
    if(!std::strncmp(command,"COM:CUEENV ",11)) {
        // Build 36. COM:CUEENV GAIN|LIM|AX|TILT ... | OFF | SAVE (R14CueLive.h): request kind 12, between runs only.
        r14::cuelive::EnvReq q;
        if(!r14::cuelive::parse_env(command+11,q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        Request c;c.kind=12;
        if(q.op==r14::cuelive::E_SAVE)c.cue_what=7;
        else {c.cue_what=6;c.op=q.op;c.count=q.axis;for(int i=0;i<3;++i)c.pose[i]=q.v[i];}
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:LIVEM?")) {
        // Build 36, read-only: compact live metrics of the LIVE6 run in hand over the window since the last read
        // (read and cleared; the run's books are not touched). err / peak: per lane, pulses (the app converts with
        // COM:GEAR? ppd); div: window, run peak, ceiling; frames / soft / held: the cue stage since the last read.
        static R14Live6Win w;w=R14Live6Win();
        const bool on=r14_stream_live6_window(w);
        portENTER_CRITICAL(&track_lock);
        const uint32_t n=cue_pub.n,fr=cue_pub.frames,so=cue_pub.soft,he=cue_pub.held,clip=cue_pub.clip,cn=cue_pub.cue_n;const int32_t cus=cue_pub.cue_us;
        const int64_t csum=cue_pub.cue_sum;const uint32_t ap=cue_pub.live_applied,an=cue_pub.live_at_n;const bool lon=cue_pub.live_on,lsl=cue_pub.live_slew;
        const int32_t g=cue_pub.live_on?cue_pub.live_now.gain_milli:int32_t(lroundf(live_setup.ct.gain*1000));const int32_t ikm=pose_pub.ik_max;
        portEXIT_CRITICAL(&track_lock);
        const uint32_t run=live_run.load();const int64_t now=esp_timer_get_time();
        if(livem_con.run!=run || fr<livem_con.frames){livem_con.run=run;livem_con.frames=livem_con.soft=livem_con.held=0;}
        const uint32_t win_ms=livem_con.last_us?uint32_t((now-livem_con.last_us)/1000):0;
        ++livem_con.seq;
        wide_printf("LIVEM:run=%d live_run=%lu seq=%lu run_ms=%lu win_ms=%lu n=%lu frames=%lu err=%ld,%ld,%ld,%ld,%ld,%ld div=%ld,%ld,%ld peak=%ld,%ld,%ld,%ld,%ld,%ld"
            " blocks=%lu n500=%lu stale=%lu clip=%lu soft=%lu held=%lu gen_max_us=%lu cue_us=%ld,%ld ik_max=%ld live=%lu@%lu gain_milli=%ld slewing=%d\r\n",
            on?1:0,(unsigned long)run,(unsigned long)livem_con.seq,(unsigned long)w.run_ms,(unsigned long)win_ms,(unsigned long)n,(unsigned long)(fr-livem_con.frames),
            (long)w.err[0],(long)w.err[1],(long)w.err[2],(long)w.err[3],(long)w.err[4],(long)w.err[5],(long)w.div,(long)w.div_peak,(long)w.div_max,
            (long)w.peak[0],(long)w.peak[1],(long)w.peak[2],(long)w.peak[3],(long)w.peak[4],(long)w.peak[5],
            (unsigned long)w.blocks,(unsigned long)w.n500,(unsigned long)w.stale,(unsigned long)clip,(unsigned long)(so-livem_con.soft),(unsigned long)(he-livem_con.held),
            (unsigned long)w.gen_max_us,(long)cus,(long)(cn?csum/int64_t(cn):0),(long)ikm,(unsigned long)ap,(unsigned long)an,(long)g,lon && lsl?1:0);
        livem_con.frames=fr;livem_con.soft=so;livem_con.held=he;livem_con.last_us=now;
        return true;
    }
    if(!std::strcmp(command,"COM:CUEAX?")) {
        // Build 35: per axis (app order surge sway heave roll pitch yaw) the gain and corner set (-1 = follow
        // COM:CUE), the corner in force (eff, 0 = off), and what the store holds (loaded at boot).
        portENTER_CRITICAL(&track_lock);const r14::CueTune t=cue_tune;const int st=cueax_stored;const r14::CueAxes sv=cueax_saved;portEXIT_CRITICAL(&track_lock);
        long e[6];for(int i=0;i<6;++i)e[i]=lroundf(t.ax.lp_hz(i,t.in_lp_hz)*1000);
        wide_printf("CUEAX:gain_milli=%ld,%ld,%ld,%ld,%ld,%ld lp_mhz=%ld,%ld,%ld,%ld,%ld,%ld eff_lp_mhz=%ld,%ld,%ld,%ld,%ld,%ld in_lp_mhz=%ld default=%d"
            " stored=%s saved_gain_milli=%ld,%ld,%ld,%ld,%ld,%ld saved_lp_mhz=%ld,%ld,%ld,%ld,%ld,%ld\r\n",
            (long)t.ax.gain_milli[0],(long)t.ax.gain_milli[1],(long)t.ax.gain_milli[2],(long)t.ax.gain_milli[3],(long)t.ax.gain_milli[4],(long)t.ax.gain_milli[5],
            (long)t.ax.lp_mhz[0],(long)t.ax.lp_mhz[1],(long)t.ax.lp_mhz[2],(long)t.ax.lp_mhz[3],(long)t.ax.lp_mhz[4],(long)t.ax.lp_mhz[5],
            e[0],e[1],e[2],e[3],e[4],e[5],lroundf(t.in_lp_hz*1000),t.ax.is_default()?1:0,r14::cueax::stored_name(st),
            (long)sv.gain_milli[0],(long)sv.gain_milli[1],(long)sv.gain_milli[2],(long)sv.gain_milli[3],(long)sv.gain_milli[4],(long)sv.gain_milli[5],
            (long)sv.lp_mhz[0],(long)sv.lp_mhz[1],(long)sv.lp_mhz[2],(long)sv.lp_mhz[3],(long)sv.lp_mhz[4],(long)sv.lp_mhz[5]);
        return true;
    }
    if(!std::strncmp(command,"COM:CUEAX ",10)) {
        // Build 35. COM:CUEAX <axis> <gain_milli> <lp_mhz> | RESET | SAVE (R14CueAxes.h). Between runs only,
        // as COM:CUE (request kind 12): the next run's start() takes it.
        const char* q=command+10;Request c;c.kind=12;
        if(!std::strcmp(q,"SAVE"))c.cue_what=5;
        else if(!std::strcmp(q,"RESET")){c.cue_what=4;c.op=6;}
        else {
            int a=-1;int32_t g=0,lp=0;
            if(!r14::cueax::parse_set(q,a,g,lp)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            c.cue_what=4;c.op=a;c.cue.ax.gain_milli[a]=g;c.cue.ax.lp_mhz[a]=lp;
        }
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:TILT?")) {
        // Build 26d: the tilt coordination in force (off = the preset's own tilt).
        portENTER_CRITICAL(&track_lock);const r14::TiltTune t=cue_tune.tilt;portEXIT_CRITICAL(&track_lock);
        serial_printf("TILT:on=%d k_surge_milli=%ld k_sway_milli=%ld lp_mhz=%ld rate_mdps=%ld max_mdeg=%ld hp_mhz=%ld fs_fwd_mg=%ld fs_back_mg=%ld fs_side_mg=%ld\r\n",
            t.on?1:0,lroundf(t.k_surge*1000),lroundf(t.k_sway*1000),lroundf(t.lp_hz*1000),lroundf(t.rate_dps*1000),lroundf(t.max_deg*1000),
            lroundf(t.hp_hz*1000),lroundf(t.fs_fwd_g*1000),lroundf(t.fs_back_g*1000),lroundf(t.fs_side_g*1000));
        return true;
    }
    if(!std::strncmp(command,"COM:TILT ",9)) {
        // Build 26d. COM:TILT OFF: the preset's own tilt again.
        // COM:TILT k_surge_milli k_sway_milli lp_mhz rate_mdps max_mdeg hp_mhz [fs_fwd_mg fs_back_mg fs_side_mg]:
        // tilt coordination of the cue stage (R14CueStage.h TiltTune): k signed, + = the physical
        // sense; lp 0 = off; rate 0 = off; hp 0 = held (no washout); full scale of the app's
        // percent in milli-G, default 1000 / 1500 / 1500 (the LFS plugin's). Between runs only.
        const char* q=command+9;
        Request c;c.kind=12;c.cue_what=3;r14::TiltTune& t=c.cue.tilt;
        if(!std::strcmp(q,"OFF"))t=r14::TiltTune{};
        else {
            int32_t v[9]={0,0,0,0,0,0,1000,1500,1500};
            bool ok=signed_value(q,v[0],-1000,1000) && signed_value(q,v[1],-1000,1000) && signed_value(q,v[2],0,5000) &&
                    signed_value(q,v[3],0,30000) && signed_value(q,v[4],500,15000) && signed_value(q,v[5],0,1000);
            if(ok && !ending(q))ok=signed_value(q,v[6],100,5000) && signed_value(q,v[7],100,5000) && signed_value(q,v[8],100,5000);
            t.on=true;t.k_surge=float(v[0])/1000.0f;t.k_sway=float(v[1])/1000.0f;t.lp_hz=float(v[2])/1000.0f;
            t.rate_dps=float(v[3])/1000.0f;t.max_deg=float(v[4])/1000.0f;t.hp_hz=float(v[5])/1000.0f;
            t.fs_fwd_g=float(v[6])/1000.0f;t.fs_back_g=float(v[7])/1000.0f;t.fs_side_g=float(v[8])/1000.0f;
            // The value at an upper bound is that bound exactly (the float division may land a step above).
            if(v[0]==1000)t.k_surge=1.0f;
            if(v[0]==-1000)t.k_surge=-1.0f;
            if(v[1]==1000)t.k_sway=1.0f;
            if(v[1]==-1000)t.k_sway=-1.0f;
            if(v[2]==5000)t.lp_hz=5.0f;
            if(v[3]==30000)t.rate_dps=30.0f;
            if(v[4]==15000)t.max_deg=15.0f;
            if(v[5]==1000)t.hp_hz=1.0f;
            if(!ok || !ending(q) || !t.valid()){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        }
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:CUEDRY RESET")) {
        // Read-only shadow of the cue stage: the settings as they are now, no shared filter
        // state, no motion. The host proves with it that its replay is this firmware.
        if(!ops.load()->axis_scales){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        portENTER_CRITICAL(&track_lock);cue_dry_tune=cue_tune;portEXIT_CRITICAL(&track_lock);
        float scale[6];ops.load()->axis_scales(scale);
        cue_dry.start(cue_dry_tune,scale,1000000);cue_dry_on=true;
        cue_dry_want=r14::cuelive::want_of(r14::cuelive::arm_of(cue_dry_tune));   // build 36
        serial_printf("CUEDRY:reset preset=%s gain_milli=%ld hz=%d\r\n",kCuePresets[cue_dry_tune.preset],lroundf(cue_dry_tune.gain*1000),cue_dry_tune.hz);
        return true;
    }
    if(!std::strncmp(command,"COM:CUEDRY LIVE ",16)) {
        // Build 36: COM:CUEDRY LIVE <the tail of COM:CUELIVE>: a live target into the shadow (no run, no envelope:
        // the grammar's own bounds and the arm-time-only rules), taken before its next frame, as the pose task does.
        r14::cuelive::Req q;
        if(!cue_dry_on || !r14::cuelive::parse(command+16,q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        static r14::cuelive::Env open;static r14::cuelive::Want nw;   // static: no stack grows
        open=r14::cuelive::Env{};open.set=true;open.gain_max=r14::cuelive::kGainMax;open.lim_min=r14::cuelive::kLimMin;open.lim_max=r14::cuelive::kLimMax;
        open.tilt_k_max=r14::cuelive::kKMax;
        for(int i=0;i<6;++i){open.ax_gain_max[i]=r14::cuelive::kGainMax;open.ax_lp_min[i]=r14::CueAxes::kLpMinMhz;open.ax_lp_max[i]=r14::CueAxes::kLpMaxMhz;}
        const char* why=r14::cuelive::refusal(open,r14::cuelive::arm_of(cue_dry_tune),cue_dry_want,q,nw);
        if(why){serial_printf("CUEDRY:live refused why=%s\r\n",why);return true;}
        cue_dry_want=nw;cue_dry.live_set(nw.v);
        serial_printf("CUEDRY:live ok gain_milli=%ld\r\n",(long)nw.v.gain_milli);
        return true;
    }
    if(!std::strncmp(command,"COM:CUEDRY ",11)) {
        // COM:CUEDRY n s0..s5: one frame through the shadow; the pose as the stage would get it
        // (um, urad) and its IK counts.
        const char* q=command+11;uint32_t n=0;int32_t v[6];bool ok=cue_dry_on && unsigned_value(q,n) && n;
        for(int i=0;i<6 && ok;++i)ok=signed_value(q,v[i],-100000,100000);
        if(!ok || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        float pct[6],pose[6];int32_t c[6];
        for(int i=0;i<6;++i)pct[i]=float(v[i])*1e-3f;
        // The shadow has no clock: frames are taken as in sequence, only the index decides.
        if(!cue_dry.feed(n,pct,0,pose)){serial_printf("COM:ERR cue output not finite\r\n");return true;}
        if(cue_dry.got==r14::CueStage::DUP){serial_printf("COM:ERR cue frame index did not advance\r\n");return true;}
        const int limited=ops.load()->ik(pose,c);
        serial_printf("CUEDRY:n=%lu x=%ld y=%ld z=%ld roll=%ld pitch=%ld yaw=%ld c0=%ld c1=%ld c2=%ld c3=%ld c4=%ld c5=%ld lim=%d soft=%lu\r\n",
            (unsigned long)n,lroundf(pose[0]*1000),lroundf(pose[1]*1000),lroundf(pose[2]*1000),lroundf(pose[3]*1000000),
            lroundf(pose[4]*1000000),lroundf(pose[5]*1000000),(long)c[0],(long)c[1],(long)c[2],(long)c[3],(long)c[4],(long)c[5],
            limited,(unsigned long)cue_dry.soft);
        return true;
    }
    if(!std::strncmp(command,"COM:CUEBENCH",12) && (command[12]==0 || command[12]==' ')) {
        // Build 44 step 1 (R14CueBench.h): the chip cost of a cue step, a pose evaluation and the IK with the settings the
        // board holds now, on core 1 in a task of its own. No run, no motion; refused while anything is armed or streams.
        const char* q=command+12;uint32_t n=2000,prio=4;
        bool ok=true;while(*q==' ')++q;
        if(*q)ok=unsigned_value(q,n);
        if(ok){while(*q==' ')++q;if(*q)ok=unsigned_value(q,prio);}
        const R14CommissionOps* o=ops.load();
        if(!ok || !ending(q) || n<10 || n>4000 || prio<1 || prio>20 || !o || !o->axis_scales || !o->ik){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(phase.load()!=Model::OFF || r14_stream_m0_state()!=0){serial_printf("COM:ERR cuebench: not idle\r\n");return true;}
        R14CueBenchArgs a;
        portENTER_CRITICAL(&track_lock);a.cue=cue_tune;portEXIT_CRITICAL(&track_lock);
        a.pose=tune;o->axis_scales(a.scale);a.ik=o->ik;a.n=int(n);a.prio=int(prio);
        if(!r14_cuebench_start(a))serial_printf("COM:ERR cuebench: busy or no task\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:RTS RESET") || !std::strcmp(command,"COM:RTS?")) {
        // Build 44 (intake study): per-task run time since RESET and the console read loop's counters (R14CueBench.h).
        r14_rts(command[7]==' '?0:1);
        return true;
    }
    if(!std::strncmp(command,"COM:RTS PRIO ",13)) {
        // Build 44 (intake study, diagnostic): the console task's priority (1..20), to find what starves the intake.
        const char* q=command+13;int32_t v=0;
        if(!signed_value(q,v,1,20) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        r14_rts_prio(int(v));
        return true;
    }
    if(!std::strcmp(command,"COM:CPU START") || !std::strcmp(command,"COM:CPU STOP") || !std::strcmp(command,"COM:CPU?")) {
        // Build 44: the idle-hook CPU meter of both cores (R14CueBench.h).
        const int op=command[8]=='S' && command[9]=='T' && command[10]=='A'?0:command[8]=='S'?1:2;
        if(!r14_cpu_meter(op))serial_printf("COM:ERR cpu meter: no hook\r\n");
        return true;
    }
    if(!std::strcmp(command,"COM:POSE?")) {
        portENTER_CRITICAL(&track_lock);const PosePub s=pose_pub;const bool on=pose_on;const int mask=pose_mask;portEXIT_CRITICAL(&track_lock);
        wide_printf("POSE:on=%d mask=%d want0=%ld want1=%ld want2=%ld want3=%ld want4=%ld want5=%ld last0=%ld lim=%d clamp=%lu sat=%lu evals=%lu ik_us=%ld ik_max=%ld cap=%d"
            " eng=%d g=%ld b=%ld parked=%d gaps=%lu jumps=%lu rejoins=%lu away=%d exact=%d\r\n",
            on,mask,(long)s.want[0],(long)s.want[1],(long)s.want[2],(long)s.want[3],(long)s.want[4],(long)s.want[5],(long)s.last[0],
            s.limited,(unsigned long)s.clamped,(unsigned long)s.saturated,(unsigned long)s.evals,(long)s.ik_us,(long)s.ik_max,cap_count.load(),
            s.eng,(long)s.g,(long)s.b,s.parked?1:0,(unsigned long)s.gaps,(unsigned long)s.jumps,(unsigned long)s.rejoins,
            away.load()?1:0,exact.load()?1:0);
        return true;
    }
    if(!std::strcmp(command,"COM:TUNE?")) {
        const r14::PoseTune t=tune;
        wide_printf("TUNE:rate=%ld window=%ld lp_mhz=%ld q_milli=%ld interp=%d div=%lu slew_um_s=%ld slew_urad_s=%ld lead_us=%ld lead_tau_us=%ld tick_us=%lu"
            " in_ms=%ld out_ms=%ld gap_ms=%ld jump_um=%ld jump_urad=%ld\r\n",
            (long)t.rate,(long)t.window,lroundf(t.lp_hz*1000),lroundf(t.lp_q*1000),t.interp,(unsigned long)t.div,
            lroundf(t.slew_lin*1000),lroundf(t.slew_ang*1000000),lroundf(t.lead*1000000),lroundf(t.lead_tau*1000000),
            (unsigned long)r14::PoseTune::kTickUs,
            (long)t.in_ms,(long)t.out_ms,(long)t.gap_ms,lroundf(t.jump_lin*1000),lroundf(t.jump_ang*1000000));
        return true;
    }
    if(!std::strcmp(command,"COM:ENG?") || !std::strcmp(command,"COM:ENG? RESET")) {
        // Read-only: step-engine ISR timing and latch accounting. RESET restarts the timing figures after the read.
        uint32_t s[32];ops.load()->engine_stats(s,command[8]!=0);
        serial_printf("ENG:isr=%lu cyc=%lu max=%lu gap_min=%lu gap_sum=%lu dneg=%lu dpos=%lu dbig=%lu mpos=%lu since_max=%lu booked=%lu resync=%lu skip_max=%lu band_skip=%lu period=%lu dir_invert=%lu\r\n",
            (unsigned long)s[0],(unsigned long)s[1],(unsigned long)s[2],(unsigned long)s[3],(unsigned long)s[4],(unsigned long)s[5],
            (unsigned long)s[6],(unsigned long)s[7],(unsigned long)s[8],(unsigned long)s[9],(unsigned long)s[10],(unsigned long)s[11],
            (unsigned long)s[12],(unsigned long)s[13],(unsigned long)s[14],(unsigned long)s[15]);
        return true;
    }
    if(!std::strcmp(command,"COM:ENGF?")) {
        // Read-only: phase frame of the step engine and its gate writes (COM:ENG? RESET restarts late_max and wr_min only).
        // The count is trustworthy while locked=1, write_unsure=0 and late_min stays near 0.
        uint32_t s[32];ops.load()->engine_stats(s,false);
        serial_printf("ENGF:boundary=%lu band_before=%lu band_after=%lu upmethod=%lu locked=%lu acq_pulls=%lu lock_retries=%lu ref_early=%lu write_slow=%lu write_unsure=%lu late_max=%lu late_min=%lu wr_min=%lu band_spin=%lu\r\n",
            (unsigned long)s[24],(unsigned long)s[25],(unsigned long)s[26],(unsigned long)s[27],(unsigned long)s[23],(unsigned long)s[16],
            (unsigned long)s[17],(unsigned long)s[18],(unsigned long)s[19],(unsigned long)s[29],(unsigned long)s[20],(unsigned long)s[21],
            (unsigned long)s[22],(unsigned long)s[28]);
        return true;
    }
    if(!std::strncmp(command,"COM:ISRDELAY ",13)) {
        // Diagnostic: lengthen the step-engine ISR (cycles): before the gate write of every tick, after the
        // decisions of ticks in which a motor steps (one motor then carries the ISR load of six stepping
        // together), and optionally before a gate write that ends a pulse train (boundary calibration).
        const char* q=command+13;int32_t all=0,step=0,fall=0;
        bool ok=signed_value(q,all,0,2000) && signed_value(q,step,0,2000);
        if(ok && !ending(q))ok=signed_value(q,fall,0,2000);
        if(!ok || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        ops.load()->engine_isr_delay(uint32_t(all),uint32_t(step),uint32_t(fall));
        serial_printf("ISRDELAY:all=%ld step=%ld fall=%ld\r\n",(long)all,(long)step,(long)fall);
        return true;
    }
    if(!std::strncmp(command,"COM:LATCHCAL ",13)) {
        // Calibration: latch boundary, band before and after it (cycles), latch event (1 TEZ, 2 TEP).
        // Refused unless the engine is stopped; in force from the next arm. Band 0 0 = no skipping.
        const char* q=command+13;int32_t boundary=0,before=0,after=0,method=0;
        if(!signed_value(q,boundary,0,2000) || !signed_value(q,before,0,480) || !signed_value(q,after,0,480) ||
           !signed_value(q,method,1,2) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        const bool ok=ops.load()->engine_latch_cal(uint32_t(boundary),uint32_t(before),uint32_t(after),uint32_t(method));
        serial_printf("LATCHCAL:ok=%d boundary=%ld band_before=%ld band_after=%ld upmethod=%ld\r\n",ok?1:0,(long)boundary,(long)before,(long)after,(long)method);
        return true;
    }
    if(!std::strncmp(command,"COM:ENGCAL ",11) || !std::strcmp(command,"COM:ENGCAL?")) {
        // Calibration: fresh-entry gap and lock tolerance (cycles), frame source (0 entries, 1 timer count,
        // 2 entries + timer count read), timer-count offset (cycles), band skips in a row (0 = always wait).
        // Refused unless the engine is stopped; in force from the next arm. COM:ENGCAL? reads back, with the
        // last timer-count reading: where in the frame the count was seen to become 0, 1, 2, 3.
        int ok=1;
        if(command[10]==' ') {
            const char* q=command+11;int32_t fresh=0,tol=0,src=0,tvoff=0,skipmax=0;
            if(!signed_value(q,fresh,0,959) || !signed_value(q,tol,0,239) || !signed_value(q,src,0,2) ||
               !signed_value(q,tvoff,0,959) || !signed_value(q,skipmax,0,8) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            ok=ops.load()->engine_eng_cal(uint32_t(fresh),uint32_t(tol),uint32_t(src),uint32_t(tvoff),uint32_t(skipmax))?1:0;
        }
        uint32_t c[11];ops.load()->engine_eng_cal_get(c);
        serial_printf("ENGCAL:ok=%d fresh=%lu tol=%lu src=%lu tvoff=%lu skipmax=%lu tv_ok=%lu tv_loops=%lu tv0=%lu tv1=%lu tv2=%lu tv3=%lu\r\n",ok,
            (unsigned long)c[0],(unsigned long)c[1],(unsigned long)c[2],(unsigned long)c[3],(unsigned long)c[4],(unsigned long)c[5],
            (unsigned long)c[6],(unsigned long)c[7],(unsigned long)c[8],(unsigned long)c[9],(unsigned long)c[10]);
        return true;
    }
    if(!std::strncmp(command,"COM:ENGL?",9)) {
        // Diagnostic: late step-engine ticks. Ticks per number of skipped periods, and for the first eight
        // ticks later than cap_min cycles what they interrupted (PC, PS, task on core 1). RESET <cap_min>
        // restarts it together with skip_max and late_max. panic_gates counts panics that forced the gates LOW.
        const char* q=command+9;
        if(!std::strncmp(q," RESET ",7)) {
            q+=7;int32_t m=0;
            if(!signed_value(q,m,100,100000) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            ops.load()->engine_hist(4,uint32_t(m),0);
        } else if(!ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        unsigned long v[11];
        for(uint32_t i=0;i<11;++i)v[i]=(unsigned long)ops.load()->engine_hist(3,i,0);
        for(uint32_t j=0;j<v[8] && j<8;++j) {
            uint32_t c[7];
            for(uint32_t i=0;i<6;++i)c[i]=ops.load()->engine_hist(3,16+6*j+i,0);
            c[6]=0;
            serial_printf("ENGLC:i=%lu pc=0x%08lx ps=0x%05lx late=%lu periods=%lu task=%.8s\r\n",(unsigned long)j,
                (unsigned long)c[0],(unsigned long)c[1],(unsigned long)c[2],(unsigned long)c[3],(const char*)&c[4]);
        }
        serial_printf("ENGL:skip0=%lu skip1=%lu skip2=%lu skip3=%lu skip4=%lu skip5=%lu skip6=%lu skip7=%lu caps=%lu cap_min=%lu panic_gates=%lu\r\n",
            v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10]);
        return true;
    }
    if(!std::strcmp(command,"COM:ENGMODE?") || !std::strncmp(command,"COM:ENGMODE ",12)) {
        // Who runs the period body of the step engine: 0 = the level-3 interrupt (default), 1 = a task
        // that owns core 1 and polls the period flag. Optional second value: cycles from the period event
        // to the first cycle read of an on-time poll tick (the frame is shifted by it; late_min of
        // COM:ENGF? reads how much later the real entry is). Refused unless the engine is stopped; in
        // force from the next arm. Mode 1 moves the core-1 loop task to core 0 first (loop_core), mode 0
        // moves it back. While armed in mode 1 nothing but interrupts runs on core 1 and a flash
        // operation stops the engine (flash_ops); beat counts the bodies, deadman the trips of the
        // core-0 watcher that found it standing still, ipc its trips on a pending IPC call to core 1
        // (either latches the engine timing fault: reboot), tv_fail the timer-count readings that had
        // to be repeated at an arm. Mode 1 needs frame source 1 (COM:ENGCAL), and refuses the others
        // while selected. COM:ENGMODE? reads back.
        int ok=1;
        if(command[11]==' ') {
            const char* q=command+12;int32_t mode=0,entry=-1;
            if(!signed_value(q,mode,0,1) || (!ending(q) && !signed_value(q,entry,0,479)) || !ending(q)){
                serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            ok=ops.load()->engine_hist(6,uint32_t(mode),uint32_t(entry))?1:0;
        }
        unsigned long v[13];for(uint32_t i=0;i<13;++i)v[i]=(unsigned long)ops.load()->engine_hist(7,i,0);
        serial_printf("ENGMODE:ok=%d mode=%lu entry=%lu shift=%lu boundary_eff=%lu tvoff_eff=%lu beat=%lu loops=%lu parked=%lu loop_core=%lu deadman=%lu flash_ops=%lu tv_fail=%lu ipc=%lu\r\n",
            ok,v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10],v[11],v[12]);
        return true;
    }
    if(!std::strncmp(command,"COM:LOOP ",9)) {
        // Diagnostic: period (ms) of the core-1 loop task and task-watchdog feed every n-th pass (A/B for the
        // source of the interrupt hold-off). n x ms stays under 2 s, the task watchdog allows 5 s.
        const char* q=command+9;int32_t ms=0,every=0;
        if(!signed_value(q,ms,1,100) || !signed_value(q,every,1,2000) || !ending(q) || ms*every>2000){
            serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        ops.load()->engine_hist(5,uint32_t(ms),uint32_t(every));
        serial_printf("LOOP:ms=%ld wdt_every=%ld\r\n",(long)ms,(long)every);
        return true;
    }
    if(!std::strncmp(command,"COM:ENGH? ",10)) {
        // Diagnostic: step-engine timing histograms. START <ticks> captures the next ticks; <table> <first>
        // prints up to 16 values of a table (SharedMcpwmStepEngine::histStart lists them).
        const char* q=command+10;
        if(!std::strncmp(q,"START ",6)) {
            q+=6;int32_t ticks=0;
            if(!signed_value(q,ticks,1,2000000) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
            ops.load()->engine_hist(0,uint32_t(ticks),0);
            serial_printf("ENGH:start=%ld\r\n",(long)ticks);
            return true;
        }
        int32_t table=0,first=0;
        if(!signed_value(q,table,0,8) || !signed_value(q,first,0,255) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        const uint32_t len=ops.load()->engine_hist(2,uint32_t(table),0);
        char line[200];int used=0,n=0;
        for(uint32_t i=uint32_t(first);i<len && n<16;++i,++n)
            used+=std::snprintf(line+used,sizeof(line)-size_t(used),"%s%lu",n?",":"",(unsigned long)ops.load()->engine_hist(1,uint32_t(table),i));
        line[used]=0;
        serial_printf("ENGH:t=%ld i=%ld len=%lu n=%d v=%s\r\n",(long)table,(long)first,(unsigned long)len,n,line);
        return true;
    }
    if(!std::strncmp(command,"COM:IK? ",8)) {
        // Read-only: the firmware IK for a pose in um and urad, as counts about home.
        const char* q=command+8;int32_t v[6];bool ok=true;
        for(int i=0;i<6 && ok;++i)ok=signed_value(q,v[i],-1000000,1000000);
        if(!ok || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        float pose[6];int32_t c[6];
        for(int i=0;i<6;++i)pose[i]=float(v[i])*(i<3?1e-3f:1e-6f);
        const int64_t t0=esp_timer_get_time();const int limited=ops.load()->ik(pose,c);
        serial_printf("IK:c0=%ld c1=%ld c2=%ld c3=%ld c4=%ld c5=%ld lim=%d us=%ld\r\n",(long)c[0],(long)c[1],(long)c[2],
            (long)c[3],(long)c[4],(long)c[5],limited,(long)(esp_timer_get_time()-t0));
        return true;
    }
    if(!std::strncmp(command,"COM:CAP ",8)) {
        // COM:CAP decim pose_axis: restart the capture; it fills from the next stage period.
        const char* q=command+8;int32_t decim=0,axis=0;
        if(!signed_value(q,decim,1,1000) || !signed_value(q,axis,0,5) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(r14_stream_m0_state()!=0){serial_printf("COM:ERR the capture memory is lent to the stream of motor 0\r\n");return true;}
        cap_on.store(false);cap_decim.store(decim);cap_axis.store(axis);cap_count.store(0);cap_on.store(true);
        serial_printf("CAP:armed decim=%ld axis=%ld size=%d\r\n",(long)decim,(long)axis,kCapN);
        return true;
    }
    if(!std::strncmp(command,"COM:CAP? ",9)) {
        const char* q=command+9;int32_t first=0;
        if(!signed_value(q,first,0,kCapN-1) || !ending(q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        // Build 31: 36 hex digits a sample (raw, want, last, pos: 8 each; us: 4), w=32 names the layout.
        char hex[8*36+1];int used=0;const int count=cap_count.load();
        for(int i=first;i<first+8 && i<count;++i)
            used+=snprintf(hex+used,sizeof(hex)-used,"%08lx%08lx%08lx%08lx%04x",(unsigned long)uint32_t(cap[i].raw),
                (unsigned long)uint32_t(cap[i].want),(unsigned long)uint32_t(cap[i].last),(unsigned long)uint32_t(cap[i].pos),(unsigned)cap[i].us);
        hex[used]=0;
        wide_printf("CAP:i=%ld n=%d t0=%lld d=%d a=%d w=32 x=%s\r\n",(long)first,count,(long long)cap_t0.load(),cap_decim.load(),cap_axis.load(),hex);
        return true;
    }
    if(!std::strcmp(command,"COM:HOME?")) {
        // Build 39: the homed mask, whether motion needs a home first, the last thing that cleared it.
        const unsigned h=homed_pub.load();
        // Build 42: + the torque-off dwell (ms; saturating at 2^31-1): torque_off now, off_ms its span so far, last_off_ms the
        // span that ended at the last torque-on (boot counts as off), ever_on (torque seen on since boot).
        HintPub t;portENTER_CRITICAL(&status_lock);t=hint_pub;portEXIT_CRITICAL(&status_lock);
        auto ms=[](uint64_t us)->unsigned long{const uint64_t m=us/1000;return (unsigned long)(m>0x7fffffffu?0x7fffffffu:m);};
        serial_printf("HOME:homed=0x%02x needs_home=%d gate=%d lost=%s power_events=%lu refused=%lu torque_off=%d off_ms=%lu last_off_ms=%lu ever_on=%d\r\n",h,(h&0x3f)==0x3f?0:1,r14_home_gate.load()?1:0,
            home_lost.load(),(unsigned long)home_events.load(),(unsigned long)home_refusals.load(),t.torque_off?1:0,ms(t.torque_off_us),ms(t.torque_last_off_us),t.torque_ever_on?1:0);
        return true;
    }
    if(!std::strcmp(command,"COM:DROP?")) {
        // Build 42b: the torque-drop homing in hand or the last one: state (IDLE DROP DWELL CHECK ENERGISE SETTLE SEEK DONE FAIL),
        // its result, the dwell asked and how long torque has been off, the Hall bits at the check and the axes still open.
        DropPub d;portENTER_CRITICAL(&status_lock);d=drop_pub;portEXIT_CRITICAL(&status_lock);
        serial_printf("DROP:seq=%lu state=%s result=%s dwell_ms=%ld off_ms=%lu closed=0x%02x open=0x%02x torque=%d reason=%s\r\n",(unsigned long)d.seq,
            drop_state_name(d.state),d.result,(long)d.dwell_ms,(unsigned long)d.off_ms,(unsigned)d.closed,(unsigned)d.open,d.torque?1:0,d.reason);
        return true;
    }
    if(!std::strcmp(command,"COM:HINT?")) {
        // Build 42: the position hint of every axis (R14Homing.h Hint): cls RAM / POWER / NVS / STALE / NONE, e counts from
        // the fine edge, h counts from home (e - the offset in force), the Hall bit when it was taken, the store (none / ok /
        // bad, moving = hn_mv), the counters of the store's writes (the stored values: COM:HINT? lists them only by mask), the plan of the last seek start per axis (T D M B U A,
        // R14Homing.h PlanRow) and the last start the guard refused, the torque-off dwell, and the margins in counts.
        HintPub t;portENTER_CRITICAL(&status_lock);t=hint_pub;portEXIT_CRITICAL(&status_lock);
        char cls[48],e[96],hh[96];size_t a=0,b=0,c=0;uint8_t cl=0,nm=0;
        for(int i=0;i<6;++i) {
            const char* sep=i?",":"";const r14home::Hint& x=t.ram[i];
            a+=size_t(snprintf(cls+a,sizeof(cls)-a,"%s%s",sep,r14home::hint_class_name(x.valid?x.cls:r14home::H_NONE)));
            b+=size_t(snprintf(e+b,sizeof(e)-b,"%s%ld",sep,(long)(x.valid?x.e:0)));
            c+=size_t(snprintf(hh+c,sizeof(hh)-c,"%s%ld",sep,(long)(x.valid?x.e-t.off[i]:0)));
            if(x.valid && x.closed)cl|=uint8_t(1u<<i);
            if(t.nvs[i].valid)nm|=uint8_t(1u<<i);
        }
        static const char* const kSt[3]={"none","ok","bad"};
        auto ms=[](uint64_t us)->unsigned long{const uint64_t m=us/1000;return (unsigned long)(m>0x7fffffffu?0x7fffffffu:m);};
        wide_printf("HINT:cls=%s e=%s h=%s closed=0x%02x gear=%ld store=%s moving=%d nvs=0x%02x writes=%lu fails=%lu saves=%lu marks=%lu plan=%c%c%c%c%c%c"
            " refused=0x%02x refusal=%s torque_off=%d off_ms=%lu last_off_ms=%lu ever_on=%d\r\n",
            cls,e,hh,(unsigned)cl,(long)t.gear,kSt[t.stored>=0 && t.stored<3?t.stored:2],t.moving?1:0,(unsigned)nm,(unsigned long)t.writes,(unsigned long)t.fails,
            (unsigned long)t.saves,(unsigned long)t.marks,t.plan[0],t.plan[1],t.plan[2],t.plan[3],t.plan[4],t.plan[5],(unsigned)t.refused,t.refusal,
            t.torque_off?1:0,ms(t.torque_off_us),ms(t.torque_last_off_us),t.torque_ever_on?1:0);
        return true;
    }
    if(!std::strcmp(command,"COM:SEEK6?")) {
        // Build 39: the six-axis seek in hand or the last one, in two lines (counts at the gear in force).
        Seek6Pub q;portENTER_CRITICAL(&status_lock);q=seek6_pub;portEXIT_CRITICAL(&status_lock);
        static const char* const kState[3]={"NONE","RUN","DONE"};
        char b[80],st[72],rs[72],n[24],e[80],sp[56],h[80],ps[80];
        list6(q.bound,q.mask,b,sizeof(b));
        wide_printf("SEEK6:seq=%lu state=%s result=%s mask=0x%02x mode=%d far=%d down=0x%02x done=0x%02x hall=0x%02x homed=0x%02x fault_axis=%d"
            " bound=%s speed=%ld approach=%ld reps=%d reason=%s keep_ms=%lu\r\n",   // build 40: keep_ms, the seek's host lease (0: none)
            (unsigned long)q.seq,kState[q.state>=0 && q.state<3?q.state:0],r14home::result_name(q.result),(unsigned)q.mask,q.mode,q.beyond?1:0,
            (unsigned)q.down,(unsigned)q.done,(unsigned)hall_pub.load(),(unsigned)homed_pub.load(),q.fault_axis,b,(long)q.speed,(long)q.approach,q.reps,q.reason,
            (unsigned long)(Model::kSeekLeaseUs/1000));
        int32_t nn[6];for(int i=0;i<6;++i)nn[i]=q.n[i];
        names6(q.st,q.mask,true,st,sizeof(st));names6(q.res,q.mask,false,rs,sizeof(rs));list6(nn,q.mask,n,sizeof(n));
        list6(q.edge,q.mask,e,sizeof(e));list6(q.spread,q.mask,sp,sizeof(sp));list6(q.home,q.mask,h,sizeof(h));list6(q.pos,q.mask,ps,sizeof(ps));
        wide_printf("SEEK6:AX st=%s res=%s n=%s edge=%s spread=%s home=%s pos=%s\r\n",st,rs,n,e,sp,h,ps);
        return true;
    }
    if(!std::strcmp(command,"COM:SEEK?")) {
        // Build 37: the seek in hand or the last one (counts at the gear in force; edge relative to the
        // reference the seek started from), the board's Hall bits now and the sensor-referenced axes.
        SeekPub q;portENTER_CRITICAL(&status_lock);q=seek_pub;portEXIT_CRITICAL(&status_lock);
        char e[80];edges_text(q.edges,q.n,e,sizeof(e));
        wide_printf("SEEK:seq=%lu state=%s result=%s axis=%d dir=%d mode=%d far=%d down=%d reps=%d n=%d coarse=%ld edges=%s edge=%ld spread=%ld"
            " home=%ld pos=%ld target=%ld peak=%ld hall=0x%02x homed=0x%02x travel=%ld max_steps=%ld bound=%ld speed=%ld approach=%ld reason=%s keep_ms=%lu\r\n",
            (unsigned long)q.seq,r14home::stage_name(q.stage),r14home::result_name(q.result),q.axis,q.dir,q.mode,q.beyond?1:0,q.down?1:0,q.reps,q.n,
            (long)q.coarse,e,(long)q.edge,(long)q.spread,(long)q.home,(long)q.pos,(long)q.target,(long)q.peak,(unsigned)hall_pub.load(),
            (unsigned)homed_pub.load(),(long)q.travel,(long)q.max_steps,(long)q.bound,(long)q.speed,(long)q.approach,q.reason,
            (unsigned long)(Model::kSeekLeaseUs/1000));   // build 40: keep_ms, the seek's host lease (0: none)
        return true;
    }
    if(!std::strcmp(command,"COM:HOMECAL?")) {
        // Build 37: the calibration in RAM, and whether the store holds the same.
        CalPub c;portENTER_CRITICAL(&status_lock);c=cal_pub;portEXIT_CRITICAL(&status_lock);
        char off[80],dir[24],clk[24],mx[96];size_t a=0,b=0,d=0,m=0;
        for(int i=0;i<6;++i) {
            const r14home::AxisCal& x=c.cal.ax[i];const char* sep=i?",":"";
            a+=size_t(snprintf(off+a,sizeof(off)-a,"%s%ld",sep,(long)(x.set?x.offset:0)));
            b+=size_t(snprintf(dir+b,sizeof(dir)-b,"%s%d",sep,x.set?int(x.dir):0));
            d+=size_t(snprintf(clk+d,sizeof(clk)-d,"%s%d",sep,x.set?int(x.clock):0));
            m+=size_t(snprintf(mx+m,sizeof(mx)-m,"%s%ld",sep,(long)c.cal.max_steps[i]));
        }
        static const char* const kSt[3]={"none","ok","bad"};
        wide_printf("HOMECAL:stored=%s saved_equal=%d gear=%ld set=0x%02x max_set=0x%02x off=%s dir=%s clk=%s max=%s\r\n",
            kSt[c.stored>=0 && c.stored<3?c.stored:2],c.cal==c.nvs?1:0,(long)c.cal.gear,(unsigned)c.cal.mask(),(unsigned)c.cal.max_mask(),off,dir,clk,mx);
        return true;
    }
    if(!std::strncmp(command,"COM:HOMECAL ",12)) {
        // Build 37: request kind 32 (poll task). COM:HOMECAL <axis> <offset> <dir> <clock> | <axis> OFF | <axis> MAX <counts> | SAVE | LOAD
        r14home::CalCmd q;
        if(!r14home::parse_cal(command+12,q)){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        Request c;c.kind=32;c.op=q.op;c.count=q.axis;c.pose[0]=q.offset;c.pose[1]=q.dir;c.pose[2]=q.clock;c.pose[3]=q.max;
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:SEEK6 ",10)) {
        // Build 39: COM:SEEK6 token arm_id mask mode speed_mdps approach_mdps travel_md reps timeout_s [FAR] [DOWN [mask]] [ABOVE [mask]] [BELOW [mask]] [DROP ms]
        // (R14Homing.h parse_tail6): request kind 33.
        const char* q=command+10;Request c;c.kind=33;c.rx=esp_timer_get_time();r14home::Request6 h;
        if(!(unsigned_value(q,c.token) && c.token && unsigned_value(q,c.id) && c.id && r14home::parse_tail6(q,h))){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        c.count=h.mask;c.op=h.down_mask;c.cue_what=h.mode;c.pose[0]=h.speed;c.pose[1]=h.approach;c.pose[2]=h.travel;c.pose[3]=h.reps;c.pose[4]=h.timeout_s;
        c.pose[5]=(h.beyond?1:0)|(h.below_mask<<8);   // build 42: bits 8-13 the BELOW mask
        c.mask=uint32_t(h.above_mask);c.interval=uint32_t(h.drop_ms);   // build 42b: ABOVE mask, DROP dwell
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:SEEK ",9)) {
        // Build 37: COM:SEEK token arm_id axis dir mode speed_mdps approach_mdps travel_md reps timeout_s [FAR] [DOWN] [ABOVE] [BELOW]
        // (R14Homing.h): request kind 31, carried in the fields of Request (see the poll task).
        const char* q=command+9;Request c;c.kind=31;c.rx=esp_timer_get_time();r14home::Request h;
        if(!(unsigned_value(q,c.token) && c.token && unsigned_value(q,c.id) && c.id && r14home::parse_tail(q,h))){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        c.count=h.axis;c.op=h.dir;c.cue_what=h.mode;c.pose[0]=h.speed;c.pose[1]=h.approach;c.pose[2]=h.travel;c.pose[3]=h.reps;c.pose[4]=h.timeout_s;
        c.pose[5]=(h.beyond?1:0)|(h.down?2:0)|(h.below?4:0)|(h.above?8:0);   // build 42: 4 BELOW; 42b: 8 ABOVE
        if(xQueueSend(requests,&c,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    if(!std::strncmp(command,"COM:TUNE ",9)) {
        // COM:TUNE rate window lp_mhz q_milli interp div slew_um_s slew_urad_s [lead_us lead_tau_us
        //          [in_ms [out_ms [gap_ms [jump_um [jump_urad]]]]]]
        // The engagement tail: ramp in and out, stream gap, largest pose change per packet.
        // Values left out take the defaults of r14::PoseTune.
        const char* q=command+9;int32_t v[15]={};bool ok=true;int tail=0;
        for(int i=0;i<8 && ok;++i)ok=signed_value(q,v[i],0,100000000);
        if(ok && !ending(q))ok=signed_value(q,v[8],0,100000) && signed_value(q,v[9],0,50000);
        for(;tail<5 && ok && !ending(q);++tail)ok=signed_value(q,v[10+tail],0,1000000);
        Request t;t.kind=7;
        if(tail>0)t.tune.in_ms=v[10];
        if(tail>1)t.tune.out_ms=v[11];
        if(tail>2)t.tune.gap_ms=v[12];
        if(tail>3)t.tune.jump_lin=float(v[13])/1000.0f;
        if(tail>4)t.tune.jump_ang=float(v[14])/1000000.0f;
        t.tune.rate=v[0];t.tune.window=v[1];t.tune.lp_hz=float(v[2])*1e-3f;t.tune.lp_q=float(v[3])*1e-3f;
        t.tune.interp=v[4]!=0;t.tune.div=uint32_t(v[5]);t.tune.slew_lin=float(v[6])*1e-3f;t.tune.slew_ang=float(v[7])*1e-6f;
        t.tune.lead=float(v[8])*1e-6f;t.tune.lead_tau=float(v[9])*1e-6f;
        // The value at an upper bound is that bound exactly: the board's float division and
        // product may land one step above it, and valid() would refuse the documented maximum.
        if(v[2]==200000)t.tune.lp_hz=200.0f;
        if(v[3]==2000)t.tune.lp_q=2.0f;
        if(v[8]==100000)t.tune.lead=0.1f;
        if(v[9]==50000)t.tune.lead_tau=0.05f;
        if(tail>3 && v[13]==50000)t.tune.jump_lin=50.0f;
        if(tail>4 && v[14]==500000)t.tune.jump_ang=0.5f;
        if(!ok || !ending(q) || v[4]>1 || !t.tune.valid()){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
        if(xQueueSend(requests,&t,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
        return true;
    }
    Request r;const char* p=nullptr;r.rx=esp_timer_get_time();
    if(!std::strncmp(command,"COM:REF ",8)){r.kind=1;p=command+8;}
    else if(!std::strncmp(command,"COM:ARM ",8)){r.kind=2;p=command+8;}
    else if(!std::strncmp(command,"COM:KEEP ",9)){r.kind=3;p=command+9;}
    else if(!std::strncmp(command,"COM:MOVE ",9)){r.kind=4;p=command+9;}
    else if(!std::strncmp(command,"COM:TRACK ",10)){r.kind=5;p=command+10;}
    else if(!std::strncmp(command,"COM:DISARM ",11)){r.kind=6;p=command+11;}
    else if(!std::strncmp(command,"COM:POSE ",9)){r.kind=8;p=command+9;}
    else if(!std::strncmp(command,"COM:PARK ",9)){r.kind=9;p=command+9;}
    else if(!std::strncmp(command,"COM:REARM ",10)){r.kind=10;p=command+10;}
    else if(!std::strncmp(command,"COM:RAW ",8)){r.kind=11;p=command+8;}
    else if(!std::strncmp(command,"COM:RAWT ",9)){r.kind=11;p=command+9;r.iv_us=1;}   // build 44 (dt_us parsed below)
    else if(!std::strncmp(command,"COM:LT ",7)){r.kind=25;p=command+7;}
    else if(!std::strncmp(command,"COM:LT6 ",8)){r.kind=26;p=command+8;}
    bool valid=p && unsigned_value(p,r.token) && r.token;
    // COM:REARM token: the arm does not exist yet. Every other request from KEEP on names it.
    if(valid && r.kind>=3 && r.kind!=10)valid=unsigned_value(p,r.id) && r.id;
    if(valid && r.kind==1 && !ending(p)) {
        // COM:REF token [axis_mask]; the mask defaults to axis 0 only.
        valid=unsigned_value(p,r.mask) && r.mask>=1 && r.mask<=63;
    }
    if(valid && r.kind==5) {
        // COM:TRACK token arm_id interval_ms count; the model bounds window and rate.
        valid=unsigned_value(p,r.interval);
        while(*p==' ')++p;
        char* end=nullptr;errno=0;long n=strtol(p,&end,10);
        valid=valid && end!=p && !errno && n>=-Model::kTrackWindow && n<=Model::kTrackWindow && ending(end);
        r.count=valid?int(n):0;p=end;
    }
    if(valid && r.kind==8) {
        // COM:POSE token arm_id interval_ms x y z (um) roll pitch yaw (urad), about home.
        valid=unsigned_value(p,r.interval);
        for(int i=0;i<6 && valid;++i)valid=signed_value(p,r.pose[i],i<3?-200000:-700000,i<3?200000:700000);
    }
    if(valid && r.kind==11) {
        // COM:RAW token arm_id interval_ms n s0..s5: frame index (from 1) and six telemetry
        // values in milli-percent, app order surge sway heave roll pitch yaw.
        // Build 44, COM:RAWT token arm_id dt_us n s0..s5 [tag]: a frame of a TICK run; dt_us = the source's time since its
        // sample before (1000..20000: 1000 to 50 frames a second), n the source's sample index (from 1).
        if(r.iv_us){valid=unsigned_value(p,r.iv_us) && r.iv_us>=r14::fixtick::kIvMinUs && r.iv_us<=r14::fixtick::kIvMaxUs && unsigned_value(p,r.n) && r.n;}
        else
        valid=unsigned_value(p,r.interval) && unsigned_value(p,r.n) && r.n;
        for(int i=0;i<6 && valid;++i)valid=signed_value(p,r.pose[i],-100000,100000);
        // Build 43: then [tag]: the game id of the profile the frame belongs to (1..65535; R14Profile.h tag_ok). Not given: 0.
        if(valid && !ending(p))valid=unsigned_value(p,r.tag) && r14::profile::tag_ok(r.tag);
    }
    if(valid && r.kind==25) {
        // COM:LT token arm_id seq count (build 25): seq is the driver's, count the target of axis 0.
        int32_t c=0;
        valid=unsigned_value(p,r.n) && signed_value(p,c,-r14m0::ceiling_now(),r14m0::ceiling_now());
        r.count=int(c);
    }
    if(valid && r.kind==26) {
        // COM:LT6 token arm_id seq c0 c1 c2 c3 c4 c5 (build 28): six count targets, one set.
        valid=unsigned_value(p,r.n);
        for(int i=0;i<6 && valid;++i)valid=signed_value(p,r.pose[i],-r14m0::ceiling_now(),r14m0::ceiling_now());
    }
    if(valid && r.kind==4) {
        while(*p==' ')++p;
        char* end=nullptr;errno=0;long n=strtol(p,&end,10);
        valid=end!=p && !errno && n>=-350 && n<=350 && n!=0 && ending(end);
        r.count=valid?int(n):0;p=end;
    }
    valid=valid && ending(p);
    if(!valid){serial_printf("COM:ERR invalid command or bounds\r\n");return true;}
    if(xQueueSend(requests,&r,0)!=pdTRUE)serial_printf("COM:ERR request queue full\r\n");
    return true;
}

// ---- Build 49: SimTools mode, the console task (R14SimTools.h) ----
int r14_simtools_rx(const uint8_t* bytes,int len) {
    if(st_mode.load()!=r14st::M_SIMTOOLS || !ready.load())return -1;
    int cut=-1;uint32_t v[6];
    for(int i=0;i<len;++i) {
        if(st_parser.feed(bytes[i],v)==1) {
            int32_t m[6];const int c=r14st::map_frame(v,st_set,m);
            st_runner.on_frame(uint64_t(esp_timer_get_time()),m,c);cut=i;
        }
    }
    return cut;
}
int r14_simtools_active(){return st_mode.load()==r14st::M_SIMTOOLS?1:0;}
void r14_simtools_poll() {
    if(!ready.load())return;
    const int mode=st_mode.load();
    if(mode!=r14st::M_SIMTOOLS && st_runner.state==r14st::S_OFF)return;
    r14st::View v;v.now=uint64_t(esp_timer_get_time());
    {
        portENTER_CRITICAL(&status_lock);
        const StPub q=st_pub;const int ahs=ah_pub.state;const uint8_t al=ah_pub.alarms;
        portEXIT_CRITICAL(&status_lock);
        v.phase=q.phase;v.active=q.active;v.referenced=q.ref;v.token=q.token;v.arm_id=q.arm_id;v.run_live=q.run_live;v.estop=q.estop;
        v.engine_busy=q.engine_busy;v.reason=q.reason;v.alarms=al;v.ah_busy=ahs>=AH_FIELD && ahs<=AH_SEEK;
    }
    v.homed=homed_pub.load();
    {
        portENTER_CRITICAL(&track_lock);
        v.cue_mode=cue_tune.mode;v.cue_hz=cue_tune.hz;v.prof_bound=prof_pub.bound;v.prof_game=prof_pub.game;v.sil=pose_on?pose_pub.sil:0;
        portEXIT_CRITICAL(&track_lock);
    }
    v.setup=st_setup_refusal();v.digest=prof_board_digest;
    st_runner.end_ms_=st_set.end_ms;st_runner.recipe=&st_recipe;
    // The run's walk home on silence is SimTools mode's own from the LIVE line on (the stage reads it when the run opens and
    // at every evaluation); -1 again once the runner holds no run.
    {const int s=st_runner.state;st_run_home_after.store(mode==r14st::M_SIMTOOLS && s>=r14st::S_OPEN && s<=r14st::S_STOP?st_set.walk_ms:-1);}
    st_runner.pass(mode,v,st_answer_of,st_ans_seq.load());
    {const int s=st_runner.state;st_run_home_after.store(mode==r14st::M_SIMTOOLS && s>=r14st::S_ARMWAIT && s<=r14st::S_STOP?st_set.walk_ms:-1);}
    if(st_runner.line[0]) {
        st_injecting=true;
        r14_commission_command(st_runner.line,COBS_SRC_SERIAL);
        st_injecting=false;
        st_runner.line[0]=0;
    }
}
