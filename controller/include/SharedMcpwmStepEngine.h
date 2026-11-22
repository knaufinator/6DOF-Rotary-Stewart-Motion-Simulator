#pragma once
// NOTE: This header defines file-scope IRAM_ATTR ISR handlers.
// Include in exactly ONE translation unit (main.cpp).

/*
 * SharedMcpwmStepEngine — 1 MCPWM timer, 6 hardware pulse channels
 *
 * Architecture:
 *   One MCPWM timer (group 0, timer 0) runs COUNT_UP at 4µs period (250 kHz).
 *   3 operators are connected to that single timer.
 *   Each operator owns 2 comparators + 2 generators → 6 channels total.
 *
 *   Hardware topology:
 *     Timer 0 ──┬── Operator 0 ──┬── CmpA / GenA → Motor 0 STEP pin
 *               │                └── CmpB / GenB → Motor 1 STEP pin
 *               ├── Operator 1 ──┬── CmpA / GenA → Motor 2 STEP pin
 *               │                └── CmpB / GenB → Motor 3 STEP pin
 *               └── Operator 2 ──┬── CmpA / GenA → Motor 4 STEP pin
 *                                └── CmpB / GenB → Motor 5 STEP pin
 *
 *   Pulse generation (fully hardware, gated per period):
 *     - Each generator: HIGH on comparator A (count = SMSE_PULSE_START), LOW on
 *       comparator B (count = SMSE_PULSE_START + SMSE_PULSE_US). The compare values
 *       never change while running.
 *     - Whether a period pulses is decided by the continuous software force of the
 *       generator (gen_force, forced LOW = no pulse), shadow-latched by the hardware at
 *       TEP (SMSE_FORCE_UPMETHOD = 2; 1 = TEZ). A latched gate stays in force until another
 *       write is latched: one pulse per period for as long as it is released.
 *     - The ISR is a level-3 handler raised by TEP (through the IDF dispatcher, entered
 *       ~1.3 µs after the event). Each tick first writes the
 *       gates decided in the previous tick, at a fixed place early in the period, and
 *       books for every motor the pulses of the gate that this write replaces: the
 *       number of latch events between the two writes, taken from the CPU cycle counter
 *       before the write. A tick that would have to write inside the uncertain band
 *       around the latch boundary writes nothing and decides nothing; the gate in force
 *       runs one more period, and the next write books that period. The count does not
 *       depend on how late a tick runs or on how many motors step in it.
 *
 *   DIR/STEP synchronisation (counted in latch events, not in ticks):
 *     - DIR moves only when the LOW gate of the motor has been in force for
 *       SMSE_DIR_QUIET_LATCHES latch events: the last falling edge is more than 4 µs
 *       old and no pulse is pending.
 *     - The first step is decided SMSE_DIR_SETUP_LATCHES latch events later, written in
 *       the tick after that, and pulses in the period after its latch: DIR setup
 *       ≥ 13 µs — AASD-15A needs ≥ 2 µs.
 *
 *   Motors at their target simply keep their gate forced LOW. The timer runs freely
 *   at 250 kHz; idle motors cost nothing.
 *
 * Properties:
 *   - Max step rate:   250 kHz/motor (one pulse per 4µs period)
 *   - Step pulse width: SMSE_PULSE_US µs (default 2µs, meets AASD-15A ≥ 1.5µs)
 *   - DIR setup time:   ≥ 13µs — AASD-15A requires ≥ 2µs
 *   - MCPWM resources:  1 timer, 3 operators, 6 comparators, 6 generators
 *   - No PCNT, no RMT, no per-motor timer
 *   - ISR budget: an on-time tick writes the gates ~150 cycles after the latch event of
 *     its period (the handler is entered ~320 cycles after TEP, ~80 after that latch) and
 *     may be ~600 cycles late before it has to skip; COM:ENG? reports the measured figures
 *   - DIR via direct GPIO w1ts/w1tc; both STEP edges by the MCPWM generator
 *
 * R13 axis-0 bench evidence: hardware/pcb/6dof2_r13/bringup/README.md (earlier engine).
 * History, R14 2026-11-18: until rev 6 the ISR decided, spun past the latch boundary if
 * it had the time, wrote, and classified the write from one timestamp taken after the
 * three register writes. With six motors stepping (or COM:ISRDELAY on one) the spin ran
 * out of budget, writes went out inside the band, and a write that the hardware latched
 * early was booked as latched late: the step was un-booked and issued again, one pulse
 * more on the pin than in the count, always in the direction of travel (STEP0 pad
 * counter and camera, evidence in firmware/bringup/2026-11-18-six-axis-heave). The
 * order above removes the dependence of the write position on the load.
 * Constants were calibrated at 4 us / 240 MHz; remeasure after ISR/toolchain changes
 * (COM:LATCHCAL, COM:ISRDELAY).
 */

#include "driver/mcpwm_timer.h"
#include "driver/mcpwm_oper.h"
#include "driver/mcpwm_cmpr.h"
#include "driver/mcpwm_gen.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <atomic>
#if defined(ESP_PLATFORM)
#include "freertos/task.h"
#include "esp_task_wdt.h"
#define SMSE_POLL_TASK 1                 // the poll loop is a FreeRTOS task (host builds drive _smse_poll_step themselves)
#endif
#include "esp_attr.h"
#include "esp_private/periph_ctrl.h"
#include "soc/mcpwm_periph.h"
#include "soc/mcpwm_struct.h"
#include "soc/gpio_struct.h"
#include "esp_cpu.h"
#include "esp_intr_alloc.h"
#include "sdkconfig.h"
#include "debug_uart.h"
#include "StepQuiescence.h"

#define SMSE_NUM_MOTORS        6
// The SMSE_* constants below are overridable from the build (idf.py -DSMSE_...=..., passed
// through by main/CMakeLists.txt; CMake caches them per build directory). The defaults are
// the verified bench values. SMSE_TEP_BOUNDARY_CYC is calibrated for the 4 µs period only.
#ifndef SMSE_PERIOD_US_DEFAULT
#define SMSE_PERIOD_US_DEFAULT 4    // 4µs period → 250 kHz tick rate, 250 kHz max step rate
#endif
#define SMSE_PERIOD_US_MIN     4    // hard floor: WDT-safe on ESP32-S3
#define SMSE_PERIOD_US_MAX     100  // 100µs period → 5 kHz max step rate
#ifndef SMSE_PULSE_US
#define SMSE_PULSE_US          2    // 2µs pulse width (comparator B − comparator A, must be < period)
#endif
// Pulse window inside the period: rising edge at count SMSE_PULSE_START, falling edge
// SMSE_PULSE_US later. START >= 1 keeps the edge clear of the TEZ latch of the gate.
#ifndef SMSE_PULSE_START
#define SMSE_PULSE_START       1
#endif
// gen_cntuforce_upmethod for the pulse gate: 1 = latch at TEZ (the wrap), 2 = latch at TEP.
// The ISR is raised by TEP and entered ~1.3 µs later (~320 cycles through the IDF level-3
// dispatcher), just after the TEZ latch of that period (TEZ + its latch delay = TEP + 240
// cycles). It writes the gates first thing. Measured on the R14 board 2026-11-18 (COM:ENGH?
// histograms, rev 8): handler and dispatcher together take about one period, so ticks run
// back to back and the gate writes land at frame phases ~930..308 (wrapping through the
// origin). The TEZ boundary (955) sits inside that range: with it one write in five fell
// into the band and was skipped. The TEP boundary (640) is ~330 cycles after the latest
// and ~290 before the earliest normal write, hence TEP is the default. COM:LATCHCAL
// switches it at run time for comparison (engine stopped).
#ifndef SMSE_FORCE_UPMETHOD
#define SMSE_FORCE_UPMETHOD    2
#endif
// Where the latch boundary sits in the phase frame of the ISR, in cycles. The origin of
// the frame is SMSE_ISR_ENTRY_CYC before the first cycle-counter read of a tick that
// enters on time (that is TEP + ~245 cycles, not the TEP itself). A write that starts before the boundary is
// taken by this latch event, a later one by the next. Calibrated on the R13 bench
// 2026-10-20 with BENCH:ISRDELAY (shift the gate write in 10–50-cycle steps, watch the
// STEP-pad counter): ~715 for the TEP latch, ~955 for the TEZ latch, with the code of that
// time. Re-measured for the TEP latch with this code on the R14 board 2026-11-18 (frame
// from the timer count, 0.1 deg 2 Hz, COM:ISRDELAY 0 750 to push the writes of stepping
// ticks across the boundary, band 128 before / 0 after, STEP-pad counter against the booked
// count): assumed boundary 655, 685, 715, 745, 760 -> residual 0; 775 -> +1; 625 -> +16;
// 595 -> -27; 565 -> stopped by the pad check. The boundary is therefore in 632..647 for
// operator 0 (the only one with a pad counter; operators 1 and 2 are stored a few cycles
// later, so theirs is slightly earlier: the band before the boundary covers that). 640 is
// the default. It applies to SMSE_FORCE_UPMETHOD 2 only; for method 1 give 955 with a band
// of 192/64 (COM:LATCHCAL 955 192 64 1). Re-measure after any change to the code between
// ISR entry and the gate stores, the CPU clock or the period (COM:LATCHCAL, COM:ISRDELAY).
#ifndef SMSE_TEP_BOUNDARY_CYC
#define SMSE_TEP_BOUNDARY_CYC  640
#endif
// Uncertain band around the boundary: a tick whose write would start less than
// SMSE_BAND_BEFORE_CYC before it or less than SMSE_BAND_AFTER_CYC after it skips (no
// write, no decision; see SMSE_BAND_SKIP_MAX). BEFORE has to cover the three register writes after the timestamp
// plus the error of the frame and of the calibration; AFTER only the latter two, and it
// stays below SMSE_ISR_ENTRY_CYC + the distance from the boundary to the next origin, so
// that a tick that enters on time can never find itself in the band, however short the
// code before the write gets. Both 0 disables the band (calibration only).
// (Hardware classification by the TEZ raw flag was tried and does not work: the force shadow
// applies ~150-200 cycles after the TEZ flag, so the flag mis-classifies writes in between.)
// With the boundary at 640 the band is 512..704: the bracket above leaves +-8 for the
// boundary itself and the frame is within +-14 of true (see SMSE_TV_OFFSET_CYC).
#ifndef SMSE_BAND_BEFORE_CYC
#define SMSE_BAND_BEFORE_CYC   128
#endif
#ifndef SMSE_BAND_AFTER_CYC
#define SMSE_BAND_AFTER_CYC    64
#endif
// Frame convention, not a latency: the first cycle-counter read of an on-time tick is
// placed this far after the frame origin (the R13 bench figures were taken that way). The
// boundary above was measured relative to it, so the two must change together.
#define SMSE_ISR_ENTRY_CYC     72
// Phase frame after a (re)start. Only entries that interrupted something else say where
// the TEP was (fresh: the previous tick ended at least SMSE_FRESH_GAP_CYC before; a tick
// taken back to back comes ~140 cycles after it, whenever its TEP was, and can enter
// earlier in the period than any fresh one). The origin
// follows the earliest fresh entry until SMSE_LOCK_TICKS ticks in a row needed no
// correction and a fresh entry among them came within SMSE_LOCK_TOL_CYC of on time; no
// step is released before that. After the lock the frame stays where it is: CPU and timer
// run from the same PLL, so it cannot drift, and whatever the lock was off by (a few
// cycles at most) the band covers. COM:ENG? shows the health: late_min near 0 and
// ref_early not growing on every tick.
#ifndef SMSE_LOCK_TICKS
#define SMSE_LOCK_TICKS          1024
#endif
#ifndef SMSE_FRESH_GAP_CYC
#define SMSE_FRESH_GAP_CYC       200
#endif
#ifndef SMSE_LOCK_TOL_CYC
#define SMSE_LOCK_TOL_CYC        8
#endif
// Where the frame comes from. 0: the fresh entries (above). 1: the hardware timer count,
// read in the first tick after a start until it has changed four times; the origin is
// SMSE_TV_OFFSET_CYC before the cycle count at which the count was seen to become 0.
// 2: as 0, and the count is read as for 1 (diagnostics only). COM:ENGCAL changes them.
// 1 is the default: on the R14 board (2026-11-18, rev 8) the entries never satisfied the
// lock of source 0, because handler plus dispatcher exceed one period from idle and the
// entry phase wanders over ~300 cycles, so no step was released. The count is seen to
// become 0 at the TEP (measured; why it is not at the TEZ was not looked into); one pass
// of the reading loop is ~30 cycles, so the edge is seen 0..27 cycles late and the origin
// (TEP + 245) is that edge minus 729, within +-14 cycles, once per start.
#ifndef SMSE_LOCK_SRC
#define SMSE_LOCK_SRC            1
#endif
#ifndef SMSE_TV_OFFSET_CYC
#define SMSE_TV_OFFSET_CYC       729
#endif
#define SMSE_HIST_BINS           60     // COM:ENGH?: one period in 16-cycle bins
#define SMSE_HIST_TV             32     // COM:ENGH?: readings of the timer count per capture
// A tick whose write would start in the band skips, but only SMSE_BAND_SKIP_MAX ticks in a
// row: the next one waits for the end of the band and writes, so a released gate can never
// run on unattended.
#define SMSE_BAND_SKIP_MAX       2
// Longest the three gate stores may take after the timestamp before the write is counted
// as slow (something above level 3 ran in between: write_slow). If a latch boundary
// passed meanwhile the booking of that write may be one period off: write_unsure, which
// has to stay 0 for the count to be trusted.
#define SMSE_WRITE_MAX_CYC       96
// DIR timing in latch events, see the header comment.
#define SMSE_DIR_QUIET_LATCHES   2
// Latch events every gate must have been LOW before the pulse width may change (setPulseWidthUs).
#define SMSE_WIDTH_QUIET_LATCHES 2
#define SMSE_DIR_SETUP_LATCHES   2
// Run-time copy of SMSE_FORCE_UPMETHOD (COM:LATCHCAL).
static DRAM_ATTR uint32_t _smse_upmethod = SMSE_FORCE_UPMETHOD;
static inline uint32_t _smse_gate_value(bool pulseA, bool pulseB); // IRAM on definition
void _smse_direct_isr(void *); // IRAM on definition, avoids conflicting section counters
#define SMSE_INT_TEP0 (1u << 6)          // MCPWM int bit: timer 0 reached its period (TEP)
// Poll mode (setPollMode, COM:ENGMODE): the TEP interrupt is disabled and a task that owns
// the engine's core watches the raw TEP flag and runs the same body. The body is then
// entered much sooner after the TEP than through the level-3 dispatcher, so the phase frame
// is moved: its origin stays SMSE_ISR_ENTRY_CYC before the first cycle-counter read of an
// on-time tick, and the latch boundary and the timer-count offset, which are fixed to the
// TEP, are shifted by the difference of the two entry latencies (_frameShift). In
// interrupt mode that read comes SMSE_IRQ_ENTRY_TEP_CYC after the TEP (origin = TEP + 245);
// in poll mode SMSE_POLL_ENTRY_CYC after it. That figure is an ESTIMATE until it has been
// measured on the board: COM:ENGMODE 1 <entry> sets it, and late_min of COM:ENGF? reads the
// cycles by which the real entry is later than the figure in force (0 = right; a figure
// that is too large shows as late_min near a period and ref_early counting).
// With the frame from the timer count (SMSE_LOCK_SRC 1) the booking does not depend on the
// figure, only the 'late' statistics and the margin of an on-time write to the band do.
#define SMSE_IRQ_ENTRY_TEP_CYC (245 + SMSE_ISR_ENTRY_CYC)
#ifndef SMSE_POLL_ENTRY_CYC
#define SMSE_POLL_ENTRY_CYC    48
#endif
#if defined(SMSE_POLL_TASK)
#define SMSE_POLL_TASK_PRIO    (configMAX_PRIORITIES - 1)
#define SMSE_POLL_MASK()       portSET_INTERRUPT_MASK_FROM_ISR()       // to level 3, the level of the handler
#define SMSE_POLL_UNMASK(s)    portCLEAR_INTERRUPT_MASK_FROM_ISR(s)
void _smse_poll_task(void *);            // IRAM on definition
#else
#define SMSE_POLL_MASK()       0u
#define SMSE_POLL_UNMASK(s)    ((void)(s))
#endif
static inline bool _smse_poll_step(void); // IRAM on definition
// Deadman watcher for poll mode, looked at from the other core at a fixed interval:
// serving = the loop is supposed to run bodies (SharedMcpwmStepEngine::pollServing()),
// beat = pollBeat(). True (trip) at the 'looks'-th look in a row that finds the count where
// the look before left it. The first look after a stall still sees a changed count, so with
// looks every T the trip comes between looks*T and (looks+1)*T after the loop stopped.
struct SmsePollWatch {
    uint32_t last = 0;
    uint8_t  still = 0;
    bool look(bool serving, uint32_t beat, uint8_t looks = 2) {
        const bool same = serving && beat == last;
        last = beat;
        if (!same) { still = 0; return false; }
        if (++still < looks) return false;
        still = 0;
        return true;
    }
};

// Forward declaration
class SharedMcpwmStepEngine;
static DRAM_ATTR SharedMcpwmStepEngine* _smse_instance = nullptr;

// Forward-declare the ISR body so the friend declaration inside the class is valid
void _smse_period_body(void);

class SharedMcpwmStepEngine {
public:
    struct MotorConfig {
        gpio_num_t stepPin;
        gpio_num_t dirPin;
        bool       invertDir;
        int32_t    softLimitMin;
        int32_t    softLimitMax;
        bool       enableSoftLimits;

        MotorConfig() :
            stepPin(GPIO_NUM_NC), dirPin(GPIO_NUM_NC),
            invertDir(false), softLimitMin(-100000), softLimitMax(100000),
            enableSoftLimits(true) {}
    };

    struct MotorState {
        volatile int32_t  currentPos;
        volatile int32_t  targetPos;
        volatile bool     lastDir;
        volatile uint32_t totalSteps;
        volatile uint32_t dirChanges;
    };

    static SharedMcpwmStepEngine& instance() {
        static SharedMcpwmStepEngine eng;
        return eng;
    }

    bool init(const MotorConfig configs[SMSE_NUM_MOTORS]) {
        if (_initialized) return true;

        for (int i = 0; i < SMSE_NUM_MOTORS; i++) {
            _cfg[i] = configs[i];

            gpio_config_t io = {};
            io.pin_bit_mask = (1ULL << configs[i].stepPin);
            io.mode = GPIO_MODE_OUTPUT;
            io.pull_up_en = GPIO_PULLUP_DISABLE;
            io.pull_down_en = GPIO_PULLDOWN_DISABLE;
            io.intr_type = GPIO_INTR_DISABLE;
            gpio_config(&io);
            gpio_set_level(configs[i].stepPin, 0);

            io.pin_bit_mask = (1ULL << configs[i].dirPin);
            gpio_config(&io);
            gpio_set_level(configs[i].dirPin, 0);

            _state[i] = {};
        }

        _initialized = true;
        DEBUG_PRINTF("SharedMcpwmStepEngine: %d motors initialized\n", SMSE_NUM_MOTORS);
        return true;
    }

    bool start() {
        if (!_initialized || _running) return _running;
        if (_timer) { resume(); return _running; } // reuse allocated hardware after stop
        _smse_instance = this;

        // Reset MCPWM group 0 peripheral for clean slate after any prior WDT reset
        periph_module_reset(PERIPH_PWM0_MODULE);

        // ── Allocate 1 shared timer ────────────────────────────────────
        mcpwm_timer_config_t t_cfg = {};
        t_cfg.group_id      = 0;
        t_cfg.clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT;
        t_cfg.resolution_hz = 1000000;          // 1 MHz → 1µs per tick
        t_cfg.count_mode    = MCPWM_TIMER_COUNT_MODE_UP;
        t_cfg.period_ticks  = _tickUs;
        t_cfg.intr_priority = 0;
        t_cfg.flags.update_period_on_empty = true;  // shadow: new period loads at next TEZ

        if (mcpwm_new_timer(&t_cfg, &_timer) != ESP_OK) {
            DEBUG_PRINTLN("SharedMcpwmStepEngine: timer alloc failed");
            return false;
        }

        // ── Allocate 3 operators, connect each to the shared timer ─────
        for (int op = 0; op < 3; op++) {
            mcpwm_operator_config_t o_cfg = {};
            o_cfg.group_id      = 0;
            o_cfg.intr_priority = 0;
            o_cfg.flags.update_gen_action_on_tez = true;

            if (mcpwm_new_operator(&o_cfg, &_oper[op]) != ESP_OK) {
                DEBUG_PRINTF("SharedMcpwmStepEngine: operator %d alloc failed\n", op);
                _cleanup();
                return false;
            }
            if (mcpwm_operator_connect_timer(_oper[op], _timer) != ESP_OK) {
                DEBUG_PRINTF("SharedMcpwmStepEngine: operator %d connect failed\n", op);
                _cleanup();
                return false;
            }
        }

        // ── Allocate 6 comparators (2 per operator), fixed pulse window ──
        // Both comparators of an operator are shared by its two generators: A marks the
        // rising edge at count SMSE_PULSE_START, B the falling edge SMSE_PULSE_US later.
        // The values never change; whether a period pulses is decided per generator by
        // the software force (gen_force), see below.
        for (int i = 0; i < SMSE_NUM_MOTORS; i++) {
            int op  = i / 2;   // operator index: 0,0,1,1,2,2

            mcpwm_comparator_config_t c_cfg = {};
            c_cfg.intr_priority = 0;
            c_cfg.flags.update_cmp_on_tez = false;

            if (mcpwm_new_comparator(_oper[op], &c_cfg, &_cmpr[i]) != ESP_OK) {
                DEBUG_PRINTF("SharedMcpwmStepEngine: comparator %d alloc failed\n", i);
                _cleanup();
                return false;
            }
            mcpwm_comparator_set_compare_value(_cmpr[i], (i % 2 == 0) ? SMSE_PULSE_START
                                                                      : SMSE_PULSE_START + SMSE_PULSE_US);
        }

        // ── Allocate 6 generators: HIGH on comparator A, LOW on comparator B ──
        // No timer-event action: the rising edge is deliberately NOT at TEZ, because the
        // force gate is latched at TEZ and the two must not coincide.
        for (int i = 0; i < SMSE_NUM_MOTORS; i++) {
            int op  = i / 2;

            mcpwm_generator_config_t g_cfg = {};
            g_cfg.gen_gpio_num = _cfg[i].stepPin;
#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
            g_cfg.flags.io_loop_back = 1;   // bench self-test: the STEP pad level can be read back
#endif

            if (mcpwm_new_generator(_oper[op], &g_cfg, &_gen[i]) != ESP_OK) {
                DEBUG_PRINTF("SharedMcpwmStepEngine: generator %d alloc failed\n", i);
                _cleanup();
                return false;
            }

            mcpwm_gen_compare_event_action_t hi_act = {};
            hi_act.direction  = MCPWM_TIMER_DIRECTION_UP;
            hi_act.comparator = _cmpr[2 * op];
            hi_act.action     = MCPWM_GEN_ACTION_HIGH;
            mcpwm_generator_set_action_on_compare_event(_gen[i], hi_act);

            mcpwm_gen_compare_event_action_t lo_act = {};
            lo_act.direction  = MCPWM_TIMER_DIRECTION_UP;
            lo_act.comparator = _cmpr[2 * op + 1];
            lo_act.action     = MCPWM_GEN_ACTION_LOW;
            mcpwm_generator_set_action_on_compare_event(_gen[i], lo_act);
        }

        // ── Pulse gate: continuous software force, shadow-updated at TEZ ──
        // Each generator starts forced LOW. The ISR releases the force for a motor that
        // steps and re-applies it otherwise; with gen_cntuforce_upmethod = TEZ
        // (SMSE_FORCE_UPMETHOD, 2 = TEP) the write is latched into the hardware at the next
        // TEZ, whenever inside the period the ISR happened to run, and stays in force until
        // another write is latched: one pulse per period while released, rising at count
        // SMSE_PULSE_START, so the latch and the edge never coincide. The first scheme moved
        // the compare value between 0 and SMSE_PULSE_US from the ISR with an immediate
        // (non-shadow) write; the ISR runs ~1 µs after its event, so the write landed before
        // or after the rising edge at random and pulses were lost or doubled (R13 bench
        // 2026-10-20, PCNT on STEP0).
        // Both forced LOW with an immediate update, the state stop() leaves: the timer is not
        // running, so a shadowed value would only take effect at the first latch event after
        // the start, and with the TEP latch that comes after the first pulse window. (Rev 9 as
        // first flashed wrote the shadowed value here: STEP-pad counter -1 at the first arm
        // after boot, 0 at the next three arms; R14 board 2026-11-18. The host model starts
        // with unforced gates since then and shows the same pulse on all six outputs.)
        for (int op = 0; op < 3; op++) MCPWM0.operators[op].gen_force.val = (1u << 6) | (1u << 8);

        // ── Per-period ISR on TEP ────────────────────────────────────────
        // Timing (4 µs period = counts 0..3, 240 MHz, direct handler): TEP k fires at count
        // 3, the handler starts ~0.3 µs later and writes the gates decided in the previous
        // tick ~0.6 µs after TEP k. The write is latched at the TEZ after the next latch
        // boundary (SMSE_TEP_BOUNDARY_CYC, ~3.3 µs after the write) and decides the pulses
        // from the period that TEZ starts (counts SMSE_PULSE_START..+SMSE_PULSE_US). A tick
        // that runs so late that its write would start inside the band around the boundary
        // skips, see the ISR.
        // (With the old IDF callback path the write landed within 0.5 µs of the wrap and
        // 250 kHz trains gained a pulse at ~20 % of their boundaries.)
        //
        // Direct interrupt instead of the driver's callback: the IDF path (shared-interrupt
        // dispatcher → mcpwm_timer_default_isr → status read/clear → callback) costs a
        // measured 513 cycles per period on top of the body, i.e. 2.1 µs of a 4 µs period.
        // A non-shared level-3 handler on the group's IRQ clears the TEP flag itself and
        // runs the body; level 3 also keeps the FreeRTOS tick (level 1) from delaying it.
        // No driver callbacks are registered, so the driver never allocates this source.
        if (esp_intr_alloc(mcpwm_periph_signals.groups[0].irq_id,
                           ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3,
                           ::_smse_direct_isr, nullptr, &_intr) != ESP_OK) {
            DEBUG_PRINTLN("SharedMcpwmStepEngine: esp_intr_alloc failed");
            _cleanup();
            return false;
        }
        MCPWM0.int_clr.val = SMSE_INT_TEP0;
        MCPWM0.int_ena.val |= SMSE_INT_TEP0;

        if (mcpwm_timer_enable(_timer) != ESP_OK) {
            DEBUG_PRINTLN("SharedMcpwmStepEngine: timer enable failed");
            _cleanup();
            return false;
        }

#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
        // Bench: leave the period timer stopped. The engine ISR takes ~90 % of core 1 at a
        // 4 µs period (2026-10-20 measurements) and, while core 0 is still booting (flash
        // traffic on the shared bus), more than that — the boot task on core 1 then never
        // runs and the task WDT reboots the board. BENCH:ARM resumes the timer, so
        // isRunning() is false after a successful start() in bench builds.
        _running = false;
        return true;
#endif
        // Free-running timer. (A one-shot timer restarted by the ISR was tried on
        // 2026-10-20 to make missed periods impossible: the period stretched to ~5 µs idle
        // and ~12 µs inside a train, so the engine could not hold 250 kHz. Instead the ISR
        // measures how late it is and books the pulses the hardware emitted meanwhile.)
        _resetPipeline();
        if (mcpwm_timer_start_stop(_timer, MCPWM_TIMER_START_NO_STOP) != ESP_OK) {
            DEBUG_PRINTLN("SharedMcpwmStepEngine: timer start failed");
            mcpwm_timer_disable(_timer);
            _cleanup();
            return false;
        }

        _running = true;
        DEBUG_PRINTF("SharedMcpwmStepEngine: started — %luµs period, %lu Hz tick, %lu Hz max step/motor\n",
            (unsigned long)_tickUs,
            (unsigned long)(1000000UL / _tickUs),
            (unsigned long)(1000000UL / _tickUs));
        return true;
    }

    // The ISR owns the final LOW gates and accounts the in-flight pipeline.
    // Never race an ISR gate rewrite from task context. This R14 change requires
    // fresh pad captures; the original R13 soak does not validate stop/resume.
    void stop() {
        // Noted before the test: a stop that finds a resume() of another task half done
        // (not running yet) is carried out by that resume() when it is.
        _stopWanted = true;
        if (!_running) return;
        _quiescence.request_stop();
        const uint32_t began = esp_cpu_get_cycle_count();
        while (!_quiescence.drained() &&
               esp_cpu_get_cycle_count() - began < 1000u * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ) { }
        if (!_quiescence.drained()) _stopTimingFault = true;
        mcpwm_timer_start_stop(_timer, MCPWM_TIMER_STOP_FULL);
        esp_rom_delay_us(2 * _tickUs);
        // Poll mode: the body runs in the poll task. Take the task out of its loop before
        // the gates are written from here; a loop that does not park is a timing fault.
        if (_pollMode && !_pollPark()) _stopTimingFault = true;
        for (int op = 0; op < 3; op++) {
            // Immediate continuous LOW also covers a drain-timeout fault.
            MCPWM0.operators[op].gen_force.val = (1u << 6) | (1u << 8);
        }
        emergencyStop(); // discard targets only after final pipeline accounting
        _running = false;
        // (The STEP pads are routed to the MCPWM generators; gpio_set_level would not reach
        // them. The forced-LOW gate keeps them low while the timer is stopped.)
        DEBUG_PRINTLN("SharedMcpwmStepEngine: stopped");
    }

    void resume() {
        // Not while setPollMode() of another task is at work, and the other way round (each
        // raises its flag, then looks at the other's): the mode a resume starts in is the
        // mode the engine is in when it runs.
        _resumeBusy.store(true);
        const bool started = !_modeBusy.load() && _resume();
        _resumeBusy.store(false);
        // A stop() that came while this was under way returned at once (not running yet).
        if (started && _stopWanted) stop();
    }

    // Poll mode: on = the period body is run by a task that polls the raw TEP flag instead
    // of by the level-3 interrupt (see SMSE_POLL_ENTRY_CYC). Only while the engine is
    // stopped and after start() has allocated the hardware; in force from the next resume().
    // entryCyc: TEP to the first cycle-counter read of an on-time poll tick, < 0 keeps the
    // figure in force. While the engine RUNS in poll mode the task never blocks: nothing
    // else gets to run on its core except interrupts, see pollBeat() for the deadman.
    // Interrupts stay enabled in the loop and are masked to level 3 (the level the handler
    // runs at in interrupt mode) only around the flag clear and the body.
    // Poll mode takes the frame from the timer count only (frame source 1, setEngCal): with
    // the frame from the entries the boundary would sit by the error of the entry figure
    // off the real one, and nothing would show it.
    bool setPollMode(bool on, int32_t entryCyc = -1) {
        _modeBusy.store(true);                 // see resume()
        const bool ok = !_resumeBusy.load() && _setPollMode(on, entryCyc);
        _modeBusy.store(false);
        return ok;
    }
    bool     pollMode()   const { return _pollMode; }
    // Deadman: counts the bodies the poll loop has run (one per period while the engine
    // runs, 250000/s). Readable from any core; a reader that sees it stand still while
    // pollServing() knows that the loop is not serving the engine (SmsePollWatch).
    uint32_t pollBeat()   const { return _pollBeat; }
    // The loop is supposed to run bodies: poll mode, running, no stop() asked for.
    bool     pollServing() const { return _pollMode && _running && !_stopWanted; }
    // Timer-count readings that failed at a poll-mode start (each is tried again at the
    // next tick; no step is released before one succeeds).
    uint32_t pollTvFail() const { return _tvFail; }
    // For the watcher on the other core that found the loop not serving a running engine:
    // all six gates LOW at once, as the panic hook does. The loop's accounting does not
    // know of this write, so the count is no longer trusted: latched as the stop timing
    // fault (no resume until reboot). Follow with stop().
    void     faultGatesLow() {
        for (int op = 0; op < 3; op++) MCPWM0.operators[op].gen_force.val = (1u << 6) | (1u << 8);
        _stopTimingFault = true;
    }
    // Pulse high width (the falling-edge compare): SMSE_PULSE_US (the default, set by
    // start()) or 1 us, for all six motors. RAM only: a reboot is back at the default.
    // Taken only with the engine stopped by a stop() that drained in time (timer halted,
    // every gate forced LOW) and after each of the six gates had been latched LOW for
    // SMSE_WIDTH_QUIET_LATCHES latch events or more by the period body: the count the DIR
    // quiet time is taken from. An engine that has not run since boot has counted none and
    // refuses. The period body is not touched: the compare value is the only thing changed.
    bool setPulseWidthUs(uint32_t us) {
        if (us != 1u && us != (uint32_t)SMSE_PULSE_US) return false;
        if (!_initialized || _running || _stopTimingFault || !_timer) return false;
        for (int i = 0; i < SMSE_NUM_MOTORS; i++)
            if (_quiet[i] < (uint8_t)SMSE_WIDTH_QUIET_LATCHES || !_cmpr[i]) return false;
        for (int op = 0; op < 3; op++)
            if (mcpwm_comparator_set_compare_value(_cmpr[2 * op + 1], SMSE_PULSE_START + us) != ESP_OK) return false;
        _pulseUs = us;
        return true;
    }
    uint32_t pulseWidthUs() const { return _pulseUs; }
private:
    bool _resume() {
        if (!_initialized || _running || _stopTimingFault) return false;
        // Poll mode: the caller must not live on the core the poll task takes over (it
        // would never get to start the timer), and the loop has to be at work first.
        if (_pollMode && !_pollCallerOk()) return false;
        _stopWanted = false;
        _quiescence.prepare_resume(); // three quiet periods before even changing DIR
        _resetPipeline();
        if (_pollMode && !_pollLaunch()) return false;
        mcpwm_timer_start_stop(_timer, MCPWM_TIMER_START_NO_STOP);
        _running = true;
        DEBUG_PRINTLN("SharedMcpwmStepEngine: resumed");
        return true;
    }
    bool _setPollMode(bool on, int32_t entryCyc) {
        if (!_initialized || _running || !_intr || !_timer) return false;
        if (on) {
            if (_lockSrc != 1u) return false;
            const uint32_t e = entryCyc < 0 ? _pollEntryCyc : (uint32_t)entryCyc;
            // The frame shift must leave an on-time write (a few hundred cycles into the
            // frame at most) well before the band: entry figures up to half a period do.
            if (e >= _periodCycles / 2u) return false;
            if (!_pollTaskEnsure()) return false;
            MCPWM0.int_ena.val &= ~SMSE_INT_TEP0;
            MCPWM0.int_clr.val = SMSE_INT_TEP0;
            _pollEntryCyc = e; _pollMode = true;
        } else {
            if (_pollRun || !_pollParked) return false;
            _pollMode = false;
            MCPWM0.int_clr.val = SMSE_INT_TEP0;
            MCPWM0.int_ena.val |= SMSE_INT_TEP0;
        }
        _frameShift();
        return true;
    }
public:
    // mode, entry figure, frame shift, effective boundary, effective timer-count offset,
    // bodies run, passes of the loop (updated every 256), loop parked.
    void     pollInfo(uint32_t out[8]) const {
        out[0] = _pollMode ? 1u : 0u; out[1] = _pollEntryCyc; out[2] = _frameShiftCyc; out[3] = _boundaryEff;
        out[4] = _tvOffEff; out[5] = _pollBeat; out[6] = _pollLoops; out[7] = _pollParked ? 1u : 0u;
    }
    uint32_t frameBoundary() const { return _boundaryEff; }   // latch boundary in the frame in force

    bool setTarget(int i, int32_t pos) {
        if (i < 0 || i >= SMSE_NUM_MOTORS) return false;
        if (_cfg[i].enableSoftLimits) {
            if (pos < _cfg[i].softLimitMin || pos > _cfg[i].softLimitMax) return false;
        }
        _state[i].targetPos = pos;
        return true;
    }

    // Re-apply soft limits at runtime (the drive gear changed: limits are kept in degrees
    // by the caller and converted with the new steps_per_degree). Targets are checked
    // against them on the next setTarget(); the current target is not re-validated.
    bool setSoftLimits(int i, int32_t minPos, int32_t maxPos) {
        if (i < 0 || i >= SMSE_NUM_MOTORS || minPos > maxPos || _running) return false;
        if (_state[i].currentPos < minPos || _state[i].currentPos > maxPos ||
            _state[i].targetPos < minPos || _state[i].targetPos > maxPos) return false;
        _cfg[i].softLimitMin = minPos;
        _cfg[i].softLimitMax = maxPos;
        return true;
    }

    int32_t getPosition(int i)   const { return (i >= 0 && i < SMSE_NUM_MOTORS) ? _state[i].currentPos : 0; }
    int32_t getTarget(int i)     const { return (i >= 0 && i < SMSE_NUM_MOTORS) ? _state[i].targetPos  : 0; }

    void resetPosition(int i) {
        if (i < 0 || i >= SMSE_NUM_MOTORS) return;
        _state[i].currentPos = 0;
        _state[i].targetPos  = 0;
    }

    void emergencyStop() {
        for (int i = 0; i < SMSE_NUM_MOTORS; i++)
            _state[i].targetPos = _state[i].currentPos;
    }

    bool     isInitialized() const { return _initialized; }
    bool     isRunning()     const { return _running; }
    bool     stopTimingFault() const { return _stopTimingFault; }
    uint32_t getTotalSteps(int i) const { return (i >= 0 && i < SMSE_NUM_MOTORS) ? _state[i].totalSteps : 0; }
    uint32_t getDirChanges(int i) const { return (i >= 0 && i < SMSE_NUM_MOTORS) ? _state[i].dirChanges : 0; }

    void resetStats(int i) {
        if (i < 0 || i >= SMSE_NUM_MOTORS) return;
        _state[i].totalSteps = 0;
        _state[i].dirChanges = 0;
    }

    uint32_t getTickUs()    const { return _tickUs; }
    uint32_t getMaxStepHz() const { return 1000000UL / _tickUs; }  // one pulse per period
    uint32_t getTickHz()    const { return 1000000UL / _tickUs; }
    // Latch-accounting statistics (kept in production; cheap, and the only window into
    // whether the ISR ever had to correct the count). dneg/dpos/dbig: gate writes that found
    // a released gate in force for 0 / 2 / more periods instead of one (booked; 0 = two
    // writes inside one latch interval, the first was never latched); mpos: writes
    // that went out after the boundary of their period; smax: latest write in the frame.
    void     latchStats(uint32_t *dneg, uint32_t *dpos, uint32_t *dbig, uint32_t *mpos, uint32_t *smax) const {
        *dneg = _dNeg; *dpos = _dPos; *dbig = _dBig; *mpos = _mPos; *smax = _sinceMax;
    }
    uint32_t bandSkips()    const { return _bandSkips; }      // ticks that did not write because the write would have started in the band
    uint32_t guardCapped()  const { return _bandSkips; }      // name of the rev-6 guard counter, kept for the bench tools
    void     resetSinceMax() { _sinceMax = 0; _sinceMin = 0xffffffffu; _lateMax = 0; }
    // Late ticks: ticks per number of skipped periods [0..7] (7 = seven or more), [8] captures
    // held, [9] capture threshold in cycles, then from [16] six words per capture: what the
    // tick interrupted (PC, PS), cycles late, periods gone, name of the task that ran.
    uint32_t lateRead(uint32_t i) const {
        if (i < 8u) return _lateHist[i];
        if (i == 8u) return _capN;
        if (i == 9u) return _capMin;
        return (i >= 16u && i < 64u) ? _capData[(i - 16u) / 6u][(i - 16u) % 6u] : 0u;
    }
    void     lateReset(uint32_t capMin) {
        _capN = 8u;                                           // holds the handler off the table
        for (int i = 0; i < 8; i++) _lateHist[i] = 0;
        _skipMax = 0; _lateMax = 0;
        if (capMin) _capMin = capMin;
        _capN = 0;
    }
    uint32_t isrMissed()    const { return _isrMissed; }      // |d| summed: pulses booked by the accounting
    uint32_t resyncs()      const { return _resyncs; }        // ticks that found more than 8 periods gone (booked exactly all the same)
    uint32_t skipMax()      const { return _skipMax; }
    uint32_t periodCycles() const { return _periodCycles; }
    void     setLatchComp(bool on) { _applyLatchComp = on; }
    bool     latchComp() const { return _applyLatchComp; }
    // Phase frame and gate write: origin corrections during the acquisition and the rounds
    // that had to start over, fresh entries ahead of the frame after the lock (nearly a
    // period late, or the lock a few cycles off), slow writes, the largest entry lateness,
    // the smallest lateness of the fresh entries among the last 4096 ticks (far above 0 =
    // the origin sits too early), the earliest write position in the frame, lock state,
    // the calibration in force, and the ticks that waited for the end of the band after
    // SMSE_BAND_SKIP_MAX skips, and the slow writes that a latch boundary passed.
    void     frameStats(uint32_t out[14]) const {
        out[0] = _refPulls; out[1] = _lockRetries; out[2] = _refEarly; out[3] = _writeSlow;
        out[4] = _lateMax; out[5] = _lateWinLast; out[6] = _sinceMin; out[7] = _refLocked ? 1u : 0u;
        out[8] = _boundaryCyc; out[9] = _bandBefore; out[10] = _bandAfter; out[11] = _smse_upmethod;
        out[12] = _bandSpins; out[13] = _writeUnsure;
    }
    bool     frameLocked() const { return _refLocked; }   // steps are released only after the lock
    // No gate released and no decided step waiting for its write: the booked count and the
    // pins agree once the pulse in flight (if any) has ended. A step is booked in the tick
    // that decides it, one tick before its gate is written.
    bool     pipelineIdle() const { return (_gateMask | _pendMask) == 0; }
    // COM:LATCHCAL: latch boundary and band in cycles of the phase frame, latch event of the
    // gate (1 = TEZ, 2 = TEP). Only while the engine is stopped; takes effect at the next
    // resume. before = after = 0 disables the band (calibration: find the boundary with
    // COM:ISRDELAY and the pad counter).
    bool     setLatchCal(uint32_t boundary, uint32_t before, uint32_t after, uint32_t upmethod) {
        if (_running || boundary >= _periodCycles || before + after >= _periodCycles / 2u ||
            (upmethod != 1u && upmethod != 2u)) return false;
        _boundaryCyc = boundary; _bandBefore = before; _bandAfter = after; _smse_upmethod = upmethod;
        _frameShift();
        return true;
    }
    // COM:ENGCAL: frame acquisition and band policy (SMSE_FRESH_GAP_CYC, SMSE_LOCK_TOL_CYC,
    // SMSE_LOCK_SRC, SMSE_TV_OFFSET_CYC, SMSE_BAND_SKIP_MAX; skipMax 0 = never skip, always
    // wait for the end of the band). Only while the engine is stopped.
    bool     setEngCal(uint32_t freshGap, uint32_t tol, uint32_t src, uint32_t tvOff, uint32_t skipMax) {
        if (_running || freshGap >= _periodCycles || tol >= _periodCycles / 4u || src > 2u ||
            tvOff >= _periodCycles || skipMax > 8u) return false;
        if (_pollMode && src != 1u) return false;      // see setPollMode
        _freshGap = freshGap; _lockTol = tol; _lockSrc = src; _tvOff = tvOff; _skipMaxCfg = skipMax;
        _frameShift();
        return true;
    }
    // Position of cycle count a after cycle count b, in cycles of one period (0..period-1).
    uint32_t phaseOf(uint32_t a, uint32_t b) const {
        const int32_t p = (int32_t)_periodCycles;
        int32_t r = (int32_t)(a - b) % p;
        return (uint32_t)(r < 0 ? r + p : r);
    }
    // The calibration in force, and the last reading of the timer count (SMSE_LOCK_SRC 1, 2):
    // valid, passes of the reading loop, and where in the frame the count was seen to become
    // 0, 1, 2, 3.
    void     engCal(uint32_t out[11]) const {
        out[0] = _freshGap; out[1] = _lockTol; out[2] = _lockSrc; out[3] = _tvOff; out[4] = _skipMaxCfg;
        out[5] = _tvOk ? 1u : 0u; out[6] = _tvLoops;
        for (int i = 0; i < 4; i++) out[7 + i] = _tvOk ? phaseOf(_tvEdge[i], _tepRef) : 0xffffu;
    }
#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
    // ISR cost instrumentation (bench): invocations, summed CPU cycles, worst single run,
    // gap from body exit to the next entry.
    uint32_t isrCount()     const { return _isrCount; }
    uint32_t isrCycles()    const { return _isrCycles; }
    uint32_t isrMaxCycles() const { return _isrMax; }
    uint32_t isrGapMin()    const { return _isrGapMin; }
    uint32_t isrGapSum()    const { return _isrGapSum; }
    void     resetIsrStats() { _isrCount = 0; _isrCycles = 0; _isrMax = 0; _isrGapMin = 0xffffffff; _isrGapSum = 0; }
    // BENCH:ISRDELAY / COM:ISRDELAY: extra cycles in the ISR. cyc: before the gate write of
    // every tick (moves the write). stepCyc: after the decisions of a tick in which a motor
    // steps (one motor then carries the ISR load of six stepping together). fallCyc: before a
    // gate write that ends a pulse train, in addition to cyc (moves only that write, the
    // ticks around it stay on time: calibration of the latch boundary).
    void     setIsrDelay(uint32_t cyc, uint32_t stepCyc = 0, uint32_t fallCyc = 0) {
        _isrDelayCycles = cyc; _isrStepDelayCycles = stepCyc; _isrFallDelayCycles = fallCyc;
    }
    uint32_t isrDelay()     const { return _isrDelayCycles; }
    uint32_t isrStepDelay() const { return _isrStepDelayCycles; }
    uint32_t isrFallDelay() const { return _isrFallDelayCycles; }
    // COM:ENGH?: timing histograms of the next `ticks` ticks on a grid of one period in
    // 16-cycle bins that starts at the first of them. Tables: 0..2 entry (the previous tick
    // ended < 160, < 480, >= 480 cycles before), 3 gate write, 4 skipped gate write, 5 gap
    // from the end of a tick to the next entry, 6 duration of a tick (5 and 6: 16 cycles per
    // bin, last bin = that or more), 7 readings of the timer count (every 256th tick, which
    // then takes more than a period and is left out of table 6; four values each: where on
    // the grid the count was seen to become 0, 1, 2, 3), 8 summary: ticks left, frame origin
    // on the grid, readings taken.
    void     histStart(uint32_t ticks) {
        _hLeft = 0;
        esp_rom_delay_us(5 * _tickUs);          // a tick under way still counts into the old tables
        for (int i = 0; i < SMSE_HIST_BINS; i++) { _hEntry[0][i] = _hEntry[1][i] = _hEntry[2][i] = 0; _hWrite[0][i] = _hWrite[1][i] = 0; }
        for (int i = 0; i < 64; i++) { _hGap[i] = 0; _hBody[i] = 0; }
        _hTvN = 0; _hRefValid = false;
        _hLeft = ticks;
    }
    uint32_t histLen(uint32_t table) const {
        return table < 5u ? (uint32_t)SMSE_HIST_BINS : table < 7u ? 64u : table == 7u ? 4u * _hTvN : table == 8u ? 3u : 0u;
    }
    uint32_t histRead(uint32_t table, uint32_t i) const {
        if (i >= histLen(table)) return 0xffffffffu;
        if (table < 3u) return _hEntry[table][i];
        if (table < 5u) return _hWrite[table - 3u][i];
        if (table == 5u) return _hGap[i];
        if (table == 6u) return _hBody[i];
        if (table == 7u) return _hTv[i / 4u][i % 4u];
        return i == 0u ? (uint32_t)_hLeft : i == 1u ? phaseOf(_tepRef, _hRef) : _hTvN;
    }
#endif

    // Change the period. Only SMSE_PERIOD_US_DEFAULT is accepted: the latch boundary
    // (SMSE_TEP_BOUNDARY_CYC) and the band were calibrated at that period and the
    // accounting would be wrong at any other. (A "tick_us" saved in NVS by older firmware
    // is rejected here too.) Kept so TICKRATE: reports a clear error.
    bool setTickRate(uint32_t new_tick_us) {
        if (new_tick_us < SMSE_PERIOD_US_MIN || new_tick_us > SMSE_PERIOD_US_MAX) {
            DEBUG_PRINTF("SharedMcpwmStepEngine: setTickRate %lu µs out of range [%d, %d]\n",
                (unsigned long)new_tick_us, SMSE_PERIOD_US_MIN, SMSE_PERIOD_US_MAX);
            return false;
        }
        if (new_tick_us <= SMSE_PULSE_START + SMSE_PULSE_US) {
            DEBUG_PRINTF("SharedMcpwmStepEngine: setTickRate %lu µs must be > SMSE_PULSE_START + SMSE_PULSE_US (%d)\n",
                (unsigned long)new_tick_us, SMSE_PULSE_START + SMSE_PULSE_US);
            return false;
        }
        if (new_tick_us != SMSE_PERIOD_US_DEFAULT) {
            DEBUG_PRINTF("SharedMcpwmStepEngine: setTickRate %lu µs refused; the latch accounting is calibrated for %d µs only\n",
                (unsigned long)new_tick_us, SMSE_PERIOD_US_DEFAULT);
            return false;
        }
        _tickUs = new_tick_us;
        _periodCycles = _tickUs * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
        if (!_running) return true;  // takes effect on next start()
        esp_err_t e = mcpwm_timer_set_period(_timer, _tickUs);
        if (e != ESP_OK) {
            DEBUG_PRINTF("SharedMcpwmStepEngine: set_period failed: %d\n", e);
            return false;
        }
        // (Only the calibrated period is accepted above, so the phase frame stays valid.)
        // Comparators stay at SMSE_PULSE_START / +SMSE_PULSE_US; idle motors are gated by gen_force.
        DEBUG_PRINTF("SharedMcpwmStepEngine: tick rate → %lu µs (%lu Hz, %lu Hz max step)\n",
            (unsigned long)_tickUs,
            (unsigned long)(1000000UL / _tickUs),
            (unsigned long)(1000000UL / _tickUs));
        return true;
    }

#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
    // Latch-event ring (bench diagnostics, BENCH:LATCHDUMP): one entry per gate write that
    // booked d != 0 for axis 0 (hist0: bit1 = the replaced gate was released, bit0 = the
    // written one is).
    struct LatchEvent { uint32_t tick, since, m, skip; int32_t d; uint8_t hist0; };
    static const int LATCH_RING = 48;
    volatile LatchEvent  _ring[LATCH_RING];
    volatile uint32_t    _ringN = 0;      // total events recorded (ring index = n % LATCH_RING)
#endif

private:
    SharedMcpwmStepEngine() : _initialized(false), _running(false), _timer(nullptr),
                               _tickUs(SMSE_PERIOD_US_DEFAULT) {
        for (int i = 0; i < 3; i++) _oper[i] = nullptr;
        for (int i = 0; i < SMSE_NUM_MOTORS; i++) { _cmpr[i] = nullptr; _gen[i] = nullptr; }
    }

    void _cleanup() {
        if (_intr) { MCPWM0.int_ena.val &= ~SMSE_INT_TEP0; esp_intr_free(_intr); _intr = nullptr; }
        for (int i = 0; i < SMSE_NUM_MOTORS; i++) {
            if (_gen[i])  { mcpwm_del_generator(_gen[i]);   _gen[i]  = nullptr; }
            if (_cmpr[i]) { mcpwm_del_comparator(_cmpr[i]); _cmpr[i] = nullptr; }
        }
        for (int i = 0; i < 3; i++) {
            if (_oper[i]) { mcpwm_del_operator(_oper[i]); _oper[i] = nullptr; }
        }
        if (_timer) { mcpwm_del_timer(_timer); _timer = nullptr; }
    }

    // Back to the state of a stopped engine: every gate LOW, nothing pending, phase frame to
    // be found again. Only while the timer is stopped.
    // The frame in force: in poll mode its origin is earlier than in interrupt mode by the
    // difference of the entry latencies, so what is fixed to the TEP moves the other way.
    void _frameShift() {
        const uint32_t p = _periodCycles;
        _frameShiftCyc = _pollMode ? (_pollEntryCyc + p - (uint32_t)SMSE_IRQ_ENTRY_TEP_CYC % p) % p : 0u;
        _boundaryEff = (_boundaryCyc + p - _frameShiftCyc) % p;
        _tvOffEff = (_tvOff + p - _frameShiftCyc) % p;
    }
    bool _pollCallerOk() const {
#if defined(SMSE_POLL_TASK)
        return xPortGetCoreID() != esp_intr_get_cpu(_intr);
#else
        return true;
#endif
    }
    // smse_poll never blocks from resume() to stop() and outranks every task: nothing else runs on
    // its core meanwhile. Build 26c: nothing the COM:KEEP / COM:STOP / heartbeat path needs (USB
    // console task InterfaceMonitor, R14IO) may be pinned to that core (26b's console on core 1
    // starved for one heartbeat at COM:ARM and the board disarmed HOST_LOST).
    bool _pollTaskEnsure() {
#if defined(SMSE_POLL_TASK)
        if (!_pollTask &&
            xTaskCreatePinnedToCore(::_smse_poll_task, "smse_poll", 4096, nullptr, SMSE_POLL_TASK_PRIO,
                                    &_pollTask, esp_intr_get_cpu(_intr)) != pdPASS) { _pollTask = nullptr; return false; }
#endif
        return true;
    }
    // Timer stopped, pipeline reset: put the loop to work and wait until it is.
    bool _pollLaunch() {
        MCPWM0.int_clr.val = SMSE_INT_TEP0;
        _pollRun = true;
#if defined(SMSE_POLL_TASK)
        xTaskNotifyGive(_pollTask);
        const uint32_t began = esp_cpu_get_cycle_count();
        while (_pollParked && esp_cpu_get_cycle_count() - began < 20000u * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ) { }
        if (_pollParked) { _pollRun = false; return false; }
#else
        _pollParked = false;
#endif
        return true;
    }
    // Timer stopped: take the loop out of work; false if it did not park within 5 ms.
    bool _pollPark() {
        _pollRun = false;
#if defined(SMSE_POLL_TASK)
        const uint32_t began = esp_cpu_get_cycle_count();
        while (!_pollParked && esp_cpu_get_cycle_count() - began < 5000u * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ) { }
#else
        _pollParked = true;
#endif
        MCPWM0.int_clr.val = SMSE_INT_TEP0;
        return _pollParked;
    }

    void _resetPipeline() {
        _frameShift();
        _gateMask = 0; _pendMask = 0;
        for (int op = 0; op < 3; op++) { _gateReg[op] = _smse_gate_value(false, false); _gateHw[op] = 0xffffffffu; }
        for (int i = 0; i < SMSE_NUM_MOTORS; i++) { _quiet[i] = 0; _dirWait[i] = SMSE_DIR_SETUP_LATCHES; }
        _refPulls = 0; _skipRun = 0;
        _tepRefValid = false;
    }

    MotorConfig  _cfg[SMSE_NUM_MOTORS];
    MotorState   _state[SMSE_NUM_MOTORS];
    bool         _initialized;
    bool         _running;
    StepQuiescence _quiescence;
    bool _stopTimingFault = false;
    uint32_t _pulseUs = SMSE_PULSE_US;   // falling-edge compare in force (setPulseWidthUs)

    mcpwm_timer_handle_t _timer;
    intr_handle_t        _intr = nullptr;
    uint32_t             _tickUs;
    uint32_t             _periodCycles = SMSE_PERIOD_US_DEFAULT * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    // Owned by the ISR while the timer runs (the task touches them only while it is stopped);
    // not volatile, every volatile access costs the ISR a memory barrier.
    uint32_t             _tepRef = 0;           // frame origin: cycle count of the TEP of the current period
    uint32_t             _tepIdx = 0;           // running index of that period (wrap-safe arithmetic)
    uint32_t             _latchPrev = 0;        // latch index of the previous gate write
    uint32_t             _gateMask = 0;         // motors whose gate was released by the previous write
    uint32_t             _pendMask = 0;         // motors with a step decided and booked, released by the next write
    uint32_t             _gateReg[3] = {};      // gen_force values for _pendMask, one per operator
    uint32_t             _gateHw[3] = {0xffffffffu, 0xffffffffu, 0xffffffffu};   // value last stored to each gen_force by a tick; all ones = none yet
    uint8_t              _quiet[SMSE_NUM_MOTORS] = {};    // latch events the LOW gate has been in force (saturating)
    uint8_t              _dirWait[SMSE_NUM_MOTORS] = {};  // latch events until a step may be decided after DIR moved
    bool                 _firstWrite = true;    // no previous write to account against
    bool                 _refLocked = false;    // phase frame settled, steps may be released
    uint32_t             _lockQuiet = 0, _lockMin = 0xffffffffu;   // acquisition: ticks without correction, earliest fresh entry
    uint32_t             _isrEnd = 0;           // cycle count at the end of the previous tick
    uint32_t             _skipRun = 0;          // band skips in a row
    uint32_t             _lateWinMin = 0xffffffffu, _lateWinN = 0;
    uint32_t             _boundaryCyc = SMSE_TEP_BOUNDARY_CYC;      // COM:LATCHCAL
    uint32_t             _bandBefore = SMSE_BAND_BEFORE_CYC, _bandAfter = SMSE_BAND_AFTER_CYC;
    uint32_t             _freshGap = SMSE_FRESH_GAP_CYC, _lockTol = SMSE_LOCK_TOL_CYC;    // COM:ENGCAL
    uint32_t             _lockSrc = SMSE_LOCK_SRC, _tvOff = SMSE_TV_OFFSET_CYC, _skipMaxCfg = SMSE_BAND_SKIP_MAX;
    uint32_t             _tvEdge[4] = {}, _tvLoops = 0;    // last reading of the timer count
    bool                 _tvOk = false;
    // Statistics written by the ISR every tick, read by the task one word at a time.
    uint32_t             _sinceMax = 0, _sinceMin = 0xffffffffu, _lateMax = 0, _lateWinLast = 0, _skipMax = 0;
    uint32_t             _lateHist[8] = {}, _capMin = 1500, _capData[8][6] = {};   // late ticks (COM:ENGL?)
    volatile uint32_t    _capN = 0;
    // Poll mode. _boundaryEff/_tvOffEff are what the body uses in either mode (equal to
    // _boundaryCyc/_tvOff in interrupt mode); written only while the timer is stopped.
    uint32_t             _boundaryEff = SMSE_TEP_BOUNDARY_CYC, _tvOffEff = SMSE_TV_OFFSET_CYC, _frameShiftCyc = 0;
    uint32_t             _pollEntryCyc = SMSE_POLL_ENTRY_CYC;
    volatile bool        _pollMode = false, _pollRun = false, _pollParked = true;
    volatile uint32_t    _pollBeat = 0, _pollLoops = 0, _tvFail = 0;
    volatile bool        _stopWanted = false;       // stop() called since the last resume() began
    std::atomic<bool>    _resumeBusy{false}, _modeBusy{false};
#if defined(SMSE_POLL_TASK)
    TaskHandle_t         _pollTask = nullptr;
#endif
    volatile bool        _tepRefValid = false;
    volatile bool        _applyLatchComp = true;    // latch accounting on (validated on the R13 bench 2026-10-20; BENCH:LATCH 0 disables)
    volatile uint32_t    _isrMissed = 0;        // |d| summed (stat)
    volatile uint32_t    _dNeg = 0, _dPos = 0, _dBig = 0, _mPos = 0;                   // stats
    volatile uint32_t    _resyncs = 0, _bandSkips = 0, _bandSpins = 0;                              // stats
    volatile uint32_t    _refPulls = 0, _refEarly = 0, _writeSlow = 0, _writeUnsure = 0, _lockRetries = 0;   // stats
#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
    volatile uint32_t    _isrDelayCycles = 0, _isrStepDelayCycles = 0, _isrFallDelayCycles = 0;   // bench calibration knobs
    uint32_t             _isrCount = 0, _isrCycles = 0, _isrMax = 0;
    uint32_t             _isrGapMin = 0xffffffff, _isrGapSum = 0;
    // COM:ENGH? tables (see histStart)
    uint32_t             _hEntry[3][SMSE_HIST_BINS] = {}, _hWrite[2][SMSE_HIST_BINS] = {}, _hGap[64] = {}, _hBody[64] = {};
    uint16_t             _hTv[SMSE_HIST_TV][4] = {};
    volatile uint32_t    _hLeft = 0;
    uint32_t             _hRef = 0, _hTvN = 0;
    bool                 _hRefValid = false;
#endif
    mcpwm_oper_handle_t  _oper[3];
    mcpwm_cmpr_handle_t  _cmpr[SMSE_NUM_MOTORS];
    mcpwm_gen_handle_t   _gen[SMSE_NUM_MOTORS];

    friend void _smse_period_body(void);
    friend void _smse_direct_isr(void*);
    friend bool _smse_poll_step(void);
#if defined(SMSE_POLL_TASK)
    friend void _smse_poll_task(void*);
#endif
};

// ── Inline GPIO helpers (IRAM, direct register) ───────────────────────────
static inline void IRAM_ATTR _smse_gpio_set(int pin) {
    if (pin < 32) { GPIO.out_w1ts = (1u << pin); }
    else          { GPIO.out1_w1ts.val = (1u << (pin - 32)); }
}
static inline void IRAM_ATTR _smse_gpio_clr(int pin) {
    if (pin < 32) { GPIO.out_w1tc = (1u << pin); }
    else          { GPIO.out1_w1tc.val = (1u << (pin - 32)); }
}
// Value of gen_force for both generators of one operator: pulse = release the software
// force (the periods after the latch pulse), otherwise force LOW. Stored with one pure
// 32-bit write of the whole register (no read-modify-write on the APB bus) and latched into
// the hardware at the next TEZ (gen_cntuforce_upmethod).
static inline uint32_t IRAM_ATTR _smse_gate_value(bool pulseA, bool pulseB) {
    uint32_t v = _smse_upmethod;
    if (!pulseA) v |= (1u << 6);     // gen_a_cntuforce_mode = 1 (force LOW)
    if (!pulseB) v |= (1u << 8);     // gen_b_cntuforce_mode = 1
    return v;
}

// Where the hardware timer is: follow its count until it has become 0, 1, 2 and 3 once each
// and note the cycle count at which each value was first seen (late by up to one pass of
// the loop, and by what the register lags the timer). Takes a little over a period; gives
// up after two and a half.
static inline bool IRAM_ATTR _smse_timer_phase(uint32_t period, uint32_t edge[4], uint32_t *loops) {
    const uint32_t t0 = esp_cpu_get_cycle_count();
    uint32_t v = MCPWM0.timer[0].timer_status.timer_value, seen = 0, n = 0, t;
    do {
        const uint32_t w = MCPWM0.timer[0].timer_status.timer_value;
        t = esp_cpu_get_cycle_count();
        n++;
        if (w != v) { v = w; if (w < 4u) { edge[w] = t; seen |= 1u << w; } }
    } while (seen != 0xfu && t - t0 < 2u * period + period / 2u);
    *loops = n;
    return seen == 0xfu;
}

// ── Period ISR body — called once per TEP by _smse_direct_isr ────────────────
// A tick (1) places itself in the phase frame, (2) writes the gates decided in the previous
// tick, or skips when the write would start inside the band around the latch boundary,
// (3) books the gate that the write replaces: it was in force for as many periods as there
// are latch events between the two writes, and one of them was counted when the step was
// decided, (4) decides per motor: DIR, and whether it steps. A step is booked when it is
// decided, written in the next tick, latched at the TEZ after that and pulsed in the
// period that TEZ starts.
void IRAM_ATTR _smse_period_body(void) {
    SharedMcpwmStepEngine* self = _smse_instance;
    if (!self) return;
    const uint32_t cc0 = esp_cpu_get_cycle_count();
    const uint32_t period = self->_periodCycles;
    if (period == 0) return;                       // never divide by it

    // (1) Phase frame. CPU (240 MHz) and MCPWM (1 MHz) clocks come from the same PLL, so
    // the TEPs are exactly one period apart in CPU cycles. _tepRef/_tepIdx are a time base
    // on that grid: origin and index of the period this tick entered in. The accounting
    // needs nothing else; which TEP raised the tick, and whether a TEP in between was
    // absorbed (one flag, cleared at entry) or raises one more tick in the same period
    // (k = 0), makes no difference to it.
    // The phase of the grid is found from the entries that interrupted something else
    // (fresh: the previous tick returned SMSE_FRESH_GAP_CYC or more ago). Such an entry
    // cannot come sooner after its TEP than the entry latency, and with an idle handler
    // nearly all of them come exactly then, so they mark the origin + SMSE_ISR_ENTRY_CYC.
    // A tick that follows the previous one back to back says nothing: its TEP was raised
    // at an unknown time while the handler ran, and it can enter earlier in the period
    // than any fresh one.
    const uint32_t gap = cc0 - self->_isrEnd;
    const bool fresh = gap >= self->_freshGap;
    uint32_t skipped = 0;
    if (!self->_tepRefValid) {
        self->_tepRef = cc0 - SMSE_ISR_ENTRY_CYC; self->_tepIdx = 0; self->_tepRefValid = true;
        self->_firstWrite = true; self->_refLocked = false; self->_lockQuiet = 0; self->_lockMin = 0xffffffffu;
        self->_lateWinMin = 0xffffffffu; self->_lateWinN = 0;
        self->_refPulls = 0; self->_skipRun = 0;
        if (self->_lockSrc != 0u) {
            self->_tvOk = _smse_timer_phase(period, self->_tvEdge, &self->_tvLoops);
            if (self->_tvOk && self->_lockSrc == 1u) {
                // The origin is the period boundary at or before the end of the reading.
                const uint32_t now = esp_cpu_get_cycle_count();
                uint32_t ref = self->_tvEdge[0] - self->_tvOffEff;
                while ((int32_t)(now - ref) < 0) ref -= period;
                while (now - ref >= period) ref += period;
                self->_tepRef = ref; self->_refLocked = true;
            }
        }
        if (self->_pollMode && !self->_refLocked) {
            // Poll mode locks on the timer count only (setPollMode): the reading failed,
            // take this tick as a first one again at the next. Nothing is released.
            self->_tepRefValid = false;
            self->_tvFail = self->_tvFail + 1;
        }
    } else {
        uint32_t e = cc0 - self->_tepRef, k = 0;
        if (e >= 8u * period) { k = e / period; e -= k * period; }
        while (e >= period) { e -= period; k++; }
        self->_tepRef += k * period; self->_tepIdx += k;
        bool pulled = false;
        if (fresh && !self->_refLocked) {
            // Acquisition (no step is released yet): earlier than the frame allows means
            // the origin was too late, move it.
            if (k == 0) { self->_tepRef = cc0 - SMSE_ISR_ENTRY_CYC; self->_tepIdx++; k = 1; e = SMSE_ISR_ENTRY_CYC; pulled = true; }
            else if (e < (uint32_t)SMSE_ISR_ENTRY_CYC) { self->_tepRef -= SMSE_ISR_ENTRY_CYC - e; e = SMSE_ISR_ENTRY_CYC; pulled = true; }
            if (pulled) self->_refPulls++;
        } else if (fresh && k != 0 && e < (uint32_t)SMSE_ISR_ENTRY_CYC) {
            // Locked: the frame no longer moves (the clocks are coherent, so it cannot
            // drift). Such an entry is nearly a whole period late, or the lock was a few
            // cycles off; the band covers the second. Counted only.
            self->_refEarly++;
        }
        uint32_t late = (e >= (uint32_t)SMSE_ISR_ENTRY_CYC) ? e - SMSE_ISR_ENTRY_CYC : e + period - SMSE_ISR_ENTRY_CYC;
        if (k > 1u) late += (k - 1u) * period;
        if (late > self->_lateMax) self->_lateMax = late;
        if (fresh && late < self->_lateWinMin) self->_lateWinMin = late;
        if (++self->_lateWinN >= 4096u) { self->_lateWinLast = self->_lateWinMin; self->_lateWinMin = 0xffffffffu; self->_lateWinN = 0; }
        skipped = k ? k - 1u : 0u;
        if (skipped > self->_skipMax) self->_skipMax = skipped;
        if (skipped > 8u) self->_resyncs++;
#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
        self->_lateHist[skipped > 7u ? 7u : skipped]++;
#if defined(__XTENSA__)
        if (late >= self->_capMin && self->_capN < 8u) {
            // The tick was held off: it interrupts the code that had the interrupt masked
            // at the place where the mask ends.
            uint32_t *c = self->_capData[self->_capN];
            if (self->_pollMode) {
                // Poll mode: the body was not entered by the level-3 interrupt, EPC3/EPS3
                // hold nothing about this tick and the current task is the poll task.
                c[0] = 0u; c[1] = 0xffffffffu; c[2] = late; c[3] = k;
                c[4] = 0x6c6c6f70u; c[5] = 0u;                 // "poll"
            } else {
                uint32_t pc, ps;
                __asm__ __volatile__("rsr.epc3 %0" : "=r"(pc));
                __asm__ __volatile__("rsr.eps3 %0" : "=r"(ps));
                c[0] = pc; c[1] = ps; c[2] = late; c[3] = k;
                const char *name = pcTaskGetName(xTaskGetCurrentTaskHandle());
                for (int j = 0; j < 8; j++) ((char *)&c[4])[j] = name[j];
            }
            self->_capN = self->_capN + 1;
        }
#endif
#endif
        if (!self->_refLocked) {
            // Lock after SMSE_LOCK_TICKS ticks without a correction, if the fresh entries
            // among them came on time. If none did, the origin sits too early by what the
            // earliest of them was late (it was taken from a late tick): move it there.
            if (pulled) { self->_lockQuiet = 0; self->_lockMin = 0xffffffffu; }
            else {
                if (fresh && late < self->_lockMin) self->_lockMin = late;
                if (++self->_lockQuiet >= (uint32_t)SMSE_LOCK_TICKS) {
                    if (self->_lockMin <= self->_lockTol) self->_refLocked = true;
                    else {
                        if (self->_lockMin != 0xffffffffu) {
                            self->_tepRef += self->_lockMin;
                            if ((int32_t)(cc0 - self->_tepRef) < 0) { self->_tepRef -= period; self->_tepIdx--; }
                        } else {
                            self->_tepRef = cc0 - SMSE_ISR_ENTRY_CYC;
                        }
                        self->_lockQuiet = 0; self->_lockMin = 0xffffffffu; self->_lockRetries++;
                    }
                }
            }
        }
    }
    (void)skipped;
#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
    self->_isrGapSum += gap; if (gap < self->_isrGapMin) self->_isrGapMin = gap;
    const bool hist = self->_hLeft != 0;
    bool histTv = false;
    if (hist) {                                // COM:ENGH?
        if (!self->_hRefValid) { self->_hRef = cc0; self->_hRefValid = true; }
        uint32_t e = cc0 - self->_hRef;
        while (e >= period) { e -= period; self->_hRef += period; }
        uint32_t b = e >> 4; if (b >= (uint32_t)SMSE_HIST_BINS) b = SMSE_HIST_BINS - 1;
        self->_hEntry[gap < 160u ? 0 : (gap < 480u ? 1 : 2)][b]++;
        b = gap >> 4; if (b > 63u) b = 63u;
        self->_hGap[b]++;
    }
#endif


    const uint32_t gateOld = self->_gateMask;      // written by the previous tick: in force, or about to be latched
    const uint32_t gateNew = self->_pendMask;      // decided and booked in the previous tick, written now
    uint32_t pend = gateNew;
#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
    {                                          // BENCH:ISRDELAY: shift the gate write for calibration
        uint32_t spin = self->_isrDelayCycles;
        if ((gateOld & ~gateNew) != 0) spin += self->_isrFallDelayCycles;
        if (spin) {
            const uint32_t t = esp_cpu_get_cycle_count();
            while (esp_cpu_get_cycle_count() - t < spin) { }
        }
    }
#endif
    // (2) The gate write. Its place in the frame is taken before the first store: m latch
    // boundaries lie between the origin and the write, so the latch event of period
    // _tepIdx + m takes it and it rules the pulses from the period after that one.
    uint32_t tw = esp_cpu_get_cycle_count();
    uint32_t since = tw - self->_tepRef;                          // cycles since the TEP of this period
    uint32_t ph = since + (period - self->_boundaryEff), m = 0;   // cycles past the last boundary
    while (ph >= period) { ph -= period; m++; }
    bool inBand = (ph < self->_bandAfter || ph + self->_bandBefore >= period);
    if (inBand && self->_skipRun >= self->_skipMaxCfg) {
        // Too many skips in a row: wait for the end of the band and write there.
        do {
            tw = esp_cpu_get_cycle_count();
            since = tw - self->_tepRef;
            ph = since + (period - self->_boundaryEff); m = 0;
            while (ph >= period) { ph -= period; m++; }
        } while (ph < self->_bandAfter || ph + self->_bandBefore >= period);
        inBand = false;
        self->_bandSpins++;
    }
    if (inBand) {
        // Too close to the boundary to know which latch event would take the write, and
        // with three registers to store they could even be split between two. Leave the
        // hardware alone: the gate in force runs one more period, which the next write
        // books, and the steps decided in the previous tick stay pending. Nothing is
        // decided either, the pipeline holds exactly one undelivered write.
        self->_bandSkips++; self->_skipRun++;
    } else {
        self->_skipRun = 0;
        // One store per operator (motors 2k and 2k+1 share a register), and only when the
        // value differs from the one the register holds: a store to the peripheral takes
        // about 40 cycles (three took 126 at best, R14 board), and every tick had three of
        // them, steps or not. The register content is the same either way, and so is the
        // accounting: this tick still is the write of gateNew at tw. _gateHw is all ones
        // after a start, so the first write stores all three.
        { const uint32_t g = self->_gateReg[0]; if (g != self->_gateHw[0]) { MCPWM0.operators[0].gen_force.val = g; self->_gateHw[0] = g; } }
        { const uint32_t g = self->_gateReg[1]; if (g != self->_gateHw[1]) { MCPWM0.operators[1].gen_force.val = g; self->_gateHw[1] = g; } }
        { const uint32_t g = self->_gateReg[2]; if (g != self->_gateHw[2]) { MCPWM0.operators[2].gen_force.val = g; self->_gateHw[2] = g; } }
        {
            const uint32_t took = esp_cpu_get_cycle_count() - tw;
            if (took > (uint32_t)SMSE_WRITE_MAX_CYC) {
                self->_writeSlow++;
                if (ph + took + self->_bandAfter >= period) self->_writeUnsure++;   // a boundary passed during the stores
            }
        }

        // (3) Latch-span accounting. The hardware pulses a motor once per period while its
        // latched gate is released; the count holds one step for the tick that decided it.
        // The gate written by the previous tick was in force from its latch event to the
        // one of this write, dl periods: book dl - 1 to every motor it released. dl is 1
        // for ticks that run on time, 2 or more after a skipped or late tick, and 0 when a
        // late tick and the one after it write inside the same latch interval: the first
        // of the two writes was never latched and its steps are taken back.
        const uint32_t lw = self->_tepIdx + m;
        uint32_t dl = 1;
        if (self->_firstWrite) self->_firstWrite = false; else dl = lw - self->_latchPrev;
        self->_latchPrev = lw;
        if (m) self->_mPos++;
        if (since > self->_sinceMax) self->_sinceMax = since;
        if (since < self->_sinceMin) self->_sinceMin = since;
        const int32_t d = (int32_t)dl - 1;
        bool book = false;
        if (d != 0 && gateOld != 0) {
            if (d == -1) self->_dNeg++; else if (d == 1) self->_dPos++; else self->_dBig++;
            book = self->_applyLatchComp;
            if (book) self->_isrMissed += (uint32_t)(d < 0 ? -d : d);
#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
            if (gateOld & 1u) {                    // axis 0 only
                volatile SharedMcpwmStepEngine::LatchEvent &ev = self->_ring[self->_ringN % SharedMcpwmStepEngine::LATCH_RING];
                ev.tick = self->_tepIdx; ev.since = since; ev.m = m; ev.skip = skipped; ev.d = d;
                ev.hist0 = (uint8_t)(2u | (gateNew & 1u));
                self->_ringN++;
            }
#endif
        }

        // (4) Decisions. DIR moves only when the LOW gate has ruled for SMSE_DIR_QUIET_LATCHES
        // latch events (no pulse in flight, none pending, the last falling edge more than
        // a period old); the first step is decided SMSE_DIR_SETUP_LATCHES latch events
        // after that. Both are counted in latch events, so a late tick only makes them
        // longer.
        const uint32_t dq = (dl > 255u) ? 255u : dl;
        const bool permit = self->_refLocked && self->_quiescence.allow_new_steps();
        pend = 0;
        for (int i = 0; i < SMSE_NUM_MOTORS; i++) {
            SharedMcpwmStepEngine::MotorState&        s = self->_state[i];
            const SharedMcpwmStepEngine::MotorConfig& c = self->_cfg[i];
            const uint32_t bit = 1u << i;
            int32_t cur = s.currentPos;
            // At rest: on target, gate LOW for 255 latch events or more, no DIR wait left.
            // The rest of the loop body would only store back what it read.
            if (!((gateOld | gateNew) & bit) && s.targetPos == cur && self->_quiet[i] == 255u && self->_dirWait[i] == 0u) continue;
            const bool lastDir = s.lastDir;
            if (book && (gateOld & bit)) {
                const bool fwd = c.invertDir ? !lastDir : lastDir;   // DIR cannot have moved under a released gate
                cur += fwd ? d : -d;
                s.currentPos = cur;
                s.totalSteps = (uint32_t)((int32_t)s.totalSteps + d);
            }
            uint32_t quiet = 0;
            if (!((gateOld | gateNew) & bit)) { quiet = self->_quiet[i] + dq; if (quiet > 255u) quiet = 255u; }
            uint32_t wait = self->_dirWait[i];
            wait = (wait > dq) ? wait - dq : 0u;

            const int32_t delta = s.targetPos - cur;
            if (delta != 0 && permit) {
                const bool forward = (delta > 0);
                const bool physDir = c.invertDir ? !forward : forward;
                if (physDir != lastDir) {
                    if (quiet >= (uint32_t)SMSE_DIR_QUIET_LATCHES) {
                        if (physDir) _smse_gpio_set(c.dirPin);
                        else         _smse_gpio_clr(c.dirPin);
                        s.lastDir = physDir;
                        s.dirChanges++;
                        wait = SMSE_DIR_SETUP_LATCHES;
                    }
                } else if (wait == 0) {
                    pend |= bit;
                    s.currentPos = cur + (forward ? 1 : -1);
                    s.totalSteps++;
                }
            }
            self->_quiet[i] = (uint8_t)quiet; self->_dirWait[i] = (uint8_t)wait;
        }
        self->_gateMask = gateNew; self->_pendMask = pend;
        if (pend != gateNew) {                     // otherwise _gateReg already holds these values
            self->_gateReg[0] = _smse_gate_value(pend & 1u,  pend & 2u);
            self->_gateReg[1] = _smse_gate_value(pend & 4u,  pend & 8u);
            self->_gateReg[2] = _smse_gate_value(pend & 16u, pend & 32u);
        }
#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
        if (pend != 0 && self->_isrStepDelayCycles) {   // BENCH:ISRDELAY: the load of a tick with steps
            const uint32_t spin = self->_isrStepDelayCycles;
            const uint32_t t = esp_cpu_get_cycle_count();
            while (esp_cpu_get_cycle_count() - t < spin) { }
        }
#endif
    }
    // Quiet only when nothing is released, on its way or pending: three such ticks in a
    // row and the LOW gates are latched with certainty.
    self->_quiescence.period_complete((gateOld | gateNew | pend) != 0);

#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
    if (hist) {
        uint32_t e = tw - self->_hRef;
        while (e >= period) e -= period;
        uint32_t b = e >> 4; if (b >= (uint32_t)SMSE_HIST_BINS) b = SMSE_HIST_BINS - 1;
        self->_hWrite[inBand ? 1 : 0][b]++;
        if ((self->_hLeft & 255u) == 1u && self->_hTvN < (uint32_t)SMSE_HIST_TV) {
            uint32_t edge[4], loops;
            {                                  // another alignment of the reading loop every time
                const uint32_t spin = (self->_hTvN * 7u) & 31u, t = esp_cpu_get_cycle_count();
                while (esp_cpu_get_cycle_count() - t < spin) { }
            }
            if (_smse_timer_phase(period, edge, &loops)) {
                for (int i = 0; i < 4; i++) {
                    uint32_t p = edge[i] - self->_hRef;
                    while (p >= period) p -= period;
                    self->_hTv[self->_hTvN][i] = (uint16_t)p;
                }
                self->_hTvN++;
            }
            histTv = true;
        }
    }
#endif
    const uint32_t ce = esp_cpu_get_cycle_count();
    self->_isrEnd = ce;
#if defined(R13_BENCH_ONE_AXIS) || defined(R14_AXIS0_COMMISSION)
    const uint32_t dc = ce - cc0;
    self->_isrCount++; self->_isrCycles += dc; if (dc > self->_isrMax) self->_isrMax = dc;
    if (hist) {
        if (!histTv) { uint32_t b = dc >> 4; if (b > 63u) b = 63u; self->_hBody[b]++; }
        if (self->_hLeft) self->_hLeft = self->_hLeft - 1;
    }
#endif
}

// Direct level-3 handler on the MCPWM0 group interrupt (only TEP of timer 0 is enabled).
void IRAM_ATTR _smse_direct_isr(void *) {
    MCPWM0.int_clr.val = SMSE_INT_TEP0;
    _smse_period_body();
}

// Poll mode: one look at the raw TEP flag (the hardware sets it whether or not the
// interrupt is enabled); if it is up, clear it and run the body exactly as the handler
// does, with interrupts masked to the handler's level, so that nothing a level-3 handler
// could not be interrupted by can come between the body's timestamp and its gate stores.
// True when a body ran. Never called while the TEP interrupt is enabled.
static inline bool IRAM_ATTR _smse_poll_step(void) {
    if ((MCPWM0.int_raw.val & SMSE_INT_TEP0) == 0u) return false;
    SharedMcpwmStepEngine* self = _smse_instance;
    const uint32_t s = SMSE_POLL_MASK();
    MCPWM0.int_clr.val = SMSE_INT_TEP0;
    _smse_period_body();
    SMSE_POLL_UNMASK(s);
    if (self) self->_pollBeat = self->_pollBeat + 1;
    return true;
}

#if defined(SMSE_POLL_TASK)
// The poll task, pinned to the core the handler was allocated on. Parked (blocked until
// _pollLaunch notifies it: no wake-ups on this core while the engine is stopped or runs in
// interrupt mode) until resume() sets _pollRun; then it spins without ever blocking until
// stop() clears _pollRun, and says so through _pollParked.
void IRAM_ATTR _smse_poll_task(void *) {
    SharedMcpwmStepEngine* self = _smse_instance;
    // While the loop spins the idle task of this core does not run: take it out of the
    // task watchdog for that time (the timer is stopped on both transitions, so the flash
    // code called here costs no tick). Only if it is subscribed: esp_task_wdt_delete of a
    // task that is not prints an error with esp_rom_printf, past the COBS framing of the
    // console (and this firmware runs the watchdog with idle_core_mask 0).
    const TaskHandle_t idle = xTaskGetIdleTaskHandleForCore(xPortGetCoreID());
    for (;;) {
        self->_pollParked = true;
        while (!self->_pollRun) ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const bool watched = esp_task_wdt_status(idle) == ESP_OK && esp_task_wdt_delete(idle) == ESP_OK;
        self->_pollParked = false;
        uint32_t n = self->_pollLoops;
        while (self->_pollRun) {
            _smse_poll_step();
            if ((++n & 0xffu) == 0u) self->_pollLoops = n;
        }
        if (watched) esp_task_wdt_add(idle);
    }
}
#endif
