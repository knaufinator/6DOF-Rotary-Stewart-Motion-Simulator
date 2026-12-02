/*
 * iRacing telemetry plugin ("iRacing SHM")
 * ========================================
 * Reads iRacing's live telemetry memory map (Local\IRSDKMemMapFileName) on its own thread and hands the app the
 * same six channels, units, signs and scaling as the Assetto Corsa plugin (plugin_ac_raw.c, contract in ac_shm.h).
 * Layout, variable table, axis signs and the open questions: ir_shm.h and docs/IRACING.md.
 *
 * What it does:
 *   - a reader thread (HIGHEST priority) sleeps on iRacing's data-valid event (Local\IRSDKDataValidEvent) and on
 *     its own stop event: no polling, near zero CPU while waiting. Without iRacing it retries opening the map once
 *     a second (a wait on the stop event, not a spin);
 *   - at connect, and whenever the header's layout fields or sessionInfoUpdate change, it resolves every variable
 *     by name from the var headers (bounds checked). A missing variable degrades: its axis reads 0 and its name is
 *     in plugin_stats ("missing");
 *   - per tick: the newest row (highest tickCount), copied whole into a buffer sized at connect, kept only when the
 *     row's tickCount is unchanged after the copy (torn copies are counted, one retry); no allocation, no logging;
 *   - only with the player in the car on track (IsOnTrack, not IsReplayPlaying, not IsInGarage) and a SessionTime
 *     that moved: else no sample ("no data": the app holds, process() fades to zero as for an AC stall);
 *   - rate mode 0 (default): one sample per iRacing tick (60 Hz) at t_src_us = ticks x 1e6 / tickRate;
 *     rate mode 1: the 360 Hz _ST arrays, newest sub-sample of each 10 ms step, t_src_us = step x 10 ms;
 *   - iRacing gone (status bit 0 clear, or no new row for `lost_s`): the map is closed and reopened when iRacing
 *     is back; the first sample after any break carries RESYNC.
 *
 * What it does NOT do: cueing, filtering, washout, gap filling, writing to iRacing (no broadcast messages).
 *
 * Build (Windows only):  cl /LD /I ..\src plugin_iracing.c
 */

#include "plugin_api.h"
#include "plugin_stream.h"
#include "plugin_game.h"    /* build 43: the game identity (per-game cue profiles) */
#include "plugin_ring.h"
#include "ir_shm.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef _WIN32
#error "plugin_iracing: Windows only (iRacing memory map)"
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#define REOPEN_PERIOD_MS 1000
#define WAIT_MS          200          /* longest sleep on the data event before the liveness checks run */
#define STATUS_LINE_S    10.0

/* ── Configuration (host thread writes, reader reads under s_lock) ──────────────────────── */

static int   s_axis_ch[6]  = { AC_CH_SURGE_G, AC_CH_SWAY_G, AC_CH_HEAVE_G, AC_CH_ROLL, AC_CH_PITCH, AC_CH_YAW_RATE };
static float s_axis_min[6] = { -1.5f, -1.5f, -1.0f, -0.5f, -0.5f, -1.5f };
static float s_axis_max[6] = {  1.0f,  1.5f,  1.0f,  0.5f,  0.5f,  1.5f };
static float s_axis_inv[6] = { 0, 0, 0, 0, 0, 0 };
static volatile int s_timeout_ms = 250;
static int   s_fade_ms = 500;
static volatile int s_rate_mode = 0;      /* 0 = 60 Hz rows, 1 = 360 Hz _ST arrays on the 10 ms grid, 2 = every _ST sub-sample (build 44) */
static volatile int s_grav_mode = IR_GRAV_FULL;   /* exact removal by default (banked tracks) */
static volatile int s_lost_ms = 3000;     /* no new row for this long with the map open = iRacing gone: close */

/* ── Shared state (s_lock) ──────────────────────────────────────────────────────────────── */

static CRITICAL_SECTION s_lock;
static int s_lock_ready = 0;

static AcMotion  s_latest;               /* newest LIVE motion (contract frame)                     */
static int       s_have_latest = 0;
static double    s_latest_t = 0.0;
static AcRawStats s_raw;                 /* rows (new + consistent), all gates                      */
static AcRawStats s_emit;                /* samples handed to the stream                            */
static uint64_t  s_live_rows = 0, s_gated_rows = 0, s_frozen_rows = 0, s_bad_rows = 0, s_spurious_wakes = 0;
static uint64_t  s_resolves = 0, s_opens = 0, s_closes = 0;
static int       s_gate = -1;            /* IR_GATE_* of the newest row, -1 = none                 */
static int       s_connected = 0;        /* map open and status connected                          */
static int       s_map_open = 0;
static IrVars    s_vars_pub;             /* copy of the resolved table for the stats               */
static int32_t   s_tick_rate = 0, s_num_vars = 0, s_buf_len = 0, s_session_update = -1;
static double    s_rpm = 0.0, s_gear = 0.0, s_session_flags = 0.0, s_session_num = -1.0;
static PluginSampleRing s_ring;
static int       s_ring_on = 0;
static uint64_t  s_seq = 0;
static int       s_resync_next = 1;
static int       s_settled = 0;

/* ── Reader / host state ────────────────────────────────────────────────────────────────── */

static HANDLE s_thread = NULL, s_stop_ev = NULL;
static int    s_active = 0;
static PluginHandover s_handover;
static double s_last_process_s = 0.0;
static float  s_held_pct[6], s_held_raw[6];
static int    s_state = 0;               /* 0 NO_SIM 1 LIVE 2 STALLED 3 WAITING (sim up, car not driving) */
static double s_age_ms = -1.0, s_gain = 0.0;

/* Test hook (tests/test_iracing.c only; the app never calls it): runs between the row copy and its re-check. */
static IrBetweenFn s_test_between = NULL;
static void*       s_test_between_ctx = NULL;

static double now_s(void) {
    static LARGE_INTEGER freq;
    LARGE_INTEGER t;
    if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&t);
    return (double)t.QuadPart / (double)freq.QuadPart;
}

/* ── Map ────────────────────────────────────────────────────────────────────────────────── */

typedef struct {
    HANDLE map, ev;
    const volatile unsigned char* view;
    size_t bytes;
    unsigned char* row;                  /* bufLen bytes, allocated at connect / re-resolve only */
    int32_t row_cap;
    IrVars vars;
    int resolved;
    IrHeader layout;                     /* header fields the table was resolved for */
} IrConn;

static void conn_close(IrConn* c) {
    if (c->view) UnmapViewOfFile((LPCVOID)c->view);
    if (c->map) CloseHandle(c->map);
    if (c->ev) CloseHandle(c->ev);
    free(c->row);
    memset(c, 0, sizeof(*c));
}

static int conn_open(IrConn* c) {
    MEMORY_BASIC_INFORMATION mi;
    memset(c, 0, sizeof(*c));
    c->map = OpenFileMappingA(FILE_MAP_READ, FALSE, IR_MAP_NAME);
    if (!c->map) return 0;
    c->view = (const volatile unsigned char*)MapViewOfFile(c->map, FILE_MAP_READ, 0, 0, 0);
    if (!c->view) { conn_close(c); return 0; }
    if (!VirtualQuery((LPCVOID)c->view, &mi, sizeof(mi)) || mi.RegionSize < IR_HEADER_BYTES) { conn_close(c); return 0; }
    c->bytes = mi.RegionSize;
    c->ev = OpenEventA(SYNCHRONIZE, FALSE, IR_EVENT_NAME);   /* may be absent: then the reader waits by time */
    return 1;
}

static int layout_changed(const IrHeader* a, const IrHeader* b) {
    int i;
    if (a->numVars != b->numVars || a->varHeaderOffset != b->varHeaderOffset || a->bufLen != b->bufLen ||
        a->numBuf != b->numBuf || a->sessionInfoUpdate != b->sessionInfoUpdate || a->tickRate != b->tickRate) return 1;
    for (i = 0; i < a->numBuf && i < IR_MAX_BUFS; i++) if (a->varBuf[i].bufOffset != b->varBuf[i].bufOffset) return 1;
    return 0;
}

/* Resolve the variable table for the header `h` (not the per-tick path: runs on connect and on a change). */
static int conn_resolve(IrConn* c, const IrHeader* h) {
    IrVars v;
    unsigned char* hdr_snapshot;
    int ok;
    /* The var headers are read from the live view; iRacing writes them before it raises sessionInfoUpdate. */
    hdr_snapshot = (unsigned char*)(void*)c->view;
    ok = ir_resolve(hdr_snapshot, c->bytes, h, &v);
    c->resolved = 0;
    if (!ok) return 0;
    if (h->bufLen > c->row_cap) {
        unsigned char* nb = (unsigned char*)realloc(c->row, (size_t)h->bufLen);
        if (!nb) return 0;
        c->row = nb; c->row_cap = h->bufLen;
    }
    c->vars = v; c->layout = *h; c->resolved = 1;
    EnterCriticalSection(&s_lock);
    s_vars_pub = v; s_resolves++;
    s_tick_rate = h->tickRate; s_num_vars = h->numVars; s_buf_len = h->bufLen; s_session_update = h->sessionInfoUpdate;
    LeaveCriticalSection(&s_lock);
    printf("[IR] variables resolved: %d vars in the map, %d of %d used found, _ST %s (%d per row), tickRate %d, bufLen %d,"
           " sessionInfoUpdate %d%s%s\n", h->numVars, v.found, IR_V_COUNT, v.st_ok ? "yes" : "no", v.st_count, h->tickRate,
           h->bufLen, h->sessionInfoUpdate, v.missing[0] ? ", MISSING: " : "", v.missing);
    fflush(stdout);
    return 1;
}

/* ── Per tick (no allocation, no logging) ──────────────────────────────────────────────── */

typedef struct {
    int have_tick;
    int32_t last_tick;
    int have_base;
    int32_t base_tick;
    uint64_t base_us;            /* source time of base_tick (keeps time increasing across rebases) */
    uint64_t last_src_us;
    int64_t last_step;
    int have_step;
    double last_session_time;
    int have_session_time;
    double last_row_t;
    /* Build 44, rate mode 2 (every 360 Hz sub-sample): the previous live row's Roll / Pitch (iRacing units), its source
     * time and tick, for the interpolation of the two 60 Hz angles to each sub-sample's instant. */
    int have_rp;
    double prev_roll, prev_pitch;
    uint64_t prev_row_us;
    int32_t prev_tick;
} IrTickState;

/* Build 44, rate mode 2 counters (s_lock). */
static uint64_t s_st_subs = 0;        /* sub-samples handed to the stream                                  */
static uint64_t s_st_lost = 0;        /* sub-samples of rows never seen (tick skips): 6 per skipped row     */
static uint64_t s_st_old = 0;         /* sub-samples at or before the newest time already sent (skipped)  */
static uint64_t s_st_interp = 0;      /* sub-samples whose Roll / Pitch were interpolated (else held)     */

static void push_sample(const AcMotion* m, uint64_t src_us, double t, int resync) {
    /* s_lock held */
    PluginSample smp;
    ac_scale_axes(m, s_axis_ch, s_axis_min, s_axis_max, s_axis_inv, smp.pct, smp.raw);
    s_seq++;
    ac_raw_feed(&s_emit, (int32_t)s_seq, t);
    if (resync) s_settled = 0;
    if (s_ring_on) {
        smp.flags = PLUGIN_SAMPLE_SRC_TIME | (s_settled ? PLUGIN_SAMPLE_SETTLED : 0u) |
                    ((resync || s_resync_next) ? PLUGIN_SAMPLE_RESYNC : 0u);
        smp.pad = 0;
        smp.seq = s_seq;
        smp.t_arrival_s = t;
        smp.t_src_us = src_us;
        plugin_ring_push(&s_ring, &smp);
        s_resync_next = 0;
    } else {
        s_resync_next = 1;
    }
}

static void handle_row(IrConn* c, const IrHeader* h, int32_t tick, IrTickState* ts, double t) {
    const unsigned char* row = c->row;
    int gate = ir_gate(row, &c->vars);
    double st = ir_get(row, &c->vars.v[IR_V_SESSION_TIME], 0, -1.0);
    int frozen = 0, resync = 0, mode, grav;
    AcMotion m;
    int64_t dtick;
    EnterCriticalSection(&s_lock);
    ac_raw_feed(&s_raw, tick, t);
    s_gate = gate;
    s_rpm = ir_get(row, &c->vars.v[IR_V_RPM], 0, 0.0);
    s_gear = ir_get(row, &c->vars.v[IR_V_GEAR], 0, 0.0);
    s_session_flags = ir_get(row, &c->vars.v[IR_V_SESSION_FLAGS], 0, 0.0);
    s_session_num = ir_get(row, &c->vars.v[IR_V_SESSION_NUM], 0, -1.0);
    mode = s_rate_mode; grav = s_grav_mode;
    if (c->vars.v[IR_V_SESSION_TIME].found && ts->have_session_time && st == ts->last_session_time) frozen = 1;
    ts->last_session_time = st; ts->have_session_time = c->vars.v[IR_V_SESSION_TIME].found;
    if (gate != IR_GATE_LIVE) { s_gated_rows++; ts->have_base = 0; LeaveCriticalSection(&s_lock); return; }
    if (frozen) { s_frozen_rows++; LeaveCriticalSection(&s_lock); return; }   /* paused: no new physics */
    if (!ir_row_to_motion(row, &c->vars, NULL, grav, -1, &m)) { s_bad_rows++; LeaveCriticalSection(&s_lock); return; }
    /* Source time: ticks since the base, on top of the time already handed out (never decreases). */
    if (!ts->have_base) {
        ts->have_base = 1; ts->base_tick = tick;
        ts->base_us = ts->last_src_us + (s_seq ? 100000u : 0u);   /* a break: jump 100 ms (FrameIndex rebases) */
        ts->have_step = 0; ts->have_rp = 0;
        resync = 1;
    } else if (t - ts->last_row_t > (double)s_timeout_ms * 1e-3) {
        resync = 1; ts->have_rp = 0;
    }
    dtick = (int64_t)tick - (int64_t)ts->base_tick;
    if (dtick < 0) {   /* tick went back without a gate break: rebase */
        ts->base_tick = tick; ts->base_us = ts->last_src_us + 100000u; dtick = 0; resync = 1; ts->have_step = 0; ts->have_rp = 0;
    }
    ts->last_row_t = t;
    s_live_rows++;
    s_latest = m; s_latest_t = t; s_have_latest = 1;
    {
        uint64_t row_us = ts->base_us + ir_tick_us(dtick, h->tickRate);
        if (mode == 2 && c->vars.st_ok) {
            /* Build 44, rate mode 2: EVERY _ST sub-sample of the row, oldest first (element 0 = oldest is assumed:
             * docs/IRACING.md Unverified 3), each at its own source instant row_us - (n-1-j) x 1e6/(tickRate x n).
             * Roll and Pitch exist at 60 Hz only: linear between the previous live row's value and this row's, at the
             * sub-sample's instant (the last sub-sample is the row's own instant, so its angles are the row's exactly;
             * nothing is extrapolated, no latency is added). Without a previous row (first row, after a break) they
             * are held at the row's value. A tick skip loses that row's sub-samples (counted st_lost). */
            int n = c->vars.st_count, j;
            const double roll = ir_get_last(row, &c->vars.v[IR_V_ROLL], 0.0), pitch = ir_get_last(row, &c->vars.v[IR_V_PITCH], 0.0);
            const int interp = ts->have_rp && row_us > ts->prev_row_us;
            if (ts->have_rp && tick - ts->prev_tick > 1) s_st_lost += (uint64_t)(tick - ts->prev_tick - 1) * (uint64_t)n;
            for (j = 0; j < n; j++) {
                int64_t sub_us = ir_sub_us(row_us, j, n, h->tickRate);
                double rp[2];
                AcMotion ms;
                if (sub_us < 0) sub_us = 0;
                if (s_seq && (uint64_t)sub_us <= ts->last_src_us) { s_st_old++; continue; }
                if (interp) {
                    double f = (double)(sub_us - (int64_t)ts->prev_row_us) / (double)(row_us - ts->prev_row_us);
                    if (f < 0.0) f = 0.0; else if (f > 1.0) f = 1.0;
                    rp[0] = ts->prev_roll + (roll - ts->prev_roll) * f;
                    rp[1] = ts->prev_pitch + (pitch - ts->prev_pitch) * f;
                    s_st_interp++;
                } else { rp[0] = roll; rp[1] = pitch; }
                if (!ir_row_to_motion_rp(row, &c->vars, NULL, grav, j, rp, &ms)) continue;
                push_sample(&ms, (uint64_t)sub_us, t, resync);
                resync = 0; s_st_subs++;
                ts->last_src_us = (uint64_t)sub_us;
                s_latest = ms;
            }
            ts->prev_roll = roll; ts->prev_pitch = pitch; ts->prev_row_us = row_us; ts->prev_tick = tick; ts->have_rp = 1;
            ts->last_step = ir_grid_step((int64_t)row_us); ts->have_step = 1;
        } else if (mode == 1 && c->vars.st_ok) {
            int n = c->vars.st_count, j;
            for (j = 0; j < n; j++) {
                int64_t sub_us = ir_sub_us(row_us, j, n, h->tickRate);
                int64_t step = ir_grid_step(sub_us);
                AcMotion ms;
                if (ts->have_step && step <= ts->last_step) continue;
                if (j + 1 < n && ir_grid_step(ir_sub_us(row_us, j + 1, n, h->tickRate)) == step) continue;  /* newest of the step */
                if (!ir_row_to_motion(row, &c->vars, NULL, grav, j, &ms)) continue;
                push_sample(&ms, (uint64_t)(step < 0 ? 0 : step) * 10000u, t, resync);
                resync = 0;
                ts->last_step = step; ts->have_step = 1;
                ts->last_src_us = (uint64_t)(step < 0 ? 0 : step) * 10000u;
                s_latest = ms;
            }
            ts->have_rp = 0;
        } else {
            push_sample(&m, row_us, t, resync);
            ts->last_src_us = row_us;
            ts->last_step = ir_grid_step((int64_t)row_us); ts->have_step = 1;
            ts->have_rp = 0;
        }
    }
    LeaveCriticalSection(&s_lock);
}

static void status_line(double t) {
    /* s_lock held */
    printf("[IR] t=%.0f rows %.1f/s (n %llu, live %llu, gated %llu, frozen %llu, bad %llu, torn %llu, skips %llu, back %llu,"
           " gap max %.1f ms) samples %.1f/s gate %d connected %d opens %llu resolves %llu\n",
           t, ac_raw_rate(&s_raw, t, 1.0), (unsigned long long)s_raw.samples, (unsigned long long)s_live_rows,
           (unsigned long long)s_gated_rows, (unsigned long long)s_frozen_rows, (unsigned long long)s_bad_rows,
           (unsigned long long)s_raw.torn, (unsigned long long)s_raw.pid_skips, (unsigned long long)s_raw.pid_back,
           s_raw.gap_max_ms, ac_raw_rate(&s_emit, t, 1.0), s_gate, s_connected, (unsigned long long)s_opens,
           (unsigned long long)s_resolves);
    fflush(stdout);
}

static void set_conn_state(int map_open, int connected) {
    EnterCriticalSection(&s_lock);
    s_map_open = map_open; s_connected = connected;
    if (!connected) s_gate = -1;
    LeaveCriticalSection(&s_lock);
}

static DWORD WINAPI reader_thread(LPVOID arg) {
    IrConn c;
    IrTickState ts;
    double next_line = now_s() + STATUS_LINE_S, last_new = 0.0;
    int empty_wakes = 0, was_connected = 0, seen_connected = 0, woke_by_event = 0, quiet_reopen = 0;
    (void)arg;
    memset(&c, 0, sizeof(c));
    memset(&ts, 0, sizeof(ts));
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
    for (;;) {
        double t = now_s();
        IrHeader h;
        if (!c.view) {
            if (!conn_open(&c)) {
                if (WaitForSingleObject(s_stop_ev, REOPEN_PERIOD_MS) == WAIT_OBJECT_0) break;
                continue;
            }
            EnterCriticalSection(&s_lock); s_opens++; LeaveCriticalSection(&s_lock);
            set_conn_state(1, 0);
            if (!quiet_reopen) {
                printf("[IR] memory map open (%u bytes)%s\n", (unsigned)c.bytes, c.ev ? "" : ", no data-valid event yet");
                fflush(stdout);
            }
            quiet_reopen = 1;          /* cleared when iRacing is seen connected on this open */
            last_new = now_s(); was_connected = 0; seen_connected = 0;
            ts.have_tick = 0; ts.have_base = 0; ts.have_session_time = 0;
        }
        /* Sleep until iRacing says a row is ready, or stop, or WAIT_MS. */
        {
            HANDLE hs[2]; DWORD n = 0, w;
            hs[n++] = s_stop_ev;
            if (!c.ev) c.ev = OpenEventA(SYNCHRONIZE, FALSE, IR_EVENT_NAME);
            if (c.ev) hs[n++] = c.ev;
            w = WaitForMultipleObjects(n, hs, FALSE, WAIT_MS);
            if (w == WAIT_OBJECT_0) break;
            woke_by_event = (w == WAIT_OBJECT_0 + 1);
        }
        t = now_s();
        memcpy(&h, (const void*)c.view, sizeof(h));
        if (!(h.status & IR_STATUS_CONNECTED)) {
            if (was_connected) { printf("[IR] iRacing disconnected (status %d)\n", h.status); fflush(stdout); }
            was_connected = 0;
            set_conn_state(1, 0);
            ts.have_base = 0;
            if ((t - last_new) * 1000.0 > (double)s_lost_ms) {
                /* Let go of the map so a new iRacing gets a fresh one; look again in REOPEN_PERIOD_MS. A map that
                 * stays (another telemetry client holds it) is reopened and let go quietly once a period. */
                if (seen_connected) { printf("[IR] no iRacing for %d ms: map closed, reopening when it is back\n", s_lost_ms); fflush(stdout); }
                conn_close(&c);
                EnterCriticalSection(&s_lock); s_closes++; LeaveCriticalSection(&s_lock);
                set_conn_state(0, 0);
                if (WaitForSingleObject(s_stop_ev, REOPEN_PERIOD_MS) == WAIT_OBJECT_0) break;
            }
            continue;
        }
        if (!was_connected) { printf("[IR] iRacing connected (ver %d, tickRate %d)\n", h.ver, h.tickRate); fflush(stdout); }
        was_connected = 1; seen_connected = 1; quiet_reopen = 0;
        set_conn_state(1, 1);
        if (!c.resolved || layout_changed(&h, &c.layout)) {
            if (!conn_resolve(&c, &h)) {
                /* header not usable yet (iRacing starting): try again at the next wake, from a fresh map after a while */
                if ((t - last_new) * 1000.0 > (double)s_lost_ms) {
                    conn_close(&c); set_conn_state(0, 0);
                    EnterCriticalSection(&s_lock); s_closes++; LeaveCriticalSection(&s_lock);
                    if (WaitForSingleObject(s_stop_ev, REOPEN_PERIOD_MS) == WAIT_OBJECT_0) break;
                }
                continue;
            }
            ts.have_tick = 0;
        }
        {
            int32_t tick = 0;
            uint64_t torn = 0;
            int r = ir_copy_newest(c.view, c.layout.numBuf, c.layout.bufLen, c.row, ts.have_tick, ts.last_tick, &tick,
                                   &torn, s_test_between, s_test_between_ctx);
            if (torn) { EnterCriticalSection(&s_lock); s_raw.torn += torn; LeaveCriticalSection(&s_lock); }
            if (r == 1) {
                /* The layout may have changed between the header read and the copy: re-check before using it. */
                IrHeader h2;
                memcpy(&h2, (const void*)c.view, sizeof(h2));
                if (layout_changed(&h2, &c.layout)) { c.resolved = 0; continue; }
                empty_wakes = 0;
                last_new = t;
                if (ts.have_tick && tick < ts.last_tick) ts.have_base = 0;   /* iRacing restarted its counter */
                ts.have_tick = 1; ts.last_tick = tick;
                handle_row(&c, &h, tick, &ts, now_s());
            } else if (r == -1) {
                /* Woken with nothing new: a timeout, or an event left signalled. Never spin: after a few, wait 2 ms. */
                if (woke_by_event && ++empty_wakes > 3) {
                    EnterCriticalSection(&s_lock); s_spurious_wakes++; LeaveCriticalSection(&s_lock);
                    if (WaitForSingleObject(s_stop_ev, 2) == WAIT_OBJECT_0) break;
                }
                /* Connected but silent (menu, pause, a crash that left status set): keep the map. The samples
                 * simply stop; process() fades on its timeout. A restarted iRacing opens this same map. */
            }
        }
        if (t >= next_line) {
            EnterCriticalSection(&s_lock); status_line(t); LeaveCriticalSection(&s_lock);
            next_line = t + STATUS_LINE_S;
        }
    }
    conn_close(&c);
    set_conn_state(0, 0);
    return 0;
}

/* ── Parameters ─────────────────────────────────────────────────────────────────────────── */

#define CHANNEL_ENUM_LABELS \
    "None\0" \
    "Surge G (body fwd accel)\0" \
    "Sway G (body right accel)\0" \
    "Heave G (body up accel)\0" \
    "Roll angle (rad)\0" \
    "Pitch angle (rad)\0" \
    "Roll rate (rad/s)\0" \
    "Pitch rate (rad/s)\0" \
    "Yaw rate (rad/s)\0" \
    "(unused)\0" \
    "Speed (m/s)\0" \
    "\0"

#define AXIS_PARAMS(key, Label, ch, mn, mx, lim) \
    { key "_ch",  Label " Channel", "Telemetry channel for the " key " axis", STEWART_PARAM_ENUM,  (float)(ch), 0, AC_CH_COUNT - 1, CHANNEL_ENUM_LABELS }, \
    { key "_min", Label " Min",     "Raw value mapping to -100%",            STEWART_PARAM_FLOAT, mn, -lim, 0.0f, NULL }, \
    { key "_max", Label " Max",     "Raw value mapping to +100%",            STEWART_PARAM_FLOAT, mx, 0.0f, lim, NULL }, \
    { key "_inv", Label " Invert",  "Flip the " key " axis direction",       STEWART_PARAM_BOOL,  0, 0, 1, NULL }

static const StewartParamDef s_params[] = {
    { "timeout_ms", "Stall Timeout (ms)", "No new on-track row for this long = stall. Output then fades to zero",
      STEWART_PARAM_INT, 250.0f, 20.0f, 5000.0f, NULL },
    { "fade_ms", "Stall Fade (ms)", "Length of the smooth fade to zero on a stall, and of the blend back in",
      STEWART_PARAM_INT, 500.0f, 50.0f, 5000.0f, NULL },
    { "rate_mode", "Rate", "60 Hz: one sample per iRacing tick. 360 Hz grid: the _ST arrays, one sample per 10 ms frame. "
      "360 Hz all: every _ST sub-sample at its own time (for fixed-tick cue profiles)",
      STEWART_PARAM_ENUM, 0.0f, 0.0f, 2.0f, "60 Hz rows\0" "360 Hz _ST (10 ms grid)\0" "360 Hz _ST (every sub-sample)\0" "\0" },
    { "grav_mode", "Gravity", "Accelerations include gravity. Full (default): remove the true gravity share from all "
      "three channels using roll and pitch (a banked or sloped track reads 0 at rest). Vertical only: remove g cos(roll) "
      "cos(pitch) from heave, keep the slope's lateral / longitudinal shares (felt through tilt coordination: lower the "
      "roll / pitch angle gains so the bank is not felt twice). Heave -1 g: the old fixed 1 g (error g(1-cos r cos p) in heave)",
      STEWART_PARAM_ENUM, 1.0f, 0.0f, 2.0f, "Heave -1 g\0" "Full (roll/pitch)\0" "Vertical only (roll/pitch)\0" "\0" },
    { "lost_ms", "Lost After (ms)", "No new row (or iRacing disconnected) this long: close the map and reopen later",
      STEWART_PARAM_INT, 3000.0f, 200.0f, 60000.0f, NULL },
    AXIS_PARAMS("surge", "Surge", PAD_SURGE_CH, PAD_SURGE_MIN, PAD_SURGE_MAX, PAD_SURGE_LIM),
    AXIS_PARAMS("sway", "Sway", PAD_SWAY_CH, PAD_SWAY_MIN, PAD_SWAY_MAX, PAD_SWAY_LIM),
    AXIS_PARAMS("heave", "Heave", PAD_HEAVE_CH, PAD_HEAVE_MIN, PAD_HEAVE_MAX, PAD_HEAVE_LIM),
    AXIS_PARAMS("roll", "Roll", PAD_ROLL_CH, PAD_ROLL_MIN, PAD_ROLL_MAX, PAD_ROLL_LIM),
    AXIS_PARAMS("pitch", "Pitch", PAD_PITCH_CH, PAD_PITCH_MIN, PAD_PITCH_MAX, PAD_PITCH_LIM),
    AXIS_PARAMS("yaw", "Yaw", PAD_YAW_CH, PAD_YAW_MIN, PAD_YAW_MAX, PAD_YAW_LIM),
};

static const StewartPluginInfo s_info = {
    STEWART_PLUGIN_API_VERSION,
    "iRacing SHM",
    "Stewart Platform Project",
    "0.1.0",
    "iRacing telemetry memory map (60 Hz rows or the 360 Hz _ST arrays); only with the player in the car on track. "
    "Raw body-frame values as signed percent (asymmetric min/max), same contract as AC Raw SHM. No cueing.",
    0,
    6,
    { NULL, NULL, NULL, NULL, NULL, NULL },
    sizeof(s_params) / sizeof(s_params[0]),
    s_params
};

/* ── Entry points ───────────────────────────────────────────────────────────────────────── */

STEWART_EXPORT const StewartPluginInfo* stewart_plugin_info(void) { return &s_info; }
/* Build 43: the game this plugin feeds (plugin_game.h): its profile key and the tag of every sample. */
static const StewartGameInfo s_game = { sizeof(StewartGameInfo), STEWART_GAME_IRACING, 0, "iracing", "iRacing" };
STEWART_EXPORT const StewartGameInfo* stewart_plugin_game(void) { return &s_game; }

static void stop_reader(void) {
    if (s_thread) {
        SetEvent(s_stop_ev);
        WaitForSingleObject(s_thread, INFINITE);
        CloseHandle(s_thread);
        s_thread = NULL;
    }
    if (s_stop_ev) { CloseHandle(s_stop_ev); s_stop_ev = NULL; }
}

STEWART_EXPORT int stewart_plugin_init(float sample_rate) {
    (void)sample_rate;
    if (!s_lock_ready) { InitializeCriticalSection(&s_lock); s_lock_ready = 1; }
    stop_reader();
    plugin_handover_reset(&s_handover);
    memset(s_held_pct, 0, sizeof(s_held_pct)); memset(s_held_raw, 0, sizeof(s_held_raw));
    s_last_process_s = 0.0; s_state = 0; s_age_ms = -1.0; s_gain = 0.0;
    EnterCriticalSection(&s_lock);
    memset(&s_latest, 0, sizeof(s_latest));
    s_have_latest = 0; s_latest_t = 0.0;
    ac_raw_reset(&s_raw); ac_raw_reset(&s_emit);
    s_live_rows = s_gated_rows = s_frozen_rows = s_bad_rows = s_spurious_wakes = 0;
    s_resolves = s_opens = s_closes = 0;
    s_gate = -1; s_connected = 0; s_map_open = 0;
    memset(&s_vars_pub, 0, sizeof(s_vars_pub));
    s_tick_rate = s_num_vars = s_buf_len = 0; s_session_update = -1;
    s_rpm = s_gear = s_session_flags = 0.0; s_session_num = -1.0;
    plugin_ring_reset(&s_ring); s_ring_on = 0; s_seq = 0; s_resync_next = 1; s_settled = 0;
    s_st_subs = s_st_lost = s_st_old = s_st_interp = 0;
    LeaveCriticalSection(&s_lock);
    s_stop_ev = CreateEventA(NULL, TRUE, FALSE, NULL);
    if (!s_stop_ev) return -1;
    s_thread = CreateThread(NULL, 0, reader_thread, NULL, 0, NULL);
    if (!s_thread) { CloseHandle(s_stop_ev); s_stop_ev = NULL; return -1; }
    s_active = 1;
    printf("[IR] init: map %s, event %s, rate mode %d, gravity mode %d, timeout %d ms\n", IR_MAP_NAME, IR_EVENT_NAME,
           s_rate_mode, s_grav_mode, s_timeout_ms);
    fflush(stdout);
    return 0;   /* iRacing not running is not an error: the reader opens the map when it appears */
}

STEWART_EXPORT int stewart_plugin_process(StewartPluginContext* ctx) {
    AcMotion m;
    double t, dt, age = -1.0, hold = 1.0;
    int have = 0, alive, i, settled, open, connected, gate;
    if (!s_lock_ready) return -1;
    EnterCriticalSection(&s_lock);
    t = now_s();
    if (s_have_latest) { m = s_latest; have = 1; age = t - s_latest_t; if (age < 0.0) age = 0.0; }
    open = s_map_open; connected = s_connected; gate = s_gate;
    LeaveCriticalSection(&s_lock);
    dt = (s_last_process_s > 0.0) ? (t - s_last_process_s) : 0.0;
    if (dt < 0.0) dt = 0.0;
    if (dt > 0.1) dt = 0.1;
    s_last_process_s = t;
    alive = have && connected && gate == IR_GATE_LIVE && age * 1000.0 <= (double)s_timeout_ms;
    if (have) ac_scale_axes(&m, s_axis_ch, s_axis_min, s_axis_max, s_axis_inv, s_held_pct, s_held_raw);
    s_gain = plugin_handover_step(&s_handover, alive, s_held_pct, dt, (double)s_fade_ms * 0.001, ctx->output, &hold);
    for (i = 0; i < 6; i++) ctx->raw_input[i] = (float)(s_held_raw[i] * hold);
    settled = alive && s_handover.live && s_handover.u >= 1.0;
    EnterCriticalSection(&s_lock);
    s_settled = settled;
    LeaveCriticalSection(&s_lock);
    s_age_ms = have ? age * 1000.0 : -1.0;
    s_state = !open || !connected ? 0 : alive ? 1 : (gate != IR_GATE_LIVE ? 3 : 2);
    return 0;
}

STEWART_EXPORT void stewart_plugin_shutdown(void) {
    s_active = 0;
    stop_reader();
    plugin_handover_reset(&s_handover);
    memset(s_held_pct, 0, sizeof(s_held_pct)); memset(s_held_raw, 0, sizeof(s_held_raw));
    if (s_lock_ready) {
        EnterCriticalSection(&s_lock);
        plugin_ring_flush(&s_ring); s_ring_on = 0; s_settled = 0; s_have_latest = 0;
        LeaveCriticalSection(&s_lock);
    }
    printf("[IR] shutdown\n"); fflush(stdout);
}

static int axis_index(const char* name, const char** suffix) {
    static const char* keys[6] = { "surge", "sway", "heave", "roll", "pitch", "yaw" };
    int i;
    for (i = 0; i < 6; i++) {
        size_t n = strlen(keys[i]);
        if (strncmp(name, keys[i], n) == 0 && name[n] == '_') { *suffix = name + n + 1; return i; }
    }
    return -1;
}

STEWART_EXPORT void stewart_plugin_set_param(const char* name, float value) {
    const char* suffix = NULL;
    int ax;
    if (!name) return;
    if (strcmp(name, "timeout_ms") == 0) { s_timeout_ms = (int)value < 20 ? 20 : (int)value; return; }
    if (strcmp(name, "fade_ms") == 0) { s_fade_ms = (int)value < 1 ? 1 : (int)value; return; }
    if (strcmp(name, "rate_mode") == 0) { int v = (int)value; s_rate_mode = v <= 0 ? 0 : v >= 2 ? 2 : 1; return; }
    if (strcmp(name, "grav_mode") == 0) { int v = (int)value; s_grav_mode = v == 0 ? IR_GRAV_HEAVE_1G : v >= 2 ? IR_GRAV_VERT : IR_GRAV_FULL; return; }
    if (strcmp(name, "lost_ms") == 0) { s_lost_ms = (int)value < 200 ? 200 : (int)value; return; }
    if ((ax = axis_index(name, &suffix)) < 0) return;
    if (s_lock_ready) EnterCriticalSection(&s_lock);
    if      (strcmp(suffix, "ch") == 0)  s_axis_ch[ax]  = (int)value;
    else if (strcmp(suffix, "min") == 0) s_axis_min[ax] = value;
    else if (strcmp(suffix, "max") == 0) s_axis_max[ax] = value;
    else if (strcmp(suffix, "inv") == 0) s_axis_inv[ax] = value;
    if (s_lock_ready) LeaveCriticalSection(&s_lock);
}

/* ── Toolbar + stats ────────────────────────────────────────────────────────────────────── */

static char s_tb_label[4][96];
static StewartToolbarItem s_tb_items[4] = {
    { "ir_state", s_tb_label[0], STEWART_TOOLBAR_BUTTON, 0, NULL, 0, 0.0f },
    { "ir_rate",  s_tb_label[1], STEWART_TOOLBAR_BUTTON, 0, NULL, 0, 0.0f },
    { "ir_age",   s_tb_label[2], STEWART_TOOLBAR_BUTTON, 0, NULL, 0, 0.0f },
    { "ir_vars",  s_tb_label[3], STEWART_TOOLBAR_BUTTON, 0, NULL, 0, 0.0f },
};
static const char* s_state_txt[4] = { "NO_SIM", "LIVE", "STALLED", "WAITING" };

STEWART_EXPORT StewartToolbarItem* stewart_plugin_get_toolbar(int* out_count) {
    double raw_hz = 0, em_hz = 0; int gate = -1, missing = 0;
    if (s_lock_ready) {
        double t;
        EnterCriticalSection(&s_lock);
        t = now_s();
        raw_hz = ac_raw_rate(&s_raw, t, 1.0); em_hz = ac_raw_rate(&s_emit, t, 1.0);
        gate = s_gate; missing = s_vars_pub.motion_missing;
        LeaveCriticalSection(&s_lock);
    }
    snprintf(s_tb_label[0], sizeof(s_tb_label[0]), "iR %s%s%s", s_state_txt[(unsigned)s_state < 4 ? s_state : 0],
             gate > 0 && gate < 4 ? ": " : "", gate > 0 && gate < 4 ? IR_GATE_TXT[gate] : "");
    snprintf(s_tb_label[1], sizeof(s_tb_label[1]), "rows %.0f/s samples %.0f/s", raw_hz, em_hz);
    if (s_age_ms < 0.0) snprintf(s_tb_label[2], sizeof(s_tb_label[2]), "age --");
    else                snprintf(s_tb_label[2], sizeof(s_tb_label[2]), "age %.0f ms", s_age_ms);
    snprintf(s_tb_label[3], sizeof(s_tb_label[3]), missing ? "vars: %d missing" : "vars ok", missing);
    if (out_count) *out_count = 4;
    return s_tb_items;
}

STEWART_EXPORT void stewart_plugin_toolbar_action(const char* id, int value) { (void)id; (void)value; }

STEWART_EXPORT int stewart_plugin_stream_read(StewartStreamSample* out, int max, int sample_size,
                                              StewartStreamInfo* info, int info_size) {
    StewartStreamInfo inf;
    int n = 0;
    int copy = sample_size < (int)sizeof(StewartStreamSample) ? sample_size : (int)sizeof(StewartStreamSample);
    if (max < 0 || (max > 0 && !out) || sample_size < 80) return -1;
    memset(&inf, 0, sizeof(inf));
    inf.struct_size = (uint32_t)sizeof(inf);
    if (s_lock_ready && s_active) {
        PluginSample smp;
        EnterCriticalSection(&s_lock);
        s_ring_on = 1;
        while (n < max && plugin_ring_pop(&s_ring, &smp)) {
            StewartStreamSample o;
            o.struct_size = (uint32_t)copy;
            o.flags = smp.flags;
            o.seq = smp.seq;
            o.t_arrival_s = smp.t_arrival_s;
            o.t_src_us = smp.t_src_us;
            memcpy(o.output, smp.pct, sizeof(o.output));
            memcpy(o.raw_input, smp.raw, sizeof(o.raw_input));
            memcpy((char*)out + (size_t)n * (size_t)sample_size, &o, (size_t)copy);
            n++;
        }
        inf.t_now_s = now_s();
        inf.overruns = s_ring.overruns;
        inf.pending = s_ring.count;
        inf.last_seq = s_ring.last_seq;
        LeaveCriticalSection(&s_lock);
    } else {
        inf.t_now_s = now_s();
    }
    if (info && info_size > 0) {
        int isz = info_size < (int)sizeof(inf) ? info_size : (int)sizeof(inf);
        inf.struct_size = (uint32_t)isz;
        memcpy(info, &inf, (size_t)isz);
    }
    return n;
}

STEWART_EXPORT int stewart_plugin_get_stats(StewartStatItem* out, int max, int item_size) {
    static char missing[256];
    StewartStatItem it[64];   /* build 44: 49 items with the mode 2 counters */
    int n = 0, i;
    double t, raw_hz = 0, em_hz = 0;
    AcRawStats r;
    IrVars v;
    uint64_t live = 0, gated = 0, frozen = 0, bad = 0, spur = 0, resolves = 0, opens = 0, closes = 0;
    uint64_t pushed = 0, overruns = 0, pending = 0, seq = 0, st_subs = 0, st_lost = 0, st_old = 0, st_interp = 0;
    int on = 0, settled = 0, gate = -1, conn = 0, mapo = 0;
    int32_t rate = 0, nvars = 0, blen = 0, supd = -1;
    double rpm = 0, gear = 0, flags = 0, snum = -1;
    if (item_size < (int)sizeof(StewartStatItem)) return -1;
    memset(&r, 0, sizeof(r)); memset(&v, 0, sizeof(v));
    if (s_lock_ready) {
        EnterCriticalSection(&s_lock);
        t = now_s();
        raw_hz = ac_raw_rate(&s_raw, t, 1.0); em_hz = ac_raw_rate(&s_emit, t, 1.0);
        r = s_raw; v = s_vars_pub;
        live = s_live_rows; gated = s_gated_rows; frozen = s_frozen_rows; bad = s_bad_rows; spur = s_spurious_wakes;
        resolves = s_resolves; opens = s_opens; closes = s_closes;
        pushed = s_ring.pushed; overruns = s_ring.overruns; pending = s_ring.count; seq = s_seq;
        on = s_ring_on; settled = s_settled; gate = s_gate; conn = s_connected; mapo = s_map_open;
        rate = s_tick_rate; nvars = s_num_vars; blen = s_buf_len; supd = s_session_update;
        rpm = s_rpm; gear = s_gear; flags = s_session_flags; snum = s_session_num;
        st_subs = s_st_subs; st_lost = s_st_lost; st_old = s_st_old; st_interp = s_st_interp;   /* build 44 */
        LeaveCriticalSection(&s_lock);
    }
    memcpy(missing, v.missing, sizeof(missing));
#define STAT(nm, val) do { it[n].name = nm; it[n].value = (double)(val); it[n].text = NULL; n++; } while (0)
    STAT("state", s_state);
    it[0].text = s_state_txt[(unsigned)s_state < 4 ? s_state : 0];
    STAT("rx_total", r.samples);            /* rows read (new, consistent)            */
    STAT("accepted", seq);                  /* samples made (stream)                  */
    STAT("arrival_hz", raw_hz);             /* rows per second, last 1 s (MEASURED)   */
    STAT("source_hz", em_hz);               /* samples per second, last 1 s           */
    STAT("age_ms", s_age_ms);
    STAT("gain", s_gain);
    STAT("gate", gate);
    it[n - 1].text = (gate >= 0 && gate < 4) ? IR_GATE_TXT[gate] : "none";
    STAT("rows_live", live);
    STAT("rows_gated", gated);
    STAT("rows_frozen", frozen);
    STAT("rows_bad", bad);
    STAT("torn", r.torn);
    STAT("tick_skips", r.pid_skips);
    STAT("tick_back", r.pid_back);
    STAT("row_gap_max_ms", r.gap_max_ms);
    STAT("row_gaps_over_20ms", r.gaps_over_20ms);
    STAT("row_gaps_over_50ms", r.gaps_over_50ms);
    STAT("spurious_wakes", spur);
    STAT("map_open", mapo);
    STAT("connected", conn);
    STAT("opens", opens);
    STAT("closes", closes);
    STAT("resolves", resolves);
    STAT("tick_rate", rate);
    STAT("num_vars", nvars);
    STAT("buf_len", blen);
    STAT("session_info_update", supd);
    STAT("vars_found", v.found);
    STAT("motion_missing", v.motion_missing);
    STAT("missing", v.motion_missing);
    it[n - 1].text = missing;
    STAT("st_available", v.st_ok);
    STAT("st_per_row", v.st_count);
    STAT("rate_mode", s_rate_mode);
    STAT("st_subs", st_subs);               /* build 44, mode 2: sub-samples handed on        */
    STAT("st_lost", st_lost);               /* sub-samples of rows never seen (tick skips)   */
    STAT("st_old", st_old);                 /* sub-samples not newer than the last sent       */
    STAT("st_interp", st_interp);           /* sub-samples with interpolated Roll / Pitch     */
    STAT("grav_mode", s_grav_mode);
    STAT("rpm", rpm);
    STAT("gear", gear);
    STAT("session_flags", flags);
    STAT("session_num", snum);
    STAT("stream_on", on);
    STAT("stream_seq", seq);
    STAT("stream_queued", pushed);
    STAT("stream_overruns", overruns);
    STAT("stream_pending", pending);
    STAT("stream_settled", settled);
#undef STAT
    for (i = 0; i < n && i < max && out; i++)
        memcpy((char*)out + (size_t)i * (size_t)item_size, &it[i], sizeof(StewartStatItem));
    return n;
}

/* Test only (tests/test_iracing.c): a function run between the row copy and its tick re-check, to make a torn
 * copy on purpose. The app never looks this symbol up. NULL removes it. */
STEWART_EXPORT void stewart_iracing_test_set_copy_hook(IrBetweenFn fn, void* ctx) {
    s_test_between_ctx = ctx;
    s_test_between = fn;
}
