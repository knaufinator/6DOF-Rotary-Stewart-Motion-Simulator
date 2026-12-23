/*
 * Cobra 27 telemetry plugin ("Cobra 27")
 * ======================================
 * Reads the Cobra simulator's physics page (Local\CobraPhysics150, wire format 15001: one row per physics sample, up to
 * 1000 a second, each with a sequence number, a QPC time and 51 values) on its own thread and hands the app every sample, or
 * one per 10 ms of the car's own time.
 *
 *   - The game writes 4096 rows as a ring. This plugin reads every row in order and counts any it missed. A row is taken only
 *     when its sequence number is the same before and after the copy.
 *   - The game signals Local\CobraReady162_<session>_1 after each commit. The reader wakes on it and falls back to a 1 ms poll.
 *   - t_src_us is the car's own clock (the physics tick, 1 ms), so uneven frames of the game do not bend the motion.
 *   - raw_emit 0: the sample at every 10th tick, exactly 100 a second. raw_emit 1: every sample.
 *   - Units and signs are the app's scaling contract (ac_shm.h): g, rad, rad/s; + = speeding up, accelerating right,
 *     accelerating up, right side down, nose up, nose turning left. The Cobra's own signs are turned into these here, checked by
 *     tools/cobra/test_cobra_plugin.py, so every *_inv is 0.
 *   - On a stall (game paused, in a menu or closed for timeout_ms) process() fades to zero, as the AC plugin does, and the
 *     stream gets no samples.
 *
 * No cueing, filtering, washout or gap filling here, and no path to the rig: the host does all of that.
 *
 * Test hook: STEWART_COBRA_PAGE names another page (a synthetic one).
 * Build (Windows only): cl /LD /I ..\src plugin_cobra27.c
 */
#include "plugin_api.h"
#include "plugin_stream.h"
#include "plugin_game.h"
#include "plugin_ring.h"
#include "plugin_axis_defaults.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef _WIN32
#error "plugin_cobra27: Windows only (shared memory)"
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#define COBRA_MAGIC   15001ull
#define COBRA_ROWS    4096
typedef unsigned long long U64;
typedef struct { U64 seq, stamp; double d[51]; } CobraRow;                                   /* 424 bytes */
typedef struct { U64 magic, epoch, hz, mode, published, frequency, paused, pid; CobraRow rows[COBRA_ROWS]; } CobraPage;
typedef char cobra_row_is_424[(sizeof(CobraRow) == 424) ? 1 : -1];
enum { D_TICK = 0, D_SPEED = 4, D_SURGE = 20, D_SWAY, D_HEAVE, D_ROLL, D_PITCH, D_YAW, D_ROLL_RATE, D_PITCH_RATE, D_YAW_RATE };

static CRITICAL_SECTION s_lock;
static int s_lock_ready = 0;
static int   s_ch[6] = PAD_CH_LIST;
static float s_min[6] = PAD_MIN_LIST, s_max[6] = PAD_MAX_LIST, s_inv[6] = { 0, 0, 0, 0, 0, 0 };
static volatile int s_timeout_ms = 250, s_fade_ms = 500, s_raw_emit = 0;
static char s_page_name[128];

static CobraRow s_latest;
static int      s_have = 0, s_open = 0, s_ring_on = 0, s_resync = 1, s_settled = 0;
static double   s_latest_t = 0.0;
static U64      s_epoch = 0, s_hz = 0, s_rows = 0, s_missed = 0, s_bad = 0, s_sessions = 0, s_restarts = 0, s_sent = 0, s_woken = 0;
static double   s_delay_max_ms = 0.0, s_delay_sum_ms = 0.0, s_gap_max_ms = 0.0;
static PluginSampleRing s_ring;
static void* volatile s_notify = NULL;
static uint64_t s_seq = 0;
static HANDLE   s_thread = NULL, s_quit = NULL;
static PluginHandover s_handover;
static double   s_last_process = 0.0, s_age_ms = -1.0, s_gain = 0.0, s_rate = 0.0;
static float    s_held_pct[6], s_held_raw[6];
static int      s_active = 0, s_state = 0;
static const char* s_state_txt[4] = { "WAITING", "LIVE", "STALLED", "NO_GAME" };

static double qpf(void) { static LARGE_INTEGER f; if (!f.QuadPart) QueryPerformanceFrequency(&f); return (double)f.QuadPart; }
static double now_s(void) { LARGE_INTEGER t; QueryPerformanceCounter(&t); return (double)t.QuadPart / qpf(); }
static U64 acquire(const volatile U64* v) { U64 n = *v; MemoryBarrier(); return n; }

/* The contract's signs from the Cobra's (see the header). */
static double channel(const CobraRow* r, int ch) {
    const double* d = r->d;
    switch (ch) {
        case AC_CH_SURGE_G:    return d[D_SURGE] / 9.80665;
        case AC_CH_SWAY_G:     return d[D_SWAY] / 9.80665;
        case AC_CH_HEAVE_G:    return d[D_HEAVE] / 9.80665;
        case AC_CH_ROLL:       return d[D_ROLL];
        case AC_CH_PITCH:      return d[D_PITCH];
        case AC_CH_ROLL_RATE:  return d[D_ROLL_RATE];
        case AC_CH_PITCH_RATE: return d[D_PITCH_RATE];
        case AC_CH_YAW_RATE:   return -d[D_YAW_RATE];
        case AC_CH_SPEED:      return d[D_SPEED];
        default:               return 0.0;
    }
}
static void scale(const CobraRow* r, float pct[6], float raw[6]) {
    int i;
    for (i = 0; i < 6; i++) {
        double v = channel(r, s_ch[i]), lim;
        raw[i] = (float)v;
        if (s_inv[i] != 0.0f) v = -v;
        lim = v < 0.0 ? (s_min[i] < -0.001f ? -s_min[i] : 1.0) : (s_max[i] > 0.001f ? s_max[i] : 1.0);
        v = 100.0 * v / lim;
        pct[i] = (float)(v > 100.0 ? 100.0 : v < -100.0 ? -100.0 : v);
    }
}

/* s_lock held. */
static void take(const CobraRow* r, double t) {
    const double f = qpf(), stamp = (double)r->stamp / f;
    U64 tick, old = (U64)s_latest.d[D_TICK];
    double delay = (t - stamp) * 1000.0;
    int i;
    for (i = 0; i < 51; i++) if (!(r->d[i] == r->d[i]) || r->d[i] > 1e13 || r->d[i] < -1e13) { s_bad++; return; }
    if (r->d[D_TICK] < 1.0) { s_bad++; return; }
    tick = (U64)r->d[D_TICK];
    if (s_have) {
        double gap = (stamp - (double)s_latest.stamp / f) * 1000.0;
        if (gap > s_gap_max_ms) s_gap_max_ms = gap;
        if (tick <= old) { s_restarts++; s_resync = 1; }                       /* the drive was reset */
        else if (gap > (double)s_timeout_ms || tick - old > (U64)s_timeout_ms) s_resync = 1;
    } else s_resync = 1;
    if (delay < 0.0) delay = 0.0;
    if (delay > s_delay_max_ms) s_delay_max_ms = delay;
    s_delay_sum_ms += delay;
    s_latest = *r; s_latest_t = t; s_have = 1; s_rows++;
    if (s_raw_emit || tick % 10 == 0 || s_hz < 100) {
        PluginSample p;
        if (s_resync) s_settled = 0;
        if (!s_ring_on) { s_resync = 1; return; }
        scale(r, p.pct, p.raw);
        p.flags = PLUGIN_SAMPLE_SRC_TIME | (s_settled ? PLUGIN_SAMPLE_SETTLED : 0u) | (s_resync ? PLUGIN_SAMPLE_RESYNC : 0u);
        p.pad = 0; p.seq = ++s_seq; p.t_arrival_s = t; p.t_src_us = tick * 1000ull;
        plugin_ring_push(&s_ring, &p);
        s_sent++; s_resync = 0;
        { void* ev = s_notify; if (ev) SetEvent((HANDLE)ev); }
    }
}

static DWORD WINAPI reader(LPVOID arg) {
    HANDLE file = NULL, ready = NULL;
    const CobraPage* p = NULL;
    U64 epoch = 0, next = 1;
    double next_open = 0.0, next_pid = 0.0, rate_t = now_s();
    U64 rate_n = 0;
    (void)arg;
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
    for (;;) {
        double t = now_s();
        int more = 0;
        if (!p && t >= next_open) {
            file = OpenFileMappingA(FILE_MAP_READ, FALSE, s_page_name);
            if (file) p = (const CobraPage*)MapViewOfFile(file, FILE_MAP_READ, 0, 0, sizeof(CobraPage));
            if (file && !p) { CloseHandle(file); file = NULL; }
            next_open = t + 0.5; next_pid = 0.0;
            epoch = 0;
        }
        if (p) {
            /* A page kept alive only by its readers: the game's process is gone. Asked before the first row is read, then every second. */
            if (t >= next_pid) {
                HANDLE g = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, (DWORD)acquire(&p->pid));
                DWORD code = STILL_ACTIVE;
                int gone = !g ? GetLastError() == ERROR_INVALID_PARAMETER : (GetExitCodeProcess(g, &code) && code != STILL_ACTIVE);
                if (g) CloseHandle(g);
                next_pid = t + 1.0;
                if (gone) {
                    UnmapViewOfFile(p); p = NULL; CloseHandle(file); file = NULL;
                    if (ready) { CloseHandle(ready); ready = NULL; }
                    EnterCriticalSection(&s_lock); s_open = 0; LeaveCriticalSection(&s_lock);
                }
            }
        }
        if (p && acquire(&p->magic) == COBRA_MAGIC) {
            U64 e = acquire(&p->epoch), hz = acquire(&p->hz), end = acquire(&p->published);
            int k;
            if (e != epoch) {
                char name[96];
                epoch = e;
                /* Start with what comes next, not with up to four seconds of history. */
                next = end + 1;
                if (ready) CloseHandle(ready);
                snprintf(name, sizeof(name), "Local\\CobraReady162_%llu_1", e);
                ready = OpenEventA(SYNCHRONIZE, FALSE, name);
                EnterCriticalSection(&s_lock);
                s_epoch = e; s_hz = hz; s_sessions++; s_resync = 1; s_have = 0; s_open = 1;
                LeaveCriticalSection(&s_lock);
            }
            if (end >= next + COBRA_ROWS) {
                EnterCriticalSection(&s_lock);
                s_missed += end - (COBRA_ROWS - 1) - next; s_resync = 1;
                LeaveCriticalSection(&s_lock);
                next = end - (COBRA_ROWS - 1);
            }
            for (k = 0; next <= end && k < 256; k++) {
                const CobraRow* src = &p->rows[(next - 1) % COBRA_ROWS];
                CobraRow r;
                if (acquire(&src->seq) != next) break;
                r = *src;
                MemoryBarrier();
                if (acquire(&src->seq) != next || acquire(&p->epoch) != epoch) break;
                EnterCriticalSection(&s_lock);
                take(&r, now_s());
                LeaveCriticalSection(&s_lock);
                next++;
            }
            more = next <= end && k == 256;
        } else if (p) {
            /* The game closed its session. Let go of the page, or a new game could not make a fresh one. */
            UnmapViewOfFile(p); p = NULL; CloseHandle(file); file = NULL;
            if (ready) { CloseHandle(ready); ready = NULL; }
            EnterCriticalSection(&s_lock); s_open = 0; LeaveCriticalSection(&s_lock);
        }
        if (t - rate_t >= 1.0) {
            EnterCriticalSection(&s_lock);
            s_rate = (double)(s_rows - rate_n) / (t - rate_t); rate_n = s_rows; rate_t = t;
            LeaveCriticalSection(&s_lock);
        }
        if (more) { if (WaitForSingleObject(s_quit, 0) == WAIT_OBJECT_0) break; continue; }
        {
            HANDLE h[2]; DWORD w;
            h[0] = s_quit; h[1] = ready;
            w = WaitForMultipleObjects(ready ? 2 : 1, h, FALSE, p ? 1 : 100);
            if (w == WAIT_OBJECT_0) break;
            if (w == WAIT_OBJECT_0 + 1) s_woken++;
        }
    }
    if (ready) CloseHandle(ready);
    if (p) UnmapViewOfFile(p);
    if (file) CloseHandle(file);
    return 0;
}

/* Parameters: the same names as the other game plugins, so a profile reads the same. */
#define CHANNELS "None\0Surge G (speeding up)\0Sway G (accelerating right)\0Heave G (accelerating up)\0Roll angle (rad)\0" \
    "Pitch angle (rad)\0Roll rate (rad/s)\0Pitch rate (rad/s)\0Yaw rate (rad/s)\0(unused)\0Speed (m/s)\0\0"
#define AXIS(key, Label, ch, mn, mx, lim) \
    { key "_ch",  Label " Channel", "Telemetry channel for the " key " axis", STEWART_PARAM_ENUM, (float)(ch), 0, AC_CH_COUNT - 1, CHANNELS }, \
    { key "_min", Label " Min", "Raw value mapping to -100%", STEWART_PARAM_FLOAT, mn, -lim, 0.0f, NULL }, \
    { key "_max", Label " Max", "Raw value mapping to +100%", STEWART_PARAM_FLOAT, mx, 0.0f, lim, NULL }, \
    { key "_inv", Label " Invert", "Flip the " key " axis direction", STEWART_PARAM_BOOL, 0, 0, 1, NULL }
static const StewartParamDef s_params[] = {
    { "timeout_ms", "Stall Timeout (ms)", "No new sample for this long = stall. Output then fades to zero", STEWART_PARAM_INT, 250.0f, 20.0f, 5000.0f, NULL },
    { "fade_ms", "Stall Fade (ms)", "Length of the fade to zero on a stall, and of the blend back in", STEWART_PARAM_INT, 500.0f, 50.0f, 5000.0f, NULL },
    { "raw_emit", "Every Sample", "Fixed-tick profiles: every physics sample instead of one per 10 ms", STEWART_PARAM_BOOL, 0.0f, 0.0f, 1.0f, NULL },
    AXIS("surge", "Surge", PAD_SURGE_CH, PAD_SURGE_MIN, PAD_SURGE_MAX, PAD_SURGE_LIM),
    AXIS("sway", "Sway", PAD_SWAY_CH, PAD_SWAY_MIN, PAD_SWAY_MAX, PAD_SWAY_LIM),
    AXIS("heave", "Heave", PAD_HEAVE_CH, PAD_HEAVE_MIN, PAD_HEAVE_MAX, PAD_HEAVE_LIM),
    AXIS("roll", "Roll", PAD_ROLL_CH, PAD_ROLL_MIN, PAD_ROLL_MAX, PAD_ROLL_LIM),
    AXIS("pitch", "Pitch", PAD_PITCH_CH, PAD_PITCH_MIN, PAD_PITCH_MAX, PAD_PITCH_LIM),
    AXIS("yaw", "Yaw", PAD_YAW_CH, PAD_YAW_MIN, PAD_YAW_MAX, PAD_YAW_LIM),
};
static const StewartPluginInfo s_info = {
    STEWART_PLUGIN_API_VERSION, "Cobra 27", "Cobra Lab", "2.0.0",
    "The Cobra simulator's physics, up to 1000 samples a second on the car's own clock. No cueing.",
    0, 6, { NULL, NULL, NULL, NULL, NULL, NULL }, sizeof(s_params) / sizeof(s_params[0]), s_params
};
static const StewartGameInfo s_game = { sizeof(StewartGameInfo), STEWART_GAME_COBRA27, 0, "cobra27", "Cobra 27" };
STEWART_EXPORT const StewartPluginInfo* stewart_plugin_info(void) { return &s_info; }
STEWART_EXPORT const StewartGameInfo* stewart_plugin_game(void) { return &s_game; }

static void stop_reader(void) {
    if (!s_thread) return;
    SetEvent(s_quit);
    WaitForSingleObject(s_thread, INFINITE);
    CloseHandle(s_thread); s_thread = NULL;
}
STEWART_EXPORT int stewart_plugin_init(float sample_rate) {
    const char* page = getenv("STEWART_COBRA_PAGE");
    (void)sample_rate;
    if (!s_lock_ready) { InitializeCriticalSection(&s_lock); s_lock_ready = 1; }
    if (!s_quit) s_quit = CreateEventA(NULL, FALSE, FALSE, NULL);
    if (!s_quit) return -1;
    stop_reader();
    ResetEvent(s_quit);
    snprintf(s_page_name, sizeof(s_page_name), "%s", (page && *page) ? page : "Local\\CobraPhysics150");
    plugin_handover_reset(&s_handover);
    memset(s_held_pct, 0, sizeof(s_held_pct)); memset(s_held_raw, 0, sizeof(s_held_raw));
    s_last_process = 0.0; s_age_ms = -1.0; s_gain = 0.0; s_state = 0;
    EnterCriticalSection(&s_lock);
    memset(&s_latest, 0, sizeof(s_latest));
    s_have = s_open = s_ring_on = s_settled = 0; s_resync = 1;
    s_epoch = s_hz = s_rows = s_missed = s_bad = s_sessions = s_restarts = s_sent = s_woken = 0;
    s_delay_max_ms = s_delay_sum_ms = s_gap_max_ms = s_rate = 0.0;
    plugin_ring_reset(&s_ring); s_seq = 0;
    LeaveCriticalSection(&s_lock);
    s_thread = CreateThread(NULL, 0, reader, NULL, 0, NULL);
    if (!s_thread) return -1;
    s_active = 1;
    return 0;      /* the game need not run yet */
}
STEWART_EXPORT int stewart_plugin_process(StewartPluginContext* ctx) {
    double t, dt, age = -1.0, hold = 1.0;
    int have, open, alive, i;
    if (!s_lock_ready) return -1;
    EnterCriticalSection(&s_lock);
    t = now_s(); have = s_have; open = s_open;
    if (have) { age = t - s_latest_t; if (age < 0.0) age = 0.0; scale(&s_latest, s_held_pct, s_held_raw); }
    LeaveCriticalSection(&s_lock);
    dt = s_last_process > 0.0 ? t - s_last_process : 0.0;
    if (dt > 0.1) dt = 0.1;
    s_last_process = t;
    alive = have && open && age * 1000.0 <= (double)s_timeout_ms;
    s_gain = plugin_handover_step(&s_handover, alive, s_held_pct, dt, s_fade_ms * 0.001, ctx->output, &hold);
    for (i = 0; i < 6; i++) ctx->raw_input[i] = (float)(s_held_raw[i] * hold);
    EnterCriticalSection(&s_lock);
    s_settled = alive && s_handover.live && s_handover.u >= 1.0;
    LeaveCriticalSection(&s_lock);
    s_age_ms = have ? age * 1000.0 : -1.0;
    s_state = !open ? 3 : !have ? 0 : alive ? 1 : 2;
    return 0;
}
STEWART_EXPORT void stewart_plugin_stream_notify(void* event) { s_notify = event; }
STEWART_EXPORT void stewart_plugin_shutdown(void) {
    s_notify = NULL; s_active = 0;
    stop_reader();
    plugin_handover_reset(&s_handover);
    memset(s_held_pct, 0, sizeof(s_held_pct)); memset(s_held_raw, 0, sizeof(s_held_raw));
    if (s_lock_ready) {
        EnterCriticalSection(&s_lock);
        plugin_ring_flush(&s_ring); s_ring_on = 0; s_settled = 0; s_have = 0; s_open = 0;
        LeaveCriticalSection(&s_lock);
    }
}
STEWART_EXPORT void stewart_plugin_set_param(const char* name, float value) {
    static const char* keys[6] = { "surge", "sway", "heave", "roll", "pitch", "yaw" };
    int i;
    if (!name) return;
    if (!strcmp(name, "timeout_ms")) { s_timeout_ms = (int)value < 20 ? 20 : (int)value; return; }
    if (!strcmp(name, "fade_ms")) { s_fade_ms = (int)value < 1 ? 1 : (int)value; return; }
    if (s_lock_ready) EnterCriticalSection(&s_lock);
    if (!strcmp(name, "raw_emit")) s_raw_emit = value >= 0.5f;
    for (i = 0; i < 6; i++) {
        size_t n = strlen(keys[i]);
        if (strncmp(name, keys[i], n) || name[n] != '_') continue;
        if      (!strcmp(name + n, "_ch") && value >= 0 && value < AC_CH_COUNT) s_ch[i] = (int)value;
        else if (!strcmp(name + n, "_min")) s_min[i] = value;
        else if (!strcmp(name + n, "_max")) s_max[i] = value;
        else if (!strcmp(name + n, "_inv")) s_inv[i] = value;
    }
    if (s_lock_ready) LeaveCriticalSection(&s_lock);
}
STEWART_EXPORT int stewart_plugin_stream_read(StewartStreamSample* out, int max, int sample_size, StewartStreamInfo* info, int info_size) {
    StewartStreamInfo inf;
    int n = 0, copy = sample_size < (int)sizeof(StewartStreamSample) ? sample_size : (int)sizeof(StewartStreamSample);
    if (max < 0 || (max > 0 && !out) || sample_size < 80) return -1;
    memset(&inf, 0, sizeof(inf));
    if (s_lock_ready && s_active) {
        PluginSample p;
        EnterCriticalSection(&s_lock);
        s_ring_on = 1;
        while (n < max && plugin_ring_pop(&s_ring, &p)) {
            StewartStreamSample o;
            o.struct_size = (uint32_t)copy; o.flags = p.flags; o.seq = p.seq; o.t_arrival_s = p.t_arrival_s; o.t_src_us = p.t_src_us;
            memcpy(o.output, p.pct, sizeof(o.output)); memcpy(o.raw_input, p.raw, sizeof(o.raw_input));
            memcpy((char*)out + (size_t)n * (size_t)sample_size, &o, (size_t)copy);
            n++;
        }
        inf.overruns = s_ring.overruns; inf.pending = s_ring.count; inf.last_seq = s_ring.last_seq;
        LeaveCriticalSection(&s_lock);
    }
    inf.t_now_s = now_s();
    if (info && info_size > 0) {
        int z = info_size < (int)sizeof(inf) ? info_size : (int)sizeof(inf);
        inf.struct_size = (uint32_t)z;
        memcpy(info, &inf, (size_t)z);
    }
    return n;
}
STEWART_EXPORT int stewart_plugin_get_stats(StewartStatItem* out, int max, int item_size) {
    StewartStatItem it[24];
    int n = 0, i;
    if (item_size < (int)sizeof(StewartStatItem) || !s_lock_ready) return -1;
#define STAT(nm, v) do { it[n].name = nm; it[n].value = (double)(v); it[n].text = NULL; n++; } while (0)
    EnterCriticalSection(&s_lock);
    STAT("state", s_state); it[0].text = s_state_txt[(unsigned)s_state < 4 ? s_state : 0];
    STAT("rx_total", s_rows); STAT("accepted", s_sent); STAT("arrival_hz", s_rate); STAT("source_hz", s_hz); STAT("age_ms", s_age_ms);
    STAT("gain", s_gain); STAT("missed", s_missed); STAT("bad_value", s_bad); STAT("sessions", s_sessions); STAT("restarts", s_restarts);
    STAT("delay_mean_ms", s_rows ? s_delay_sum_ms / (double)s_rows : 0.0); STAT("delay_max_ms", s_delay_max_ms); STAT("raw_gap_max_ms", s_gap_max_ms);
    STAT("event_wakes", s_woken); STAT("stream_on", s_ring_on); STAT("stream_seq", s_seq); STAT("stream_overruns", s_ring.overruns); STAT("stream_settled", s_settled);
    LeaveCriticalSection(&s_lock);
#undef STAT
    for (i = 0; i < n && i < max && out; i++) memcpy((char*)out + (size_t)i * (size_t)item_size, &it[i], sizeof(StewartStatItem));
    return n;
}
