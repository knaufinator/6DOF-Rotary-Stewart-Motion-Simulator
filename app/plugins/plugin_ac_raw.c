/*
 * Assetto Corsa raw shared-memory plugin ("AC Raw SHM")
 * =====================================================
 * Reads Assetto Corsa's physics page (Local\acpmf_physics) at its FULL raw
 * rate on its own thread, and hands the app ONE sample per 10 ms frame: the
 * newest raw sample, or nothing when no new one arrived (decimation of a
 * faster source; never a repeated, blended or invented value).
 *
 * What it does:
 *   - a reader thread (HIGHEST priority) polls the page about every 1 ms,
 *     takes a copy only when packetId changed, and keeps the copy only when
 *     two copies around it agree (torn reads are discarded and counted);
 *   - measures the real raw rate, the arrival gaps, missed packetIds and
 *     torn copies (plugin_stats, the toolbar, and a line in the app's stdout
 *     every 10 s);
 *   - a 10 ms frame clock on the plugin clock (ac_shm.h AcFrameClock): at
 *     tick k the newest sample goes to the app's stream with t_src_us =
 *     k x 10000, so the app's R14 link (FrameIndex) sends it as one COM:RAW
 *     with interval 10 ms: 100 frames/s, what build 33b accepts (interval x
 *     cue hz = 1000);
 *   - standardizes to the app's six inputs with the app's scaling
 *     contract (ac_shm.h): body-frame raw value -> invert -> asymmetric
 *     min/max -> signed percent, clamped to +-100;
 *   - a raw-stream recorder: with the environment variable STEWART_AC_REC
 *     set to a file path, every raw sample (the whole physics copy), every
 *     frame handed over and every open / stall note go to that file from a
 *     low-priority writer thread (format: ac_shm.h, reader: tools/ac);
 *   - on a stall (no new sample for timeout_ms: AC paused, in a menu, closed)
 *     process() fades its output to zero (plugin_ring.h handover); the
 *     stream simply gets no frames (the app holds, then stops the run).
 *
 * What it does NOT do: cueing, filtering, washout, gap filling, resampling.
 *
 * Test hook: STEWART_AC_SHM_PREFIX replaces "Local\acpmf_" in the three
 * page names (a synthetic or replayed page beside a running AC). The rig
 * runner refuses to run with it set.
 *
 * Build (Windows only):
 *   cl /LD /I ..\src plugin_ac_raw.c
 */

#include "plugin_api.h"
#include "plugin_stream.h"
#include "plugin_game.h"    /* build 43: the game identity (per-game cue profiles) */
#include "plugin_ring.h"    /* PluginHandover, PluginSampleRing: shared plugin code */
#include "ac_shm.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef _WIN32
#error "plugin_ac_raw: Windows only (AC shared memory)"
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif

#define REOPEN_PERIOD_S 1.0
#define REC_RING        8192         /* ~24 s of raw at 333 Hz, 5 MB      */
#define STATUS_LINE_S   10.0

/* ── Configuration (host thread writes, reader reads under s_lock) ──── */

static int   s_axis_ch[6]  = { AC_CH_SURGE_G, AC_CH_SWAY_G, AC_CH_HEAVE_G,
                               AC_CH_ROLL, AC_CH_PITCH, AC_CH_YAW_RATE };
/* Default per-axis full scale (raw units at -100 / +100 %). */
static float s_axis_min[6] = { -1.5f, -1.5f, -1.0f, -0.5f, -0.5f, -1.5f };
static float s_axis_max[6] = {  1.0f,  1.5f,  1.0f,  0.5f,  0.5f,  1.5f };
static float s_axis_inv[6] = { 0, 0, 0, 0, 0, 0 };
static volatile int s_timeout_ms = 250;
static int   s_fade_ms = 500;
static int   s_raw_emit = 0;   /* build 44: 1 = every new physics sample (fixed-tick profiles), 0 = one per 10 ms frame */
static char  s_prefix[128] = "Local\\acpmf_";

/* ── Shared state (s_lock) ────────────────────────────────────────── */

static CRITICAL_SECTION s_lock;
static int s_lock_ready = 0;

static AcPhysics s_latest;
static int       s_have_latest = 0;
static double    s_latest_t = 0.0;
static int32_t   s_status = -1;          /* graphics status, -1 = no page  */
static int32_t   s_icurtime = 0;
static AcRawStats s_raw;
static AcRawStats s_emit;                /* the frames handed over         */
static AcFrameClock s_clock;
static uint64_t  s_emitted_raw_n = 0;    /* raw sample counter last handed over */
static double    s_last_emit_t = 0.0;
static uint64_t  s_pid_back_at_emit = 0;
static int       s_shm_open = 0;
static uint64_t  s_opens = 0;
static PluginSampleRing s_ring;
static int       s_ring_on = 0;
static void* volatile s_notify = NULL;  /* perf41: the host's stream wake-up event (plugin_stream.h), or NULL */
static uint64_t  s_seq = 0;
static int       s_resync_next = 1;
static int       s_settled = 0;
static char      s_car[80], s_track[80], s_acver[40];

/* ── Recorder (s_rec_lock) ────────────────────────────────────────── */

static CRITICAL_SECTION s_rec_lock;
static AcRecord* s_rec_ring = NULL;
static uint32_t s_rec_tail = 0, s_rec_count = 0;
static uint64_t s_rec_written = 0, s_rec_dropped = 0, s_rec_errors = 0;
static FILE*    s_rec_file = NULL;
static volatile int s_rec_stop = 0;
static HANDLE   s_rec_thread = NULL;

/* ── Reader thread / host-thread state ────────────────────────────── */

static HANDLE s_thread = NULL;
static volatile int s_thread_stop = 0;
static int    s_active = 0;
static PluginHandover s_handover;
static double s_last_process_s = 0.0;
static float  s_held_pct[6], s_held_raw[6];
static int    s_state = 0;               /* 0 WAITING 1 LIVE 2 STALLED 3 NO_SHM */
static double s_age_ms = -1.0, s_gain = 0.0;

static double now_s(void) {
    static LARGE_INTEGER freq;
    LARGE_INTEGER t;
    if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&t);
    return (double)t.QuadPart / (double)freq.QuadPart;
}

/* ── Recorder ─────────────────────────────────────────────────────── */

static void rec_push(const AcRecord* r) {
    if (!s_rec_ring) return;
    EnterCriticalSection(&s_rec_lock);
    if (s_rec_count == REC_RING) s_rec_dropped++;
    else {
        s_rec_ring[(s_rec_tail + s_rec_count) % REC_RING] = *r;
        s_rec_count++;
    }
    LeaveCriticalSection(&s_rec_lock);
}

static void rec_note(double t, const char* text) {
    AcRecord r;
    if (!s_rec_ring) return;
    memset(&r, 0, sizeof(r));
    r.type = AC_REC_NOTE; r.t = t; r.status = s_status;
    strncpy((char*)r.payload, text, sizeof(r.payload) - 1);
    rec_push(&r);
}

static void rec_drain(void) {
    static AcRecord batch[256];
    for (;;) {
        uint32_t n = 0;
        EnterCriticalSection(&s_rec_lock);
        while (n < 256 && s_rec_count) {
            batch[n++] = s_rec_ring[s_rec_tail];
            s_rec_tail = (s_rec_tail + 1) % REC_RING;
            s_rec_count--;
        }
        LeaveCriticalSection(&s_rec_lock);
        if (!n) break;
        if (fwrite(batch, sizeof(AcRecord), n, s_rec_file) != n) s_rec_errors++;
        else s_rec_written += n;
    }
}

static DWORD WINAPI rec_thread(LPVOID arg) {
    (void)arg;
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
    while (!s_rec_stop) {
        Sleep(50);
        rec_drain();
    }
    rec_drain();
    fflush(s_rec_file);
    return 0;
}

static void rec_open(void) {
    const char* path = getenv("STEWART_AC_REC");
    unsigned char hdr[AC_REC_HEADER];
    uint32_t v;
    double t0;
    if (!path || !*path) return;
    s_rec_file = fopen(path, "wb");
    if (!s_rec_file) { fprintf(stderr, "[AC] recorder: cannot open %s\n", path); return; }
    s_rec_ring = (AcRecord*)calloc(REC_RING, sizeof(AcRecord));
    if (!s_rec_ring) { fclose(s_rec_file); s_rec_file = NULL; return; }
    memset(hdr, 0, sizeof(hdr));
    memcpy(hdr, AC_REC_MAGIC, 8);
    v = 1;                         memcpy(hdr + 8, &v, 4);
    v = (uint32_t)sizeof(AcRecord); memcpy(hdr + 12, &v, 4);
    v = (uint32_t)sizeof(AcPhysics); memcpy(hdr + 16, &v, 4);
    t0 = now_s();                  memcpy(hdr + 24, &t0, 8);
    fwrite(hdr, 1, sizeof(hdr), s_rec_file);
    s_rec_tail = s_rec_count = 0;
    s_rec_written = s_rec_dropped = s_rec_errors = 0;
    s_rec_stop = 0;
    s_rec_thread = CreateThread(NULL, 0, rec_thread, NULL, 0, NULL);
    printf("[AC] recorder on: %s\n", path); fflush(stdout);
}

static void rec_close(void) {
    if (s_rec_thread) {
        s_rec_stop = 1;
        WaitForSingleObject(s_rec_thread, INFINITE);
        CloseHandle(s_rec_thread);
        s_rec_thread = NULL;
    }
    if (s_rec_file) {
        printf("[AC] recorder off: %llu records, %llu dropped, %llu write errors\n",
               (unsigned long long)s_rec_written, (unsigned long long)s_rec_dropped,
               (unsigned long long)s_rec_errors);
        fflush(stdout);
        fclose(s_rec_file); s_rec_file = NULL;
    }
    free(s_rec_ring); s_rec_ring = NULL;
}

/* ── Shared memory ────────────────────────────────────────────────── */

static HANDLE s_map_phys = NULL, s_map_gfx = NULL;
static const volatile AcPhysics* s_view_phys = NULL;
static const volatile unsigned char* s_view_gfx = NULL;

static void wide_to_utf8(const void* w, int wchars, char* out, int out_n) {
    wchar_t buf[64];
    int n = wchars < 63 ? wchars : 63;
    memcpy(buf, w, (size_t)n * sizeof(wchar_t));
    buf[n] = 0;
    if (!WideCharToMultiByte(CP_UTF8, 0, buf, -1, out, out_n, NULL, NULL)) out[0] = 0;
}

static void shm_close(void) {
    if (s_view_phys) { UnmapViewOfFile((LPCVOID)s_view_phys); s_view_phys = NULL; }
    if (s_map_phys) { CloseHandle(s_map_phys); s_map_phys = NULL; }
    if (s_view_gfx) { UnmapViewOfFile((LPCVOID)s_view_gfx); s_view_gfx = NULL; }
    if (s_map_gfx) { CloseHandle(s_map_gfx); s_map_gfx = NULL; }
}

static int ac_shm_open(double t) {
    char name[192];
    HANDLE h;
    snprintf(name, sizeof(name), "%sphysics", s_prefix);
    s_map_phys = OpenFileMappingA(FILE_MAP_READ, FALSE, name);
    if (!s_map_phys) return 0;
    s_view_phys = (const volatile AcPhysics*)MapViewOfFile(s_map_phys, FILE_MAP_READ, 0, 0, sizeof(AcPhysics));
    if (!s_view_phys) { CloseHandle(s_map_phys); s_map_phys = NULL; return 0; }
    snprintf(name, sizeof(name), "%sgraphics", s_prefix);
    s_map_gfx = OpenFileMappingA(FILE_MAP_READ, FALSE, name);
    if (s_map_gfx) {
        s_view_gfx = (const volatile unsigned char*)MapViewOfFile(s_map_gfx, FILE_MAP_READ, 0, 0, AC_GFX_MAP_BYTES);
        if (!s_view_gfx) { CloseHandle(s_map_gfx); s_map_gfx = NULL; }
    }
    snprintf(name, sizeof(name), "%sstatic", s_prefix);
    h = OpenFileMappingA(FILE_MAP_READ, FALSE, name);
    if (h) {
        const unsigned char* v = (const unsigned char*)MapViewOfFile(h, FILE_MAP_READ, 0, 0, 400);
        if (v) {
            char sm[40], ac[40], car[80], trk[80], note[300];
            wide_to_utf8(v + 0, 15, sm, sizeof(sm));
            wide_to_utf8(v + 30, 15, ac, sizeof(ac));
            wide_to_utf8(v + 68, 33, car, sizeof(car));
            wide_to_utf8(v + 134, 33, trk, sizeof(trk));
            EnterCriticalSection(&s_lock);
            strncpy(s_car, car, sizeof(s_car) - 1); strncpy(s_track, trk, sizeof(s_track) - 1);
            strncpy(s_acver, ac, sizeof(s_acver) - 1);
            LeaveCriticalSection(&s_lock);
            snprintf(note, sizeof(note), "open sm=%s ac=%s car=%s track=%s", sm, ac, car, trk);
            rec_note(t, note);
            printf("[AC] shared memory open (%s): %s\n", s_prefix, note); fflush(stdout);
            UnmapViewOfFile(v);
        }
        CloseHandle(h);
    } else {
        rec_note(t, "open (no static page)");
        printf("[AC] shared memory open (%s), no static page\n", s_prefix); fflush(stdout);
    }
    EnterCriticalSection(&s_lock);
    s_shm_open = 1; s_opens++;
    LeaveCriticalSection(&s_lock);
    return 1;
}

/* One consistent copy, or 0. pid1 == pid2 == pid3 and the two copies equal. */
static int shm_read(AcPhysics* out, int32_t last_pid, int have_last, uint64_t* torn) {
    static AcPhysics b;
    int32_t p1, p2, p3;
    p1 = s_view_phys->packetId;
    if (have_last && p1 == last_pid) return 0;
    memcpy(out, (const void*)s_view_phys, sizeof(AcPhysics));
    p2 = s_view_phys->packetId;
    memcpy(&b, (const void*)s_view_phys, sizeof(AcPhysics));
    p3 = s_view_phys->packetId;
    if (p1 != p2 || p2 != p3 || out->packetId != p1 || memcmp(out, &b, sizeof(AcPhysics)) != 0) {
        (*torn)++;
        return 0;
    }
    return 1;
}

/* ── Reader thread ────────────────────────────────────────────────── */

/* Build 44 (fixed-tick profiles, raw_emit 1): every new physics sample goes out at once, its source time its arrival on
   the reader's clock (us). The 10 ms frame clock still runs (its counters), but emits nothing. s_lock held. */
static void emit_raw(double t) {
    AcMotion m;
    PluginSample smp;
    int resync = s_resync_next || s_emitted_raw_n == 0 || (t - s_last_emit_t) * 1000.0 > (double)s_timeout_ms || s_raw.pid_back != s_pid_back_at_emit;
    ac_to_motion(&s_latest, NULL, &m);
    ac_scale_axes(&m, s_axis_ch, s_axis_min, s_axis_max, s_axis_inv, smp.pct, smp.raw);
    s_seq++;
    s_clock.emitted++;
    s_emitted_raw_n = s_raw.samples;
    s_pid_back_at_emit = s_raw.pid_back;
    if (resync) s_settled = 0;
    s_last_emit_t = t;
    ac_raw_feed(&s_emit, s_latest.packetId, t);
    if (s_ring_on) {
        smp.flags = PLUGIN_SAMPLE_SRC_TIME | (s_settled ? PLUGIN_SAMPLE_SETTLED : 0u) | (resync ? PLUGIN_SAMPLE_RESYNC : 0u);
        smp.pad = 0; smp.seq = s_seq; smp.t_arrival_s = s_latest_t;
        smp.t_src_us = (uint64_t)(s_latest_t * 1e6);
        plugin_ring_push(&s_ring, &smp);
        { void* ev = s_notify; if (ev) SetEvent((HANDLE)ev); }
        s_resync_next = 0;
    } else s_resync_next = 1;
}

static void emit_tick(uint64_t k, double t) {
    /* s_lock held. The newest raw sample, once, at its frame. */
    double age_ms = s_have_latest ? (t - s_latest_t) * 1000.0 : -1.0;
    if (!s_have_latest || s_raw.samples == s_emitted_raw_n || age_ms > (double)s_timeout_ms) {
        s_clock.empty++;
        return;
    }
    {
        AcMotion m;
        PluginSample smp;
        AcRecord r;
        int resync = s_resync_next || s_emitted_raw_n == 0 ||
                     (t - s_last_emit_t) * 1000.0 > (double)s_timeout_ms ||
                     s_raw.pid_back != s_pid_back_at_emit;
        ac_to_motion(&s_latest, NULL, &m);
        ac_scale_axes(&m, s_axis_ch, s_axis_min, s_axis_max, s_axis_inv, smp.pct, smp.raw);
        s_seq++;
        s_clock.emitted++;
        s_emitted_raw_n = s_raw.samples;
        s_pid_back_at_emit = s_raw.pid_back;
        if (resync) s_settled = 0;
        s_last_emit_t = t;
        ac_raw_feed(&s_emit, s_latest.packetId, t);
        if (s_ring_on) {
            smp.flags = PLUGIN_SAMPLE_SRC_TIME | (s_settled ? PLUGIN_SAMPLE_SETTLED : 0u) | (resync ? PLUGIN_SAMPLE_RESYNC : 0u);
            smp.pad = 0;
            smp.seq = s_seq;
            smp.t_arrival_s = s_latest_t;
            smp.t_src_us = k * (uint64_t)AC_FRAME_US;
            plugin_ring_push(&s_ring, &smp);
            { void* ev = s_notify; if (ev) SetEvent((HANDLE)ev); }   /* perf41: the host reads now, not at its next 1 ms poll */
            s_resync_next = 0;
        } else {
            s_resync_next = 1;
        }
        if (s_rec_ring) {
            double t_raw = s_latest_t;
            memset(&r, 0, sizeof(r));
            r.type = AC_REC_FRAME;
            r.flags = PLUGIN_SAMPLE_SRC_TIME | (resync ? PLUGIN_SAMPLE_RESYNC : 0u);
            r.t = t; r.pid = s_latest.packetId; r.status = s_status; r.n = k;
            memcpy(r.payload, smp.pct, sizeof(smp.pct));
            memcpy(r.payload + 24, smp.raw, sizeof(smp.raw));
            memcpy(r.payload + 48, &t_raw, sizeof(t_raw));
            rec_push(&r);
        }
    }
}

static void status_line(double t) {
    printf("[AC] t=%.0f raw %.1f/s (n %llu, gaps>=20ms %llu, >=50ms %llu, max %.1f ms, pid skips %llu, back %llu, torn %llu, bad %llu)"
           " frames %.1f/s (taken %llu, sent %llu, empty %llu, missed %llu, late max %.2f ms) poll gap max %.2f ms status %d rec %llu/%llu\n",
           t, ac_raw_rate(&s_raw, t, 1.0), (unsigned long long)s_raw.samples,
           (unsigned long long)s_raw.gaps_over_20ms, (unsigned long long)s_raw.gaps_over_50ms, s_raw.gap_max_ms,
           (unsigned long long)s_raw.pid_skips, (unsigned long long)s_raw.pid_back, (unsigned long long)s_raw.torn,
           (unsigned long long)s_raw.bad_value, ac_raw_rate(&s_emit, t, 1.0),
           (unsigned long long)s_clock.ticks, (unsigned long long)s_clock.emitted, (unsigned long long)s_clock.empty,
           (unsigned long long)s_clock.missed, s_clock.late_max_ms, s_raw.poll_gap_max_ms, s_status,
           (unsigned long long)s_rec_written, (unsigned long long)s_rec_dropped);
    fflush(stdout);
}

static DWORD WINAPI reader_thread(LPVOID arg) {
    HANDLE timer = CreateWaitableTimerExW(NULL, NULL, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    double next_open = 0.0, last_poll = 0.0, next_line = now_s() + STATUS_LINE_S;
    int32_t last_pid = 0;
    int have_last = 0, stalled_noted = 0;
    AcPhysics cp;
    (void)arg;
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
    while (!s_thread_stop) {
        double t = now_s(), wait_s;
        if (!s_view_phys && t >= next_open) {
            if (!ac_shm_open(t)) next_open = t + REOPEN_PERIOD_S;
            /* A page nobody has written yet reads packetId 0 and all zeros: not a sample. */
            else if (!have_last) { have_last = 1; last_pid = 0; }
        }
        if (s_view_phys) {
            uint64_t torn = 0;
            int got;
            if (last_poll > 0.0) {
                double g = (t - last_poll) * 1000.0;
                if (g > s_raw.poll_gap_max_ms) s_raw.poll_gap_max_ms = g;   /* reader-only field */
            }
            last_poll = t;
            got = shm_read(&cp, last_pid, have_last, &torn);
            t = now_s();   /* arrival = when the copy was complete */
            EnterCriticalSection(&s_lock);
            s_raw.torn += torn;
            if (s_view_gfx) { s_status = *(const volatile int32_t*)(s_view_gfx + AC_GFX_OFF_STATUS);
                              s_icurtime = *(const volatile int32_t*)(s_view_gfx + AC_GFX_OFF_ICURTIME); }
            if (got) {
                last_pid = cp.packetId; have_last = 1;
                if (!ac_finite_physics(&cp)) s_raw.bad_value++;
                else {
                    ac_raw_feed(&s_raw, cp.packetId, t);
                    s_latest = cp; s_latest_t = t; s_have_latest = 1;
                    if (s_raw_emit) emit_raw(t);   /* build 44: fixed tick, each new sample at once */
                    if (stalled_noted) { stalled_noted = 0; rec_note(t, "data again"); }
                    if (s_rec_ring) {
                        AcRecord r;
                        memset(&r, 0, sizeof(r));
                        r.type = AC_REC_RAW; r.t = t; r.pid = cp.packetId; r.status = s_status; r.n = s_raw.samples;
                        memcpy(r.payload, &cp, sizeof(cp));
                        rec_push(&r);
                    }
                }
            } else if (s_have_latest && !stalled_noted && (t - s_latest_t) * 1000.0 > (double)s_timeout_ms) {
                stalled_noted = 1;
                rec_note(t, "stall: no new physics sample for timeout_ms");
            }
            /* The frame clock: one decision per 10 ms tick, right after the poll. */
            if (t >= ac_clock_next_s(&s_clock)) {
                uint64_t k;
                if (ac_clock_take(&s_clock, t, &k)) { if (!s_raw_emit) emit_tick(k, t); else s_clock.empty++; }
            }
            LeaveCriticalSection(&s_lock);
        } else {
            /* No page: the clock keeps ticking (all ticks empty) so frame indices stay on wall time. */
            EnterCriticalSection(&s_lock);
            if (t >= ac_clock_next_s(&s_clock)) { uint64_t k; if (ac_clock_take(&s_clock, t, &k)) s_clock.empty++; }
            LeaveCriticalSection(&s_lock);
        }
        if (t >= next_line) {
            EnterCriticalSection(&s_lock);
            status_line(t);
            LeaveCriticalSection(&s_lock);
            next_line = t + STATUS_LINE_S;
        }
        /* Wait 1 ms, or less when the next tick is sooner (never under 0.2 ms). */
        wait_s = ac_clock_next_s(&s_clock) - now_s();
        if (wait_s > 0.001) wait_s = 0.001;
        if (wait_s < 0.0002) wait_s = 0.0002;
        if (timer) {
            LARGE_INTEGER due; due.QuadPart = -(LONGLONG)(wait_s * 1e7);
            if (SetWaitableTimer(timer, &due, 0, NULL, NULL, FALSE)) { WaitForSingleObject(timer, 50); continue; }
        }
        Sleep(1);
    }
    if (timer) CloseHandle(timer);
    shm_close();
    EnterCriticalSection(&s_lock);
    s_shm_open = 0;
    LeaveCriticalSection(&s_lock);
    return 0;
}

/* ── Parameters ───────────────────────────────────────────────────── */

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
    { "timeout_ms", "Stall Timeout (ms)", "No new physics sample for this long = stall. Output then fades to zero",
      STEWART_PARAM_INT, 250.0f, 20.0f, 5000.0f, NULL },
    { "fade_ms", "Stall Fade (ms)", "Length of the smooth fade to zero on a stall, and of the blend back in",
      STEWART_PARAM_INT, 500.0f, 50.0f, 5000.0f, NULL },
    { "raw_emit", "Every Raw Sample", "Build 44 fixed-tick profiles: send each new physics packet (~333/s) instead of one per 10 ms frame",
      STEWART_PARAM_BOOL, 0.0f, 0.0f, 1.0f, NULL },
    AXIS_PARAMS("surge", "Surge", PAD_SURGE_CH, PAD_SURGE_MIN, PAD_SURGE_MAX, PAD_SURGE_LIM),
    AXIS_PARAMS("sway", "Sway", PAD_SWAY_CH, PAD_SWAY_MIN, PAD_SWAY_MAX, PAD_SWAY_LIM),
    AXIS_PARAMS("heave", "Heave", PAD_HEAVE_CH, PAD_HEAVE_MIN, PAD_HEAVE_MAX, PAD_HEAVE_LIM),
    AXIS_PARAMS("roll", "Roll", PAD_ROLL_CH, PAD_ROLL_MIN, PAD_ROLL_MAX, PAD_ROLL_LIM),
    AXIS_PARAMS("pitch", "Pitch", PAD_PITCH_CH, PAD_PITCH_MIN, PAD_PITCH_MAX, PAD_PITCH_LIM),
    AXIS_PARAMS("yaw", "Yaw", PAD_YAW_CH, PAD_YAW_MIN, PAD_YAW_MAX, PAD_YAW_LIM),
};

static const StewartPluginInfo s_info = {
    STEWART_PLUGIN_API_VERSION,
    "AC Raw SHM",
    "Stewart Platform Project",
    "1.0.0",
    "Assetto Corsa physics shared memory at its full raw rate; one newest sample per "
    "10 ms frame to the app. Raw body-frame values as signed percent (asymmetric min/max). No cueing.",
    0,
    6,
    { NULL, NULL, NULL, NULL, NULL, NULL },
    sizeof(s_params) / sizeof(s_params[0]),
    s_params
};

/* ── Entry points ─────────────────────────────────────────────────── */

STEWART_EXPORT const StewartPluginInfo* stewart_plugin_info(void) { return &s_info; }
/* Build 43: the game this plugin feeds (plugin_game.h): its profile key and the tag of every sample. */
static const StewartGameInfo s_game = { sizeof(StewartGameInfo), STEWART_GAME_ASSETTO_CORSA, 0, "assetto_corsa", "Assetto Corsa" };
STEWART_EXPORT const StewartGameInfo* stewart_plugin_game(void) { return &s_game; }

static void stop_reader(void) {
    if (s_thread) {
        s_thread_stop = 1;
        WaitForSingleObject(s_thread, INFINITE);   /* re-checks the flag every <= 1 ms */
        CloseHandle(s_thread);
        s_thread = NULL;
    }
}

STEWART_EXPORT int stewart_plugin_init(float sample_rate) {
    const char* pre = getenv("STEWART_AC_SHM_PREFIX");
    double t;
    (void)sample_rate;
    if (!s_lock_ready) { InitializeCriticalSection(&s_lock); InitializeCriticalSection(&s_rec_lock); s_lock_ready = 1; }
    stop_reader();
    rec_close();
    snprintf(s_prefix, sizeof(s_prefix), "%s", (pre && *pre) ? pre : "Local\\acpmf_");
    plugin_handover_reset(&s_handover);
    memset(s_held_pct, 0, sizeof(s_held_pct)); memset(s_held_raw, 0, sizeof(s_held_raw));
    s_last_process_s = 0.0; s_state = 0; s_age_ms = -1.0; s_gain = 0.0;
    t = now_s();
    EnterCriticalSection(&s_lock);
    memset(&s_latest, 0, sizeof(s_latest));
    s_have_latest = 0; s_latest_t = 0.0; s_status = -1; s_icurtime = 0;
    ac_raw_reset(&s_raw); ac_raw_reset(&s_emit);
    ac_clock_reset(&s_clock, t);
    s_emitted_raw_n = 0; s_last_emit_t = 0.0; s_pid_back_at_emit = 0;
    s_shm_open = 0; s_opens = 0;
    plugin_ring_reset(&s_ring); s_ring_on = 0; s_seq = 0; s_resync_next = 1; s_settled = 0;
    s_car[0] = s_track[0] = s_acver[0] = 0;
    LeaveCriticalSection(&s_lock);
    rec_open();
    s_thread_stop = 0;
    s_thread = CreateThread(NULL, 0, reader_thread, NULL, 0, NULL);
    if (!s_thread) { rec_close(); return -1; }
    s_active = 1;
    printf("[AC] init: pages %s{physics,graphics,static}, frame 10 ms, timeout %d ms\n", s_prefix, s_timeout_ms); fflush(stdout);
    return 0;   /* AC not running is not an error: the reader opens the page when it appears */
}

STEWART_EXPORT int stewart_plugin_process(StewartPluginContext* ctx) {
    AcPhysics p;
    AcMotion m;
    double t, dt, age = -1.0, hold = 1.0;
    int have = 0, alive, i, settled, open;
    if (!s_lock_ready) return -1;
    EnterCriticalSection(&s_lock);
    t = now_s();
    if (s_have_latest) { p = s_latest; have = 1; age = t - s_latest_t; if (age < 0.0) age = 0.0; }
    open = s_shm_open;
    LeaveCriticalSection(&s_lock);
    dt = (s_last_process_s > 0.0) ? (t - s_last_process_s) : 0.0;
    if (dt < 0.0) dt = 0.0;
    if (dt > 0.1) dt = 0.1;
    s_last_process_s = t;
    alive = have && age * 1000.0 <= (double)s_timeout_ms;
    if (have) {
        ac_to_motion(&p, NULL, &m);
        ac_scale_axes(&m, s_axis_ch, s_axis_min, s_axis_max, s_axis_inv, s_held_pct, s_held_raw);
    }
    s_gain = plugin_handover_step(&s_handover, alive, s_held_pct, dt, (double)s_fade_ms * 0.001, ctx->output, &hold);
    for (i = 0; i < 6; i++) ctx->raw_input[i] = (float)(s_held_raw[i] * hold);
    settled = alive && s_handover.live && s_handover.u >= 1.0;
    EnterCriticalSection(&s_lock);
    s_settled = settled;
    LeaveCriticalSection(&s_lock);
    s_age_ms = have ? age * 1000.0 : -1.0;
    s_state = !open ? 3 : !have ? 0 : alive ? 1 : 2;
    return 0;
}

/* perf41 (plugin_stream.h): the host's auto-reset event, SetEvent after every sample queued for stream_read; NULL: none.
 * The host owns the handle for its whole life, so a SetEvent racing a NULL here is still on a valid handle. */
STEWART_EXPORT void stewart_plugin_stream_notify(void* event) {
    s_notify = event;
}

STEWART_EXPORT void stewart_plugin_shutdown(void) {
    s_notify = NULL;
    s_active = 0;
    stop_reader();
    rec_close();
    plugin_handover_reset(&s_handover);
    memset(s_held_pct, 0, sizeof(s_held_pct)); memset(s_held_raw, 0, sizeof(s_held_raw));
    if (s_lock_ready) {
        EnterCriticalSection(&s_lock);
        plugin_ring_flush(&s_ring); s_ring_on = 0; s_settled = 0; s_have_latest = 0;
        LeaveCriticalSection(&s_lock);
    }
    printf("[AC] shutdown\n"); fflush(stdout);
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
    /* Build 44: every new physics sample (a fixed-tick profile), not one per 10 ms frame. */
    if (strcmp(name, "raw_emit") == 0) { if (s_lock_ready) EnterCriticalSection(&s_lock); s_raw_emit = value >= 0.5f; if (s_lock_ready) LeaveCriticalSection(&s_lock); return; }
    if ((ax = axis_index(name, &suffix)) < 0) return;
    /* The reader scales every frame with these tables: change them under the lock. */
    if (s_lock_ready) EnterCriticalSection(&s_lock);
    if      (strcmp(suffix, "ch") == 0)  s_axis_ch[ax]  = (int)value;
    else if (strcmp(suffix, "min") == 0) s_axis_min[ax] = value;
    else if (strcmp(suffix, "max") == 0) s_axis_max[ax] = value;
    else if (strcmp(suffix, "inv") == 0) s_axis_inv[ax] = value;
    if (s_lock_ready) LeaveCriticalSection(&s_lock);
}

/* ── Toolbar + stats ──────────────────────────────────────────────── */

static char s_tb_label[4][96];
static StewartToolbarItem s_tb_items[4] = {
    { "ac_state", s_tb_label[0], STEWART_TOOLBAR_BUTTON, 0, NULL, 0, 0.0f },
    { "ac_rate",  s_tb_label[1], STEWART_TOOLBAR_BUTTON, 0, NULL, 0, 0.0f },
    { "ac_age",   s_tb_label[2], STEWART_TOOLBAR_BUTTON, 0, NULL, 0, 0.0f },
    { "ac_gaps",  s_tb_label[3], STEWART_TOOLBAR_BUTTON, 0, NULL, 0, 0.0f },
};
static const char* s_state_txt[4] = { "WAITING", "LIVE", "STALLED", "NO_SHM" };

STEWART_EXPORT StewartToolbarItem* stewart_plugin_get_toolbar(int* out_count) {
    double raw_hz = 0, fr_hz = 0, gmax = 0; uint64_t g50 = 0, skips = 0;
    if (s_lock_ready) {
        double t;
        EnterCriticalSection(&s_lock);
        t = now_s();
        raw_hz = ac_raw_rate(&s_raw, t, 1.0); fr_hz = ac_raw_rate(&s_emit, t, 1.0);
        gmax = s_raw.gap_max_ms; g50 = s_raw.gaps_over_50ms; skips = s_raw.pid_skips;
        LeaveCriticalSection(&s_lock);
    }
    snprintf(s_tb_label[0], sizeof(s_tb_label[0]), "AC %s", s_state_txt[(unsigned)s_state < 4 ? s_state : 0]);
    snprintf(s_tb_label[1], sizeof(s_tb_label[1]), "raw %.0f/s frames %.0f/s", raw_hz, fr_hz);
    if (s_age_ms < 0.0) snprintf(s_tb_label[2], sizeof(s_tb_label[2]), "age --");
    else                snprintf(s_tb_label[2], sizeof(s_tb_label[2]), "age %.0f ms", s_age_ms);
    snprintf(s_tb_label[3], sizeof(s_tb_label[3]), "gap max %.0f ms >=50 %llu skips %llu", gmax,
             (unsigned long long)g50, (unsigned long long)skips);
    if (out_count) *out_count = 4;
    return s_tb_items;
}

STEWART_EXPORT void stewart_plugin_toolbar_action(const char* id, int value) {
    (void)id; (void)value;   /* counters are kept for the run's record: no reset from the UI */
}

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
    static char car[80], track[80], acver[40];
    StewartStatItem it[48];
    int n = 0, i;
    double t, raw_hz = 0, fr_hz = 0;
    AcRawStats r; AcFrameClock c;
    uint64_t pushed = 0, overruns = 0, pending = 0, seq = 0, opens = 0;
    int on = 0, settled = 0, status = -1, shm = 0, icur = 0;
    if (item_size < (int)sizeof(StewartStatItem)) return -1;
    memset(&r, 0, sizeof(r)); memset(&c, 0, sizeof(c));
    if (s_lock_ready) {
        EnterCriticalSection(&s_lock);
        t = now_s();
        raw_hz = ac_raw_rate(&s_raw, t, 1.0); fr_hz = ac_raw_rate(&s_emit, t, 1.0);
        r = s_raw; c = s_clock;
        pushed = s_ring.pushed; overruns = s_ring.overruns; pending = s_ring.count; seq = s_seq;
        on = s_ring_on; settled = s_settled; status = s_status; shm = s_shm_open; opens = s_opens; icur = s_icurtime;
        memcpy(car, s_car, sizeof(car)); memcpy(track, s_track, sizeof(track)); memcpy(acver, s_acver, sizeof(acver));
        LeaveCriticalSection(&s_lock);
    }
#define STAT(nm, v) do { it[n].name = nm; it[n].value = (double)(v); it[n].text = NULL; n++; } while (0)
    STAT("state", s_state);
    it[0].text = s_state_txt[(unsigned)s_state < 4 ? s_state : 0];
    STAT("rx_total", r.samples);              /* raw physics samples (new, consistent) */
    STAT("accepted", c.emitted);              /* frames handed to the app            */
    STAT("arrival_hz", raw_hz);               /* raw rate, last 1 s (MEASURED)        */
    STAT("source_hz", fr_hz);                 /* frame rate handed over, last 1 s     */
    STAT("age_ms", s_age_ms);
    STAT("gain", s_gain);
    STAT("raw_gap_max_ms", r.gap_max_ms);
    STAT("raw_gaps_over_20ms", r.gaps_over_20ms);
    STAT("raw_gaps_over_50ms", r.gaps_over_50ms);
    STAT("pid_skips", r.pid_skips);
    STAT("pid_back", r.pid_back);
    STAT("torn", r.torn);
    STAT("bad_value", r.bad_value);
    STAT("poll_gap_max_ms", r.poll_gap_max_ms);
    STAT("ticks", c.ticks);
    STAT("ticks_empty", c.empty);
    STAT("ticks_missed", c.missed);
    STAT("tick_late_max_ms", c.late_max_ms);
    STAT("ac_status", status);
    STAT("ac_icurrenttime_ms", icur);
    STAT("shm_open", shm);
    STAT("shm_opens", opens);
    STAT("car", 0); it[n - 1].text = car;
    STAT("track", 0); it[n - 1].text = track;
    STAT("ac_version", 0); it[n - 1].text = acver;
    STAT("rec_on", s_rec_ring != NULL);
    STAT("rec_written", s_rec_written);
    STAT("rec_dropped", s_rec_dropped);
    STAT("rec_errors", s_rec_errors);
    STAT("port", 0);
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
