/*
 * test_iracing.c - the built plugin_iracing.dll against a FAKE iRacing in this process: the real map and event
 * names (Local\IRSDKMemMapFileName, Local\IRSDKDataValidEvent), a generated header, var headers and three rotating
 * rows written the way iRacing writes them (oldest row first, its tickCount set after the data), then the event.
 * The plugin is driven through its exports exactly as the host calls them. No game, no app, no rig, no port.
 *
 *   test_iracing <plugin_iracing.dll> [--live-dump FILE] [--ibt FILE]
 *
 * Refuses to run (exit 77 = skipped) when a real iRacing map already exists on this PC.
 * --live-dump: a dump of the REAL live map (teamjorge/ibt .testing/live_test_file.ibt) is loaded into the fake map:
 *   the plugin must resolve its 323 variables and see the replay; then the row is patched to "on track" with known
 *   accelerations in the float[6] arrays and the plugin must read them.
 * --ibt: a REAL .ibt disk file is replayed row by row through the fake map; every sample is checked against the
 *   file's own values with the conversion written out here independently of ir_shm.h.
 */
#include "plugin_api.h"
#include "plugin_stream.h"
#include "ir_shm.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define WIN32_LEAN_AND_MEAN
#include <windows.h>

/* ── tiny check framework ─────────────────────────────────────────────────────────────────── */
static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) g_pass++; else { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define APPROX(a, b, tol) (fabs((double)(a) - (double)(b)) <= (tol))

/* ── the plugin through its exports ──────────────────────────────────────────────────────── */
typedef const StewartPluginInfo* (*InfoFn)(void);
typedef void (*SetHookFn)(IrBetweenFn, void*);
static InfoFn P_info; static StewartPluginInitFn P_init; static StewartPluginProcessFn P_process;
static StewartPluginShutdownFn P_shutdown; static StewartPluginSetParamFn P_set; static StewartPluginStreamReadFn P_read;
static StewartPluginGetStatsFn P_stats; static SetHookFn P_hook;

static double stat(const char* name, const char** text) {
    StewartStatItem it[64];
    int n = P_stats(it, 64, sizeof(StewartStatItem)), i;
    for (i = 0; i < n && i < 64; i++)
        if (strcmp(it[i].name, name) == 0) { if (text) *text = it[i].text; return it[i].value; }
    if (text) *text = NULL;
    return -12345.0;
}
static int wait_stat_above(const char* name, double v, int ms) {
    int i;
    for (i = 0; i < ms; i++) { if (stat(name, NULL) > v) return 1; Sleep(1); }
    return 0;
}
static int wait_stat_eq(const char* name, double v, int ms) {
    int i;
    for (i = 0; i < ms; i++) { if (stat(name, NULL) == v) return 1; Sleep(1); }
    return 0;
}

#define MAXS 256
static StewartStreamSample g_s[MAXS];
static int read_all(void) { StewartStreamInfo inf; return P_read(g_s, MAXS, sizeof(StewartStreamSample), &inf, sizeof(inf)); }

/* ── the fake iRacing ────────────────────────────────────────────────────────────────────── */
typedef struct { const char* name; int type, count; } FVar;
#define FMAX_VARS 96
typedef struct {
    HANDLE map, ev;
    unsigned char* base;
    size_t bytes;
    int nvars; FVar vars[FMAX_VARS]; int off[FMAX_VARS];
    int buf_len, num_buf;
    int32_t tick;
} Fake;

typedef struct {
    int on_track, on_track_car, garage, replay;
    double session_time; int session_num; uint32_t flags;
    float speed, rpm; int gear;
    float lon, lat, ver, roll, pitch, yaw, rr, pr, yr, vx, vy, vz;
    float st[6][6];   /* [lon lat ver rr pr yr][sub] */
} Truth;

static const char* ST_NAMES[6] = { "LongAccel_ST", "LatAccel_ST", "VertAccel_ST", "RollRate_ST", "PitchRate_ST", "YawRate_ST" };

/* The standard set: like the real map (the motion arrays as count `base_count`: 1 in disk files, 6 in the dump). */
static int std_vars(FVar* v, int base_count, int with_st, int fillers, const char* drop1, const char* drop2) {
    static char fill_names[32][16];
    int n = 0, i;
    const FVar all[] = {
        { "SessionTime", IR_T_DOUBLE, 1 }, { "SessionTick", IR_T_INT, 1 }, { "SessionNum", IR_T_INT, 1 },
        { "SessionFlags", IR_T_BITFIELD, 1 }, { "IsOnTrack", IR_T_BOOL, 1 }, { "IsReplayPlaying", IR_T_BOOL, 1 },
        { "Speed", IR_T_FLOAT, 1 }, { "RPM", IR_T_FLOAT, 1 }, { "Gear", IR_T_INT, 1 },
        { "Yaw", IR_T_FLOAT, 1 }, { "Pitch", IR_T_FLOAT, 1 }, { "Roll", IR_T_FLOAT, 1 },
        { "IsOnTrackCar", IR_T_BOOL, 1 }, { "IsInGarage", IR_T_BOOL, 1 },
        { "VelocityZ", IR_T_FLOAT, 0 }, { "VelocityY", IR_T_FLOAT, 0 }, { "VelocityX", IR_T_FLOAT, 0 },
        { "YawRate", IR_T_FLOAT, 0 }, { "PitchRate", IR_T_FLOAT, 0 }, { "RollRate", IR_T_FLOAT, 0 },
        { "VertAccel", IR_T_FLOAT, 0 }, { "LatAccel", IR_T_FLOAT, 0 }, { "LongAccel", IR_T_FLOAT, 0 },
    };
    for (i = 0; i < (int)(sizeof(all) / sizeof(all[0])); i++) {
        if ((drop1 && strcmp(all[i].name, drop1) == 0) || (drop2 && strcmp(all[i].name, drop2) == 0)) continue;
        v[n] = all[i];
        if (v[n].count == 0) v[n].count = base_count;
        n++;
    }
    if (with_st) for (i = 0; i < 6; i++) { v[n].name = ST_NAMES[i]; v[n].type = IR_T_FLOAT; v[n].count = 6; n++; }
    for (i = 0; i < fillers && i < 32; i++) {
        snprintf(fill_names[i], sizeof(fill_names[i]), "Filler%02d", i);
        v[n].name = fill_names[i]; v[n].type = (i % 3 == 0) ? IR_T_DOUBLE : IR_T_FLOAT; v[n].count = 1 + (i % 4); n++;
    }
    return n;
}

static void fake_close(Fake* f) {
    if (f->base) UnmapViewOfFile(f->base);
    if (f->map) CloseHandle(f->map);
    if (f->ev) CloseHandle(f->ev);
    memset(f, 0, sizeof(*f));
}

static int fake_create(Fake* f, int manual_reset_event) {
    memset(f, 0, sizeof(*f));
    f->bytes = IR_MAP_BYTES_SEEN;
    f->map = CreateFileMappingA(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE, 0, (DWORD)f->bytes, IR_MAP_NAME);
    if (!f->map) return 0;
    if (GetLastError() == ERROR_ALREADY_EXISTS) { CloseHandle(f->map); f->map = NULL; return -1; }
    f->base = (unsigned char*)MapViewOfFile(f->map, FILE_MAP_ALL_ACCESS, 0, 0, 0);
    f->ev = CreateEventA(NULL, manual_reset_event ? TRUE : FALSE, FALSE, IR_EVENT_NAME);
    return f->base && f->ev ? 1 : 0;
}

/* Lay out the header, var headers and three rows (session string at 112 like the real map). */
static void fake_layout(Fake* f, const FVar* vars, int n, int session_update, int status) {
    IrHeader h;
    int i, at = 0, vh_off = IR_HEADER_BYTES + 4096, data_off;
    memset(f->base, 0, f->bytes);
    f->nvars = n;
    for (i = 0; i < n; i++) { f->vars[i] = vars[i]; f->off[i] = at; at += ir_type_size(vars[i].type) * vars[i].count; }
    f->buf_len = (at + 15) & ~15;
    f->num_buf = 3;
    data_off = (vh_off + n * IR_VARHDR_BYTES + 0xFFF) & ~0xFFF;
    memset(&h, 0, sizeof(h));
    h.ver = 2; h.status = status; h.tickRate = 60; h.sessionInfoUpdate = session_update;
    h.sessionInfoLen = 4096; h.sessionInfoOffset = IR_HEADER_BYTES;
    h.numVars = n; h.varHeaderOffset = vh_off; h.numBuf = 3; h.bufLen = f->buf_len;
    for (i = 0; i < 3; i++) { h.varBuf[i].tickCount = 0; h.varBuf[i].bufOffset = data_off + i * ((f->buf_len + 0xFFF) & ~0xFFF); }
    memcpy(f->base + IR_HEADER_BYTES, "---\nWeekendInfo:\n TrackName: fake\n...\n", 40);
    for (i = 0; i < n; i++) {
        IrVarHeader vh;
        memset(&vh, 0, sizeof(vh));
        vh.type = vars[i].type; vh.offset = f->off[i]; vh.count = vars[i].count;
        strncpy(vh.name, vars[i].name, sizeof(vh.name) - 1);
        memcpy(f->base + vh_off + i * IR_VARHDR_BYTES, &vh, sizeof(vh));
    }
    memcpy(f->base, &h, sizeof(h));
}

static IrHeader* fh(Fake* f) { return (IrHeader*)f->base; }

static void put(unsigned char* row, const FVar* v, int off, int idx, double val) {
    unsigned char* p = row + off + idx * ir_type_size(v->type);
    switch (v->type) {
        case IR_T_BOOL: case IR_T_CHAR: *p = (unsigned char)(val != 0.0); break;
        case IR_T_INT: { int32_t x = (int32_t)val; memcpy(p, &x, 4); } break;
        case IR_T_BITFIELD: { uint32_t x = (uint32_t)val; memcpy(p, &x, 4); } break;
        case IR_T_FLOAT: { float x = (float)val; memcpy(p, &x, 4); } break;
        case IR_T_DOUBLE: memcpy(p, &val, 8); break;
    }
}

static void fill_row(Fake* f, unsigned char* row, const Truth* t) {
    int i, j;
    for (i = 0; i < f->nvars; i++) {
        const FVar* v = &f->vars[i];
        const char* n = v->name;
        double s = 0.0; int st = -1;
        if (!strcmp(n, "SessionTime")) s = t->session_time;
        else if (!strcmp(n, "SessionTick")) s = f->tick;
        else if (!strcmp(n, "SessionNum")) s = t->session_num;
        else if (!strcmp(n, "SessionFlags")) s = t->flags;
        else if (!strcmp(n, "IsOnTrack")) s = t->on_track;
        else if (!strcmp(n, "IsOnTrackCar")) s = t->on_track_car;
        else if (!strcmp(n, "IsInGarage")) s = t->garage;
        else if (!strcmp(n, "IsReplayPlaying")) s = t->replay;
        else if (!strcmp(n, "Speed")) s = t->speed;
        else if (!strcmp(n, "RPM")) s = t->rpm;
        else if (!strcmp(n, "Gear")) s = t->gear;
        else if (!strcmp(n, "LongAccel")) s = t->lon;
        else if (!strcmp(n, "LatAccel")) s = t->lat;
        else if (!strcmp(n, "VertAccel")) s = t->ver;
        else if (!strcmp(n, "Roll")) s = t->roll;
        else if (!strcmp(n, "Pitch")) s = t->pitch;
        else if (!strcmp(n, "Yaw")) s = t->yaw;
        else if (!strcmp(n, "RollRate")) s = t->rr;
        else if (!strcmp(n, "PitchRate")) s = t->pr;
        else if (!strcmp(n, "YawRate")) s = t->yr;
        else if (!strcmp(n, "VelocityX")) s = t->vx;
        else if (!strcmp(n, "VelocityY")) s = t->vy;
        else if (!strcmp(n, "VelocityZ")) s = t->vz;
        else { for (j = 0; j < 6; j++) if (!strcmp(n, ST_NAMES[j])) st = j; if (st < 0) s = 1234.5; }
        for (j = 0; j < v->count; j++) {
            /* An array of a 60 Hz variable (the dump's float[6]): older elements hold a decoy, the LAST the value. */
            double val = st >= 0 ? t->st[st][j] : (j == v->count - 1 ? s : (v->count > 1 ? -777.0 : s));
            put(row, v, f->off[i], j, val);
        }
    }
}

/* Write one tick the way iRacing does: into the OLDEST row, then that row's tickCount, then the event. */
static void fake_tick(Fake* f, const Truth* t) {
    IrHeader* h = fh(f);
    int i, old = 0;
    for (i = 1; i < h->numBuf; i++) if (h->varBuf[i].tickCount < h->varBuf[old].tickCount) old = i;
    f->tick++;
    fill_row(f, f->base + h->varBuf[old].bufOffset, t);
    MemoryBarrier();
    h->varBuf[old].tickCount = f->tick;
    SetEvent(f->ev);
}

static Truth truth_at(int k) {
    Truth t;
    int a, j;
    memset(&t, 0, sizeof(t));
    t.on_track = 1; t.on_track_car = 1;
    t.session_time = 100.0 + k / 60.0; t.session_num = 2; t.flags = 0x4;
    t.speed = 30.0f + 0.1f * k; t.rpm = 6000.0f + k; t.gear = 3;
    t.lon = 4.0f + 0.01f * k;      /* speeding up ~0.41 g                     */
    t.lat = 6.0f - 0.02f * k;      /* + = LEFT in iRacing: sway (right +) negative */
    t.ver = 11.0f + 0.005f * k;    /* gravity included: heave ~ +0.12 g        */
    t.roll = 0.03f + 0.0005f * k;  /* + = right side down                     */
    t.pitch = 0.02f + 0.0003f * k; /* + = nose DOWN in iRacing                 */
    t.yaw = 1.0f; t.rr = 0.2f; t.pr = 0.15f; t.yr = 0.5f + 0.001f * k;
    t.vx = 30.0f; t.vy = 0.5f; t.vz = 0.1f;
    for (a = 0; a < 6; a++) for (j = 0; j < 6; j++) t.st[a][j] = (float)(a + 1) * 0.1f + 0.01f * (float)j + 0.001f * (float)(k % 7);
    return t;
}

/* Expected contract values (written out independently of ir_shm.h). */
static void expect(const Truth* t, int grav_full, double out[9]) {
    const double g = 9.80665;
    double surge = t->lon / g, sway = -t->lat / g, heave = t->ver / g, roll = t->roll, pitch = -t->pitch;
    if (grav_full) { surge -= sin(pitch); sway += cos(pitch) * sin(roll); heave -= cos(pitch) * cos(roll); }
    else heave -= 1.0;
    out[0] = surge; out[1] = sway; out[2] = heave; out[3] = roll; out[4] = pitch; out[5] = t->yr;
    out[6] = t->rr; out[7] = -t->pr; out[8] = t->speed;
}

static Fake F;
static double g_last_rx = 0;

/* One tick; wait until the plugin has read it. */
static int tick_sync(const Truth* t) {
    double rx = stat("rx_total", NULL);
    fake_tick(&F, t);
    return wait_stat_above("rx_total", rx, 2000);
}

/* A new layout the way iRacing changes session: var headers rewritten, rows keep their tick counts, then
 * sessionInfoUpdate. Waits until the plugin has resolved it (and read the stale row that goes with it). */
static int relayout(const FVar* v, int nv, int session_update) {
    int32_t ticks[3]; int j;
    double res = stat("resolves", NULL);
    for (j = 0; j < 3; j++) ticks[j] = fh(&F)->varBuf[j].tickCount;
    fake_layout(&F, v, nv, session_update, IR_STATUS_CONNECTED);
    for (j = 0; j < 3; j++) fh(&F)->varBuf[j].tickCount = ticks[j];
    j = wait_stat_above("resolves", res, 2000);
    Sleep(50);
    read_all();
    return j;
}

static void set_defaults(void) {
    P_set("surge_ch", AC_CH_SURGE_G); P_set("sway_ch", AC_CH_SWAY_G); P_set("heave_ch", AC_CH_HEAVE_G);
    P_set("roll_ch", AC_CH_ROLL); P_set("pitch_ch", AC_CH_PITCH); P_set("yaw_ch", AC_CH_YAW_RATE);
    P_set("sway_inv", 0); P_set("grav_mode", 0); P_set("rate_mode", 0);
}

static double proc_cpu_s(void) {
    FILETIME c, e, k, u;
    GetProcessTimes(GetCurrentProcess(), &c, &e, &k, &u);
    return ((double)(((uint64_t)k.dwHighDateTime << 32) | k.dwLowDateTime) +
            (double)(((uint64_t)u.dwHighDateTime << 32) | u.dwLowDateTime)) * 1e-7;
}

/* process() at ~200 Hz for `ms` of wall time (Sleep granularity is coarse: time it, do not count it). */
static void run_process(StewartPluginContext* ctx, int ms) {
    ULONGLONG end = GetTickCount64() + (ULONGLONG)ms;
    do { memset(ctx, 0, sizeof(*ctx)); P_process(ctx); Sleep(5); } while (GetTickCount64() < end);
    memset(ctx, 0, sizeof(*ctx)); P_process(ctx);
}

static void dump_stats(const char* where) {
    static const char* names[] = { "state", "gate", "connected", "map_open", "opens", "closes", "resolves", "rx_total",
                                   "rows_live", "rows_gated", "rows_frozen", "torn", "age_ms", "gain" };
    int i;
    printf("  stats at %s:", where);
    for (i = 0; i < (int)(sizeof(names) / sizeof(names[0])); i++) printf(" %s=%g", names[i], stat(names[i], NULL));
    printf("\n");
}

/* Torn-copy hook: the writer "laps" onto the row being copied. */
static int g_hook_calls = 0, g_hook_mode = 0;
static void hook_lap(void* ctx) {
    IrHeader* h = fh(&F);
    int i, newest = 0;
    (void)ctx;
    g_hook_calls++;
    if (g_hook_mode == 1 && g_hook_calls > 1) return;          /* only the first copy is torn */
    for (i = 1; i < h->numBuf; i++) if (h->varBuf[i].tickCount > h->varBuf[newest].tickCount) newest = i;
    { Truth t = truth_at(500 + g_hook_calls); F.tick++; fill_row(&F, F.base + h->varBuf[newest].bufOffset, &t);
      h->varBuf[newest].tickCount = F.tick; }
}

static long file_bytes(const char* path, unsigned char** out) {
    FILE* fp = fopen(path, "rb");
    long n;
    if (!fp) return -1;
    fseek(fp, 0, SEEK_END); n = ftell(fp); fseek(fp, 0, SEEK_SET);
    *out = (unsigned char*)malloc((size_t)n);
    if (fread(*out, 1, (size_t)n, fp) != (size_t)n) { fclose(fp); free(*out); return -1; }
    fclose(fp);
    return n;
}

int main(int argc, char** argv) {
    HMODULE dll;
    StewartPluginContext ctx;
    const char* live_dump = NULL; const char* ibt_path = NULL;
    int i, n, k, rc;
    double e[9];
    if (argc < 2) { printf("usage: test_iracing <plugin_iracing.dll> [--live-dump FILE] [--ibt FILE]\n"); return 2; }
    for (i = 2; i + 1 < argc; i++) {
        if (!strcmp(argv[i], "--live-dump")) live_dump = argv[++i];
        else if (!strcmp(argv[i], "--ibt")) ibt_path = argv[++i];
    }
    { HANDLE real = OpenFileMappingA(FILE_MAP_READ, FALSE, IR_MAP_NAME);
      if (real) { CloseHandle(real); printf("SKIP: a real iRacing memory map exists on this PC; not touching it\n"); return 77; } }
    SetPriorityClass(GetCurrentProcess(), BELOW_NORMAL_PRIORITY_CLASS);
    dll = LoadLibraryA(argv[1]);
    if (!dll) { printf("cannot load %s\n", argv[1]); return 2; }
    P_info = (InfoFn)GetProcAddress(dll, STEWART_SYM_INFO);
    P_init = (StewartPluginInitFn)GetProcAddress(dll, STEWART_SYM_INIT);
    P_process = (StewartPluginProcessFn)GetProcAddress(dll, STEWART_SYM_PROCESS);
    P_shutdown = (StewartPluginShutdownFn)GetProcAddress(dll, STEWART_SYM_SHUTDOWN);
    P_set = (StewartPluginSetParamFn)GetProcAddress(dll, STEWART_SYM_SET_PARAM);
    P_read = (StewartPluginStreamReadFn)GetProcAddress(dll, STEWART_SYM_STREAM_READ);
    P_stats = (StewartPluginGetStatsFn)GetProcAddress(dll, STEWART_SYM_GET_STATS);
    P_hook = (SetHookFn)GetProcAddress(dll, "stewart_iracing_test_set_copy_hook");
    if (!P_info || !P_init || !P_process || !P_shutdown || !P_set || !P_read || !P_stats || !P_hook) { printf("missing export\n"); return 2; }
    CHECK(P_info()->api_version == STEWART_PLUGIN_API_VERSION && P_info()->axis_count == 6, "plugin info");
    printf("plugin: %s %s\n", P_info()->name, P_info()->version);

    /* ── 0. unit: ir_resolve refuses a broken header ─────────────────────────────────────── */
    {
        static unsigned char buf[4096];
        IrHeader h; IrVars v;
        memset(&h, 0, sizeof(h));
        h.numVars = 1; h.varHeaderOffset = 112; h.numBuf = 9; h.bufLen = 16;
        CHECK(!ir_resolve(buf, sizeof(buf), &h, &v), "numBuf 9 refused");
        h.numBuf = 1; h.varBuf[0].bufOffset = 4090;
        CHECK(!ir_resolve(buf, sizeof(buf), &h, &v), "row past the map refused");
        h.varBuf[0].bufOffset = 1024; h.numVars = 100;
        CHECK(!ir_resolve(buf, sizeof(buf), &h, &v), "var headers past the map refused");
    }

    /* ── 1. no iRacing ───────────────────────────────────────────────────────────────────── */
    P_set("fade_ms", 50); P_set("timeout_ms", 250); P_set("lost_ms", 300);
    rc = P_init(100.0f);
    CHECK(rc == 0, "init without iRacing returns 0");
    read_all();   /* the host's stream reader is on from here */
    {
        double c0 = proc_cpu_s();
        Sleep(1000);
        run_process(&ctx, 20);
        CHECK(proc_cpu_s() - c0 < 0.15, "idle without iRacing: CPU %.3f s in 1 s", proc_cpu_s() - c0);
    }
    CHECK(stat("state", NULL) == 0 && stat("map_open", NULL) == 0, "state NO_SIM without a map");
    CHECK(ctx.output[0] == 0.0f, "no output without iRacing");

    /* Sections 2-4 were written for the fixed 1 g gravity mode; the default since build 44 (full removal) is checked in 4b. */
    P_set("grav_mode", 0);
    /* ── 2. iRacing appears, car on track: values, signs, units, timing ─────────────────── */
    {
        FVar v[FMAX_VARS];
        int nv = std_vars(v, 1, 1, 8, NULL, NULL);
        rc = fake_create(&F, 0);
        if (rc == -1) { printf("SKIP: real map appeared\n"); return 77; }
        CHECK(rc == 1, "fake map created");
        fake_layout(&F, v, nv, 1, IR_STATUS_CONNECTED);
    }
    CHECK(wait_stat_eq("connected", 1, 3000) || (fake_tick(&F, &(Truth){0}), wait_stat_eq("connected", 1, 3000)),
          "plugin connects to the fake map");
    read_all();
    for (k = 0; k < 20; k++) { Truth t = truth_at(k); CHECK(tick_sync(&t), "tick %d read", k); }
    n = read_all();
    CHECK(n == 20, "20 ticks -> 20 samples (got %d)", n);
    if (n == 20) {
        CHECK(g_s[0].flags & STEWART_STREAM_RESYNC, "first sample RESYNC");
        for (k = 0; k < n; k++) {
            Truth t = truth_at(k);
            expect(&t, 0, e);
            CHECK(g_s[k].flags & STEWART_STREAM_SRC_TIME, "SRC_TIME");
            CHECK(APPROX(g_s[k].raw_input[0], e[0], 1e-5), "surge G k=%d %.6f vs %.6f", k, g_s[k].raw_input[0], e[0]);
            CHECK(APPROX(g_s[k].raw_input[1], e[1], 1e-5), "sway G k=%d %.6f vs %.6f", k, g_s[k].raw_input[1], e[1]);
            CHECK(APPROX(g_s[k].raw_input[2], e[2], 1e-5), "heave G k=%d %.6f vs %.6f", k, g_s[k].raw_input[2], e[2]);
            CHECK(APPROX(g_s[k].raw_input[3], e[3], 1e-6), "roll k=%d", k);
            CHECK(APPROX(g_s[k].raw_input[4], e[4], 1e-6), "pitch k=%d %.6f vs %.6f", k, g_s[k].raw_input[4], e[4]);
            CHECK(APPROX(g_s[k].raw_input[5], e[5], 1e-6), "yaw rate k=%d", k);
            if (k) {
                CHECK(g_s[k].seq == g_s[k - 1].seq + 1, "seq +1");
                CHECK(g_s[k].t_src_us - g_s[k - 1].t_src_us >= 16666 && g_s[k].t_src_us - g_s[k - 1].t_src_us <= 16667,
                      "t_src_us step %llu", (unsigned long long)(g_s[k].t_src_us - g_s[k - 1].t_src_us));
            }
        }
        /* signs in words: speeding up, accelerating LEFT (iRacing LatAccel +), right side down, nose DOWN (iRacing Pitch +) */
        CHECK(g_s[0].raw_input[0] > 0 && g_s[0].raw_input[1] < 0 && g_s[0].raw_input[3] > 0 && g_s[0].raw_input[4] < 0,
              "signs: surge +, sway - (left), roll + (right down), pitch - (nose down)");
        /* scaling: surge 0.4079 g with max 1.0 -> 40.79 %; sway -0.6118 g with min -1.5 -> -40.79 % */
        CHECK(APPROX(g_s[0].output[0], e[0] * 0 + (4.0 / 9.80665) * 100.0, 1e-3), "surge %% %.4f", g_s[0].output[0]);
        CHECK(APPROX(g_s[0].output[1], -(6.0 / 9.80665) / 1.5 * 100.0, 1e-3), "sway %% %.4f", g_s[0].output[1]);
    }
    /* process(): after the fade the output equals the newest sample */
    {
        Truth t = truth_at(20);
        tick_sync(&t);
        run_process(&ctx, 120);          /* 120 ms < timeout 250 ms: still live on this one row */
        expect(&t, 0, e);
        CHECK(stat("state", NULL) == 1, "state LIVE");
        if (stat("state", NULL) != 1) dump_stats("process");
        CHECK(APPROX(ctx.raw_input[0], e[0], 1e-5) && APPROX(ctx.output[0], e[0] * 100.0, 1e-3), "process surge %.4f", ctx.output[0]);
        read_all();
    }

    /* ── 3. the other channels: roll rate, pitch rate, speed; invert ───────────────────── */
    P_set("roll_ch", AC_CH_ROLL_RATE); P_set("pitch_ch", AC_CH_PITCH_RATE); P_set("yaw_ch", AC_CH_SPEED); P_set("sway_inv", 1);
    { Truth t = truth_at(21); tick_sync(&t); n = read_all(); expect(&t, 0, e);
      CHECK(n == 1, "one sample");
      CHECK(n >= 1 && APPROX(g_s[0].raw_input[3], e[6], 1e-6), "roll rate channel = +RollRate");
      CHECK(n >= 1 && APPROX(g_s[0].raw_input[4], e[7], 1e-6), "pitch rate channel = -PitchRate");
      CHECK(n >= 1 && APPROX(g_s[0].raw_input[5], e[8], 1e-4), "speed channel m/s");
      CHECK(n >= 1 && APPROX(g_s[0].output[1], -e[1] / 1.5 * 100.0 * (e[1] < 0 ? 1 : 1), 1e-3) && g_s[0].output[1] > 0,
            "sway_inv flips the percent (raw stays) %.3f", n >= 1 ? g_s[0].output[1] : 0); }
    set_defaults();

    /* ── 4. gravity mode full ───────────────────────────────────────────────────────────── */
    P_set("grav_mode", 1);
    { Truth t = truth_at(22); t.roll = 0.2f; t.pitch = -0.15f; t.lon = 9.80665f * (float)sin(0.15); t.ver = 9.80665f * (float)(cos(0.15) * cos(0.2));
      t.lat = 9.80665f * (float)(cos(0.15) * sin(0.2));
      tick_sync(&t); n = read_all(); expect(&t, 1, e);
      CHECK(n == 1 && APPROX(g_s[0].raw_input[0], e[0], 1e-5) && APPROX(g_s[0].raw_input[1], e[1], 1e-5) && APPROX(g_s[0].raw_input[2], e[2], 1e-5),
            "full gravity removal formula");
      /* a parked car on that slope: full mode gives ~0 on all three */
      CHECK(n == 1 && APPROX(g_s[0].raw_input[0], 0, 2e-6) && APPROX(g_s[0].raw_input[2], 0, 2e-6),
            "parked on a slope (nose up 0.15 rad, iRacing Pitch -0.15) -> surge %.6f heave %.6f", n ? g_s[0].raw_input[0] : 0, n ? g_s[0].raw_input[2] : 0);
      CHECK(n == 1 && APPROX(g_s[0].raw_input[1], 0, 2e-6), "parked on a bank (iRacing Roll +0.2 with LatAccel +) -> sway %.6f", n ? g_s[0].raw_input[1] : 0); }
    set_defaults();

    /* ── 4b. build 44 / gravity on a banked (31 deg) and a sloped (10 deg) track, car at rest ─────────────────── *
     * The accelerometer of a car at rest reads the reaction to gravity: in iRacing's frame (Pitch + = nose down, LatAccel +
     * = left, Roll + = right side down) LongAccel = g sin(nose-up), LatAccel = g cos(p) sin(roll), VertAccel = g cos p cos r. */
    {
        const double g = 9.80665, D = 3.14159265358979 / 180.0;
        int gi, ok_default = 0;
        for (gi = 0; gi < P_info()->param_count; gi++)
            if (!strcmp(P_info()->params[gi].name, "grav_mode")) ok_default = P_info()->params[gi].default_val == 1.0f && P_info()->params[gi].max_val == 2.0f;
        CHECK(ok_default, "grav_mode default is 1 (full removal), 3 choices");
        static const struct { double roll_deg, nose_up_deg; const char* what; } C[3] = {
            { 31.0, 0.0, "31 deg bank" }, { 0.0, 10.0, "10 deg slope (nose up)" }, { 31.0, -10.0, "31 deg bank + 10 deg nose down" } };
        for (gi = 0; gi < 3; gi++) {
            const double r = C[gi].roll_deg * D, p = C[gi].nose_up_deg * D;
            Truth t = truth_at(30 + gi);
            int m;
            t.roll = (float)r; t.pitch = (float)(-p);
            t.lon = (float)(g * sin(p)); t.lat = (float)(g * cos(p) * sin(r)); t.ver = (float)(g * cos(p) * cos(r));
            for (m = 0; m < 3; m++) {
                P_set("grav_mode", (float)m);
                t.session_time += 0.01;   /* a new row each time (a frozen SessionTime gives no sample) */
                tick_sync(&t); n = read_all();
                if (n != 1) { CHECK(0, "%s mode %d: one sample (got %d) frozen %g gated %g bad %g live %g", C[gi].what, m, n, stat("rows_frozen", NULL), stat("rows_gated", NULL), stat("rows_bad", NULL), stat("rows_live", NULL)); continue; }
                if (m == 1)
                    CHECK(APPROX(g_s[0].raw_input[0], 0, 1e-5) && APPROX(g_s[0].raw_input[1], 0, 1e-5) && APPROX(g_s[0].raw_input[2], 0, 1e-5),
                          "%s, full: ~0 on all three (%.6f %.6f %.6f)", C[gi].what, g_s[0].raw_input[0], g_s[0].raw_input[1], g_s[0].raw_input[2]);
                else if (m == 2)   /* vertical only: surge keeps sin p, sway keeps -cos p sin r (right +), heave 0 */
                    CHECK(APPROX(g_s[0].raw_input[0], sin(p), 1e-5) && APPROX(g_s[0].raw_input[1], -cos(p) * sin(r), 1e-5) && APPROX(g_s[0].raw_input[2], 0, 1e-5),
                          "%s, vertical only: surge %.5f (exp %.5f) sway %.5f (exp %.5f) heave %.6f", C[gi].what, g_s[0].raw_input[0], sin(p),
                          g_s[0].raw_input[1], -cos(p) * sin(r), g_s[0].raw_input[2]);
                else               /* the old fixed 1 g: heave error -(1 - cos r cos p) */
                    CHECK(APPROX(g_s[0].raw_input[2], cos(p) * cos(r) - 1.0, 1e-5),
                          "%s, fixed 1 g: heave %.5f = -(1 - cos r cos p) = %.5f", C[gi].what, g_s[0].raw_input[2], cos(p) * cos(r) - 1.0);
            }
        }
        { Truth t = truth_at(40); t.roll = (float)(31.0 * D); t.pitch = 0; t.lon = 0; t.lat = (float)(g * sin(31.0 * D)); t.ver = (float)(g * cos(31.0 * D));
          P_set("grav_mode", 0); tick_sync(&t); n = read_all();
          CHECK(n == 1 && fabs(g_s[0].raw_input[2] + 0.1428) < 0.001, "31 deg bank, fixed 1 g: the known 0.14 g vertical error (%.4f g)", n ? g_s[0].raw_input[2] : 0); }
    }
    set_defaults();

    /* ── 5. not on track / replay / garage / paused: no samples, the output fades ─────── */
    {
        static const struct { int on, rep, gar; double gate; const char* what; } G[3] = {
            { 0, 0, 0, IR_GATE_NOT_ON_TRACK, "not on track" }, { 1, 1, 0, IR_GATE_REPLAY, "replay" }, { 1, 0, 1, IR_GATE_GARAGE, "garage" } };
        int gi;
        for (gi = 0; gi < 3; gi++) {
            double gated = stat("rows_gated", NULL);
            for (k = 0; k < 10; k++) { Truth t = truth_at(30 + k); t.on_track = G[gi].on; t.replay = G[gi].rep; t.garage = G[gi].gar; tick_sync(&t); }
            n = read_all();
            CHECK(n == 0, "%s: no samples (got %d)", G[gi].what, n);
            CHECK(stat("rows_gated", NULL) == gated + 10, "%s: rows counted as gated", G[gi].what);
            CHECK(stat("gate", NULL) == G[gi].gate, "%s: gate %g", G[gi].what, stat("gate", NULL));
            run_process(&ctx, 120);
            CHECK(stat("state", NULL) == 3 && ctx.output[0] == 0.0f && ctx.output[1] == 0.0f, "%s: WAITING, output faded to 0", G[gi].what);
        }
        /* back on track: the first sample is a RESYNC */
        { Truth t = truth_at(50); tick_sync(&t); n = read_all();
          CHECK(n == 1 && (g_s[0].flags & STEWART_STREAM_RESYNC), "back on track -> RESYNC sample"); }
        /* paused: rows keep coming, SessionTime does not move -> no samples */
        { double fr = stat("rows_frozen", NULL);
          for (k = 0; k < 5; k++) { Truth t = truth_at(50); tick_sync(&t); }
          n = read_all();
          CHECK(n == 0 && stat("rows_frozen", NULL) == fr + 5, "frozen SessionTime: no samples (%d)", n); }
    }

    /* ── 6. session change moves every offset (and the row length) ───────────────────── */
    {
        FVar v[FMAX_VARS], w[FMAX_VARS];
        int nv = std_vars(v, 1, 1, 20, NULL, NULL), j;
        double res = stat("resolves", NULL);
        uint64_t last_src;
        for (j = 0; j < nv; j++) w[j] = v[nv - 1 - j];          /* reversed order: every offset differs */
        { Truth t = truth_at(60); tick_sync(&t); n = read_all(); last_src = n ? g_s[n - 1].t_src_us : 0; }
        CHECK(relayout(w, nv, 2), "re-resolved after the session change");
        for (k = 0; k < 5; k++) { Truth t = truth_at(61 + k); tick_sync(&t); }
        n = read_all();
        CHECK(stat("resolves", NULL) == res + 1, "session change -> one re-resolve (%g)", stat("resolves", NULL) - res);
        CHECK(n == 5, "5 samples after the change (got %d)", n);
        for (k = 0; k < n; k++) {
            Truth t = truth_at(61 + k); expect(&t, 0, e);
            CHECK(APPROX(g_s[k].raw_input[0], e[0], 1e-5) && APPROX(g_s[k].raw_input[1], e[1], 1e-5) && APPROX(g_s[k].raw_input[4], e[4], 1e-6),
                  "values right with the new offsets k=%d", k);
        }
        CHECK(n && g_s[0].t_src_us > last_src, "source time keeps increasing over the change");
    }

    /* ── 7. missing variables degrade (axis 0, named in the stats) ────────────────────── */
    {
        FVar v[FMAX_VARS];
        int nv = std_vars(v, 1, 1, 3, "VertAccel", "YawRate");
        const char* miss = NULL;
        relayout(v, nv, 3);
        for (k = 0; k < 3; k++) { Truth t = truth_at(70 + k); tick_sync(&t); }
        n = read_all();
        stat("missing", &miss);
        CHECK(miss && strstr(miss, "VertAccel") && strstr(miss, "YawRate"), "missing names reported: %s", miss ? miss : "(null)");
        CHECK(stat("motion_missing", NULL) == 2, "two motion variables missing");
        CHECK(n == 3, "still delivers (got %d)", n);
        if (n) { Truth t = truth_at(72); expect(&t, 0, e);
          CHECK(g_s[n - 1].raw_input[2] == 0.0f && g_s[n - 1].raw_input[5] == 0.0f, "missing axes read 0");
          CHECK(APPROX(g_s[n - 1].raw_input[0], e[0], 1e-5) && APPROX(g_s[n - 1].raw_input[3], e[3], 1e-6), "the other axes are right"); }
    }

    /* ── 8. the real map's float[6] arrays for the 60 Hz variables: the last element is read ── */
    {
        FVar v[FMAX_VARS];
        int nv = std_vars(v, 6, 1, 3, NULL, NULL);
        relayout(v, nv, 4);
        { Truth t = truth_at(80); tick_sync(&t); n = read_all(); expect(&t, 0, e);
          CHECK(n == 1 && APPROX(g_s[0].raw_input[0], e[0], 1e-5) && APPROX(g_s[0].raw_input[5], e[5], 1e-6),
                "float[6] LongAccel / YawRate: last element (decoys -777 elsewhere)"); }
    }

    /* ── 9. torn copy: the writer laps onto the row during the copy ───────────────────── */
    {
        FVar v[FMAX_VARS];
        int nv = std_vars(v, 1, 1, 3, NULL, NULL);
        double torn0;
        relayout(v, nv, 5);
        { Truth t = truth_at(90); tick_sync(&t); read_all(); }
        torn0 = stat("torn", NULL);
        g_hook_calls = 0; g_hook_mode = 1; P_hook(hook_lap, NULL);
        { Truth t = truth_at(91); tick_sync(&t); }
        P_hook(NULL, NULL);
        n = read_all();
        CHECK(stat("torn", NULL) == torn0 + 1, "one torn copy counted (%g)", stat("torn", NULL) - torn0);
        { Truth t = truth_at(501); expect(&t, 0, e);   /* the retry took the lapped row, whole */
          CHECK(n == 1 && APPROX(g_s[0].raw_input[0], e[0], 1e-5) && APPROX(g_s[0].raw_input[4], e[4], 1e-6),
                "after a torn copy the retry delivers the newer row, consistent (n=%d)", n); }
        /* torn twice: nothing delivered */
        torn0 = stat("torn", NULL);
        g_hook_calls = 0; g_hook_mode = 2; P_hook(hook_lap, NULL);
        { Truth t = truth_at(92); fake_tick(&F, &t); }
        CHECK(wait_stat_above("torn", torn0 + 1, 2000), "two torn copies counted");
        n = read_all();                    /* before the hook goes: every copy is still torn */
        CHECK(n == 0, "both copies torn: no sample (got %d)", n);
        P_hook(NULL, NULL);
    }

    /* ── 10. 360 Hz mode: _ST arrays onto the 10 ms grid ──────────────────────────────── */
    {
        FVar v[FMAX_VARS];
        int nv = std_vars(v, 1, 1, 3, NULL, NULL), total = 0, bad_step = 0, bad_val = 0;
        uint64_t prev = 0;
        relayout(v, nv, 6);
        P_set("rate_mode", 1);
        { Truth t = truth_at(100); tick_sync(&t); read_all(); }
        for (k = 0; k < 60; k++) {
            Truth t = truth_at(101 + k);
            tick_sync(&t);
            n = read_all();
            for (i = 0; i < n; i++) {
                /* sample i of this tick is one sub-sample: find which by its value (st[0][j] = 0.1 + 0.01 j + ...) */
                double base = 0.1 + 0.001 * ((101 + k) % 7), j = (g_s[i].raw_input[0] * 9.80665 - base) / 0.01;
                if (fabs(j - floor(j + 0.5)) > 1e-3 || j < -0.5 || j > 5.5) bad_val++;
                if (g_s[i].t_src_us % 10000 != 0 || (prev && g_s[i].t_src_us != prev + 10000)) bad_step++;
                /* sway from LatAccel_ST, sign flipped */
                if (!APPROX(g_s[i].raw_input[1], -(0.2 + 0.01 * floor(j + 0.5) + 0.001 * ((101 + k) % 7)) / 9.80665, 1e-5)) bad_val++;
                prev = g_s[i].t_src_us; total++;
            }
        }
        CHECK(total >= 99 && total <= 101, "60 ticks at 360 Hz -> ~100 samples on the 10 ms grid (got %d)", total);
        CHECK(bad_step == 0, "every sample on the next 10 ms step (%d bad)", bad_step);
        CHECK(bad_val == 0, "every sample is one whole sub-sample (%d bad)", bad_val);
        P_set("rate_mode", 0);
    }

    /* ── 10b. build 44, rate mode 2: EVERY _ST sub-sample, in order, at its own time; Roll / Pitch interpolated ──── */
    {
        FVar v[FMAX_VARS];
        int nv = std_vars(v, 1, 1, 3, NULL, NULL), total = 0, bad_order = 0, bad_dt = 0, bad_val = 0, bad_seq = 0, bad_rp = 0, k0 = 200;
        uint64_t prev = 0, prev_seq = 0;
        relayout(v, nv, 7);
        P_set("rate_mode", 2);
        { Truth t = truth_at(k0); tick_sync(&t); n = read_all();
          CHECK(n == 6, "mode 2: the first row gives its 6 sub-samples (got %d)", n);
          for (i = 0; i < n; i++) {   /* no previous row: Roll held at the row's value */
              if (!APPROX(g_s[i].raw_input[3], t.roll, 1e-6)) bad_rp++;
              prev = g_s[i].t_src_us; prev_seq = g_s[i].seq; } }
        for (k = 1; k <= 60; k++) {
            Truth t = truth_at(k0 + k), tp = truth_at(k0 + k - 1);
            tick_sync(&t);
            n = read_all();
            if (n != 6) bad_order++;
            for (i = 0; i < n; i++) {
                const double base = 0.1 + 0.001 * ((k0 + k) % 7), j = (g_s[i].raw_input[0] * 9.80665 - base) / 0.01;
                const uint64_t d = g_s[i].t_src_us - prev;
                if (fabs(j - floor(j + 0.5)) > 1e-3 || (int)floor(j + 0.5) != i) bad_order++;   /* element i, in order */
                if (d < 2777 || d > 2778) bad_dt++;                                               /* 1e6 / 360 us apart  */
                if (g_s[i].seq != prev_seq + 1) bad_seq++;
                if (!APPROX(g_s[i].raw_input[1], -(0.2 + 0.01 * i + 0.001 * ((k0 + k) % 7)) / 9.80665, 1e-5)) bad_val++;
                {   /* Roll at the sub-sample's instant: linear from the previous row (f = (i+1)/6), the last = the row's own */
                    const double f = (double)(i + 1) / 6.0, want = tp.roll + (t.roll - tp.roll) * f;
                    if (!APPROX(g_s[i].raw_input[3], want, 2e-6)) bad_rp++;
                    if (!APPROX(g_s[i].raw_input[4], -(tp.pitch + (t.pitch - tp.pitch) * f), 2e-6)) bad_rp++; }
                prev = g_s[i].t_src_us; prev_seq = g_s[i].seq; total++;
            }
        }
        CHECK(total == 360, "60 rows in mode 2 -> 360 samples (got %d)", total);
        CHECK(bad_order == 0, "every sub-sample, element 0..5 in order, none lost or reordered (%d bad)", bad_order);
        CHECK(bad_dt == 0, "source times 2777/2778 us apart (%d bad)", bad_dt);
        CHECK(bad_seq == 0, "seq +1 each (%d bad)", bad_seq);
        CHECK(bad_val == 0, "values from the sub-sample (%d bad)", bad_val);
        CHECK(bad_rp == 0, "Roll / Pitch interpolated between rows, held at the first (%d bad)", bad_rp);
        CHECK(stat("st_subs", NULL) >= 366 && stat("st_lost", NULL) == 0, "stats st_subs %g st_lost %g", stat("st_subs", NULL), stat("st_lost", NULL));
        {   /* a skipped tick: its 6 sub-samples are lost and counted; the next row's are all delivered */
            Truth t = truth_at(k0 + 62); double lost0 = stat("st_lost", NULL);
            F.tick++;   /* iRacing wrote a row the plugin never saw */
            tick_sync(&t); n = read_all();
            CHECK(n == 6 && stat("st_lost", NULL) == lost0 + 6, "tick skip: 6 sub-samples counted lost (%g), next row whole (%d)", stat("st_lost", NULL) - lost0, n);
        }
        P_set("rate_mode", 0);
    }

    /* ── 11. iRacing exits and starts again (new map, lower tick counter, new layout) ──── */
    {
        FVar v[FMAX_VARS];
        int nv;
        uint64_t last_src;
        double opens0 = stat("opens", NULL);
        { Truth t = truth_at(200); tick_sync(&t); n = read_all(); last_src = n ? g_s[n - 1].t_src_us : 0; }
        fh(&F)->status = 0;                                            /* iRacing shutting down */
        CHECK(wait_stat_eq("connected", 0, 2000), "status 0 -> disconnected");
        run_process(&ctx, 120);
        CHECK(stat("state", NULL) == 0 && ctx.output[0] == 0.0f, "state NO_SIM, output faded to 0");
        CHECK(wait_stat_eq("map_open", 0, 3000), "map closed after lost_ms");
        if (stat("map_open", NULL) != 0) dump_stats("lost");
        fake_close(&F);                                                /* iRacing gone: the map object dies */
        Sleep(300);
        nv = std_vars(v, 6, 1, 11, NULL, NULL);
        rc = fake_create(&F, 0);
        CHECK(rc == 1, "the map was really gone (created new, not reopened)");
        if (rc != 1) { printf("cannot continue without the fake map\n"); P_shutdown(); return 1; }
        fake_layout(&F, v, nv, 1, IR_STATUS_CONNECTED);
        CHECK(wait_stat_above("opens", opens0, 3000), "plugin reopened the new map");
        CHECK(wait_stat_eq("connected", 1, 2000) || (fake_tick(&F, &(Truth){0}), wait_stat_eq("connected", 1, 2000)), "reconnected");
        read_all();
        for (k = 0; k < 3; k++) { Truth t = truth_at(300 + k); tick_sync(&t); }
        n = read_all();
        CHECK(n == 3, "samples after the restart (got %d)", n);
        if (n) { Truth t = truth_at(300); expect(&t, 0, e);
          CHECK(g_s[0].flags & STEWART_STREAM_RESYNC, "first sample after the restart: RESYNC");
          CHECK(g_s[0].t_src_us > last_src, "source time still increases over the restart");
          CHECK(APPROX(g_s[0].raw_input[1], e[1], 1e-5), "values right in the new map"); }
    }

    /* ── 12. a data event left signalled (manual reset, never reset): no spinning ─────── */
    {
        double c0;
        FVar v[FMAX_VARS];
        int nv = std_vars(v, 1, 1, 3, NULL, NULL);
        P_shutdown();
        fake_close(&F);
        rc = fake_create(&F, 1);
        CHECK(rc == 1, "fake map with a manual-reset event");
        if (rc != 1) { printf("cannot continue without the fake map\n"); return 1; }
        fake_layout(&F, v, nv, 1, IR_STATUS_CONNECTED);
        P_init(100.0f); read_all();
        { Truth t = truth_at(400); fake_tick(&F, &t); }                 /* SetEvent and never ResetEvent */
        CHECK(wait_stat_above("rx_total", 0, 3000), "read with the manual event");
        c0 = proc_cpu_s();
        Sleep(1000);
        CHECK(proc_cpu_s() - c0 < 0.15, "event left signalled: CPU %.3f s in 1 s (spurious wakes %g)", proc_cpu_s() - c0, stat("spurious_wakes", NULL));
        { Truth t = truth_at(401); tick_sync(&t); n = read_all(); CHECK(n >= 1, "still delivers"); }
        ResetEvent(F.ev);
        /* idle CPU while connected and iRacing quiet */
        c0 = proc_cpu_s();
        Sleep(1000);
        CHECK(proc_cpu_s() - c0 < 0.1, "connected, no ticks: CPU %.3f s in 1 s", proc_cpu_s() - c0);
    }

    /* ── 13. a dump of the REAL live map (optional) ───────────────────────────────────── */
    if (live_dump) {
        unsigned char* d = NULL;
        long nb = file_bytes(live_dump, &d);
        CHECK(nb > 0 && nb <= (long)F.bytes, "live dump read (%ld bytes)", nb);
        if (nb > 0 && nb <= (long)F.bytes) {
            IrHeader* h; IrVars vars; int best;
            double res = stat("resolves", NULL), gated = stat("rows_gated", NULL);
            memset(F.base, 0, F.bytes);
            memcpy(F.base, d, (size_t)nb);
            h = fh(&F);
            h->sessionInfoUpdate += 100;   /* a new session for the plugin */
            /* a new row: copy of the newest, tick + 1, into the oldest slot */
            {
                int old = 0, j;
                best = ir_latest_buf(h);
                for (j = 1; j < h->numBuf; j++) if (h->varBuf[j].tickCount < h->varBuf[old].tickCount) old = j;
                memcpy(F.base + h->varBuf[old].bufOffset, F.base + h->varBuf[best].bufOffset, (size_t)h->bufLen);
                h->varBuf[old].tickCount = h->varBuf[best].tickCount + 1;
                SetEvent(F.ev);
            }
            CHECK(wait_stat_above("rows_gated", gated, 2000), "real dump: row read and gated");
            CHECK(stat("resolves", NULL) > res, "real dump: resolved");
            CHECK(stat("num_vars", NULL) == h->numVars && stat("vars_found", NULL) >= 26,
                  "real dump: %g vars, %g of ours found", stat("num_vars", NULL), stat("vars_found", NULL));
            CHECK(stat("gate", NULL) == IR_GATE_REPLAY, "real dump: replay seen (gate %g)", stat("gate", NULL));
            CHECK(stat("motion_missing", NULL) == 0 && stat("st_available", NULL) == 1 && stat("st_per_row", NULL) == 6,
                  "real dump: all motion vars, _ST x6");
            /* patch the newest row: on track, no replay, known accelerations in the float[6] arrays */
            ir_resolve(F.base, F.bytes, h, &vars);
            {
                int old = 0, j, q;
                unsigned char* row;
                best = ir_latest_buf(h);
                for (j = 1; j < h->numBuf; j++) if (h->varBuf[j].tickCount < h->varBuf[old].tickCount) old = j;
                row = F.base + h->varBuf[old].bufOffset;
                memcpy(row, F.base + h->varBuf[best].bufOffset, (size_t)h->bufLen);
                row[vars.v[IR_V_IS_REPLAY].offset] = 0;
                row[vars.v[IR_V_IS_ON_TRACK].offset] = 1;
                { double stt; memcpy(&stt, row + vars.v[IR_V_SESSION_TIME].offset, 8); stt += 1.0; memcpy(row + vars.v[IR_V_SESSION_TIME].offset, &stt, 8); }
                for (q = 0; q < vars.v[IR_V_LONG_ACCEL].count; q++) {
                    float a = (q == vars.v[IR_V_LONG_ACCEL].count - 1) ? 4.903325f : 0.0f;
                    memcpy(row + vars.v[IR_V_LONG_ACCEL].offset + 4 * q, &a, 4);
                }
                { float g = 9.80665f; for (q = 0; q < vars.v[IR_V_VERT_ACCEL].count; q++) memcpy(row + vars.v[IR_V_VERT_ACCEL].offset + 4 * q, &g, 4); }
                read_all();
                h->varBuf[old].tickCount = h->varBuf[best].tickCount + 1;
                SetEvent(F.ev);
            }
            Sleep(300);
            n = read_all();
            CHECK(n == 1 && APPROX(g_s[0].raw_input[0], 0.5, 1e-6) && APPROX(g_s[0].raw_input[2], 0.0, 1e-6),
                  "real dump patched on track: LongAccel[last] 4.903 m/s^2 -> surge 0.5 g, heave 0 (n=%d, %.4f)", n, n ? g_s[0].raw_input[0] : 0);
        }
        free(d);
    }

    /* ── 14. replay a REAL .ibt disk file through the fake map (optional) ─────────────── */
    if (ibt_path) {
        unsigned char* d = NULL;
        long nb = file_bytes(ibt_path, &d);
        CHECK(nb > (long)(IR_HEADER_BYTES + sizeof(IrDiskSubHeader)), "ibt read");
        if (nb > (long)(IR_HEADER_BYTES + sizeof(IrDiskSubHeader))) {
            IrHeader dh, *h; IrDiskSubHeader sh; IrVars vars;
            int rec, ok_rows = 0, live_rows = 0, mism = 0, got = 0, j;
            memcpy(&dh, d, sizeof(dh)); memcpy(&sh, d + IR_HEADER_BYTES, sizeof(sh));
            printf("ibt: %d vars, bufLen %d, %d records, tickRate %d\n", dh.numVars, dh.bufLen, sh.sessionRecordCount, dh.tickRate);
            CHECK(ir_resolve(d, (size_t)nb, &dh, &vars) && vars.motion_missing == 0, "ibt: every motion variable present");
            /* fake map: header + var headers copied, three rows after them */
            memset(F.base, 0, F.bytes);
            h = fh(&F);
            *h = dh;
            h->status = IR_STATUS_CONNECTED; h->numBuf = 3; h->sessionInfoUpdate = 777; h->sessionInfoLen = 0; h->sessionInfoOffset = 0;
            h->varHeaderOffset = IR_HEADER_BYTES;
            memcpy(F.base + IR_HEADER_BYTES, d + dh.varHeaderOffset, (size_t)dh.numVars * IR_VARHDR_BYTES);
            for (j = 0; j < 3; j++) { h->varBuf[j].tickCount = 0; h->varBuf[j].bufOffset = 0x40000 + j * 0x10000; }
            read_all();
            for (rec = 0; rec < sh.sessionRecordCount; rec++) {
                const unsigned char* src = d + dh.varBuf[0].bufOffset + (size_t)rec * (size_t)dh.bufLen;
                int old = 0; double rx = stat("rx_total", NULL);
                if ((long)(src - d) + dh.bufLen > nb) break;
                for (j = 1; j < 3; j++) if (h->varBuf[j].tickCount < h->varBuf[old].tickCount) old = j;
                memcpy(F.base + h->varBuf[old].bufOffset, src, (size_t)dh.bufLen);
                h->varBuf[old].tickCount = rec + 1;
                SetEvent(F.ev);
                if (!wait_stat_above("rx_total", rx, 2000)) break;
                ok_rows++;
                n = read_all();
                {   /* independent conversion from the file's own values */
                    float lon, lat, ver, roll, pitch, yr; uint8_t on;
                    memcpy(&on, src + vars.v[IR_V_IS_ON_TRACK].offset, 1);
                    memcpy(&lon, src + vars.v[IR_V_LONG_ACCEL].offset, 4); memcpy(&lat, src + vars.v[IR_V_LAT_ACCEL].offset, 4);
                    memcpy(&ver, src + vars.v[IR_V_VERT_ACCEL].offset, 4); memcpy(&roll, src + vars.v[IR_V_ROLL].offset, 4);
                    memcpy(&pitch, src + vars.v[IR_V_PITCH].offset, 4); memcpy(&yr, src + vars.v[IR_V_YAW_RATE].offset, 4);
                    if (on) live_rows++;
                    for (i = 0; i < n; i++, got++) {
                        if (!APPROX(g_s[i].raw_input[0], lon / 9.80665, 1e-5) || !APPROX(g_s[i].raw_input[1], -lat / 9.80665, 1e-5) ||
                            !APPROX(g_s[i].raw_input[2], ver / 9.80665 - 1.0, 1e-5) || !APPROX(g_s[i].raw_input[3], roll, 1e-6) ||
                            !APPROX(g_s[i].raw_input[4], -pitch, 1e-6) || !APPROX(g_s[i].raw_input[5], yr, 1e-6)) mism++;
                    }
                }
            }
            CHECK(ok_rows == sh.sessionRecordCount, "ibt: every record read (%d of %d)", ok_rows, sh.sessionRecordCount);
            CHECK(got > 0 && mism == 0, "ibt: %d samples (%d on-track rows, frozen ones dropped), %d mismatches", got, live_rows, mism);
        }
        free(d);
    }

    P_shutdown();
    fake_close(&F);
    printf("%s: %d passed, %d failed\n", g_fail ? "FAILED" : "OK", g_pass, g_fail);
    (void)g_last_rx;
    return g_fail ? 1 : 0;
}
