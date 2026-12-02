/*
 * ir_shm.h - iRacing telemetry memory map: layout, variable lookup by name, the consistent-row rule and the
 * conversion to the app's body-frame channels (the SAME contract, channel numbers and scaler as the Assetto
 * Corsa plugin: ac_shm.h). No Windows dependency: unit tested by tests/test_iracing.c.
 *
 * WHERE THE LAYOUT COMES FROM. The structures below are written here from the publicly described memory layout
 * (docs/IRACING.md, Sources: pyirsdk, the iracing-telem crate, the goirsdk variable list) and checked against a
 * real dump of the live map (teamjorge/ibt .testing/live_test_file.ibt: ver 2, tickRate 60, 323 vars, 3 buffers).
 * No file of iRacing's SDK (irsdk_defines.h, irsdk_utils.cpp) is copied: its licence could not be verified.
 *
 *   map   "Local\IRSDKMemMapFileName"  (1164 KiB in the dump)       event "Local\IRSDKDataValidEvent"
 *   header (112 bytes at 0), little endian, all int32:
 *     0 ver  4 status (bit 0 = connected)  8 tickRate  12 sessionInfoUpdate  16 sessionInfoLen  20 sessionInfoOffset
 *    24 numVars  28 varHeaderOffset  32 numBuf (<= 4)  36 bufLen  40 pad[2]
 *    48 varBuf[4] of { tickCount, bufOffset, pad[2] } (16 bytes each)
 *   disk files (.ibt) only: a 32-byte sub header at 112 (sessionStartDate i64, start/end time f64, lapCount,
 *     recordCount), rows at varBuf[0].bufOffset + i * bufLen.
 *   var header (144 bytes): type, offset (in the row), count, countAsTime (u8) + 3 pad, name[32], desc[64], unit[32]
 *   types: 0 char 1 bool 2 int 3 bitfield 4 float 5 double (1 1 4 4 4 8 bytes)
 *
 * CONSISTENT ROW. iRacing writes the rows round robin and sets a row's tickCount after writing it. The newest
 * row is the one with the highest tickCount. Copy it, then read its tickCount again: unchanged = the copy is
 * whole; changed = the writer lapped onto it during the copy (torn): discard, retry once with the newest.
 *
 * AXES. iRacing reports the car in its own frame, X forward, Y left, Z up (right handed). Accelerations INCLUDE
 * gravity (VertAccel is about +9.8 m/s^2 parked). The plugin's contract (ac_shm.h) is
 *     surge G + = speeding up   sway G + = accelerating right   heave G + = accelerating up
 *     roll + = right side down  pitch + = nose up   yaw rate + = nose turns left   (rad, rad/s)
 * so the default table is: surge = +LongAccel/g, sway = -LatAccel/g, heave = +VertAccel/g - 1 (gravity mode 0),
 * roll = +Roll, pitch = -Pitch, roll rate = +RollRate, pitch rate = -PitchRate, yaw rate = +YawRate.
 * Status of each sign: docs/IRACING.md "Axis signs" (some MEASURED from a real iRacing file, the rest from the
 * right-handed X-forward/Y-left/Z-up frame and NOT verified until tools/iracing/ir_axis_check.py has run on an
 * .ibt the owner records). The plugin's *_inv parameters flip any axis without a rebuild.
 */
#ifndef IR_SHM_H
#define IR_SHM_H

#include "ac_shm.h"      /* AcMotion, AC_CH_*, ac_scale_axes: the one contract for every game plugin */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IR_MAP_NAME       "Local\\IRSDKMemMapFileName"
#define IR_EVENT_NAME      "Local\\IRSDKDataValidEvent"
#define IR_BROADCAST_MSG   "IRSDK_BROADCASTMSG"     /* not used: this plugin only reads */
#define IR_MAP_BYTES_SEEN  (1164u * 1024u)          /* size of the real map in the dump  */
#define IR_MAX_BUFS        4
#define IR_STATUS_CONNECTED 1
#define IR_HEADER_BYTES    112
#define IR_VARHDR_BYTES    144
#define IR_NAME_LEN        32
#define IR_G               9.80665

enum { IR_T_CHAR = 0, IR_T_BOOL = 1, IR_T_INT = 2, IR_T_BITFIELD = 3, IR_T_FLOAT = 4, IR_T_DOUBLE = 5 };

#pragma pack(push, 4)
typedef struct { int32_t tickCount, bufOffset, pad[2]; } IrVarBuf;
typedef struct {
    int32_t ver, status, tickRate, sessionInfoUpdate, sessionInfoLen, sessionInfoOffset;
    int32_t numVars, varHeaderOffset, numBuf, bufLen, pad[2];
    IrVarBuf varBuf[IR_MAX_BUFS];
} IrHeader;
typedef struct {
    int32_t type, offset, count;
    uint8_t countAsTime, pad[3];
    char    name[32], desc[64], unit[32];
} IrVarHeader;
#pragma pack(pop)
#pragma pack(push, 4)
typedef struct {
    int64_t sessionStartDate;
    double  sessionStartTime, sessionEndTime;
    int32_t sessionLapCount, sessionRecordCount;
} IrDiskSubHeader;
#pragma pack(pop)

typedef char ir_header_is_112[(sizeof(IrHeader) == IR_HEADER_BYTES) ? 1 : -1];
typedef char ir_varheader_is_144[(sizeof(IrVarHeader) == IR_VARHDR_BYTES) ? 1 : -1];
typedef char ir_subheader_is_32[(sizeof(IrDiskSubHeader) == 32) ? 1 : -1];

static int ir_type_size(int32_t t) {
    switch (t) {
        case IR_T_CHAR: case IR_T_BOOL: return 1;
        case IR_T_INT: case IR_T_BITFIELD: case IR_T_FLOAT: return 4;
        case IR_T_DOUBLE: return 8;
        default: return 0;
    }
}

/* ── The variables the plugin reads ─────────────────────────────────────────────────────── */

enum {
    IR_V_IS_ON_TRACK, IR_V_IS_ON_TRACK_CAR, IR_V_IS_IN_GARAGE, IR_V_IS_REPLAY,
    IR_V_SESSION_TIME, IR_V_SESSION_NUM, IR_V_SESSION_FLAGS,
    IR_V_SPEED, IR_V_RPM, IR_V_GEAR,
    IR_V_LONG_ACCEL, IR_V_LAT_ACCEL, IR_V_VERT_ACCEL,
    IR_V_ROLL, IR_V_PITCH, IR_V_YAW,
    IR_V_ROLL_RATE, IR_V_PITCH_RATE, IR_V_YAW_RATE,
    IR_V_VEL_X, IR_V_VEL_Y, IR_V_VEL_Z,
    IR_V_LONG_ACCEL_ST, IR_V_LAT_ACCEL_ST, IR_V_VERT_ACCEL_ST,
    IR_V_ROLL_RATE_ST, IR_V_PITCH_RATE_ST, IR_V_YAW_RATE_ST,
    IR_V_COUNT
};

static const char* const IR_VAR_NAMES[IR_V_COUNT] = {
    "IsOnTrack", "IsOnTrackCar", "IsInGarage", "IsReplayPlaying",
    "SessionTime", "SessionNum", "SessionFlags",
    "Speed", "RPM", "Gear",
    "LongAccel", "LatAccel", "VertAccel",
    "Roll", "Pitch", "Yaw",
    "RollRate", "PitchRate", "YawRate",
    "VelocityX", "VelocityY", "VelocityZ",
    "LongAccel_ST", "LatAccel_ST", "VertAccel_ST",
    "RollRate_ST", "PitchRate_ST", "YawRate_ST",
};

/* The variables a motion axis needs (reported when missing; the axis then reads 0). */
static const int IR_MOTION_VARS[] = { IR_V_LONG_ACCEL, IR_V_LAT_ACCEL, IR_V_VERT_ACCEL, IR_V_ROLL, IR_V_PITCH,
                                      IR_V_ROLL_RATE, IR_V_PITCH_RATE, IR_V_YAW_RATE, IR_V_SPEED };
#define IR_MOTION_VAR_N ((int)(sizeof(IR_MOTION_VARS) / sizeof(IR_MOTION_VARS[0])))

typedef struct { int32_t offset, type, count; int found; } IrVarRef;

typedef struct {
    IrVarRef v[IR_V_COUNT];
    int      found;              /* variables found                                         */
    int      motion_missing;     /* motion variables missing (IR_MOTION_VARS)               */
    int      st_ok;              /* all six _ST arrays present with count >= 2              */
    int32_t  st_count;           /* sub-samples per row in the _ST arrays (6 at 360/60 Hz)  */
    char     missing[256];       /* names of missing motion / gate variables, comma separated */
} IrVars;

/* Resolve every variable by name. `map` is the whole view, `map_bytes` its size: every offset is bounds checked
 * against it and against bufLen. Returns 0 when the header is unusable (then nothing may be read). */
static int ir_resolve(const unsigned char* map, size_t map_bytes, const IrHeader* h, IrVars* out) {
    int i, k;
    size_t vh_end;
    memset(out, 0, sizeof(*out));
    if (map_bytes < IR_HEADER_BYTES || h->numVars <= 0 || h->numVars > 100000 || h->varHeaderOffset < IR_HEADER_BYTES ||
        h->bufLen <= 0 || h->numBuf < 1 || h->numBuf > IR_MAX_BUFS) return 0;
    vh_end = (size_t)h->varHeaderOffset + (size_t)h->numVars * IR_VARHDR_BYTES;
    if (vh_end > map_bytes) return 0;
    for (k = 0; k < h->numBuf; k++)
        if (h->varBuf[k].bufOffset < IR_HEADER_BYTES || (size_t)h->varBuf[k].bufOffset + (size_t)h->bufLen > map_bytes) return 0;
    for (i = 0; i < h->numVars; i++) {
        IrVarHeader vh;
        memcpy(&vh, map + h->varHeaderOffset + (size_t)i * IR_VARHDR_BYTES, sizeof(vh));
        vh.name[IR_NAME_LEN - 1] = 0;
        for (k = 0; k < IR_V_COUNT; k++) {
            int sz = ir_type_size(vh.type);
            if (out->v[k].found || strcmp(vh.name, IR_VAR_NAMES[k]) != 0) continue;
            if (sz == 0 || vh.count < 1 || vh.offset < 0 || (int64_t)vh.offset + (int64_t)sz * vh.count > h->bufLen) break;
            out->v[k].offset = vh.offset; out->v[k].type = vh.type; out->v[k].count = vh.count; out->v[k].found = 1;
            out->found++;
            break;
        }
    }
    out->st_ok = 1; out->st_count = 0;
    for (k = IR_V_LONG_ACCEL_ST; k <= IR_V_YAW_RATE_ST; k++) {
        if (!out->v[k].found || out->v[k].count < 2) { out->st_ok = 0; break; }
        if (out->st_count == 0 || out->v[k].count < out->st_count) out->st_count = out->v[k].count;
    }
    if (!out->st_ok) out->st_count = 0;
    for (i = 0; i < IR_MOTION_VAR_N; i++) {
        int k2 = IR_MOTION_VARS[i];
        if (k2 == IR_V_SPEED && (out->v[IR_V_VEL_X].found)) continue;     /* speed falls back on |velocity| */
        if (!out->v[k2].found) {
            size_t n = strlen(out->missing);
            out->motion_missing++;
            snprintf(out->missing + n, sizeof(out->missing) - n, "%s%s", n ? "," : "", IR_VAR_NAMES[k2]);
        }
    }
    if (!out->v[IR_V_IS_ON_TRACK].found && !out->v[IR_V_IS_ON_TRACK_CAR].found) {
        size_t n = strlen(out->missing);
        snprintf(out->missing + n, sizeof(out->missing) - n, "%sIsOnTrack", n ? "," : "");
    }
    return 1;
}

/* Element `idx` of a variable as a double (idx clamped to the array; a missing variable reads `dflt`). */
static double ir_get(const unsigned char* row, const IrVarRef* r, int idx, double dflt) {
    const unsigned char* p;
    if (!r->found) return dflt;
    if (idx < 0) idx = 0;
    if (idx >= r->count) idx = r->count - 1;
    p = row + r->offset + (size_t)idx * (size_t)ir_type_size(r->type);
    switch (r->type) {
        case IR_T_CHAR: case IR_T_BOOL: return (double)*p;
        case IR_T_INT: { int32_t v; memcpy(&v, p, 4); return (double)v; }
        case IR_T_BITFIELD: { uint32_t v; memcpy(&v, p, 4); return (double)v; }
        case IR_T_FLOAT: { float v; memcpy(&v, p, 4); return (double)v; }
        case IR_T_DOUBLE: { double v; memcpy(&v, p, 8); return v; }
        default: return dflt;
    }
}
/* The newest element of a (possibly array) variable: the live map in the dump carries LongAccel, LatAccel,
 * VertAccel, the rates and the velocities as float[6] (disk files: float[1]). Which element is newest is NOT
 * documented; the last one is taken (docs/IRACING.md, unverified item). */
static double ir_get_last(const unsigned char* row, const IrVarRef* r, double dflt) {
    return ir_get(row, r, r->found ? r->count - 1 : 0, dflt);
}

/* ── Is the car driving? ─────────────────────────────────────────────────────────────────── */

enum { IR_GATE_LIVE = 0, IR_GATE_NOT_ON_TRACK = 1, IR_GATE_REPLAY = 2, IR_GATE_GARAGE = 3 };
static const char* const IR_GATE_TXT[4] = { "on track", "not on track", "replay", "garage" };

/* LIVE only with the player in the car on track, no replay playing, not in the garage. A gate variable that is
 * missing does not block (IsOnTrack falls back on IsOnTrackCar). */
static int ir_gate(const unsigned char* row, const IrVars* v) {
    double on;
    if (ir_get(row, &v->v[IR_V_IS_REPLAY], 0, 0.0) != 0.0) return IR_GATE_REPLAY;
    if (ir_get(row, &v->v[IR_V_IS_IN_GARAGE], 0, 0.0) != 0.0) return IR_GATE_GARAGE;
    on = v->v[IR_V_IS_ON_TRACK].found ? ir_get(row, &v->v[IR_V_IS_ON_TRACK], 0, 1.0)
                                      : ir_get(row, &v->v[IR_V_IS_ON_TRACK_CAR], 0, 1.0);
    return on != 0.0 ? IR_GATE_LIVE : IR_GATE_NOT_ON_TRACK;
}

/* ── Axis signs (contract value = sign x iRacing value) ──────────────────────────────────── */

typedef struct {
    float surge_from_long, sway_from_lat, heave_from_vert;
    float roll_from_roll, pitch_from_pitch, yaw_rate_from_yaw_rate;
    float roll_rate_from_roll_rate, pitch_rate_from_pitch_rate;
} IrSigns;

/* X forward, Y left, Z up. MEASURED from a real file (docs/IRACING.md): surge (+1), heave (+1 with gravity in),
 * pitch (-1, through gravity on a parked car), roll relative to sway. Frame-derived, NOT measured: sway -1 (Y left),
 * yaw rate +1, roll rate +1, pitch rate -1. */
static const IrSigns IR_SIGNS_DEFAULT = { 1, -1, 1, 1, -1, 1, 1, -1 };

/* Gravity handling (accelerations include gravity):
 *   0 = remove the static 1 g from heave only (surge and sway keep the gravity share of a slope or bank: what the
 *       driver's body feels; robust to an orientation sign error)
 *   1 = remove gravity in the car frame using roll and pitch (the kinematic acceleration of the car)        */
#define IR_GRAV_HEAVE_1G   0
#define IR_GRAV_FULL       1
/* Build 44: remove only the vertical share g cos(p) cos(r) from heave; surge / sway keep the slope's shares sin p and
 * -cos p sin r (felt through tilt coordination: reduce the roll / pitch angle gains so the bank is not felt twice). */
#define IR_GRAV_VERT       2

/* One motion sample from a row. sub < 0: the 60 Hz values (newest element of each variable). sub >= 0: sub-sample
 * `sub` of the _ST arrays (360 Hz) for the accelerations and rates; roll, pitch and speed have no _ST variable and
 * take the row's value. Returns 0 when a value is not finite or absurd (the row is then not used). */
/* Build 44: the same with the row's Roll and Pitch replaced by rp[0] / rp[1] (iRacing's own units and signs, rad), for
 * rate mode 2 where they are interpolated to a sub-sample's instant. rp NULL: the row's values (ir_row_to_motion). */
static int ir_row_to_motion_rp(const unsigned char* row, const IrVars* v, const IrSigns* s, int grav_mode, int sub,
                               const double* rp, AcMotion* m);
static int ir_row_to_motion(const unsigned char* row, const IrVars* v, const IrSigns* s, int grav_mode, int sub,
                            AcMotion* m) {
    return ir_row_to_motion_rp(row, v, s, grav_mode, sub, NULL, m);
}
static int ir_row_to_motion_rp(const unsigned char* row, const IrVars* v, const IrSigns* s, int grav_mode, int sub,
                               const double* rp, AcMotion* m) {
    const IrSigns* g = s ? s : &IR_SIGNS_DEFAULT;
    double lon, lat, ver, rr, pr, yr, roll, pitch, spd;
    if (sub >= 0 && v->st_ok) {
        lon = ir_get(row, &v->v[IR_V_LONG_ACCEL_ST], sub, 0.0);
        lat = ir_get(row, &v->v[IR_V_LAT_ACCEL_ST], sub, 0.0);
        ver = ir_get(row, &v->v[IR_V_VERT_ACCEL_ST], sub, IR_G);
        rr  = ir_get(row, &v->v[IR_V_ROLL_RATE_ST], sub, 0.0);
        pr  = ir_get(row, &v->v[IR_V_PITCH_RATE_ST], sub, 0.0);
        yr  = ir_get(row, &v->v[IR_V_YAW_RATE_ST], sub, 0.0);
    } else {
        lon = ir_get_last(row, &v->v[IR_V_LONG_ACCEL], 0.0);
        lat = ir_get_last(row, &v->v[IR_V_LAT_ACCEL], 0.0);
        ver = ir_get_last(row, &v->v[IR_V_VERT_ACCEL], IR_G);   /* missing: reads 1 g, so heave reads 0 */
        rr  = ir_get_last(row, &v->v[IR_V_ROLL_RATE], 0.0);
        pr  = ir_get_last(row, &v->v[IR_V_PITCH_RATE], 0.0);
        yr  = ir_get_last(row, &v->v[IR_V_YAW_RATE], 0.0);
    }
    roll  = rp ? rp[0] : ir_get_last(row, &v->v[IR_V_ROLL], 0.0);
    pitch = rp ? rp[1] : ir_get_last(row, &v->v[IR_V_PITCH], 0.0);
    if (v->v[IR_V_SPEED].found) spd = ir_get_last(row, &v->v[IR_V_SPEED], 0.0);
    else {
        double vx = ir_get_last(row, &v->v[IR_V_VEL_X], 0.0), vy = ir_get_last(row, &v->v[IR_V_VEL_Y], 0.0),
               vz = ir_get_last(row, &v->v[IR_V_VEL_Z], 0.0);
        spd = sqrt(vx * vx + vy * vy + vz * vz);
    }
    {
        const double vals[9] = { lon, lat, ver, rr, pr, yr, roll, pitch, spd };
        int i;
        for (i = 0; i < 9; i++) if (!(vals[i] == vals[i]) || vals[i] > 1e6 || vals[i] < -1e6) return 0;
    }
    m->roll       = g->roll_from_roll * roll;
    m->pitch      = g->pitch_from_pitch * pitch;
    m->roll_rate  = g->roll_rate_from_roll_rate * rr;
    m->pitch_rate = g->pitch_rate_from_pitch_rate * pr;
    m->yaw_rate   = g->yaw_rate_from_yaw_rate * yr;
    m->speed      = spd;
    /* Contract-frame specific force in g (gravity included), then the chosen gravity removal. */
    m->surge_g = g->surge_from_long * lon / IR_G;
    m->sway_g  = g->sway_from_lat * lat / IR_G;
    m->heave_g = g->heave_from_vert * ver / IR_G;
    if (grav_mode == IR_GRAV_FULL) {
        /* World up seen from the car (contract frame: forward, right, up) with pitch nose-up p and roll
         * right-side-down r: forward sin p, right -cos p sin r, up cos p cos r. Specific force = a + g * up. */
        double p = m->pitch, r = m->roll;
        m->surge_g -= sin(p);
        m->sway_g  += cos(p) * sin(r);
        m->heave_g -= cos(p) * cos(r);
    } else if (grav_mode == IR_GRAV_VERT) {
        m->heave_g -= cos(m->pitch) * cos(m->roll);
    } else {
        m->heave_g -= 1.0;
    }
    return 1;
}

/* ── The newest row and the copy rule ────────────────────────────────────────────────────── */

/* Index of the row with the highest tickCount (numBuf already validated by ir_resolve). */
static int ir_latest_buf(const IrHeader* h) {
    int i, best = 0;
    for (i = 1; i < h->numBuf && i < IR_MAX_BUFS; i++)
        if (h->varBuf[i].tickCount > h->varBuf[best].tickCount) best = i;
    return best;
}

/* Copy the newest row into `dst` (bufLen bytes). `hdr` points at the LIVE header (volatile: re-read).
 * `between` (tests only; NULL in use) runs between the copy and the re-check, as a writer lapping would.
 * Returns 1 and the row's tick, 0 when two tries were both torn (torn counted), -1 when nothing is newer than
 * `last_tick` (have_last set). */
typedef void (*IrBetweenFn)(void* ctx);
static int ir_copy_newest(const volatile unsigned char* map, int32_t num_buf, int32_t buf_len, unsigned char* dst,
                          int have_last, int32_t last_tick, int32_t* tick_out, uint64_t* torn,
                          IrBetweenFn between, void* between_ctx) {
    const volatile IrHeader* hdr = (const volatile IrHeader*)map;
    int attempt;
    for (attempt = 0; attempt < 2; attempt++) {
        int i, best = 0;
        int32_t t0, t1, off;
        for (i = 1; i < num_buf && i < IR_MAX_BUFS; i++)
            if (hdr->varBuf[i].tickCount > hdr->varBuf[best].tickCount) best = i;
        t0 = hdr->varBuf[best].tickCount;
        if (have_last && t0 == last_tick) return -1;
        off = hdr->varBuf[best].bufOffset;
        memcpy(dst, (const void*)(map + off), (size_t)buf_len);
        if (between) between(between_ctx);
        t1 = hdr->varBuf[best].tickCount;
        if (t1 == t0 && hdr->varBuf[best].bufOffset == off) { *tick_out = t0; return 1; }
        (*torn)++;
    }
    return 0;
}

/* ── Source time of the rows (the app's FrameIndex makes 10 ms frame numbers from it) ────── *
 * 60 Hz mode: every new row is one sample at t_src_us = (tick - base) x 1e6 / tickRate (16 667 us steps at 60):
 *   the app's frame index steps by 1 or 2 and the board's cue stage interpolates the index it skips.
 * 360 Hz mode (_ST): sub-sample j of the row at tick T lies at T - (n-1-j)/(n x tickRate) s; each sub-sample is put
 *   on the 10 ms grid (step = round(t / 10 ms)) and the NEWEST sub-sample of each new step is handed over with
 *   t_src_us = step x 10000, so the app gets one frame per 10 ms: 100 frames/s from 360 Hz, in bursts of 1 or 2 per
 *   iRacing tick. The order inside the _ST arrays (element 0 oldest) is NOT documented (docs/IRACING.md).          */

static uint64_t ir_tick_us(int64_t ticks_since_base, int32_t tick_rate) {
    if (tick_rate <= 0) tick_rate = 60;
    if (ticks_since_base < 0) ticks_since_base = 0;
    return (uint64_t)(((double)ticks_since_base * 1e6) / (double)tick_rate + 0.5);
}

/* Time of sub-sample j (0..n-1) of the row whose own time is t_row_us. */
static int64_t ir_sub_us(uint64_t t_row_us, int j, int n, int32_t tick_rate) {
    double dt_sub = 1e6 / ((double)(tick_rate > 0 ? tick_rate : 60) * (double)(n > 0 ? n : 1));
    return (int64_t)t_row_us - (int64_t)((double)(n - 1 - j) * dt_sub + 0.5);
}

static int64_t ir_grid_step(int64_t t_us) {
    return (t_us >= 0) ? (t_us + 5000) / 10000 : -((-t_us + 5000) / 10000);
}

#ifdef __cplusplus
}
#endif

#endif /* IR_SHM_H */
