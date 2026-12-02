/*
 * ac_shm.h - Assetto Corsa shared memory: page layout, body-frame channels,
 * the 10 ms frame clock and the raw-rate statistics. No Windows or app
 * dependency: unit tested by tests/test_ac_shm.c.
 *
 * Pages (AC writes them, this plugin only reads):
 *   Local\acpmf_physics   SPageFilePhysics, one update per physics step
 *   Local\acpmf_graphics  SPageFileGraphic, status (OFF/REPLAY/LIVE/PAUSE)
 *   Local\acpmf_static    SPageFileStatic, versions, car and track names
 * Layouts: AC shared memory documentation v1.7 + the 1.10-1.12 additions
 * (the same prefix plugin_assetto_corsa.c uses). Later versions append
 * fields after localVelocity; this plugin maps only the prefix below.
 *
 * SCALING CONTRACT: every axis
 * is a raw physical value in the body frame with this meaning
 *     surge G  + = speeding up          sway G  + = accelerating right
 *     heave G  + = accelerating up      roll    + = right side down (rad)
 *     pitch    + = nose up (rad)        yaw rate + = nose turns left (rad/s)
 * then per axis: invert, asymmetric min/max -> signed percent, clamped to
 * +-100 (ac_scale_asymmetric). The app turns percent into COM:RAW
 * milli-percent with its per-axis sign and gain (r14wire::normalize).
 * No cueing, no filter, no washout here: the ESP is the cue engine.
 *
 * AC's own axes (AcSigns): AC reports accG x/y/z = lateral/vertical/
 * longitudinal and localAngularVel in the car frame. Which sign of each one
 * is "right", "up", "nose up" is NOT trusted from documents: the default
 * table below is a starting point, and tools/ac/ac_axis_check.py measures
 * every sign from the car's own wheel contact points (world frame) while it
 * drives. The runner applies the measured table through the *_inv params.
 */
#ifndef AC_SHM_H
#define AC_SHM_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#pragma pack(push, 4)
typedef struct { float x, y, z; } AcVec3;

typedef struct {
    int32_t packetId;
    float   gas, brake, fuel;
    int32_t gear, rpms;
    float   steerAngle, speedKmh;
    AcVec3  velocity;               /* world frame, m/s                   */
    AcVec3  accG;                   /* x lateral, y vertical, z longitud. */
    float   wheelSlip[4], wheelLoad[4], wheelsPressure[4], wheelAngularSpeed[4];
    float   tyreWear[4], tyreDirtyLevel[4], tyreCoreTemperature[4], camberRAD[4];
    float   suspensionTravel[4];
    float   drs, tc, heading, pitch, roll, cgHeight;
    float   carDamage[5];
    int32_t numberOfTyresOut, pitLimiterOn;
    float   abs_, kersCharge, kersInput;
    int32_t autoShifterOn;
    float   rideHeight[2];
    float   turboBoost, ballast, airDensity, airTemp, roadTemp;
    AcVec3  localAngularVel;
    float   finalFF, performanceMeter;
    int32_t engineBrake, ersRecoveryLevel, ersPowerLevel, ersHeatCharging, ersIsCharging;
    float   kersCurrentKJ;
    int32_t drsAvailable, drsEnabled;
    float   brakeTemp[4];
    float   clutch;
    float   tyreTempI[4], tyreTempM[4], tyreTempO[4];
    int32_t isAIControlled;
    AcVec3  tyreContactPoint[4];    /* world frame, FL FR RL RR           */
    AcVec3  tyreContactNormal[4];
    AcVec3  tyreContactHeading[4];
    float   brakeBias;
    AcVec3  localVelocity;
} AcPhysics;                         /* 580 bytes                          */
#pragma pack(pop)

typedef char ac_physics_is_580_bytes[(sizeof(AcPhysics) == 580) ? 1 : -1];

/* Graphics page: only the fields read here (offsets of SPageFileGraphic). */
#define AC_GFX_OFF_PACKET   0
#define AC_GFX_OFF_STATUS   4
#define AC_GFX_OFF_SESSION  8
#define AC_GFX_OFF_ICURTIME 140
#define AC_GFX_MAP_BYTES    256
#define AC_STATUS_OFF    0
#define AC_STATUS_REPLAY 1
#define AC_STATUS_LIVE   2
#define AC_STATUS_PAUSE  3

/* ── Body-frame motion (raw physical, the contract above) ────────────────────── */

/* +1 / -1 per AC component: body = sign * AC value. */
typedef struct {
    float surge_from_accz;    /* surge G   = s * accG.z           */
    float sway_from_accx;     /* sway G    = s * accG.x           */
    float heave_from_accy;    /* heave G   = s * accG.y           */
    float roll_from_roll;     /* roll rad  = s * roll             */
    float pitch_from_pitch;   /* pitch rad = s * pitch            */
    float yaw_from_angy;      /* yaw rate  = s * localAngularVel.y */
    float roll_rate_from_angz;  /* roll rate  = s * localAngularVel.z */
    float pitch_rate_from_angx; /* pitch rate = s * localAngularVel.x */
} AcSigns;

/* Starting table (READ-FROM-CODE of plugin_assetto_corsa.c: all +1).
 * NOT measured: ac_axis_check.py decides, the runner sets *_inv. */
static const AcSigns AC_SIGNS_DEFAULT = { 1, 1, 1, 1, 1, 1, 1, 1 };

typedef struct {
    double surge_g, sway_g, heave_g;
    double roll, pitch, yaw_rate, roll_rate, pitch_rate;
    double speed;             /* m/s, |velocity|                         */
} AcMotion;

static void ac_to_motion(const AcPhysics* p, const AcSigns* s, AcMotion* m) {
    const AcSigns* g = s ? s : &AC_SIGNS_DEFAULT;
    m->surge_g    = g->surge_from_accz * p->accG.z;
    m->sway_g     = g->sway_from_accx * p->accG.x;
    m->heave_g    = g->heave_from_accy * p->accG.y;
    m->roll       = g->roll_from_roll * p->roll;
    m->pitch      = g->pitch_from_pitch * p->pitch;
    m->yaw_rate   = g->yaw_from_angy * p->localAngularVel.y;
    m->roll_rate  = g->roll_rate_from_angz * p->localAngularVel.z;
    m->pitch_rate = g->pitch_rate_from_angx * p->localAngularVel.x;
    m->speed = sqrt((double)p->velocity.x * p->velocity.x + (double)p->velocity.y * p->velocity.y +
                    (double)p->velocity.z * p->velocity.z);
}

/* Channel numbers 0..8 and 10 (the app's profile channel numbers); 9 (yaw
 * rate from heading) does not exist here and reads 0. */
#include "plugin_axis_defaults.h"   /* build 46b: AC_CH_* and the axis defaults, one table for plugins and profiles */

static double ac_motion_channel(const AcMotion* m, int ch) {
    switch (ch) {
        case AC_CH_SURGE_G:    return m->surge_g;
        case AC_CH_SWAY_G:     return m->sway_g;
        case AC_CH_HEAVE_G:    return m->heave_g;
        case AC_CH_ROLL:       return m->roll;
        case AC_CH_PITCH:      return m->pitch;
        case AC_CH_ROLL_RATE:  return m->roll_rate;
        case AC_CH_PITCH_RATE: return m->pitch_rate;
        case AC_CH_YAW_RATE:   return m->yaw_rate;
        case AC_CH_SPEED:      return m->speed;
        default:               return 0.0;
    }
}

/* The asymmetric scaler (this header stands alone). */
static float ac_scale_asymmetric(float raw, float min_v, float max_v) {
    float pct;
    if (raw < 0.0f) {
        float denom = (min_v < -0.001f) ? min_v : -1.0f;
        pct = (raw / denom) * -100.0f;
    } else {
        float denom = (max_v > 0.001f) ? max_v : 1.0f;
        pct = (raw / denom) * 100.0f;
    }
    if (pct > 100.0f) pct = 100.0f;
    if (pct < -100.0f) pct = -100.0f;
    return pct;
}

static int ac_finite_physics(const AcPhysics* p) {
    const float v[11] = { p->accG.x, p->accG.y, p->accG.z, p->roll, p->pitch, p->heading,
                          p->localAngularVel.x, p->localAngularVel.y, p->localAngularVel.z,
                          p->velocity.x, p->velocity.z };
    int i;
    for (i = 0; i < 11; i++) if (!(v[i] == v[i]) || v[i] > 1e6f || v[i] < -1e6f) return 0;
    return 1;
}

static void ac_scale_axes(const AcMotion* m, const int ch[6], const float min_v[6], const float max_v[6],
                          const float inv[6], float pct_out[6], float raw_out[6]) {
    int i;
    for (i = 0; i < 6; i++) {
        int c = ch[i];
        float raw = 0.0f;
        if (c > AC_CH_NONE && c < AC_CH_COUNT) raw = (float)ac_motion_channel(m, c);
        raw_out[i] = raw;
        if (c <= AC_CH_NONE || c >= AC_CH_COUNT) { pct_out[i] = 0.0f; continue; }
        if (inv[i] != 0.0f) raw = -raw;
        pct_out[i] = ac_scale_asymmetric(raw, min_v[i], max_v[i]);
    }
}

/* ── The 10 ms frame clock (decimation, never invention) ─────────────── *
 * The reader polls the physics page about once a millisecond and keeps
 * only the newest consistent sample. At every frame tick k (t0 + k x 10 ms
 * on the plugin clock) it hands the app the newest sample IF a new one
 * arrived since the last frame; otherwise the frame is empty and nothing is
 * handed over (the app holds as it does for any silent source). A tick that
 * the thread reaches late is taken once, at its own index: the ticks it
 * slept through are counted as missed, never filled. The sample carries
 * t_src_us = k x 10000, so the app's FrameIndex sends it as frame n + k. */

#define AC_FRAME_US 10000u

typedef struct {
    double   t0;              /* plugin clock of tick 0                   */
    int      started;
    uint64_t k_last;          /* index of the last tick taken             */
    uint64_t ticks;           /* ticks taken                              */
    uint64_t emitted;         /* ticks that handed over a sample          */
    uint64_t empty;           /* ticks with no new sample                 */
    uint64_t missed;          /* tick indices slept through (late thread) */
    double   late_max_ms;     /* worst lateness of a taken tick           */
} AcFrameClock;

static void ac_clock_reset(AcFrameClock* c, double t0) {
    memset(c, 0, sizeof(*c));
    c->t0 = t0;
}

/* Time of the next tick to wait for. */
static double ac_clock_next_s(const AcFrameClock* c) {
    uint64_t k = c->started ? c->k_last + 1 : 0;
    return c->t0 + (double)k * (AC_FRAME_US * 1e-6);
}

/* Call when now >= ac_clock_next_s(). Returns 1 and the tick index when a
 * tick is due (the newest one at or before now), else 0. */
static int ac_clock_take(AcFrameClock* c, double now, uint64_t* k_out) {
    double rel = now - c->t0;
    uint64_t k;
    double late;
    if (rel < 0.0) return 0;
    k = (uint64_t)floor(rel / (AC_FRAME_US * 1e-6) + 1e-9);
    if (c->started && k <= c->k_last) return 0;
    if (c->started && k > c->k_last + 1) c->missed += k - c->k_last - 1;
    else if (!c->started && k > 0) c->missed += k;
    late = (rel - (double)k * (AC_FRAME_US * 1e-6)) * 1000.0;
    if (late > c->late_max_ms) c->late_max_ms = late;
    c->k_last = k;
    c->started = 1;
    c->ticks++;
    *k_out = k;
    return 1;
}

/* ── Raw-rate statistics (every new physics sample) ──────────────────── */

#define AC_RATE_WIN 2048          /* arrival times kept for the 1 s rates */

typedef struct {
    uint64_t samples;         /* new consistent samples                   */
    uint64_t pid_skips;       /* packetId steps over 1 (missed updates)   */
    uint64_t pid_back;        /* packetId went back (AC restarted)        */
    uint64_t torn;            /* copies discarded: changed during read    */
    uint64_t bad_value;       /* non-finite / absurd values, discarded    */
    uint64_t gaps_over_20ms, gaps_over_50ms;
    double   gap_max_ms;      /* largest arrival gap between new samples  */
    double   poll_gap_max_ms; /* largest gap between two polls            */
    int      have_last;
    int32_t  last_pid;
    double   last_t;
    double   t_ring[AC_RATE_WIN];
    uint32_t ring_n, ring_at;
} AcRawStats;

static void ac_raw_reset(AcRawStats* s) { memset(s, 0, sizeof(*s)); }

/* A new consistent sample with this pid arrived at t. Returns the pid step
 * (1 = the next update, >1 = updates missed, <=0 = back / restart). */
static int64_t ac_raw_feed(AcRawStats* s, int32_t pid, double t) {
    int64_t d = 1;
    if (s->have_last) {
        double gap = (t - s->last_t) * 1000.0;
        d = (int64_t)pid - (int64_t)s->last_pid;
        if (d > 1) s->pid_skips += (uint64_t)(d - 1);
        if (d <= 0) s->pid_back++;
        if (gap > s->gap_max_ms) s->gap_max_ms = gap;
        if (gap >= 20.0) s->gaps_over_20ms++;
        if (gap >= 50.0) s->gaps_over_50ms++;
    }
    s->have_last = 1;
    s->last_pid = pid;
    s->last_t = t;
    s->samples++;
    s->t_ring[s->ring_at] = t;
    s->ring_at = (s->ring_at + 1) % AC_RATE_WIN;
    if (s->ring_n < AC_RATE_WIN) s->ring_n++;
    return d;
}

/* New samples per second over the last `win_s` (measured, never assumed). */
static double ac_raw_rate(const AcRawStats* s, double now, double win_s) {
    uint32_t i, n = 0;
    for (i = 0; i < s->ring_n; i++) {
        double t = s->t_ring[(s->ring_at + AC_RATE_WIN - 1 - i) % AC_RATE_WIN];
        if (t < now - win_s) break;
        n++;
    }
    return win_s > 0.0 ? (double)n / win_s : 0.0;
}

/* ── Raw recorder record (tools/ac/ac_raw.py reads it) ───────────────── *
 * File: 64-byte header, then fixed-size records, little endian.
 *   header: "ACRAW1\0\0", u32 version 1, u32 record bytes, u32 physics
 *           bytes, u32 reserved, f64 plugin clock at open, then zeros.
 *   record: u32 type, u32 flags, f64 t (plugin clock s), i32 pid,
 *           i32 ac status (graphics), u64 n, then the payload:
 *     type 1 RAW  : n = raw sample counter; payload = the AcPhysics copy
 *     type 2 FRAME: n = tick index k; payload = f32 pct[6], f32 raw[6],
 *                   f64 t of the raw sample handed over (zero padded)
 *     type 3 NOTE : n = 0; payload = text (zero padded): open/close/stall */
#define AC_REC_MAGIC     "ACRAW1\0\0"
#define AC_REC_HEADER    64
#define AC_REC_HEAD      32
#define AC_REC_BYTES     (AC_REC_HEAD + 584)   /* 580 physics + 4 pad     */
#define AC_REC_RAW       1u
#define AC_REC_FRAME     2u
#define AC_REC_NOTE      3u

#pragma pack(push, 4)
typedef struct {
    uint32_t type, flags;
    double   t;
    int32_t  pid, status;
    uint64_t n;
    unsigned char payload[AC_REC_BYTES - AC_REC_HEAD];
} AcRecord;
#pragma pack(pop)
typedef char ac_record_size_ok[(sizeof(AcRecord) == AC_REC_BYTES) ? 1 : -1];

#ifdef __cplusplus
}
#endif

#endif /* AC_SHM_H */
