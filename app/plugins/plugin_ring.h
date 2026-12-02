/*
 * plugin_ring.h - shared by the game input plugins (plugin_ac_raw.c): the stall
 * handover (smoothstep fade of the output to zero when the game stops sending,
 * and back) and the sample queue that feeds the host's stream reader
 * (plugin_stream.h). Pure C, no sockets, no threads, no app headers.
 */
#ifndef PLUGIN_RING_H
#define PLUGIN_RING_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* -- Stall handover -------------------------------------------------- *
 * What the plugin puts out. Two phases, each restarted at a transition:
 *   live    : out = from + (live - from) * S(u)   then exactly `live`
 *   stalled : out = from * (1 - S(u))             then exactly 0
 * `from` is the output at the moment of the transition and S is the
 * smoothstep. So the output is continuous in every case, also when the
 * stream returns part-way through a fade with different values. Once the
 * blend has finished (one fade time after the first packet) the live value
 * is copied through bit for bit.                                        */

typedef struct {
    int    live;             /* phase at the last step                     */
    double u;                /* linear progress of the phase, 0..1         */
    double w0;               /* live weight when the stall began           */
    double gain;             /* weight of the live value in the output     */
    float  from[6];          /* output at the last transition              */
    float  out[6];           /* last output                                */
} PluginHandover;

static void plugin_handover_reset(PluginHandover* h) {
    memset(h, 0, sizeof(*h));
    h->u = 1.0;              /* stalled phase, finished: output is zero    */
}

/* alive: 1 = stream is live. live_val is only read when alive.
 * out receives the six outputs. *hold_scale (optional) is 1 while live and
 * the 1..0 factor applied to the held value while stalled.
 * Returns the weight of the live value in the output: exactly 1 = values
 * pass untouched, 0 = no live content. */
static double plugin_handover_step(PluginHandover* h, int alive, const float live_val[6],
                                double dt_s, double fade_s, float out[6],
                                double* hold_scale) {
    double s;
    int i;
    alive = alive ? 1 : 0;
    if (fade_s < 0.001) fade_s = 0.001;
    if (dt_s < 0.0) dt_s = 0.0;
    if (alive != h->live) {
        for (i = 0; i < 6; i++) h->from[i] = h->out[i];
        h->w0 = h->gain;
        h->u = 0.0;
        h->live = alive;
    }
    h->u += dt_s / fade_s;
    if (h->u > 1.0) h->u = 1.0;
    s = h->u * h->u * (3.0 - 2.0 * h->u);
    if (alive) {
        for (i = 0; i < 6; i++) {
            if (h->u >= 1.0) h->out[i] = live_val[i];
            else h->out[i] = (float)(h->from[i] + ((double)live_val[i] - h->from[i]) * s);
        }
        h->gain = s;
        if (hold_scale) *hold_scale = 1.0;
    } else {
        double k = 1.0 - s;
        for (i = 0; i < 6; i++)
            h->out[i] = (h->u >= 1.0) ? 0.0f : (float)(h->from[i] * k);
        h->gain = h->w0 * k;
        if (hold_scale) *hold_scale = k;
    }
    for (i = 0; i < 6; i++) out[i] = h->out[i];
    return h->gain;
}

/* -- Sample queue: every accepted packet, for the host stream reader -- *
 * Fixed size, oldest first. When full the OLDEST sample is dropped and
 * counted, so a reader that comes late still gets the newest data. The
 * caller provides the locking.                                          */

#define PLUGIN_SAMPLE_RING 1024      /* 1 s at 1000 packets/s, 10 s at 100   */

#define PLUGIN_SAMPLE_SRC_TIME 0x1u  /* same bit values as plugin_stream.h   */
#define PLUGIN_SAMPLE_SETTLED  0x2u
#define PLUGIN_SAMPLE_RESYNC   0x4u

typedef struct {
    uint32_t flags;
    uint32_t pad;
    uint64_t seq;
    double   t_arrival_s;
    uint64_t t_src_us;
    float    pct[6];
    float    raw[6];
} PluginSample;

typedef struct {
    PluginSample item[PLUGIN_SAMPLE_RING];
    uint32_t  tail;          /* index of the oldest sample                 */
    uint32_t  count;
    uint64_t  pushed;        /* samples ever queued                        */
    uint64_t  overruns;      /* samples dropped because the queue was full */
    uint64_t  last_seq;      /* seq of the newest sample ever queued       */
} PluginSampleRing;

static void plugin_ring_reset(PluginSampleRing* r) {
    r->tail = 0; r->count = 0; r->pushed = 0; r->overruns = 0; r->last_seq = 0;
}

/* Forget queued samples, keep the counters (listener reopened). Samples
 * thrown away here were never read, so they count as overruns. */
static void plugin_ring_flush(PluginSampleRing* r) {
    r->overruns += r->count;
    r->tail = 0; r->count = 0;
}

static void plugin_ring_push(PluginSampleRing* r, const PluginSample* s) {
    uint32_t at;
    if (r->count == PLUGIN_SAMPLE_RING) {
        r->tail = (r->tail + 1) % PLUGIN_SAMPLE_RING;
        r->count--;
        r->overruns++;
    }
    at = (r->tail + r->count) % PLUGIN_SAMPLE_RING;
    r->item[at] = *s;
    r->count++;
    r->pushed++;
    r->last_seq = s->seq;
}

/* Returns 1 and fills *out with the oldest sample, or 0 when empty. */
static int plugin_ring_pop(PluginSampleRing* r, PluginSample* out) {
    if (r->count == 0) return 0;
    *out = r->item[r->tail];
    r->tail = (r->tail + 1) % PLUGIN_SAMPLE_RING;
    r->count--;
    return 1;
}

#ifdef __cplusplus
}
#endif

#endif /* PLUGIN_RING_H */
