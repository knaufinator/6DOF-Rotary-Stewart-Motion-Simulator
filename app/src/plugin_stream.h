/*
 * Stewart Platform Input Plugin: optional stream + stats exports
 * ==============================================================
 *
 * plugin_api.h is unchanged and STEWART_PLUGIN_API_VERSION stays 1. The two
 * exports below are OPTIONAL. The host looks them up by name after loading a
 * plugin; a plugin without them is called exactly as before.
 *
 * Why: the host calls stewart_plugin_process() once per render frame, which
 * is slower than most telemetry sources and stops while the window is busy.
 * A plugin that receives data on its own thread can hand over EVERY accepted
 * sample here, in order, each with a counter and its times. The host reads
 * them from a thread that does not depend on rendering.
 *
 * stewart_plugin_process() is still called once per render frame on the
 * render thread and must keep working on its own (preview, panels,
 * recording, stall fade).
 */

#ifndef STEWART_PLUGIN_STREAM_H
#define STEWART_PLUGIN_STREAM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STEWART_SYM_STREAM_READ "stewart_plugin_stream_read"
#define STEWART_SYM_GET_STATS   "stewart_plugin_get_stats"
#define STEWART_SYM_STREAM_NOTIFY "stewart_plugin_stream_notify"

/* StewartStreamSample.flags */
#define STEWART_STREAM_SRC_TIME 0x1u /* t_src_us is valid                          */
#define STEWART_STREAM_SETTLED  0x2u /* at the last process() call the plugin was
                                        passing values through untouched (no fade,
                                        no blend), and no stall was seen since     */
#define STEWART_STREAM_RESYNC   0x4u /* continuity is broken before this sample:
                                        first sample, stall, new sender, source
                                        clock restart or jump, listener reopened   */

/* One accepted sample. 80 bytes, 8-byte aligned, no padding. */
typedef struct {
    uint32_t struct_size;   /* bytes the plugin wrote for this element            */
    uint32_t flags;         /* STEWART_STREAM_*                                    */
    uint64_t seq;           /* +1 per accepted sample since stewart_plugin_init.
                               Never restarts between init and shutdown.           */
    double   t_arrival_s;   /* plugin monotonic clock when the sample arrived      */
    uint64_t t_src_us;      /* source clock, microseconds (valid with SRC_TIME).
                               Never decreases, except at a RESYNC sample.         */
    float    output[6];     /* signed percent, same scaling as process()           */
    float    raw_input[6];  /* before scaling, same as process() raw_input         */
} StewartStreamSample;

typedef struct {
    uint32_t struct_size;   /* bytes the plugin wrote                              */
    uint32_t reserved;
    double   t_now_s;       /* plugin monotonic clock during this call: lets the
                               host map t_arrival_s onto its own clock             */
    uint64_t overruns;      /* samples lost since init because nobody read in time */
    uint64_t pending;       /* samples still waiting after this call               */
    uint64_t last_seq;      /* seq of the newest sample ever queued (0 = none)     */
} StewartStreamInfo;

/* Copy up to `max` samples, oldest first, and remove them from the plugin.
 *
 *   out          array of `max` elements, each `sample_size` bytes apart
 *   sample_size  sizeof(StewartStreamSample) as the HOST compiled it. The
 *                plugin writes min(sample_size, its own size) bytes per
 *                element and steps by sample_size. Smaller than 80: error.
 *   info         optional; filled up to info_size bytes
 *
 * Returns the number of samples written (0 = nothing new), or -1 on a bad
 * argument.
 *
 * THREAD CONTRACT. The host calls this from ONE thread that is not the
 * render thread. It can run at the same time as process(), set_param(),
 * get_toolbar() and toolbar_action(). The host never runs it at the same
 * time as init() or shutdown(), and only between the two. It must not block
 * for longer than a short lock: the host holds a lock around it that STOP
 * and E-STOP wait for. */
typedef int (*StewartPluginStreamReadFn)(StewartStreamSample* out, int max, int sample_size,
                                         StewartStreamInfo* info, int info_size);

/* OPTIONAL (perf41, 2026-12-01): a wake-up for the host's stream thread.
 *
 * The host calls it right after init() with `event` = a Win32 auto-reset event
 * HANDLE that the host owns for its whole life (never closed while the plugin
 * is loaded), and with NULL before shutdown(). While it holds a non-NULL event
 * the plugin calls SetEvent(event) after every sample it queues for
 * stream_read(). The host then reads when a sample is there instead of polling
 * every millisecond (a plugin without this export is polled as before). A
 * missed or extra SetEvent is harmless: the host still reads at least every
 * 20 ms and stream_read() returns whatever is queued. Called on the thread that
 * calls init() / shutdown(). */
typedef void (*StewartPluginStreamNotifyFn)(void* event);

/* One named number for the host to show (control verb plugin_stats). */
typedef struct {
    const char* name;       /* stays valid for the plugin lifetime                 */
    double      value;
    const char* text;       /* optional word for the value (NULL = number only);
                               stays valid until the next call                     */
} StewartStatItem;

/* Fill up to `max` items, each `item_size` bytes apart (the host's
 * sizeof(StewartStatItem)). Returns the number of items the plugin has, which
 * can be more than `max`. Called from the thread that calls process(). */
typedef int (*StewartPluginGetStatsFn)(StewartStatItem* out, int max, int item_size);

/* Layout checks (C89 and C++): a size change here breaks built plugins. */
typedef char stewart_stream_sample_is_80_bytes[(sizeof(StewartStreamSample) == 80) ? 1 : -1];
typedef char stewart_stream_info_is_40_bytes[(sizeof(StewartStreamInfo) == 40) ? 1 : -1];

#ifdef __cplusplus
}
#endif

#endif /* STEWART_PLUGIN_STREAM_H */
