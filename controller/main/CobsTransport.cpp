// CobsTransport.cpp — COBS-framed multiplexed serial transport for ESP32
// Uses VFS stdin/stdout (the proven working path) for I/O.
// No uart_driver_install — avoids conflicts with ESP-IDF console subsystem.

#include "CobsTransport.h"
#include "FirmwareProfile.h"
#include "cobs.h"

#include <atomic>
#include <cstring>
#include <cstdarg>
#include <cstdio>
#include <fcntl.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_vfs.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_timer.h"
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "driver/usb_serial_jtag_select.h"   // usb_serial_jtag_get_read_bytes_available (build 26 diagnostic)
#endif

static SemaphoreHandle_t s_tx_mutex = NULL;
static cobs_data_cb_t s_data_handler = NULL;
static cobs_data_cb_t s_raw_handler = NULL;
static cobs_cmd_cb_t  s_cmd_handler  = NULL;
static cobs_tx_sink_t s_tx_sink      = NULL;
static int s_stdin_fd = -1;

// motion sequence bookkeeping (DATA18_SEQ)
static volatile uint32_t s_seq_frames = 0, s_seq_gaps = 0, s_seq_lost = 0, s_seq_restarts = 0;
static volatile int64_t  s_motion_last_us = 0;
static volatile int      s_motion_last_src = -1;
#if !FIRMWARE_PROFILE_MINI
static uint16_t s_seq_expect = 0;
static bool     s_seq_valid = false;
#endif

// Decoder accumulation buffer
static uint8_t s_rx_acc[COBS_MAX_FRAME];
static int     s_rx_pos = 0;

// console link bookkeeping (COM:LINK?), from boot. rx* belong to the read task, tx/skip/flap/short
// to the holder of the TX mutex; down is counted by both without a lock.
static volatile uint32_t s_ln_rx = 0, s_ln_rxbad = 0, s_ln_rxovf = 0;
static volatile uint32_t s_ln_tx = 0, s_ln_skip = 0, s_ln_flap = 0, s_ln_short = 0, s_ln_down = 0;
static volatile int      s_link_rule = 1;
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
static volatile int64_t  s_link_up_us = 0;      // last time the host flag was read true
static std::atomic<bool> s_link_was{false};

// The IDF flag drops for about 1 ms after a late tick (usb_serial_jtag_connection_monitor.c).
// Read in cobs_send and cobs_read_process only, so down is about a lower bound of its drops
// (two tasks, no lock: a drop at the instant of a true read can count twice).
static inline bool link_sample(void) {
    const bool up = usb_serial_jtag_is_connected();
    if (up) { s_link_up_us = esp_timer_get_time(); s_link_was.store(true); }
    else if (s_link_was.exchange(false)) s_ln_down++;
    return up;
}
#endif

// ── Init ─────────────────────────────────────────────────────────────

void cobs_transport_init(int baud_rate) {
    // Suppress ESP_LOG globally — raw log text corrupts the COBS stream.
    esp_log_level_set("*", ESP_LOG_NONE);

#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    // Console is the native USB (J11). Install the driver so reads block/poll cleanly and
    // writes are interrupt driven; 4 kB each way covers a 1 kHz motion stream with margin.
    usb_serial_jtag_driver_config_t ucfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ucfg.rx_buffer_size = 4096;
    ucfg.tx_buffer_size = 4096;
    usb_serial_jtag_driver_install(&ucfg);
    usb_serial_jtag_vfs_use_driver();
    // COBS code and payload bytes can contain CR/LF. Preserve them exactly
    // instead of applying the console's default text line-ending conversion.
    usb_serial_jtag_vfs_set_rx_line_endings(ESP_LINE_ENDINGS_LF);
    usb_serial_jtag_vfs_set_tx_line_endings(ESP_LINE_ENDINGS_LF);
    (void)baud_rate;   // USB CDC has no baud rate
#else
    // Set baud rate at runtime (sdkconfig defaults can be wrong after fullclean)
    uart_config_t cfg = {};
    cfg.baud_rate  = baud_rate;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;
    uart_param_config(UART_NUM_0, &cfg);

    // CRITICAL: Disable VFS line-ending conversion on UART0.
    // Default: TX converts \n→\r\n, RX converts \r\n→\n.
    // This corrupts binary COBS frames containing 0x0A or 0x0D bytes.
    // ESP_LINE_ENDINGS_LF = pass-through (no conversion).
    uart_vfs_dev_port_set_tx_line_endings(0, ESP_LINE_ENDINGS_LF);
    uart_vfs_dev_port_set_rx_line_endings(0, ESP_LINE_ENDINGS_LF);
#endif

    // TX mutex for thread-safe frame writes
    s_tx_mutex = xSemaphoreCreateMutex();

    // Set stdin to non-blocking (same as original InterfaceMonitorTask)
    s_stdin_fd = fileno(stdin);
    int flags = fcntl(s_stdin_fd, F_GETFL, 0);
    fcntl(s_stdin_fd, F_SETFL, flags | O_NONBLOCK);

    // Make stdout unbuffered — we use direct write() for COBS frames
    setvbuf(stdout, NULL, _IONBF, 0);

    // Cache stdout fd for direct write() calls
    static int s_stdout_fd = -1;
    s_stdout_fd = fileno(stdout);

    // Sync delimiters so receiver can resynchronize after boot garbage
    uint8_t sync[8] = {0};
    write(s_stdout_fd, sync, sizeof(sync));

    // Send init message as a proper COBS LOG frame
    cobs_send_fmt(COBS_CH_LOG, "COBS transport initialized");
}

// ── Send (via VFS stdout — proven working path) ─────────────────────

void cobs_send(uint8_t channel, const uint8_t *payload, int payload_len) {
    if (payload_len < 0 || payload_len > COBS_MAX_FRAME - 1) return;

    // Build raw frame: [channel] [payload...]
    uint8_t raw[COBS_MAX_FRAME];
    raw[0] = channel;
    if (payload_len > 0)
        memcpy(raw + 1, payload, payload_len);
    int raw_len = 1 + payload_len;

    // COBS-encode (output has no zeros)
    uint8_t enc[COBS_MAX_FRAME + 16];
    int enc_len = cobs_encode(raw, raw_len, enc);
    enc[enc_len] = 0x00;  // frame delimiter
    enc_len++;

    // Direct write() bypasses newlib stdio buffering — single VFS call
    static int s_out_fd = -1;
    if (s_out_fd < 0) s_out_fd = fileno(stdout);

    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    // The VFS write blocks forever once the 4 kB TX ring is full and no host drains the USB
    // port (port closed, cable out). Write through the driver with a short bound instead, and
    // skip the console entirely while no host is attached: the Ethernet mirror still gets it.
    (void)s_out_fd;
    // 0 ticks: write what fits in the 4 kB ring and drop the rest. With a terminal attached the
    // ring drains and nothing is lost; without one, no frame costs more than a few microseconds
    // (a 2 ms bound measured as exactly 2 ms added to every Ethernet reply).
    // Rule 0: skipped when the host flag reads false. Rule 1: only once it has read false for
    // 50 ms; the write cannot block either way.
    s_ln_tx++;
    const bool up = link_sample();
    if (!up && (s_link_rule == 0 || esp_timer_get_time() - s_link_up_us >= 50000)) {
        s_ln_skip++;
    } else {
        if (!up) s_ln_flap++;
        if (usb_serial_jtag_write_bytes(enc, enc_len, 0) < enc_len) s_ln_short++;
    }
#else
    write(s_out_fd, enc, enc_len);
#endif
    xSemaphoreGive(s_tx_mutex);

    // mirror to the secondary carrier (Ethernet peer), outside the console mutex
    cobs_tx_sink_t sink = s_tx_sink;
    if (sink) sink(enc, enc_len);
}

void cobs_send_str(uint8_t channel, const char *str) {
    cobs_send(channel, (const uint8_t *)str, (int)strlen(str));
}

void cobs_send_fmt(uint8_t channel, const char *fmt, ...) {
    char buf[256];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (len > 0) {
        if (len >= (int)sizeof(buf)) len = sizeof(buf) - 1;
        cobs_send(channel, (const uint8_t *)buf, len);
    }
}

void cobs_send_telemetry(const float angles[6], const float positions[6]) {
    // Binary telemetry: 12 x float32 LE = 48 bytes
    uint8_t buf[48];
    memcpy(buf, angles, 24);
    memcpy(buf + 24, positions, 24);
    cobs_send(COBS_CH_TEL, buf, 48);
}

// ── Receive & Dispatch (via VFS stdin — proven working path) ────────

static inline void note_motion(int source) {
    s_motion_last_us = esp_timer_get_time();
    s_motion_last_src = source;
}

void cobs_dispatch_frame(const uint8_t *data, int len, int source) {
    if (len < 1) return;
    uint8_t ch = data[0];
    const uint8_t *payload = data + 1;
    int plen = len - 1;

    switch (ch) {
#if FIRMWARE_PROFILE_MINI
        case COBS_CH_DATA:
            if (s_data_handler && plen >= 12) s_data_handler(payload, plen, source);
            break;
        case COBS_CH_DATA_RAW:
            if (s_raw_handler && plen >= 24) s_raw_handler(payload, plen, source);
            break;
#else
        case COBS_CH_DATA18:
            if (s_data_handler && plen >= 18) {
                note_motion(source);
                s_data_handler(payload, plen, source);
            }
            break;
        case COBS_CH_DATA18_SEQ:
            // [uint16 seq LE][18 bytes]: count gaps, then hand over the DATA18 part
            if (s_data_handler && plen >= 20) {
                uint16_t seq = (uint16_t)(payload[0] | (payload[1] << 8));
                if (s_seq_valid && seq != s_seq_expect) {
                    uint16_t d = (uint16_t)(seq - s_seq_expect);
                    if (seq == 0 || d > 32768) { s_seq_restarts++; }   // sender restarted / reordered, not loss
                    else { s_seq_gaps++; s_seq_lost += d; }
                }
                s_seq_expect = (uint16_t)(seq + 1);
                s_seq_valid = true;
                s_seq_frames++;
                note_motion(source);
                s_data_handler(payload + 2, plen - 2, source);
            }
            break;
#endif
        case COBS_CH_CMD:
            if (s_cmd_handler && plen > 0 && plen < 256) {
                char cmd[256];
                int clen = plen;
                memcpy(cmd, payload, clen);
                cmd[clen] = '\0';
                s_cmd_handler(cmd, source);
            }
            break;
        default:
            break;
    }
}

static inline void dispatch_frame(const uint8_t *data, int len) {
    cobs_dispatch_frame(data, len, COBS_SRC_SERIAL);
}

void cobs_motion_stats(cobs_motion_stats_t *out) {
    if (!out) return;
    out->seq_frames = s_seq_frames;
    out->seq_gaps = s_seq_gaps;
    out->seq_lost = s_seq_lost;
    out->seq_restarts = s_seq_restarts;
    out->last_rx_age_ms = s_motion_last_us ? (uint32_t)((esp_timer_get_time() - s_motion_last_us) / 1000) : 0xFFFFFFFFu;
    out->last_source = s_motion_last_src;
}

void cobs_link_stats(cobs_link_stats_t *out) {
    if (!out) return;
    out->rule = s_link_rule;
    out->rx = s_ln_rx;
    out->rxbad = s_ln_rxbad;
    out->rxovf = s_ln_rxovf;
    out->tx = s_ln_tx;
    out->skip = s_ln_skip;
    out->flap = s_ln_flap;
    out->short_ = s_ln_short;
    out->down = s_ln_down;
}

void cobs_link_set_rule(int rule) { s_link_rule = rule ? 1 : 0; }

// ---- build 26 diagnostic: the read task ----
static cobs_reader_diag_t s_rd = {};
static int64_t s_rd_last_us = 0, s_rd_since_us = 0;
static std::atomic<bool> s_rd_reset{false};
static void *s_rd_task = NULL;
static std::atomic<int> s_rd_bulk{0};
void cobs_reader_set_bulk(int on) { s_rd_bulk.store(on ? 1 : 0); }
// Diag 4: two read tasks (core 0 and core 1); the one that owns the console hands it over at its own
// loop top only, so the decoder state is never touched by both.
static std::atomic<int> s_rd_want{0}, s_rd_owner{0};
void cobs_reader_set_core(int core) { s_rd_want.store(core ? 1 : 0); }
int cobs_reader_core(void) { return s_rd_owner.load(); }
int cobs_reader_mine(int me) {
    if (s_rd_owner.load() != me) return 0;
    const int w = s_rd_want.load();
    if (w != me) { s_rd_owner.store(w); return 0; }
    return 1;
}
int cobs_reader_bulk(void) { return s_rd_bulk.load(); }
uint32_t cobs_reader_backlog(void) {
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    return (uint32_t)usb_serial_jtag_get_read_bytes_available();
#else
    return 0;
#endif
}
void cobs_reader_diag(cobs_reader_diag_t *out) {
    if (!out) return;
    *out = s_rd;
    out->since_us = (uint32_t)(esp_timer_get_time() - s_rd_since_us);
}
void cobs_reader_diag_reset(void) { s_rd_reset.store(true); }
void *cobs_reader_task(void) { return s_rd_task; }

int cobs_read_process(int timeout_ms) {
    (void)timeout_ms;
    const int64_t t_in = esp_timer_get_time();
    s_rd_task = (void *)xTaskGetCurrentTaskHandle();
    if (s_rd_reset.exchange(false)) { s_rd = cobs_reader_diag_t{}; s_rd_since_us = t_in; s_rd_last_us = 0; }
    if (s_rd_last_us) {
        const uint32_t gap = (uint32_t)(t_in - s_rd_last_us);
        if (gap > s_rd.gap_max_us) s_rd.gap_max_us = gap;
        if (gap > 2000) s_rd.gap_gt2++;
        if (gap > 5000) s_rd.gap_gt5++;
        if (gap > 10000) s_rd.gap_gt10++;
        if (gap > 20000) s_rd.gap_gt20++;
        if (gap > 50000) s_rd.gap_gt50++;
    }
    s_rd_last_us = t_in;
    s_rd.calls++;
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    link_sample();
    {
        const uint32_t backlog = cobs_reader_backlog();
        if (backlog > s_rd.backlog_max) s_rd.backlog_max = backlog;
        if (backlog >= 1024) s_rd.backlog_ge1k++;
        if (backlog >= 2048) s_rd.backlog_ge2k++;
        if (backlog >= 3072) s_rd.backlog_ge3k++;
    }
#endif
    uint8_t buf[128];
    int len;
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    if (s_rd_bulk.load()) len = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    else
#endif
    len = read(s_stdin_fd, buf, sizeof(buf));
    if (len <= 0) return 0;
    s_rd.nonempty++;
    s_rd.bytes += (uint32_t)len;
    if ((uint32_t)len > s_rd.rd_max) s_rd.rd_max = (uint32_t)len;

    for (int i = 0; i < len; i++) {
        if (buf[i] == 0x00) {
            if (s_rx_pos > 0) {
                uint8_t decoded[COBS_MAX_FRAME];
                int dec_len = cobs_decode(s_rx_acc, s_rx_pos, decoded);
                if (dec_len > 0) {
                    s_ln_rx++;
                    s_rd.frames++;
                    if (decoded[0] == COBS_CH_CMD) s_rd.lines++;
                    const int64_t td = esp_timer_get_time();
                    dispatch_frame(decoded, dec_len);
                    const uint32_t disp = (uint32_t)(esp_timer_get_time() - td);
                    s_rd.disp_sum_us += disp;
                    if (disp > s_rd.disp_max_us) s_rd.disp_max_us = disp;
                } else {
                    s_ln_rxbad++;
                }
            }
            s_rx_pos = 0;
        } else {
            if (s_rx_pos < COBS_MAX_FRAME) {
                s_rx_acc[s_rx_pos++] = buf[i];
            } else {
                s_rx_pos = 0;
                s_ln_rxovf++;
            }
        }
    }
    {
        const uint32_t proc = (uint32_t)(esp_timer_get_time() - t_in);
        s_rd.proc_sum_us += proc;
        if (proc > s_rd.proc_max_us) s_rd.proc_max_us = proc;
    }
    return len;
}

void cobs_set_data_handler(cobs_data_cb_t handler) { s_data_handler = handler; }
void cobs_set_cmd_handler(cobs_cmd_cb_t handler)   { s_cmd_handler  = handler; }
void cobs_set_tx_sink(cobs_tx_sink_t sink)         { s_tx_sink = sink; }

void cobs_set_data_raw_handler(cobs_data_cb_t handler) { s_raw_handler = handler; }
