// cobs.h — Consistent Overhead Byte Stuffing (COBS) codec
// Header-only, zero-dependency, works on ESP32 and desktop
// Reference: Cheshire & Baker, "Consistent Overhead Byte Stuffing", IEEE/ACM 1999
#ifndef COBS_H
#define COBS_H

#include <stdint.h>

// Channel IDs for multiplexed COBS transport
#define COBS_CH_DATA 0x01 // Mini baked: 6 x uint16
#define COBS_CH_DATA_RAW 0x07 // Mini pre-cue: 6 x float32
#define COBS_CH_CMD    0x02  // App->ESP: ASCII command string
#define COBS_CH_TEL    0x03  // ESP->App: telemetry (48 bytes: 12x float32 LE)
#define COBS_CH_LOG    0x04  // ESP->App: log/debug text
#define COBS_CH_RESP   0x05  // ESP->App: command response text
#define COBS_CH_DATA18 0x06  // App->ESP: motion data (18 bytes: 6x uint24 LE, low 18 bits used)
#define COBS_CH_DATA18_SEQ 0x08 // App->ESP: [uint16 seq LE][18 bytes as DATA18]; seq gaps = lost frames

// Max COBS overhead: 1 byte per 254 input bytes + 1
#define COBS_MAX_ENC_SIZE(n) ((n) + ((n) / 254) + 1)

// Encode `in_len` bytes from `in` into `out` (which must hold COBS_MAX_ENC_SIZE(in_len) bytes).
// Returns encoded length (no trailing 0x00 delimiter — caller appends it).
static inline int cobs_encode(const uint8_t *in, int in_len, uint8_t *out) {
    int ri = 0, wi = 1;
    int ci = 0;           // index of current code byte
    uint8_t code = 1;

    while (ri < in_len) {
        if (in[ri] == 0) {
            out[ci] = code;
            ci = wi++;
            code = 1;
        } else {
            out[wi++] = in[ri];
            if (++code == 0xFF) {
                out[ci] = code;
                ci = wi++;
                code = 1;
            }
        }
        ri++;
    }
    out[ci] = code;
    return wi;
}

// Decode `in_len` bytes (between 0x00 delimiters, no zeros) into `out`.
// Returns decoded length, or -1 on framing error.
static inline int cobs_decode(const uint8_t *in, int in_len, uint8_t *out) {
    if (in_len == 0) return 0;
    int ri = 0, wi = 0;
    while (ri < in_len) {
        uint8_t code = in[ri++];
        if (code == 0) return -1;
        int count = code - 1;
        if (ri + count > in_len) return -1;
        for (int i = 0; i < count; i++)
            out[wi++] = in[ri++];
        if (code < 0xFF && ri < in_len)
            out[wi++] = 0;
    }
    return wi;
}

// Build 49 (SimTools mode): a command frame (code byte, COBS_CH_CMD, text) at the end of acc[0..len) behind bytes that are not
// part of it (leftover SimTools text, which never holds the byte COBS_CH_CMD). Tries from every COBS_CH_CMD byte at index >= 1;
// true with the frame in out (out_len) only when it decodes to the command channel with a printable "COM:" or "MCA:" line (the
// only commands of the app), so random bytes of a wrong SimTools setting cannot pass for one.
static inline int cobs_rx_behind_junk(const uint8_t *acc, int len, uint8_t *out, int *out_len) {
    for (int j = 1; j < len; j++) {
        if (acc[j] != COBS_CH_CMD) continue;
        int n = cobs_decode(acc + j - 1, len - j + 1, out);
        if (n < 6 || out[0] != COBS_CH_CMD) continue;
        if (!((out[1] == 'C' && out[2] == 'O' && out[3] == 'M' && out[4] == ':') || (out[1] == 'M' && out[2] == 'C' && out[3] == 'A' && out[4] == ':'))) continue;
        int ok = 1;
        for (int k = 1; k < n && ok; k++) ok = out[k] >= 0x20 && out[k] <= 0x7e;
        if (ok) { *out_len = n; return 1; }
    }
    return 0;
}

#endif // COBS_H
