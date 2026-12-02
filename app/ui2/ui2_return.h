#pragma once
// UI2 round 5: the step time of the washout HIGH-PASS ALONE (an explanation and a sanity bound; the definition the app shows is engine/ui2_return_cue.h, measured on the motion code).
// The washout of a motion is a 2nd-order high-pass biquad (MotionCueing.cpp biquadSetHighpass: RBJ, corner fc = hp_mhz/1000 Hz,
// quality Q = hp_q_milli/1000). For a steady push (a step) its output starts at the full push and decays; this returns the time
// after the push starts until the output has fallen below 10 % of the push and stays there. The cue_check tool prints it beside the
// measured time. Assetto Corsa cornering (0.8 Hz, Q 0.6) -> 0.68 s; the old texts used 1/(2 pi fc) = 0.2 s and 3x that = 0.6 s.
// Same coefficients as biquadSetHighpass, evaluated at 1 kHz (rate-independent within a few ms); double precision.
#include <cmath>

namespace ui2 {
inline double return_time_s(int hp_mhz, int hp_q_milli) {
    if (hp_mhz <= 0) return 0.0;   // 0 = the motion does not return by itself
    const double fs = 1000.0, fc = hp_mhz / 1000.0, Q = hp_q_milli > 0 ? hp_q_milli / 1000.0 : 0.7071;
    const double w = 2.0 * 3.14159265358979 * fc / fs, sw = std::sin(w), cw = std::cos(w), al = sw / (2.0 * Q), a0 = 1.0 + al;
    const double b0 = ((1.0 + cw) / 2.0) / a0, b1 = (-(1.0 + cw)) / a0, b2 = b0, a1 = (-2.0 * cw) / a0, a2 = (1.0 - al) / a0;
    double z1 = 0, z2 = 0, last_big = 0;
    const int n = int(fs * 60.0);   // 60 s horizon
    for (int i = 0; i < n; ++i) {
        const double x = 1.0, y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y;
        if (std::fabs(y) >= 0.1) last_big = (i + 1) / fs;
    }
    return last_big;
}
}  // namespace ui2
