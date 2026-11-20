// m6p_cue: HOST PREVIEW of the firmware cue engine for a baked run (M6P2, before cueing).
//
// Links the real controller/stewart-core/src/MotionCueing.cpp (nothing is re-implemented) and runs,
// once per file frame, the chain MiniRuntime.cpp CueTask runs for TGT_RAW frames:
//     processInputFilter -> processMotionCueing -> mcaApplyOutputStage -> clamp
// in app axis order (surge sway heave roll pitch yaw), values in signed percent, and writes an M6P2
// file of the same layout holding the cued percent. The surge/sway swap and percent -> pose mapping
// stay with the caller (r14_m6p.unit_poses), as before.
//
// Differences from the firmware, on purpose and reported in the JSON on stdout:
//   - the chain runs at the FILE rate with the filters tuned to that rate (as app bake_sequence does);
//     the Mini firmware runs it at its servo loop rate on held frames, filters tuned to the loop rate;
//   - the input filter is left as initInputFilter leaves it (disabled = pass-through);
//   - intensity and per-axis gain are 1 unless --intensity is given (a board without a saved cue
//     config boots at moderate / intensity 0.25);
//   - the clamp is +-100 % (the M6P2 range); the Mini firmware clamps at +-50 % (RAW_LIMIT_PCT);
//   - the filters are settled on frame 0 for --preroll-s seconds (app bake default 5 s) so the run
//     does not start with the washout kick of a step from zero to frame 0.
//
//   m6p_cue cue IN.m6p OUT.m6p --preset off|gentle|moderate|aggressive|race_pro
//           [--intensity 1.0] [--clamp 100] [--preroll-s 5]
//   m6p_cue ik        stdin: lines of six integers x y z (um) roll pitch yaw (urad)
//                     stdout: c0..c5 lim   (same arithmetic as the COM:IK? lambda in
//                     StepDirRuntime.cpp, default geometry, gear 2: an ESTIMATE of the board IK)
#include "MotionCueing.h"
#include "InverseKinematics.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

static int fail(const char* why) { std::fprintf(stderr, "m6p_cue: %s\n", why); return 2; }

static int run_ik() {
    StewartConfig cfg;
    initDefaultStewartConfig(&cfg);
    cfg.virtual_gear = 2.0f;                       // StepDirRuntime.cpp, PCB_VERSION 2
    computeStepsPerDegree(&cfg);
    float home[6], zero[6] = {0, 0, 0, 0, 0, 0};
    calculateAllServoAngles(zero, &cfg, home);
    char line[256];
    while (std::fgets(line, sizeof line, stdin)) {
        long v[6];
        if (std::sscanf(line, "%ld %ld %ld %ld %ld %ld", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6) continue;
        float pose[6], a[6];
        int limited = 0;
        long c[6];
        for (int i = 0; i < 6; ++i) pose[i] = float(v[i]) * (i < 3 ? 1e-3f : 1e-6f);
        calculateAllServoAngles(pose, &cfg, a);
        for (int i = 0; i < 6; ++i) {
            if (a[i] <= IK_SERVO_MIN_RAD || a[i] >= IK_SERVO_MAX_RAD) limited |= 1 << i;
            c[i] = std::lroundf((a[i] - home[i]) * (float)IK_RAD_TO_DEG * cfg.steps_per_degree);
        }
        std::printf("%ld %ld %ld %ld %ld %ld %d\n", c[0], c[1], c[2], c[3], c[4], c[5], limited);
        std::fflush(stdout);
    }
    return 0;
}

static void print_six(const char* key, const double v[6], bool last = false) {
    std::printf("\"%s\": [%.6g, %.6g, %.6g, %.6g, %.6g, %.6g]%s", key, v[0], v[1], v[2], v[3], v[4], v[5], last ? "" : ", ");
}

int main(int argc, char** argv) {
    if (argc >= 2 && !std::strcmp(argv[1], "ik")) return run_ik();
    if (argc < 4 || std::strcmp(argv[1], "cue"))
        return fail("usage: m6p_cue cue IN.m6p OUT.m6p --preset NAME [--intensity X] [--clamp PCT] [--preroll-s S] | m6p_cue ik");
    const char* in_path = argv[2];
    const char* out_path = argv[3];
    std::string preset_name;
    double intensity = 1.0, clamp = 100.0, preroll_s = 5.0;
    for (int i = 4; i < argc; ++i) {
        const bool more = i + 1 < argc;
        if (!std::strcmp(argv[i], "--preset") && more) preset_name = argv[++i];
        else if (!std::strcmp(argv[i], "--intensity") && more) intensity = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--clamp") && more) clamp = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--preroll-s") && more) preroll_s = std::atof(argv[++i]);
        else return fail("argument not understood");
    }
    int preset = -1;
    for (int i = 0; i < MCA_PRESET_COUNT; ++i)
        if (preset_name == mcaPresetName(i)) preset = i;
    if (preset < 0) return fail("--preset must be one of off gentle moderate aggressive race_pro");
    if (!(intensity > 0.0 && intensity <= 4.0) || !(clamp > 0.0 && clamp <= 100.0) || !(preroll_s >= 0.0 && preroll_s <= 60.0))
        return fail("intensity 0..4, clamp 0..100 percent, preroll 0..60 s");

    std::FILE* f = std::fopen(in_path, "rb");
    if (!f) return fail("cannot open the input file");
    std::vector<unsigned char> data;
    unsigned char buf[65536];
    for (size_t n; (n = std::fread(buf, 1, sizeof buf, f)) > 0;) data.insert(data.end(), buf, buf + n);
    std::fclose(f);
    if (data.size() < 64 || std::memcmp(data.data(), "M6P2", 4)) return fail("not an M6P2 file (float32 frames before cueing)");
    const unsigned rate = data[6] | (data[7] << 8);
    const uint32_t count = data[8] | (data[9] << 8) | (data[10] << 16) | ((uint32_t)data[11] << 24);
    if (data[48] != 1 || data[49] != 6 || rate == 0 || count == 0 || data.size() < 64 + 24 * (size_t)count)
        return fail("M6P2 header not understood or file truncated");

    // Same order as the firmware: init at a seed rate, preset, then retune every filter to the rate
    // the chain runs at (MiniRuntime.cpp setup + applyServoRate), and start from reset filters (setSource).
    MotionCueingConfig mca;
    InputFilterConfig flt;
    initMotionCueing(&mca, 60.0f);
    initInputFilter(&flt, 60.0f);
    setMotionCueingPreset(&mca, preset);
    mcaSetIntensity(&mca, (float)intensity);
    mcaUpdateSampleRate(&mca, (float)rate);
    inputFilterUpdateSampleRate(&flt, (float)rate);
    resetMotionCueing(&mca);
    resetInputFilter(&flt);

    std::vector<float> frames((size_t)count * 6);
    std::memcpy(frames.data(), data.data() + 64, frames.size() * sizeof(float));   // little-endian host
    double peak_in[6] = {0}, peak_raw[6] = {0}, peak_out[6] = {0}, clipped[6] = {0};
    const float lim = (float)clamp;

    float in[6], a[6], b[6], c[6];
    std::memcpy(in, frames.data(), sizeof in);
    for (long k = 0, n = std::lround(preroll_s * rate); k < n; ++k) {
        processInputFilter(&flt, in, a);
        processMotionCueing(&mca, a, b);
    }
    for (uint32_t k = 0; k < count; ++k) {
        std::memcpy(in, &frames[(size_t)k * 6], sizeof in);
        processInputFilter(&flt, in, a);
        processMotionCueing(&mca, a, b);
        mcaApplyOutputStage(&mca, b, c);
        for (int i = 0; i < 6; ++i) {
            if (!std::isfinite(c[i])) return fail("the cue chain produced a value that is not finite");
            peak_in[i] = std::fmax(peak_in[i], std::fabs((double)in[i]));
            peak_raw[i] = std::fmax(peak_raw[i], std::fabs((double)c[i]));
            if (c[i] > lim) { c[i] = lim; clipped[i] += 1; }
            if (c[i] < -lim) { c[i] = -lim; clipped[i] += 1; }
            peak_out[i] = std::fmax(peak_out[i], std::fabs((double)c[i]));
        }
        std::memcpy(&frames[(size_t)k * 6], c, sizeof c);
    }

    f = std::fopen(out_path, "wb");
    if (!f) return fail("cannot open the output file");
    const bool ok = std::fwrite(data.data(), 1, 64, f) == 64 &&
                    std::fwrite(frames.data(), sizeof(float), frames.size(), f) == frames.size();
    if (std::fclose(f) != 0 || !ok) return fail("writing the output file failed");

    std::printf("{\"tool\": \"m6p_cue\", \"label\": \"host preview of the firmware cue engine\", \"preset\": \"%s\", "
                "\"mca_schema\": %d, \"mca_enabled\": %d, \"tilt_enabled\": %d, \"rate_hz\": %u, \"frames\": %lu, "
                "\"intensity\": %.6g, \"clamp_pct\": %.6g, \"preroll_s\": %.6g, \"axes\": \"surge sway heave roll pitch yaw\", ",
                mcaPresetName(preset), MCA_SCHEMA_VERSION, mca.enabled, mca.tilt.enabled, rate, (unsigned long)count,
                intensity, clamp, preroll_s);
    print_six("peak_in_pct", peak_in);
    print_six("peak_out_before_clamp_pct", peak_raw);
    print_six("peak_out_pct", peak_out);
    print_six("clamped_frames", clipped, true);
    std::printf("}\n");
    return 0;
}
