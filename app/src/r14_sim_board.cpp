// Simulated R14 commissioning board and its loopback transport. See r14_sim_board.h.
// SimBoard is the former FakeBoard of app/tests/test_test_sequence.cpp. It answers as firmware
// rev 10 by default; config_rev below 10 gives the rev 9 behaviour (every stop is a fault).

#include "r14_sim_board.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>

#include "cobs.h"

namespace r14sim {

static std::string sfmt(const char* f, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, f);
    vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    return buf;
}

// ---------------------------------------------------------------------------------
// SimBoard
// ---------------------------------------------------------------------------------

void fakeIkUm(const double v[6], double gain, double c[6]) {
    static const double kx[6] = {0.030, -0.030, 0.015, -0.015, 0.020, -0.020};
    static const double ky[6] = {0.010, 0.010, -0.025, -0.025, 0.018, 0.018};
    static const double krx[6] = {0.0040, -0.0040, 0.0020, -0.0020, 0.0030, -0.0030};
    static const double kry[6] = {0.0025, 0.0025, -0.0035, -0.0035, 0.0010, 0.0010};
    static const double krz[6] = {0.0030, -0.0030, 0.0030, -0.0030, 0.0030, -0.0030};
    const double heave = 0.2 * v[2] + 1e-7 * v[2] * v[2];
    for (int i = 0; i < 6; ++i)
        c[i] = gain * (heave + kx[i] * v[0] + ky[i] * v[1] + krx[i] * v[3] + kry[i] * v[4] + krz[i] * v[5]);
}

SimBoard::Model::Inputs SimBoard::inputs(uint32_t mask) const {
    Model::Inputs in;
    in.healthy = fieldGood() && !alarm && !estop;
    in.torque = torque; in.pulse = pulse;
    in.position = (int32_t)pos[0]; in.target = (int32_t)target[0]; in.pad_count = (int32_t)(pos[0] + pad_off);
    in.pad_error = (int32_t)std::labs(pad_off);
    for (int i = 0; i < 6; ++i) {
        if ((mask >> i) & 1) {
            const long m = std::max(std::labs(pos[i]), std::labs(target[i]));
            if (m > in.span) in.span = (int32_t)m;
        } else if (i && (pos[i] != 0 || target[i] != 0)) in.other_axes_zero = false;
    }
    // Rev 10: the parts of healthy, the pose stage at rest and the latched stop counts.
    // A legacy board (rev 9 and older) never reaches a hold (its COM:STOP faults directly), and
    // its reference at rest does not depend on the field, as on the rev 9 bench firmware.
    in.io_ok = true;
    in.estop = estop;
    in.power_ok = legacy() ? true : fieldGood();
    in.alarm = alarm;
    in.parked = eng == 0 && stageHome((uint8_t)mask);
    in.exact = true;
    for (int i = 0; i < 6; ++i) {
        if (pos[i] != stop_pos[i] || target[i] != stop_pos[i]) in.moved = true;
        if (unc[i] != 0) in.exact = false;
    }
    return in;
}

void SimBoard::halt() {
    pulse = false; pose_on = false;
    for (int i = 0; i < 6; ++i) target[i] = pos[i];
}

// Every stop: the six counts are latched and (rev 10) reported in a COM:HELD line.
void SimBoard::stopped(bool hard) {
    halt();
    for (int i = 0; i < 6; ++i) {
        stop_pos[i] = pos[i];
        if (hard) unc[i] += unc_inject;
    }
    if (model.phase == Model::FAULT && !legacy()) torque = false;
    if (legacy()) return;
    reply(sfmt("COM:HELD phase=%d ref=%d reason=%s pos=%ld,%ld,%ld,%ld,%ld,%ld unc=%ld,%ld,%ld,%ld,%ld,%ld", (int)model.phase,
               model.referenced ? 1 : 0, model.reason, stop_pos[0], stop_pos[1], stop_pos[2], stop_pos[3], stop_pos[4], stop_pos[5],
               unc[0], unc[1], unc[2], unc[3], unc[4], unc[5]));
}

void SimBoard::verdict(bool ok, int kind, uint32_t token) {
    reply(sfmt("COM:%s kind=%d token=%lu arm_id=%lu", ok ? "ACCEPT" : "REJECT", kind, (unsigned long)token, (unsigned long)model.arm_id));
}

void SimBoard::ikCounts(const double v[6], double c[6]) const {
    if (!ik) { fakeIkUm(v, ik_gain, c); return; }
    ik(v, c);
    for (int i = 0; i < 6; ++i) c[i] *= ik_gain;
}

// Pose stage engagement, rev 10 (R14PoseStage.h): same states, counters and rules for a
// stream gap, a jump packet and the rejoin; the ease is linear here.
bool SimBoard::stageHome(uint8_t mask) const {
    if (eng_g != 0.0 || eng_b != 0.0) return false;
    for (int i = 0; i < 6; ++i) if (((mask >> i) & 1) && (target[i] != 0 || want[i] != 0)) return false;
    return true;
}

void SimBoard::stageRebase() {
    bool away = false;
    for (int i = 0; i < 6; ++i) {
        eng_base[i] = ((model.mask >> i) & 1) ? target[i] : 0;
        if (eng_base[i]) away = true;
    }
    eng_g = 0.0; eng_b = away ? 1.0 : 0.0; eng_frozen = false;
}

void SimBoard::stageStart() {
    for (int i = 0; i < 6; ++i) { want[i] = target[i] = pos[i]; pose_in[i] = pose_prev[i] = pose_use[i] = 0; }
    stageRebase();
    for (int i = 0; i < 6; ++i) if (!((model.mask >> i) & 1)) want[i] = 0;
    eng = 0; eng_first = true; eng_run = 0; eng_new = false; eng_rx = eng_prev_rx = -1e9;
    gaps = jumps = rejoins = 0;
    clamp = sat = 0;
}

void SimBoard::stageStep(double t, bool park) {
    const double gap = tune_tail[2] / 1000.0;
    const bool stale = t - eng_rx > gap;
    bool jump = false, late = false;
    if (eng_new) {
        eng_new = false;
        const bool row = eng_run > 0 && eng_rx - eng_prev_rx <= gap;
        for (int i = 0; i < 6 && row; ++i)
            if (std::labs(pose_in[i] - pose_prev[i]) > (i < 3 ? tune_tail[3] : tune_tail[4])) jump = true;
        late = eng_run > 0 && !row;
        eng_run = row && !jump ? std::min(eng_run + 1, 255) : 1;
        eng_prev_rx = eng_rx;
        for (int i = 0; i < 6; ++i) pose_prev[i] = pose_in[i];
    }
    // Three good packets to come back; one is enough at a start.
    const bool fresh = !stale && eng_run >= (eng_first ? 1 : 3);
    const bool lost = stale || jump || late;
    switch (eng) {
    case 0:
        if (park) { if (eng_b > 0.0) eng = 3; }
        else if (fresh) { stageRebase(); eng_first = false; eng = 1; }
        break;
    case 1: case 2:
        if (lost) { eng_frozen = true; if (jump) ++jumps; else ++gaps; eng = 3; }
        else if (park) eng = 3;
        else if (eng == 1 && eng_g >= 1.0 && eng_b <= 0.0) eng = 2;
        break;
    case 3:
        if (lost) { if (jump && !eng_frozen) ++jumps; eng_frozen = true; }
        if (fresh && !park) eng = 4;
        else if (stageHome(model.mask)) eng = 0;
        break;
    default:
        if (lost || park) { if (jump) ++jumps; else if (lost) ++gaps; eng_frozen = true; eng = 3; }
        else { stageRebase(); ++rejoins; eng = 1; }
        break;
    }
    const double din = 1.0 / std::max(1L, tune_tail[0]), dout = 1.0 / std::max(1L, tune_tail[1]);
    if (eng == 1) { eng_g += din; eng_b -= din; }
    else if (eng == 3) { eng_g -= dout; eng_b -= dout; }
    if (eng_g > 1.0 - 1e-9) eng_g = 1.0;
    if (eng_g < 1e-9) eng_g = 0.0;
    if (eng_b < 1e-9) eng_b = 0.0;
    // A lost stream freezes the pose; a jump packet is never applied.
    if (!eng_frozen) for (int i = 0; i < 6; ++i) pose_use[i] = pose_in[i];
    double p[6], c[6];
    for (int i = 0; i < 6; ++i) p[i] = eng_g * (double)pose_use[i];
    ikCounts(p, c);
    bool hit = false;
    for (int i = 0; i < 6; ++i) {
        long w = std::lround(c[i]);
        if ((model.mask >> i) & 1) {
            if (eng_b > 0.0) w += std::lround(eng_b * (double)eng_base[i]);
            if (w > tune[1]) { w = tune[1]; hit = true; }
            if (w < -tune[1]) { w = -tune[1]; hit = true; }
        }
        want[i] = w;
    }
    if (hit) ++clamp;
}

void SimBoard::receive(const std::string& cmd, double t) {
    now = t;
    log.push_back(cmd);
    const uint64_t us = (uint64_t)(t * 1e6);
    unsigned long a = 0, b = 0;
    long v[15] = {0};
    int n = 0;
    if (cmd == "FINGERPRINT?") reply("FINGERPRINT:10BDA3538C0C,fw=1.0.0,proto=1,platform=mini6dof");
    else if (cmd == "VERSION?") reply("VERSION:1.0.0,proto=2,date=Nov 18 2026,time=12:06:22");
    else if (cmd == "FIXTURE?") {
        if (legacy())
            reply(sfmt("COM_CONFIG:rev=%d,axis_mask=1,required_drive_mask=63,hall_required=0,move_cap=350,window=500,hz_max=100,"
                       "heartbeat_ms=250,normal_motion_locked=1,track_mask_max=63,track_window=10500,track_rate_max=20000,pose_rate_max=200000%s", config_rev, config_extra.c_str()));
        else   // the line of controller/include/FixtureConfig.h, rev 10
            reply(sfmt("COM_CONFIG:rev=%d,axis_mask=1,required_drive_mask=63,hall_required=0,move_cap=350,window=500,"
                       "heartbeat_ms=250,normal_motion_locked=1,track_mask_max=63,track_window=10500,track_rate_max=20000,pose_rate_max=200000,"
                       "engage=1,in_ms=3000,out_ms=3000,gap_ms=100%s", config_rev, config_extra.c_str()));
        reply("FIXTURE:rev=1,hall_mask=0,estop_present=1,hw_estop=0,hw_all_torque=0,motion_locked=1");
    } else if (cmd == "COM:STATUS") {
        const Model::Inputs in = inputs(model.mask);
        std::string s = sfmt("COM:state=%d ready=1 ref=%d token=%lu arm_id=%lu pos=%ld target=%ld pad=%ld mask=%d goal=%ld span=%ld perr=%ld "
                   "raw_estop=%d reason=%s sample_us=%lld time_us=%lld",
                   (int)model.phase, model.referenced ? 1 : 0, (unsigned long)model.token, (unsigned long)model.arm_id, pos[0], target[0],
                   pos[0] + pad_off, (int)model.mask, (long)model.track_goal, (long)in.span, (long)in.pad_error, estop ? 1 : 0, model.reason,
                   (long long)us, (long long)us);
        if (!legacy()) s += stageText(in);
        reply(s);
    } else if (cmd == "COM:AXES?" && !legacy()) {
        const Model::Inputs in = inputs(model.mask);
        reply(sfmt("AXES:phase=%d ref=%d away=%d exact=%d pos=%ld,%ld,%ld,%ld,%ld,%ld tgt=%ld,%ld,%ld,%ld,%ld,%ld stop=%ld,%ld,%ld,%ld,%ld,%ld "
                   "unc=%ld,%ld,%ld,%ld,%ld,%ld", (int)model.phase, model.referenced ? 1 : 0, model.away ? 1 : 0, in.exact ? 1 : 0,
                   pos[0], pos[1], pos[2], pos[3], pos[4], pos[5], target[0], target[1], target[2], target[3], target[4], target[5],
                   stop_pos[0], stop_pos[1], stop_pos[2], stop_pos[3], stop_pos[4], stop_pos[5], unc[0], unc[1], unc[2], unc[3], unc[4], unc[5]));
    } else if (cmd == "R14:STATUS") {
        reply(sfmt("R14:iox=1 adc=1 fresh=1 hall_nc=0x00 alarms=0x%02x field_good_local=%d field_fault=0 pulse_enable=%d torque_q_all=%d "
                   "vcc5_mv=5010 motion_qualified=0", alarm ? 4 : 0, fieldGood() ? 1 : 0, pulse ? 1 : 0, torque ? 1 : 0));
    } else if (cmd == "R14:FIELD=1") { if (!field) { field = true; field_t0 = t; } reply("R14:FIELD request queued; verify R14:STATUS and remote voltage"); }
    else if (cmd == "R14:FIELD=0") { field = false; reply("R14:FIELD request queued; verify R14:STATUS and remote voltage"); }
    else if (cmd == "COM:STOP") {
        if (legacy()) {
            // Rev 9 and older: every stop is a fault and drops the reference.
            model.fault("STOP_OR_EXTERNAL_FAULT");
            stopped(true);
        } else if (model.abort(inputs(model.mask)) == Model::STOP) {
            // Rev 10: a hold (counts and reference kept) where the model grants one, a fault otherwise.
            stopped(true);
        } else pulse = false;   // idle, held or faulted: only the inhibit is asserted again
        reply("COM:STOP requested; pulse inhibit asserted");
    } else if (cmd == "COM:ENG?" || cmd == "COM:ENG? RESET") {
        reply(sfmt("ENG:isr=1000 cyc=700 max=1190 gap_min=310 gap_sum=0 dneg=0 dpos=0 dbig=0 mpos=0 since_max=0 booked=0 resync=0 "
                   "skip_max=1 guard_cap=%u period=960 dir_invert=%d", guard_cap, dir_invert));
    } else if ((cmd == "COM:ENGMODE?" || sscanf(cmd.c_str(), "COM:ENGMODE %ld %ld", &v[0], &v[1]) == 2) && !engmode_unknown) {
        // As the firmware: a change is refused unless the engine is stopped; the reply
        // always carries the mode in force.
        int ok = 1;
        if (cmd != "COM:ENGMODE?") {
            ok = !engmode_refuse && !model.active() && (v[0] == 0 || v[0] == 1) && v[1] >= 0 && v[1] <= 479 ? 1 : 0;
            if (ok) { eng_mode = (int)v[0]; eng_entry = (int)v[1]; }
        }
        reply(sfmt("ENGMODE:ok=%d mode=%d entry=%d shift=663 boundary_eff=937 tvoff_eff=0 beat=1 loops=0 parked=0 loop_core=1 "
                   "deadman=%ld flash_ops=0 tv_fail=0 ipc=0", ok, eng_mode, eng_entry, eng_deadman));
    } else if (cmd == "COM:ENGF?" && config_rev >= 7) {
        const bool locked = frame_locked && !(frame_unlock_after >= 0 && frame_reads >= frame_unlock_after);
        ++frame_reads;
        reply(sfmt("ENGF:boundary=640 band_before=128 band_after=64 upmethod=2 locked=%d acq_pulls=0 lock_retries=0 ref_early=0 "
                   "write_slow=0 write_unsure=%ld late_max=796 late_min=10 wr_min=236 band_spin=0", locked ? 1 : 0, write_unsure));
    } else if (cmd == "COM:TUNE?") {
        std::string s = sfmt("TUNE:rate=%ld window=%ld lp_mhz=%ld q_milli=%ld interp=%ld div=%ld slew_um_s=%ld slew_urad_s=%ld lead_us=%ld lead_tau_us=%ld tick_us=500",
                   tune[0], tune[1], tune[2], tune[3], tune[4], tune[5], tune[6], tune[7], tune[8], tune[9]);
        if (!legacy()) s += sfmt(" in_ms=%ld out_ms=%ld gap_ms=%ld jump_um=%ld jump_urad=%ld", tune_tail[0], tune_tail[1], tune_tail[2], tune_tail[3], tune_tail[4]);
        reply(s);
    } else if (cmd == "COM:POSE?") {
        std::string s = sfmt("POSE:on=%d mask=%d want0=%ld want1=%ld want2=%ld want3=%ld want4=%ld want5=%ld last0=%ld lim=%ld clamp=%ld sat=%ld evals=100 ik_us=40 ik_max=61 cap=0",
                   pose_on ? 1 : 0, (int)model.mask, want[0], want[1], want[2], want[3], want[4], want[5], target[0], lim_inject, clamp,
                   sat + sat_inject);
        if (!legacy()) s += stageText(inputs(model.mask));
        reply(s);
    } else if (sscanf(cmd.c_str(), "COM:IK? %ld %ld %ld %ld %ld %ld", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
        double p[6], c[6];
        for (int i = 0; i < 6; ++i) p[i] = (double)v[i];
        ikCounts(p, c);
        reply(sfmt("IK:c0=%ld c1=%ld c2=%ld c3=%ld c4=%ld c5=%ld lim=0 us=40", std::lround(c[0]), std::lround(c[1]), std::lround(c[2]),
                   std::lround(c[3]), std::lround(c[4]), std::lround(c[5])));
    } else if ((n = sscanf(cmd.c_str(), "COM:TUNE %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld %ld", &v[0], &v[1], &v[2], &v[3], &v[4],
                           &v[5], &v[6], &v[7], &v[8], &v[9], &v[10], &v[11], &v[12], &v[13], &v[14])) >= 10) {
        // The engagement tail (in_ms out_ms gap_ms jump_um jump_urad) exists from rev 10 on;
        // values left out take the defaults, as in the firmware.
        long tail[5] = {3000, 3000, 100, 2000, 20000};
        for (int i = 0; i < n - 10; ++i) tail[i] = v[10 + i];
        if (n > 10 && legacy()) { reply("COM:ERR invalid command or bounds"); return; }
        const bool ok = !model.active() && v[0] >= 2000 && v[0] <= 200000 && v[1] >= 1 && v[1] <= 10500 &&
                        tail[0] >= 500 && tail[0] <= 20000 && tail[1] >= 500 && tail[1] <= 20000 && tail[2] >= 30 && tail[2] <= 200 &&
                        tail[3] > 0 && tail[3] <= 50000 && tail[4] > 0 && tail[4] <= 500000;
        if (ok) {
            for (int i = 0; i < 10; ++i) tune[i] = v[i];
            for (int i = 0; i < 5; ++i) tune_tail[i] = tail[i];
            model.in_ms = (uint32_t)tail[0]; model.out_ms = (uint32_t)tail[1];
        }
        if (!no_tune_echo) verdict(ok, 7, 0);
    } else if (sscanf(cmd.c_str(), "COM:REF %lu %lu", &a, &b) == 2) {
        const bool ok = model.reference((uint32_t)a, us, inputs((uint32_t)b), (uint32_t)b);
        if (ok) {
            halt();
            for (int i = 0; i < 6; ++i) if (i == 0 || ((b >> i) & 1)) { offset[i] += pos[i]; pos[i] = target[i] = 0; want[i] = 0; }
            for (int i = 0; i < 6; ++i) { stop_pos[i] = pos[i]; unc[i] = 0; }
            eng = 0; eng_g = eng_b = 0.0;
            pad_off = 0; travel = 0.0;
        }
        verdict(ok, 1, (uint32_t)a);
    } else if (sscanf(cmd.c_str(), "COM:ARM %lu", &a) == 1) {
        verdict(model.arm((uint32_t)a, us, inputs(model.mask)), 2, (uint32_t)a);
    } else if (sscanf(cmd.c_str(), "COM:REARM %lu", &a) == 1 && !legacy()) {
        verdict(model.rearm((uint32_t)a, us, inputs(model.mask)), 10, (uint32_t)a);
    } else if (sscanf(cmd.c_str(), "COM:KEEP %lu %lu", &a, &b) == 2) {
        verdict(model.keep((uint32_t)a, (uint32_t)b, us), 3, (uint32_t)a);
    } else if (sscanf(cmd.c_str(), "COM:DISARM %lu %lu", &a, &b) == 2) {
        const bool ok = model.disarm((uint32_t)a, (uint32_t)b, inputs(model.mask));
        if (ok) stopped(false);
        verdict(ok, 6, (uint32_t)a);
    } else if (sscanf(cmd.c_str(), "COM:PARK %lu %lu", &a, &b) == 2 && !legacy()) {
        // Clean stop: the stage eases home. From ARMED it starts at the present counts.
        const bool was_armed = model.phase == Model::ARMED;
        const bool ok = model.park((uint32_t)a, (uint32_t)b, us, inputs(model.mask));
        if (ok && was_armed) { stageStart(); pose_on = true; }
        verdict(ok, 9, (uint32_t)a);
    } else if (sscanf(cmd.c_str(), "COM:TRACK %lu %lu %ld %ld", &a, &b, &v[0], &v[1]) == 4) {
        if (!model.track((uint32_t)a, (uint32_t)b, (int32_t)v[1], (uint32_t)v[0], us, inputs(model.mask))) verdict(false, 5, (uint32_t)a);
    } else if (sscanf(cmd.c_str(), "COM:POSE %lu %lu %ld %ld %ld %ld %ld %ld %ld", &a, &b, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6]) == 9) {
        bool bounds = true;
        for (int i = 0; i < 3; ++i) bounds = bounds && std::labs(v[1 + i]) <= 200000 && std::labs(v[4 + i]) <= 700000;
        if (!bounds) { reply("COM:ERR invalid command or bounds"); return; }
        if (!model.pose((uint32_t)a, (uint32_t)b, (uint32_t)v[0], us, inputs(model.mask))) { verdict(false, 8, (uint32_t)a); return; }
        if (!pose_on) {
            pose_on = true; clamp = sat = 0;
            if (!legacy()) stageStart();
        }
        if (!legacy()) {
            // The stage (one evaluation per millisecond in step()) turns the pose into counts.
            for (int i = 0; i < 6; ++i) pose_in[i] = v[1 + i];
            eng_rx = t; eng_new = true;
            return;
        }
        double p[6], c[6];
        for (int i = 0; i < 6; ++i) p[i] = (double)v[1 + i];
        ikCounts(p, c);
        for (int i = 0; i < 6; ++i) {
            long w = std::lround(c[i]);
            if ((model.mask >> i) & 1) {
                if (w > tune[1]) { w = tune[1]; ++clamp; }
                if (w < -tune[1]) { w = -tune[1]; ++clamp; }
            }
            want[i] = w;
        }
    } else reply("COM:ERR invalid command or bounds");
}

std::string SimBoard::stageText(const Model::Inputs& in) const {
    return sfmt(" eng=%d g=%ld b=%ld parked=%d gaps=%ld jumps=%ld rejoins=%ld away=%d exact=%d", eng, std::lround(eng_g * 1000.0),
                std::lround(eng_b * 1000.0), in.parked ? 1 : 0, gaps, jumps, rejoins, model.away ? 1 : 0, in.exact ? 1 : 0);
}

// One millisecond of firmware time.
void SimBoard::step(double t) {
    now = t;
    const uint64_t us = (uint64_t)(t * 1e6);
    const bool posing = (model.phase == Model::TRACKING || model.phase == Model::PARKING) && model.pose_mode;
    // The field supply carries the drive torque: without it the torque readback drops.
    if (!legacy() && torque && !field) torque = false;
    if (posing) {
        if (!legacy() && pose_on) stageStep(t, model.phase == Model::PARKING);
        long goal = 0;
        for (int i = 0; i < 6; ++i) if (((model.mask >> i) & 1) && std::labs(want[i]) > std::labs(goal)) goal = want[i];
        model.pose_goal((int32_t)goal);
    }
    Model::Action act = model.tick(us, inputs(model.mask));
    if (legacy()) {
        // Rev 9 and older know neither the park nor the hold: a lost host is a fault.
        if (model.phase == Model::PARKING || model.phase == Model::HELD ||
            (model.phase == Model::OFF && act == Model::STOP && !std::strcmp(model.reason, "HOST_LOST_DISARMED_REFERENCE_KEPT")))
            act = model.fault("HOST_HEARTBEAT_LOST");
    }
    if (act == Model::TORQUE || model.phase == Model::TORQUE_WAIT) torque = true;
    if (act == Model::ARM_EDGE) pulse = true;
    if (act == Model::STOP) stopped(model.phase == Model::FAULT || model.phase == Model::HELD);
    if (model.phase == Model::TRACKING || model.phase == Model::PARKING) {
        const long per_ms = model.pose_mode ? std::max(1L, tune[0] / 1000) : 20;
        for (int i = 0; i < 6; ++i) if ((model.mask >> i) & 1) {
            target[i] = model.pose_mode ? want[i] : (long)model.track_goal;
            long d = target[i] - pos[i];
            if (d > per_ms) d = per_ms;
            if (d < -per_ms) d = -per_ms;
            pos[i] += d;
            if (i == 0) { travel += std::labs(d); guard_cap += (uint32_t)(std::labs(d) / 8); }
        }
        if (model.pose_mode && drift && travel > 1000.0) pad_off = drift;
    }
}
// ---------------------------------------------------------------------------------
// SimTransport
// ---------------------------------------------------------------------------------

SimTransport::SimTransport(Clock clock) : clock_(std::move(clock)) {
    if (!clock_) {
        const auto t0 = std::chrono::steady_clock::now();
        clock_ = [t0] { return 100.0 + std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    }
}

void SimTransport::setReplyGrouping(int lines_per_payload, bool crlf) {
    std::lock_guard<std::mutex> lock(mutex_);
    lines_per_payload_ = lines_per_payload < 1 ? 1 : lines_per_payload;
    crlf_ = crlf;
}

// The board runs in whole milliseconds and never ahead of the clock, so a command
// stamped `now` is always older than the next firmware step.
void SimTransport::advanceLocked(double now) {
    if (!started_) { started_ = true; board_t_ = now; board_.now = now; return; }
    while (board_t_ + 0.001 <= now) {
        board_t_ += 0.001;
        board_.step(board_t_);
    }
}

void SimTransport::advance() {
    std::lock_guard<std::mutex> lock(mutex_);
    advanceLocked(clock_());
}

double SimTransport::boardTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return board_t_;
}

void SimTransport::dropLink() { open_.store(false); }

void SimTransport::injectFault(const char* reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    advanceLocked(clock_());
    board_.model.fault(reason);
    board_.stopped(true);
}

void SimTransport::commandLocked(const std::string& cmd, double now) {
    advanceLocked(now);
    commands_.fetch_add(1);
    board_.receive(cmd, now);
}

bool SimTransport::sendCommand(const char* cmd) {
    if (!open_.load() || !cmd) return false;
    const size_t len = strlen(cmd);
    if (len == 0 || len > 254) return false;   // same bound as SerialPort::sendCobsCommand
    std::lock_guard<std::mutex> lock(mutex_);
    tx_bytes_.fetch_add((int)len + 3);
    commandLocked(cmd, clock_());
    return true;
}

// Raw bytes as they would go to the port in COBS mode: frames ended by 0x00. A CH_CMD
// frame is a command for the board; empty frames (the 0x00 resync burst) and motion
// frames are accepted and ignored, as the commissioning firmware does not act on them here.
bool SimTransport::write(const uint8_t* data, int len) {
    if (!open_.load() || !data || len < 0) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    tx_bytes_.fetch_add(len);
    for (int i = 0; i < len; ++i) {
        if (data[i] != 0x00) {
            if (rx_acc_.size() < 512) rx_acc_.push_back(data[i]);
            continue;
        }
        cobs_delimiters_.fetch_add(1);
        if (rx_acc_.empty()) continue;
        uint8_t dec[512];
        const int n = cobs_decode(rx_acc_.data(), (int)rx_acc_.size(), dec);
        rx_acc_.clear();
        if (n < 1) { cobs_fail_.fetch_add(1); continue; }
        cobs_ok_.fetch_add(1);
        if (dec[0] == COBS_CH_CMD && n > 1) commandLocked(std::string((const char*)dec + 1, (size_t)(n - 1)), clock_());
    }
    return true;
}

bool SimTransport::sendCobsData(const uint32_t raw[6], int bit_depth) {
    (void)raw; (void)bit_depth;
    return open_.load();
}

bool SimTransport::sendCobsDataRaw(const float raw[6]) {
    (void)raw;
    return open_.load();
}

std::vector<std::string> SimTransport::drainLines() {
    std::vector<std::string> payloads;
    if (!open_.load()) return payloads;
    std::lock_guard<std::mutex> lock(mutex_);
    advanceLocked(clock_());
    std::vector<std::string> lines;
    lines.swap(board_.out);
    const bool bare = lines_per_payload_ == 1 && !crlf_;
    std::string cur;
    int in_cur = 0;
    for (const std::string& l : lines) {
        if (bare) { payloads.push_back(l); continue; }
        cur += l;
        cur += crlf_ ? "\r\n" : "\n";
        if (++in_cur >= lines_per_payload_) { payloads.push_back(cur); cur.clear(); in_cur = 0; }
    }
    if (in_cur) payloads.push_back(cur);
    for (const std::string& p : payloads) { rx_bytes_.fetch_add((int)p.size() + 3); cobs_resp_.fetch_add(1); }
    return payloads;
}

}  // namespace r14sim
