/*
 * tick_bench (ENGINE M1 test tool): the motion tick's timing harness. It runs eng::TickClock (motion_tick.h, the engine's own
 * clock) on a thread exactly as the engine does and measures, against QueryPerformanceCounter:
 *   lateness (wake - scheduled), period error (interval - 1/hz): mean, p50, p99, p99.9, max; ticks late > 1 ms; missed
 *   (skipped) grid points; drift (mean lateness of the first and the last tenth of the run); CPU of the tick thread
 *   (its cycle count at the nominal clock); holds seen (lateness > 60 ms); after an injected hold: the ticks of the first
 *   period after it (the policy says exactly one: no catch-up burst) and the grid points skipped.
 *
 *   tick_bench --hz 1000 --secs 30 [--wait hires|spin|sleep1|tq] [--prio highest|tc|normal|above] [--mmcss] [--affinity N]
 *              [--spin-us 300] [--load N] [--hold-ms 200 --hold-every 10] [--json FILE] [--label TEXT]
 *   tick_bench --burn N --secs S        (the load: N busy threads, normal priority, its own process)
 * Exit 0; the JSON line goes to stdout (and --json appends it to FILE).
 */
#include "motion_tick.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>
#include <atomic>

using namespace eng;

static double nominal_hz() {
    HKEY k; DWORD mhz = 0, sz = sizeof(mhz);
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"HARDWARE\\DESCRIPTION\\System\\CentralProcessor\\0", 0, KEY_READ, &k) == ERROR_SUCCESS) {
        RegQueryValueExW(k, L"~MHz", nullptr, nullptr, (BYTE*)&mhz, &sz); RegCloseKey(k);
    }
    return mhz ? mhz * 1e6 : 2e9;
}

static int burn(int n, double secs) {
    std::atomic<bool> stop{false};
    std::vector<std::thread> th;
    for (int i = 0; i < n; ++i) th.emplace_back([&] { volatile double x = 1; while (!stop.load(std::memory_order_relaxed)) x = x * 1.0000001 + 1e-9; });
    Sleep(DWORD(secs * 1000)); stop.store(true);
    for (auto& t : th) t.join();
    return 0;
}

static double q(std::vector<double>& v, double p) {
    if (v.empty()) return 0;
    return v[std::min(v.size() - 1, size_t(p * double(v.size() - 1) + 0.5))];
}

int main(int argc, char** argv) {
    TickConfig c; double secs = 10; int load = 0, burn_n = 0; double hold_ms = 0, hold_every = 10; std::string json, label;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto nx = [&]() { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
        if (a == "--hz") c.hz = atoi(nx().c_str());
        else if (a == "--secs") secs = atof(nx().c_str());
        else if (a == "--wait") { std::string w = nx(); c.wait = w == "spin" ? TickWait::SpinAssist : w == "sleep1" ? TickWait::Sleep1 : w == "tq" ? TickWait::TimerQueue : TickWait::HiResTimer; }
        else if (a == "--prio") { std::string p = nx(); c.priority = p == "tc" ? THREAD_PRIORITY_TIME_CRITICAL : p == "normal" ? THREAD_PRIORITY_NORMAL : p == "above" ? THREAD_PRIORITY_ABOVE_NORMAL : THREAD_PRIORITY_HIGHEST; }
        else if (a == "--mmcss") c.mmcss = true;
        else if (a == "--throttle") c.no_throttle = false;
        else if (a == "--affinity") c.affinity = DWORD_PTR(1) << atoi(nx().c_str());
        else if (a == "--spin-us") c.spin_us = atof(nx().c_str());
        else if (a == "--load") load = atoi(nx().c_str());
        else if (a == "--burn") burn_n = atoi(nx().c_str());
        else if (a == "--hold-ms") hold_ms = atof(nx().c_str());
        else if (a == "--hold-every") hold_every = atof(nx().c_str());
        else if (a == "--json") json = nx();
        else if (a == "--label") label = nx();
    }
    if (burn_n) return burn(burn_n, secs);
    PROCESS_INFORMATION lp; memset(&lp, 0, sizeof(lp));
    if (load > 0) {   // another process loading the cores
        wchar_t exe[MAX_PATH]; GetModuleFileNameW(nullptr, exe, MAX_PATH);
        std::wstring cmd = L"\"" + std::wstring(exe) + L"\" --burn " + std::to_wstring(load) + L" --secs " + std::to_wstring(int(secs + 3));
        STARTUPINFOW si; memset(&si, 0, sizeof(si)); si.cb = sizeof(si);
        CreateProcessW(exe, &cmd[0], nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &lp);
        Sleep(500);
    }
    const double cpu_hz = nominal_hz();
    std::vector<double> late, per; late.reserve(size_t(c.hz * secs * 1.1)); per.reserve(late.capacity());
    uint64_t skipped = 0, late1 = 0, holds60 = 0, inj = 0, burst_after_hold = 0, skipped_in_holds = 0;
    ULONG64 cyc0 = 0, cyc1 = 0;
    double expect_skip = 0, min_after_hold = 1e9, stall_max = 0;
    std::thread th([&] {
        TickClock clk; clk.begin(c);
        QueryThreadCycleTime(GetCurrentThread(), &cyc0);
        const double t_end = tick_qpc() + secs;
        double prev_now = 0, prev_tick = 0, next_hold = hold_ms > 0 ? tick_qpc() + hold_every : 1e300, hold_end = 0;
        int after_hold_ticks = -1;
        TickResult r;
        while (clk.next(r)) {
            if (r.now >= t_end) break;
            late.push_back(r.late_ms);
            if (prev_now > 0) per.push_back((r.now - prev_now) * 1000.0 - 1000.0 / c.hz);
            prev_now = r.now;
            skipped += r.skipped;
            if (r.late_ms > 1.0) ++late1;
            {   // a stall as the tick saw it: the skipped grid points plus the lateness (the hold rule hides the lateness itself)
                const double stall = double(r.skipped) * 1000.0 / c.hz + r.late_ms;
                if (stall > 60.0) ++holds60;
                if (stall > stall_max) stall_max = stall;
            }
            if (after_hold_ticks >= 0) {   // the first 3 intervals after a hold: none may be shorter than half a period (a burst)
                if (prev_tick > 0 && r.now - prev_tick < 0.5 / c.hz) ++burst_after_hold;
                min_after_hold = std::min(min_after_hold, (r.now - prev_tick) * 1000.0);
                if (++after_hold_ticks >= 3) after_hold_ticks = -1;
            }
            prev_tick = r.now;
            if (r.now >= next_hold) {     // an injected hold of this thread (as the PC's process-wide holds look to it)
                const double h0 = tick_qpc(); Sleep(DWORD(hold_ms)); hold_end = tick_qpc();
                ++inj; next_hold += hold_every;
                expect_skip += (hold_end - h0) * c.hz;   // grid points that passed in the hold
                TickResult r2; clk.next(r2); skipped_in_holds += r2.skipped;
                late.push_back(r2.late_ms); skipped += r2.skipped;
                min_after_hold = std::min(min_after_hold, (r2.now - prev_tick) * 1000.0);
                prev_now = r2.now; prev_tick = r2.now; after_hold_ticks = 0;
            }
        }
        QueryThreadCycleTime(GetCurrentThread(), &cyc1);
    });
    th.join();
    if (lp.hProcess) { WaitForSingleObject(lp.hProcess, 10000); CloseHandle(lp.hProcess); CloseHandle(lp.hThread); }
    const size_t n = late.size(), tenth = std::max<size_t>(1, n / 10);
    double d0 = 0, d1 = 0; for (size_t i = 0; i < tenth; ++i) { d0 += late[i]; d1 += late[n - 1 - i]; } d0 /= tenth; d1 /= tenth;
    double lm = 0; for (double x : late) lm += x; lm /= std::max<size_t>(1, n);
    double pm = 0, pa = 0; for (double x : per) { pm += x; pa += std::fabs(x); } pm /= std::max<size_t>(1, per.size()); pa /= std::max<size_t>(1, per.size());
    std::vector<double> ls = late, ps; ps.reserve(per.size()); for (double x : per) ps.push_back(std::fabs(x));
    std::sort(ls.begin(), ls.end()); std::sort(ps.begin(), ps.end());
    const double cpu = double(cyc1 - cyc0) / cpu_hz / secs * 100.0;
    char b[2048];
    snprintf(b, sizeof(b),
             "{\"label\":\"%s\",\"hz\":%d,\"secs\":%.0f,\"wait\":\"%s\",\"prio\":%d,\"mmcss\":%d,\"affinity\":%llu,\"spin_us\":%.0f,\"load\":%d,"
             "\"ticks\":%zu,\"expected\":%.0f,\"late_mean_ms\":%.4f,\"late_p50_ms\":%.4f,\"late_p99_ms\":%.4f,\"late_p999_ms\":%.4f,\"late_max_ms\":%.3f,"
             "\"per_err_mean_ms\":%.5f,\"per_abs_mean_ms\":%.4f,\"per_abs_p50_ms\":%.4f,\"per_abs_p99_ms\":%.4f,\"per_abs_p999_ms\":%.4f,\"per_abs_max_ms\":%.3f,"
             "\"late_over_1ms\":%llu,\"missed\":%llu,\"holds_over_60ms\":%llu,\"drift_first_tenth_ms\":%.4f,\"drift_last_tenth_ms\":%.4f,\"cpu_pct\":%.3f,"
             "\"injected_holds\":%llu,\"hold_ms\":%.0f,\"skipped_in_holds\":%llu,\"expected_skipped_in_holds\":%.1f,\"min_interval_after_hold_ms\":%.3f,\"burst_after_hold\":%llu,\"stall_max_ms\":%.1f}",
             label.c_str(), c.hz, secs, tick_wait_name(c.wait), c.priority, c.mmcss ? 1 : 0, (unsigned long long)c.affinity, c.spin_us, load,
             n, secs * c.hz, lm, q(ls, .5), q(ls, .99), q(ls, .999), ls.empty() ? 0 : ls.back(),
             pm, pa, q(ps, .5), q(ps, .99), q(ps, .999), ps.empty() ? 0 : ps.back(),
             (unsigned long long)late1, (unsigned long long)skipped, (unsigned long long)holds60, d0, d1, cpu,
             (unsigned long long)inj, hold_ms, (unsigned long long)skipped_in_holds, expect_skip, inj ? min_after_hold : 0.0, (unsigned long long)burst_after_hold, stall_max);
    printf("%s\n", b); fflush(stdout);
    if (!json.empty()) { FILE* f = fopen(json.c_str(), "a"); if (f) { fprintf(f, "%s\n", b); fclose(f); } }
    return 0;
}
