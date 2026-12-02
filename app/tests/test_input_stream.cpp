/*
 * InputStreamStage unit test: no plugin DLL, no socket, no serial port, no
 * window. A fake plugin (same 1024-sample drop-oldest queue as the game
 * plugins, plugin_ring.h) and a virtual clock, so every number is exact and
 * repeatable. Synthetic arrivals, 10 ms apart.
 *
 * Exit code 0 = all checks passed.
 */
#include "input_stream.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <thread>
#include <vector>

static int g_checks = 0, g_fail = 0;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; \
    printf("  FAIL line %d: %s\n", __LINE__, #c); } } while (0)

// ── Fake plugin + virtual clock ─────────────────────────────────────
struct Sim {
    enum { QUEUE = 1024 };
    static constexpr double PLUGIN_CLOCK_OFFSET = -1234.5;   // plugin clock = host clock + this
    static constexpr double CLOCK_STEP = 20e-6;              // every clock read costs 20 us

    std::vector<double> arrivals;      // host-clock arrival time of sample i (seq = i + 1)
    size_t   next = 0;                 // first sample not yet arrived
    std::deque<StewartStreamSample> q;
    uint64_t overruns = 0;
    double   now = 0.0;
    uint32_t epoch = 1;
    bool     busy = false, none = false;

    void arrive() {                    // move everything that has arrived into the queue
        while (next < arrivals.size() && arrivals[next] <= now) {
            StewartStreamSample s;
            memset(&s, 0, sizeof(s));
            s.struct_size = sizeof(s);
            s.seq = next + 1;
            s.flags = STEWART_STREAM_SRC_TIME | (next == 0 ? STEWART_STREAM_RESYNC : STEWART_STREAM_SETTLED);
            s.t_arrival_s = arrivals[next] + PLUGIN_CLOCK_OFFSET;
            s.t_src_us = (uint64_t)(arrivals[next] * 1e6);
            for (int a = 0; a < 6; a++) s.output[a] = (float)((next + 1) % 1000) + (float)a;
            if (q.size() == QUEUE) { q.pop_front(); overruns++; }
            q.push_back(s);
            next++;
        }
    }
    int read(StewartStreamSample* out, int max, StewartStreamInfo* info, uint32_t* ep) {
        if (none) return InputStreamStage::READ_NONE;
        if (busy) return InputStreamStage::READ_BUSY;
        arrive();
        int n = 0;
        while (n < max && !q.empty()) { out[n++] = q.front(); q.pop_front(); }
        info->struct_size = sizeof(*info);
        info->t_now_s = now + PLUGIN_CLOCK_OFFSET;
        info->overruns = overruns;
        info->pending = q.size();
        info->last_seq = next;
        *ep = epoch;
        return n;
    }
    double clock() { double t = now; now += CLOCK_STEP; return t; }
};

static std::vector<double> synthetic(int n, double period) {
    std::vector<double> t;
    for (int i = 0; i < n; i++) t.push_back(1.0 + i * period);
    return t;
}

struct Pause { double at_s; double len_s; };

// Run the stage over the whole arrival list. The stream thread pumps every
// `pump_period`, except during the listed pauses (thread not scheduled).
static InputStreamCounters run(InputStreamStage& st, Sim& sim, double pump_period,
                               const std::vector<Pause>& pauses) {
    auto rd = [&](StewartStreamSample* o, int m, StewartStreamInfo* i, uint32_t* e) {
        return sim.read(o, m, i, e); };
    auto ck = [&]() { return sim.clock(); };
    const double end = sim.arrivals.back() + 0.5;
    size_t pi = 0;
    double t = 0.5;
    while (t < end) {
        if (pi < pauses.size() && t >= pauses[pi].at_s) { t += pauses[pi].len_s; pi++; }
        if (sim.now < t) sim.now = t;
        st.pump(rd, ck);
        t += pump_period;
    }
    return st.counters();
}

static void report(const char* name, const InputStreamCounters& c, size_t sent) {
    printf("  %-26s sent %zu drained %llu (%.4f %%) missing %llu overruns %llu "
           "delay mean %.3f max %.3f ms, excess gap max %.3f ms, max batch %u\n",
           name, sent, (unsigned long long)c.drained, 100.0 * (double)c.drained / (double)sent,
           (unsigned long long)c.seq_missing, (unsigned long long)c.overruns,
           c.delay_ms_mean, c.delay_ms_max, c.excess_gap_ms_max, c.max_batch);
}

int main() {
    const std::vector<double> arrivals = synthetic(20000, 0.010);
    const char* what = "synthetic 100/s, 20000 samples";
    const size_t N = arrivals.size();
    printf("test_input_stream: %s (%zu samples, %.2f s)\n", what, N, arrivals.back() - arrivals.front());

    // 1. Steady 1 ms pump: every sample, in order, added delay <= one pump period.
    {
        InputStreamStage st; st.allocate();
        Sim sim; sim.arrivals = arrivals;
        InputStreamCounters c = run(st, sim, 0.001, {});
        report("steady 1 ms pump", c, N);
        CHECK(c.drained == N);
        CHECK(c.first_seq == 1 && c.last_seq == N);
        CHECK(c.seq_breaks == 0 && c.seq_missing == 0 && c.overruns == 0);
        CHECK(c.resync == 1 && c.settled == N - 1);
        CHECK(c.src_time_back == 0);
        CHECK(c.delay_ms_max <= 1.2);
        CHECK(c.excess_gap_ms_max <= 1.2);
        CHECK(fabs(c.clock_offset_s + Sim::PLUGIN_CLOCK_OFFSET) < 1e-4);
        CHECK(c.clock_uncert_ms <= 0.011);
        CHECK(c.active && c.activations == 1 && c.epoch == 1);
        uint64_t h = 0; for (int i = 0; i < 8; i++) h += c.delay_hist[i];
        CHECK(h == N);
        CHECK(c.delay_hist[2] + c.delay_hist[3] + c.delay_hist[4] + c.delay_hist[5] +
              c.delay_hist[6] + c.delay_hist[7] == 0);
        // Tap holds the newest min(N, TAP_SIZE) rows, in order, values intact.
        std::vector<HostSample> rows; st.snapshot(rows);
        CHECK(rows.size() == (N < (size_t)InputStreamStage::TAP_SIZE ? N : (size_t)InputStreamStage::TAP_SIZE));
        bool ok = !rows.empty() && rows.back().s.seq == N;
        for (size_t i = 1; i < rows.size(); i++) if (rows[i].s.seq != rows[i - 1].s.seq + 1) ok = false;
        for (const HostSample& r : rows)
            for (int a = 0; a < 6; a++)
                if (r.s.output[a] != (float)(r.s.seq % 1000) + (float)a) ok = false;
        CHECK(ok);
    }

    // 2. The stream thread is held up for 181 / 473 / 1500 ms (the three
    //    longest frame stalls seen in the live lap). Nothing may be lost:
    //    the samples wait in the plugin queue and come out late, in order.
    {
        InputStreamStage st; st.allocate();
        Sim sim; sim.arrivals = arrivals;
        InputStreamCounters c = run(st, sim, 0.001, { {arrivals[N / 4], 0.181}, {arrivals[N / 2], 0.473},
                                                      {arrivals[3 * N / 4], 1.500} });
        report("pump held 181/473/1500 ms", c, N);
        CHECK(c.drained == N);
        CHECK(c.seq_breaks == 0 && c.seq_missing == 0 && c.overruns == 0);
        CHECK(c.delay_ms_max <= 1502.0);
        CHECK(c.delay_ms_max > 1480.0);     // synthetic: a sample every 10 ms
        CHECK(c.pump_gap_ms_max > 1499.0 && c.pump_gap_ms_max <= 1502.0);
        CHECK(c.max_batch > 1);
    }

    // 3. Held up longer than the plugin queue can cover (1024 samples): the
    //    loss is counted, by the plugin (overruns) and by the host (missing),
    //    and both agree with sent - drained. Nothing is lost silently.
    {
        InputStreamStage st; st.allocate();
        Sim sim; sim.arrivals = synthetic(6000, 0.010);
        InputStreamCounters c = run(st, sim, 0.001, { {11.0, 30.0} });
        report("pump held 30 s (overrun)", c, sim.arrivals.size());
        CHECK(c.drained < 6000);
        CHECK(c.overruns > 0);
        CHECK(c.seq_missing == c.overruns);
        CHECK(c.drained + c.seq_missing == 6000);
        CHECK(c.seq_breaks == 1);
    }

    // 4. Slow pump (16.7 ms, a render frame): still every sample, delay up
    //    to one period. Shows the count does not depend on the pump rate.
    {
        InputStreamStage st; st.allocate();
        Sim sim; sim.arrivals = arrivals;
        InputStreamCounters c = run(st, sim, 1.0 / 60.0, {});
        report("pump every 16.7 ms", c, N);
        CHECK(c.drained == N && c.seq_missing == 0);
        CHECK(c.delay_ms_max <= 17.0);
    }

    // 5. BUSY and NONE are counted / reported and take no sample; a new
    //    activation (epoch) starts the counters again.
    {
        InputStreamStage st; st.allocate();
        Sim sim; sim.arrivals = synthetic(300, 0.010);
        auto rd = [&](StewartStreamSample* o, int m, StewartStreamInfo* i, uint32_t* e) {
            return sim.read(o, m, i, e); };
        auto ck = [&]() { return sim.clock(); };
        sim.none = true;
        CHECK(st.pump(rd, ck) == InputStreamStage::READ_NONE);
        CHECK(!st.counters().active && st.counters().pumps == 0);
        sim.none = false;
        sim.now = 2.0;                               // 101 samples have arrived
        CHECK(st.pump(rd, ck) == 101);
        CHECK(st.counters().active && st.counters().drained == 101);
        sim.busy = true;
        sim.now = 2.5;
        CHECK(st.pump(rd, ck) == InputStreamStage::READ_BUSY);
        CHECK(st.counters().busy == 1 && st.counters().drained == 101);
        sim.busy = false;
        CHECK(st.pump(rd, ck) == 50);                // nothing was lost while busy
        CHECK(st.counters().seq_missing == 0 && st.counters().drained == 151);
        sim.epoch = 2;                               // plugin activated again
        sim.now = 3.0;
        CHECK(st.pump(rd, ck) == 50);
        InputStreamCounters c = st.counters();
        CHECK(c.epoch == 2 && c.activations == 2 && c.drained == 50 && c.seq_breaks == 0);
        CHECK(c.tap_total == 201);
        // A read that returns a count outside 0..max is refused, not used.
        auto bad = [&](StewartStreamSample*, int, StewartStreamInfo*, uint32_t*) { return 9999; };
        CHECK(st.pump(bad, ck) == InputStreamStage::READ_ERROR);
        CHECK(st.counters().errors == 1 && st.counters().drained == 50);
    }

    // 6. Dump while the stream thread writes (two real threads): every row
    //    of every snapshot is whole and the rows are consecutive, also after
    //    the tap has wrapped many times.
    {
        InputStreamStage st; st.allocate();
        std::atomic<bool> done{false};
        std::atomic<uint64_t> written{0};
        const uint64_t TOTAL = 3000000;
        std::thread writer([&]() {
            uint64_t seq = 0;
            double t = 0.0;
            auto rd = [&](StewartStreamSample* o, int m, StewartStreamInfo* i, uint32_t* e) {
                int n = 0;
                while (n < m && seq < TOTAL) {
                    StewartStreamSample s;
                    memset(&s, 0, sizeof(s));
                    s.struct_size = sizeof(s);
                    s.seq = ++seq;
                    s.t_arrival_s = t;
                    s.t_src_us = seq * 7;
                    for (int a = 0; a < 6; a++) { s.output[a] = (float)(seq % 4096); s.raw_input[a] = (float)(seq % 1024); }
                    o[n++] = s;
                }
                i->struct_size = sizeof(*i); i->t_now_s = t; *e = 1;
                return n;
            };
            auto ck = [&]() { t += 1e-6; return t; };
            while (seq < TOTAL) { st.pump(rd, ck); written = seq; }
            done = true;
        });
        int snaps = 0, bad_rows = 0, bad_order = 0;
        size_t smallest = (size_t)-1;
        std::vector<HostSample> rows;
        while (!done.load()) {
            st.snapshot(rows);
            snaps++;
            if (rows.size() < smallest) smallest = rows.size();
            for (size_t i = 0; i < rows.size(); i++) {
                const HostSample& r = rows[i];
                bool whole = r.s.t_src_us == r.s.seq * 7;
                for (int a = 0; a < 6; a++)
                    if (r.s.output[a] != (float)(r.s.seq % 4096) || r.s.raw_input[a] != (float)(r.s.seq % 1024)) whole = false;
                if (!whole) bad_rows++;
                if (i && r.s.seq != rows[i - 1].s.seq + 1) bad_order++;
            }
        }
        writer.join();
        st.snapshot(rows);
        printf("  %-26s %d snapshots while writing %llu samples: torn rows %d, order breaks %d\n",
               "dump during writes", snaps, (unsigned long long)TOTAL, bad_rows, bad_order);
        CHECK(snaps > 0 && smallest <= (size_t)InputStreamStage::TAP_SIZE);
        CHECK(bad_rows == 0);
        CHECK(bad_order == 0);
        // After a wrap one slot is always treated as "being written".
        CHECK(rows.size() == (size_t)InputStreamStage::TAP_SIZE - 1 && rows.back().s.seq == TOTAL);
        CHECK(st.counters().drained == TOTAL && st.counters().seq_missing == 0);
    }

    // 7. CSV writer: header + one line per row; bad path reports failure.
    {
        InputStreamStage st; st.allocate();
        Sim sim; sim.arrivals = synthetic(100, 0.010);
        run(st, sim, 0.001, {});
        std::vector<HostSample> rows; st.snapshot(rows);
        std::string path = std::string(".") + "/test_input_stream_dump.csv";
        CHECK(InputStreamStage::writeCsv(path.c_str(), rows));
        FILE* f = fopen(path.c_str(), "r");
        int lines = 0;
        if (f) { char buf[512]; while (fgets(buf, sizeof(buf), f)) lines++; fclose(f); remove(path.c_str()); }
        CHECK(lines == 101);
        CHECK(!InputStreamStage::writeCsv("Z:/no/such/dir/x.csv", rows));
    }

    printf("test_input_stream: %d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
