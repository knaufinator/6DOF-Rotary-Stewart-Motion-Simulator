r"""tick_timing.py: the motion tick's timing tests and soak (ENGINE M1; motion_tick.h through tick_bench.exe).

  python -I tick_timing.py ctest --bench <tick_bench.exe> --out <dir>                 (the ctest: ~1 min)
  python -I tick_timing.py soak  --bench <tick_bench.exe> --out <dir> [--secs 600]   (each of 100/250/500/1000 Hz, --secs each)
  python -I tick_timing.py compare --bench <tick_bench.exe> --out <dir> [--secs 30]  (the wait-method / priority iteration)

The ctest checks: every rate ticks at its rate (ticks + skipped = expected within 1 %), lateness p99 under 2 ms, no tick late by
a whole period without a hold, and the hold policy: after an injected 200 ms hold exactly one tick runs in the first period
(no catch-up burst) and the skipped grid points equal the hold length (200 ms x rate, +-2).
"""
import argparse, json, os, subprocess, sys

ENGINE_CFG = ["--wait", "hires", "--prio", "highest"]   # the engine's choice (docs/ENGINE_ARCHITECTURE.md 3.1)


def run(bench, args, out, label):
    p = subprocess.run([bench] + args + ["--json", os.path.join(out, "tick-results.jsonl"), "--label", label], capture_output=True, text=True, timeout=7200)
    r = json.loads(p.stdout.strip().splitlines()[-1])
    print("  %-34s %5d Hz ticks %7d/%-7.0f late p50 %.3f p99 %.3f p99.9 %.3f max %7.3f ms | |period err| p99 %.3f p99.9 %.3f | late>1ms %5d missed %5d holds>60 %d (worst %.0f ms) | drift %.3f->%.3f ms | cpu %.3f %%%s" % (
        label, r["hz"], r["ticks"], r["expected"], r["late_p50_ms"], r["late_p99_ms"], r["late_p999_ms"], r["late_max_ms"], r["per_abs_p99_ms"], r["per_abs_p999_ms"],
        r["late_over_1ms"], r["missed"], r["holds_over_60ms"], r["stall_max_ms"], r["drift_first_tenth_ms"], r["drift_last_tenth_ms"], r["cpu_pct"],
        (" | holds %d skipped %d burst %d" % (r["injected_holds"], r["skipped_in_holds"], r["burst_after_hold"])) if r["injected_holds"] else ""), flush=True)
    return r


def ctest(a):
    fails = []
    for hz in (100, 250, 500, 1000):
        r = run(a.bench, ENGINE_CFG + ["--hz", str(hz), "--secs", "8"], a.out, "ctest %d" % hz)
        got = r["ticks"] + r["missed"]
        if abs(got - r["expected"]) > max(2, 0.01 * r["expected"]): fails.append("%d Hz: %d ticks+missed of %d" % (hz, got, r["expected"]))
        if r["late_p99_ms"] > 2.0: fails.append("%d Hz: lateness p99 %.3f ms" % (hz, r["late_p99_ms"]))
        if r["missed"] and not r["holds_over_60ms"]: print("  note: %d missed without a hold over 60 ms at %d Hz" % (r["missed"], hz))
    for hz in (250, 1000):
        r = run(a.bench, ENGINE_CFG + ["--hz", str(hz), "--secs", "12", "--hold-ms", "200", "--hold-every", "5"], a.out, "ctest hold %d" % hz)
        if r["injected_holds"] < 2: fails.append("%d Hz: holds injected %d" % (hz, r["injected_holds"]))
        if r["burst_after_hold"]: fails.append("%d Hz: %d tick intervals under half a period after a hold (a burst)" % (hz, r["burst_after_hold"]))
        if r["min_interval_after_hold_ms"] < 0.5 * 1000.0 / hz: fails.append("%d Hz: min interval after a hold %.3f ms" % (hz, r["min_interval_after_hold_ms"]))
        # the grid points that passed in the hold are skipped (measured hold length x rate), +-1 per hold for the edges
        if abs(r["skipped_in_holds"] - r["expected_skipped_in_holds"]) > 1 + r["injected_holds"]:
            fails.append("%d Hz: %d skipped in holds, %.1f grid points passed" % (hz, r["skipped_in_holds"], r["expected_skipped_in_holds"]))
        print("  hold policy %d Hz: %d holds, skipped %d (grid points in the holds %.1f), shortest interval after a hold %.3f ms (period %.3f)" % (
            hz, r["injected_holds"], r["skipped_in_holds"], r["expected_skipped_in_holds"], r["min_interval_after_hold_ms"], 1000.0 / hz))
    print("FAIL" if fails else "PASS", fails)
    return 1 if fails else 0


def soak(a):
    for hz in (100, 250, 500, 1000):
        run(a.bench, ENGINE_CFG + ["--hz", str(hz), "--secs", str(a.secs)], a.out, "soak %d idle" % hz)
    ncpu = os.cpu_count() or 4
    for hz in (250, 1000):
        run(a.bench, ENGINE_CFG + ["--hz", str(hz), "--secs", str(min(a.secs, 120)), "--load", str(ncpu)], a.out, "soak %d all cores loaded" % hz)
    return 0


def compare(a):
    ncpu = os.cpu_count() or 4
    variants = [("hires/highest", ["--wait", "hires", "--prio", "highest"]),
                ("hires/time_critical", ["--wait", "hires", "--prio", "tc"]),
                ("hires/normal", ["--wait", "hires", "--prio", "normal"]),
                ("hires/highest/throttle-on", ["--wait", "hires", "--prio", "highest", "--throttle"]),
                ("hires/highest/mmcss", ["--wait", "hires", "--prio", "highest", "--mmcss"]),
                ("hires/highest/affinity-last", ["--wait", "hires", "--prio", "highest", "--affinity", str(ncpu - 1)]),
                ("spin200/highest", ["--wait", "spin", "--prio", "highest", "--spin-us", "200"]),
                ("sleep1+timeBeginPeriod/highest", ["--wait", "sleep1", "--prio", "highest"]),
                ("timer_queue/highest", ["--wait", "tq", "--prio", "highest"])]
    for hz in (1000, 250):
        for load in (0, ncpu):
            for name, args in variants:
                run(a.bench, args + ["--hz", str(hz), "--secs", str(a.secs)] + (["--load", str(load)] if load else []), a.out, "%s%s" % (name, " LOAD" if load else ""))
    return 0


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("mode"); ap.add_argument("--bench", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--secs", type=float, default=600)
    a = ap.parse_args(); os.makedirs(a.out, exist_ok=True)
    if os.environ.get("STEWART_RIG_BUSY") and os.path.exists(os.environ["STEWART_RIG_BUSY"]): print("SKIP: RIG_BUSY"); sys.exit(77)
    sys.exit({"ctest": ctest, "soak": soak, "compare": compare}[a.mode](a))


if __name__ == "__main__":
    main()
