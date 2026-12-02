r"""ui2feed.py (TEST ONLY): keeps the synthetic Assetto Corsa page of the engine tests (app/engine/tests/ac_feed.py) alive for a
UI2 scenario (round 5: by default the recorded AC lap, ui2lapfeed.py; --synth = the synthetic wave), under a TEST prefix, after the harness command that started it has exited. The write rate is read from a control
file (one number: samples per second, 0 = the game sends nothing; the word "quit" ends the feed).

  python -I ui2feed.py --prefix Local\stewart_ui2_<n>_ --control <run>\feed_hz.txt
"""
import argparse, os, subprocess, sys, time

FEED = r"C:\GitHub\sim-wt\app-ui2\app\engine\tests\ac_feed.py"
LAP = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ui2lapfeed.py")   # round 5: the recorded AC lap (default)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--prefix", required=True); ap.add_argument("--control", required=True)
    ap.add_argument("--synth", action="store_true", help="the synthetic wave (deterministic) instead of the recorded lap")
    a = ap.parse_args()
    cmd = [sys.executable, "-I", FEED, "--prefix", a.prefix] if a.synth else [sys.executable, "-I", LAP, "--prefix", a.prefix]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    print(p.stdout.readline().strip(), flush=True)
    last = None
    while p.poll() is None:
        try:
            with open(a.control) as f: v = f.read().strip()
        except OSError: v = "quit"
        if v == "quit": break
        if v != last:
            try: hz = float(v)
            except ValueError: hz = 0.0
            p.stdin.write("hz %g\n" % hz); p.stdin.flush(); last = v
            print("hz", hz, flush=True)
        time.sleep(0.2)
    try:
        p.stdin.write("quit\n"); p.stdin.flush(); p.wait(timeout=5)
    except Exception:
        p.kill()
    print("feed ended", flush=True)


if __name__ == "__main__":
    sys.exit(main())
