r"""resilience_ui2.py: (1) the app is killed during a stream: the engine and the run go on; a new app shows the run.
(2) the engine is killed while the app is open: the app says so; the app's own "Start the engine" button brings it back and
the app recovers. Simulated board only; every process is ours (the harness's). Screenshots in shots\resilience.
  python -I resilience_ui2.py
"""
import json, os, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ui2scenario as U  # noqa: E402

OUT = os.path.join(os.path.dirname(HERE), "shots", "resilience_r2")


def shot(st, name):
    os.makedirs(OUT, exist_ok=True)
    return U.auto(st["auto_port"], {"cmd": "screenshot", "path": os.path.join(OUT, name)})


def link(st):
    r = U.call(st["engine_port"], "r14_status")["result"]
    return {"state": r["state"], "samples_in": r["samples_in"], "sent_raw": r["sent_raw"]}


def main():
    res = {}
    U.cmd_start("streaming"); st = U.load()
    time.sleep(2)
    e0 = U.call(st["engine_port"], "engine_state")["result"]; l0 = link(st); shot(st, "1_streaming.png")
    U.kill(st["app_pid"]); t_kill = time.time()
    time.sleep(10)
    e1 = U.call(st["engine_port"], "engine_state")["result"]; l1 = link(st); ph1 = U.call(st["engine_port"], "rig_state")["result"]["phase"]
    res["app_kill"] = {"engine_pid_same": e0["pid"] == e1["pid"], "stops_before": e0["stops"], "stops_after": e1["stops"], "estops_after": e1["estops"],
                       "link_before": l0, "link_after_10s": l1, "phase_after": ph1,
                       "raw_frames_during_10s": l1["sent_raw"] - l0["sent_raw"], "app_alive": U.alive(st["app_pid"])}
    U.start_app(st); time.sleep(3)
    tr = U.auto(st["auto_port"], {"cmd": "truth"}); shot(st, "2_new_app_after_kill.png")
    res["app_kill"]["new_app_connected"] = tr["app"]["engine_connected"]
    # (2) engine killed while the app is open
    epid = U.call(st["engine_port"], "engine_state")["result"]["pid"]
    U.kill(epid); time.sleep(3)
    tr = U.auto(st["auto_port"], {"cmd": "truth"}); shot(st, "3_engine_killed.png")
    res["engine_kill"] = {"app_alive": U.alive(st["app_pid"]), "app_says_connected": tr["app"]["engine_connected"]}
    # the app's own button (Drive page, the engine card): "Start the engine"
    U.auto(st["auto_port"], {"cmd": "click", "x": 359, "y": 255})
    t0 = time.time(); ok = False
    while time.time() - t0 < 20:
        try:
            tr = U.auto(st["auto_port"], {"cmd": "truth"})
            if tr["app"]["engine_connected"]: ok = True; break
        except OSError: pass
        time.sleep(0.25)
    res["engine_kill"]["recovered_s"] = round(time.time() - t0, 1) if ok else None
    time.sleep(2); shot(st, "4_engine_back.png")
    try:
        es = U.call(st["engine_port"], "engine_state")["result"]
        res["engine_kill"]["new_engine_pid"] = es["pid"]; res["engine_kill"]["new_engine_instance_ours"] = es["instance"] == st["instance"]
        res["engine_kill"]["phase_after_restart"] = U.call(st["engine_port"], "rig_state")["result"]["phase"]
    except OSError as e: res["engine_kill"]["error"] = repr(e)
    U.cmd_stop(quiet=True)
    print(json.dumps(res, indent=1))
    with open(os.path.join(OUT, "resilience.json"), "w") as f: json.dump(res, f, indent=1)


if __name__ == "__main__":
    main()
