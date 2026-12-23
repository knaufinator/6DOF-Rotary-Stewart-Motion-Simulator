r"""games_tests.py: game plugin packages in the engine (docs/GAME_PLUGIN_FORMAT.md, docs/ADDING_A_GAME.md).

  games_shipped       the shipped packages (<exe_dir>\plugins\*.simgame) give exactly the games of before: AC id 1 and iRacing id 2
                      with their plugins, rates, digests (afda4597 / 3b8ab1a4) and cue-mode parameter rules; the four input
                      plugins load without a game; a legacy loose DLL in the user's plugins folder still loads, and an old loose
                      copy of a DLL a package brings is not loaded (reported)
  games_dropin        a THIRD game made from nothing but a dropped-in package (the test-signal plugin under another name, packed
                      by tools/games/pack_game.py into <data>\plugins): listed, its profile made, runnable on the simulated profile
                      board (handshake VERIFIED with its own game id, every frame tagged with it); the cache folder is reused at the
                      next start and replaced when the package changes
  games_bad_packages  a corrupt package, a wrong format version, a compressed one, a DLL that does not match its hash, a game id
                      already taken, a DLL that is not a plugin: each skipped with a plain reason; the engine and AC keep working

The simulated board only (no COM port); every engine instance on its own test port and data folder.
"""
import hashlib, json, os, shutil, subprocess, sys, time, zipfile

import engine_client as E
import m1_tests as M

HERE = os.path.dirname(os.path.abspath(__file__))
PACKER = os.path.normpath(os.path.join(HERE, "..", "..", "..", "tools", "games", "pack_game.py"))
A = eng = check = wait_board = None


def setup(a, e, c, w):
    global A, eng, check, wait_board
    A, eng, check, wait_board = a, e, c, w


def exe_dir(): return os.path.dirname(os.path.abspath(A.exe))
def dll(name): return os.path.join(exe_dir(), "plugin-dlls", name)


def home(name):
    h = os.path.join(A.work, name, "home")
    os.makedirs(os.path.join(h, "plugins"), exist_ok=True)
    return h


def pack(folder, out, dll_path=None):
    cmd = [sys.executable, "-I", PACKER, folder, "--out", out] + (["--dll", dll_path] if dll_path else [])
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode: raise AssertionError("pack_game failed: %s %s" % (r.stdout, r.stderr))
    return out


def manifest(key, gid, plugin_file, extra=None, version=1, kind="game"):
    m = {"format": "stewart-game", "version": version, "kind": kind, "key": key, "name": key.replace("_", " ").title(), "game_id": gid,
         "package_version": "1.0.0", "plugin": {"name": "Test Signal Generator", "file": plugin_file, "rate_hz": 100}}
    if extra: m.update(extra)
    return m


def write_folder(path, m, files=None):
    os.makedirs(path, exist_ok=True)
    with open(os.path.join(path, "game.json"), "w") as f: json.dump(m, f, indent=2)
    for n, d in (files or {}).items():
        with open(os.path.join(path, n), "wb") as f: f.write(d)
    return path


def games_by_key(gl): return {g["key"]: g for g in gl["games"]}


# ── the shipped games: identical to before ──────────────────────────
def t_shipped():
    h = home("games_shipped")
    up = os.path.join(h, "plugins")
    # a legacy loose DLL (a copy of the test signal plugin under another name) and an old loose copy of a packaged DLL
    shutil.copy(dll("plugin_test_signal.dll"), os.path.join(up, "plugin_legacy_probe.dll"))
    shutil.copy(dll("plugin_sine_demo.dll"), os.path.join(up, "plugin_sine_demo.dll"))
    e = eng("games_shipped", home=h).start(); wait_board(e)
    gl = e.ok("game_list"); g = games_by_key(gl)
    print("  games:", [(x["key"], x["kind"], x["game_id"], x["source"]) for x in gl["games"]])
    print("  skipped:", [(s["name"], s["reason"]) for s in gl["skipped"]])
    check(gl["format_version"] == 1 and gl["default_game"] == "assetto_corsa", "format version 1; the default game is Assetto Corsa (the session recipe's \"game\")")
    ac, ir = g.get("assetto_corsa"), g.get("iracing")
    check(ac and ac["game_id"] == 1 and ac["packaged"] and ac["source"] == "shipped" and ac["plugin"]["name"] == "AC Raw SHM" and ac["plugin"]["stream"] and ac["plugin"]["rate_hz"] == 100,
          "Assetto Corsa: shipped package, id 1, AC Raw SHM (stream) at 100 /s")
    check(ir and ir["game_id"] == 2 and ir["packaged"] and ir["plugin"]["name"] == "iRacing SHM" and ir["plugin"]["stream"], "iRacing: shipped package, id 2, iRacing SHM")
    check(ac["processes"] == ["acs.exe"] and isinstance(ac["running"], bool), "detection facts reported (acs.exe; running now: %s)" % ac["running"])
    inputs = sorted(k for k, x in g.items() if x["kind"] == "input")
    check(inputs == ["manual_sliders", "simtools_udp", "sine_demo", "test_signal"], "the four input plugins ship as packages: %s" % inputs)
    pl = {p["name"]: p for p in e.ok("plugin_list")["plugins"]}
    check(pl["AC Raw SHM"]["game_id"] == 1 and pl["iRacing SHM"]["game_id"] == 2 and pl["SimTools UDP"]["game_id"] == 0, "plugin_list: AC game 1, iRacing game 2, SimTools UDP no game")
    check(any(p["file"] == "plugin_legacy_probe.dll" and p["valid"] for p in e.ok("plugin_list")["plugins"]) and
          any(l["file"].endswith("plugin_legacy_probe.dll") for l in gl["loose_plugins"]), "a legacy loose DLL in the user's plugins folder still loads")
    check(any(s["name"] == "plugin_sine_demo.dll" and "package" in s["reason"] for s in gl["skipped"]), "an old loose copy of a packaged DLL is not loaded (reported)")
    check(not [s for s in gl["skipped"] if s["name"].endswith(".simgame")], "no shipped package skipped")
    check(e.ok("profile_get", {"key": "assetto_corsa"})["digest"] == "afda4597" and e.ok("profile_get", {"key": "iracing"})["digest"] == "3b8ab1a4",
          "profiles made from the packages: AC afda4597, iRacing 3b8ab1a4 (the build 43-46b digests)")
    acp = e.ok("profile_get", {"key": "assetto_corsa"})["profile"]
    check(acp["plugin_params"]["sway_inv"] == 1 and acp["plugin_params"]["roll_inv"] == 1 and acp["verified"], "AC axis signs (sway, roll inverted) and tested label from its package")
    # the cue-mode parameter rules (were hard-coded: raw_emit for any plugin, rate_mode for game 2)
    e.ok("game_activate", {"key": "iracing"}, tok=True)
    e.ok("profile_set", {"key": "iracing", "cue_mode": "fixed_tick", "tick_hz": 500}, tok=True)
    time.sleep(0.3)
    rm = e.ok("profile_get", {"key": "iracing"})["profile"]["plugin_params"]["rate_mode"]
    e.ok("profile_set", {"key": "iracing", "cue_mode": "per_frame"}, tok=True); time.sleep(0.3)
    rm2 = e.ok("profile_get", {"key": "iracing"})["profile"]["plugin_params"]["rate_mode"]
    check(rm == 2 and rm2 == 0, "iRacing rate_mode follows the cue mode: fixed tick 2, per frame 0 (%s, %s)" % (rm, rm2))
    e.ok("game_activate", {"key": "assetto_corsa"}, tok=True)
    e.ok("profile_set", {"key": "assetto_corsa", "cue_mode": "fixed_tick", "tick_hz": 500}, tok=True); time.sleep(0.3)
    re1 = e.ok("profile_get", {"key": "assetto_corsa"})["profile"]["plugin_params"]["raw_emit"]
    e.ok("profile_set", {"key": "assetto_corsa", "cue_mode": "per_frame"}, tok=True); time.sleep(0.3)
    re2 = e.ok("profile_get", {"key": "assetto_corsa"})["profile"]["plugin_params"]["raw_emit"]
    check(re1 == 1 and re2 == 0, "AC raw_emit follows the cue mode: fixed tick 1, per frame 0")
    check(e.ok("profile_get", {"key": "assetto_corsa"})["digest"] == "afda4597", "AC back on per frame: digest afda4597 again")
    r = e.call("game_activate", {"key": "nope"}, tok=True)
    check(not r["ok"] and r["code"] == "REFUSED", "game_activate of an unknown game is refused")
    check(e.stop() == 0, "quit 0")


# ── a third game, dropped in ────────────────────────────────────────
def fake_package(work, name="fake_rally", version="1.0.0", gid=4242):
    src = os.path.join(work, "src-" + name + "-" + version)
    if os.path.exists(src): shutil.rmtree(src)
    amps = {"amp_" + a: 10.0 for a in ("surge", "sway", "heave", "roll", "pitch", "yaw")}
    m = manifest(name, gid, "plugin_" + name + ".dll", {"package_version": version, "detect": {"process": ["fakerally.exe"]}})
    m["plugin"]["params"] = dict(amps, freq_surge=0.5, freq_sway=0.4, freq_heave=0.7, freq_roll=0.3, freq_pitch=0.35, freq_yaw=0.2)
    write_folder(src, m)
    return src


def t_dropin():
    h = home("games_dropin")
    work = os.path.join(A.work, "games_dropin")
    src = fake_package(work)
    pkg = pack(src, os.path.join(h, "plugins", "fake_rally.simgame"), dll("plugin_test_signal.dll"))
    with zipfile.ZipFile(pkg) as z:
        names = sorted(z.namelist()); stored = all(i.compress_type == 0 for i in z.infolist())
        man = json.loads(z.read("game.json"))
    check(names == ["game.json", "plugin_fake_rally.dll"] and stored and len(man["plugin"]["sha256"]) == 64, "pack_game.py made one file: %s (stored, DLL hash in the manifest)" % names)
    e = eng("games_dropin", home=h).start(); wait_board(e)
    gl = e.ok("game_list"); g = games_by_key(gl)
    fr = g.get("fake_rally")
    print("  fake_rally:", json.dumps(fr))
    check(fr and fr["game_id"] == 4242 and fr["source"] == "user" and fr["packaged"] and fr["plugin"]["stream"], "the dropped-in package is listed: Fake Rally, id 4242, from the user's plugins folder")
    check("assetto_corsa" in g and "iracing" in g, "the shipped games are still there")
    cache_dir = os.path.join(h, "plugin-cache")
    folders1 = sorted(os.listdir(cache_dir))
    check(any(f.startswith("fake_rally-1.0.0-") for f in folders1), "extracted into the cache: %s" % [f for f in folders1 if f.startswith("fake")])
    pr = {p["key"]: p for p in e.ok("profile_list")["profiles"]}
    check("fake_rally" in pr and not pr["fake_rally"]["verified"], "its profile is made (the generic cue set, not tested)")
    prof = e.ok("profile_get", {"key": "fake_rally"})["profile"]
    check(prof["plugin_params"]["amp_surge"] == 10 and prof["game_id"] == 4242, "the package's plugin parameters are in its profile (amp_surge 10)")
    # run it on the simulated profile board
    log = os.path.join(h, "logs", "session-fake.log")
    e.ok("debug_sim_cued", {"clear": True}, tok=True)
    s = M.session(e, log, extra={"game": "fake_rally"})
    check(s["profile_state"] == "VERIFIED" and s["profile_game"] == 4242 and s["profile_digest_board"] == s["profile_digest_app"],
          "the profile handshake VERIFIED with game 4242 (digest %s both sides)" % s["profile_digest_app"])
    time.sleep(3.0)
    s0 = M.link(e); ss = e.ok("stream_stats")
    print("  stream: %.1f samples/s, link state %s, COM:RAW sent %d" % (ss["rate_hz"], s0["state"], s0["sent_raw"]))
    check(s0["state"] == "STREAMING" and s0["sent_raw"] > 150, "streaming the dropped-in game (%d COM:RAW)" % s0["sent_raw"])
    check(80 <= ss["rate_hz"] <= 120, "the plugin's samples at its package's rate (%.1f /s)" % ss["rate_hz"])
    e.call("stop")
    M.wait_link(e, ("ENDED", "READY"), 15)
    c = e.ok("debug_sim_cued", tok=True)
    check(c["total"] > 150 and c["not_cued"] == 0 and c["wrong_tag"] == 0, "every frame the board took was cued and tagged with the run's game (%s)" % c)
    check(e.stop() == 0, "quit 0")
    tags = set(cmd.split()[-1] for _, cmd in M.tx_lines(log) if cmd.startswith("COM:RAW "))
    check(tags == {"4242"}, "every COM:RAW of the run carried game 4242: %s" % tags)
    # the next start reuses the cache folder; a changed package gets a new one and the old one goes
    e2 = eng("games_dropin_2", home=h).start()
    check(sorted(os.listdir(cache_dir)) == folders1 and "fake_rally" in games_by_key(e2.ok("game_list")), "the next start: the same cache folder, the game listed")
    check(e2.stop() == 0, "quit 0")
    src2 = fake_package(work, version="1.0.1")
    pack(src2, pkg, dll("plugin_test_signal.dll"))
    e3 = eng("games_dropin_3", home=h).start()
    folders3 = sorted(os.listdir(cache_dir))
    fr3 = games_by_key(e3.ok("game_list")).get("fake_rally")
    check(fr3 and fr3["version"] == "1.0.1" and any(f.startswith("fake_rally-1.0.1-") for f in folders3) and not any(f.startswith("fake_rally-1.0.0-") for f in folders3),
          "a replaced package: its new version loads from a new cache folder, the old folder is gone")
    check(e3.ok("profile_get", {"key": "fake_rally"})["profile"]["game_id"] == 4242, "its saved profile is kept (same id and key)")
    check(e3.stop() == 0, "quit 0")


# ── bad packages are skipped, never a stop ──────────────────────────
def zip_raw(path, files, deflate=False):
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED if deflate else zipfile.ZIP_STORED) as z:
        for n, d in files.items(): z.writestr(n, d)


def t_bad_packages():
    h = home("games_bad")
    up = os.path.join(h, "plugins")
    work = os.path.join(A.work, "games_bad")
    with open(dll("plugin_test_signal.dll"), "rb") as f: d = f.read()
    sha = hashlib.sha256(d).hexdigest()
    def man(key, gid, extra=None, version=1):
        m = manifest(key, gid, "plugin_%s.dll" % key, extra, version); m["plugin"]["sha256"] = sha; return json.dumps(m)
    with open(os.path.join(up, "corrupt.simgame"), "wb") as f: f.write(b"PK\x03\x04 this is not really a zip file" * 10)
    zip_raw(os.path.join(up, "future.simgame"), {"game.json": man("future", 4301, version=2), "plugin_future.dll": d})
    zip_raw(os.path.join(up, "squeezed.simgame"), {"game.json": man("squeezed", 4302), "plugin_squeezed.dll": d}, deflate=True)
    zip_raw(os.path.join(up, "tampered.simgame"), {"game.json": man("tampered", 4303), "plugin_tampered.dll": d + b"\0"})
    zip_raw(os.path.join(up, "steal_ac.simgame"), {"game.json": man("not_ac", 1), "plugin_not_ac.dll": d})
    zip_raw(os.path.join(up, "nodll.simgame"), {"game.json": man("nodll", 4304)})
    notplugin = os.path.join(work, "notplugin"); os.makedirs(notplugin, exist_ok=True)
    m = manifest("notplugin", 4305, "plugin_notplugin.dll")
    write_folder(notplugin, m)
    pack(notplugin, os.path.join(up, "notplugin.simgame"), dll("plugin_test_signal.dll"))
    # a DLL that is not a rig plugin: a copy of a plain Windows DLL (exports none of the stewart_plugin_* functions)
    probe = os.path.join(os.environ.get("SystemRoot", r"C:\Windows"), "System32", "version.dll")
    if os.path.exists(probe):
        np = os.path.join(work, "notaplugin"); write_folder(np, manifest("notaplugin", 4306, "plugin_notaplugin.dll"))
        pack(np, os.path.join(up, "notaplugin.simgame"), probe)
    e = eng("games_bad", home=h).start(); wait_board(e)
    gl = e.ok("game_list"); g = games_by_key(gl)
    sk = {s["name"]: s["reason"] for s in gl["skipped"]}
    for k, v in sorted(sk.items()): print("  skipped %-22s %s" % (k, v))
    check("compressed" not in sk.get("corrupt.simgame", "x") and "corrupt.simgame" in sk, "a corrupt package: skipped (%s)" % sk.get("corrupt.simgame"))
    check("version 2" in sk.get("future.simgame", ""), "a newer format version: skipped with the reason")
    check("compressed" in sk.get("squeezed.simgame", ""), "a compressed zip: skipped with the reason")
    check("SHA-256" in sk.get("tampered.simgame", ""), "a DLL that does not match its hash: skipped, never loaded")
    check("already used" in sk.get("steal_ac.simgame", ""), "a package claiming Assetto Corsa's id 1: skipped (the shipped one stays)")
    check("not in the package" in sk.get("nodll.simgame", ""), "a package without its DLL: skipped")
    if os.path.exists(probe): check("not a rig plugin" in sk.get("notaplugin.simgame", ""), "a DLL that is not a rig plugin: skipped (%s)" % sk.get("notaplugin.simgame"))
    check("notplugin" in g, "a good package beside the bad ones loads")
    check(g["assetto_corsa"]["game_id"] == 1 and e.ok("profile_get", {"key": "assetto_corsa"})["digest"] == "afda4597", "Assetto Corsa unchanged")
    check(not any(p["file"].startswith("plugin_tampered") for p in e.ok("plugin_list")["plugins"]), "the tampered DLL was never loaded")
    check(e.ok("engine_state")["state"] in ("needs_home", "ready", "status_only"), "the engine runs")
    check(e.stop() == 0, "quit 0")


# ── an install without packages (only the old loose DLLs): everything as before ──
def t_legacy_only():
    h = home("games_legacy")
    pd = os.path.join(A.work, "games_legacy", "old-plugins")
    os.makedirs(pd, exist_ok=True)
    for n in ("plugin_ac_raw.dll", "plugin_iracing.dll"): shutil.copy(dll(n), os.path.join(pd, n))
    f = M.Feed("legacy"); f.hz(100)
    e = eng("games_legacy", home=h, env={"STEWART_ENGINE_PLUGIN_DIR": pd, "STEWART_AC_SHM_PREFIX": f.prefix}).start(); wait_board(e)
    gl = e.ok("game_list"); g = games_by_key(gl)
    print("  games:", [(x["key"], x["game_id"], x["source"]) for x in gl["games"]])
    check(g.get("assetto_corsa", {}).get("source") == "loose plugin" and g.get("iracing", {}).get("game_id") == 2 and gl["default_game"] == "assetto_corsa",
          "no packages: AC and iRacing come from their loose DLLs' own game exports; the default game is still AC")
    acp = e.ok("profile_get", {"key": "assetto_corsa"})
    check(acp["digest"] == "afda4597" and acp["profile"]["plugin_params"]["sway_inv"] == 1 and acp["profile"]["verified"], "AC's profile: the defaults of before (afda4597, sway / roll inverted, tested)")
    log = os.path.join(h, "logs", "session-legacy.log")
    s = M.session(e, log)
    check(s["profile_state"] == "VERIFIED" and s["profile_digest_board"] == "afda4597", "the session (recipe game assetto_corsa) runs AC from the loose DLL: VERIFIED afda4597")
    e.call("stop"); M.wait_link(e, ("ENDED", "READY"), 15)
    e.ok("game_activate", {"key": "iracing"}, tok=True)
    e.ok("profile_set", {"key": "iracing", "cue_mode": "fixed_tick", "tick_hz": 500}, tok=True); time.sleep(0.3)
    rm = e.ok("profile_get", {"key": "iracing"})["profile"]["plugin_params"]["rate_mode"]
    check(rm == 2, "a loose iRacing DLL keeps the old rate_mode rule (fixed tick: %s)" % rm)
    check(e.stop() == 0, "quit 0")


# ── choosing the game from the tray (no desktop: the menu as data, the seams for process detection and the foreground) ──
def menu_games(m):
    """the Game submenu's game entries: [(key, text, checked)]"""
    return [(i["key"], i["text"], i["checked"]) for i in m["menu"] if i["level"] == 1 and i["key"]]


def menu_id(m, key):
    return [i["id"] for i in m["menu"] if i["key"] == key][0]


def settings_game(h):
    with open(os.path.join(h, "engine_settings.json")) as f: return json.load(f).get("game")


def t_tray_choice():
    h = home("games_tray")
    # the AC plugin reads a test page, never the real game's (Assetto Corsa may run on this PC)
    env = {"STEWART_AC_SHM_PREFIX": "Local\\stewart_engtest_%d_tray_" % os.getpid()}
    e = eng("games_tray", home=h, env=env).start(); wait_board(e)
    e.ok("debug_games", {"processes": [], "foreground": "free"}, tok=True)   # no game runs, nothing in front (the seams)
    gl = e.ok("game_list"); g = games_by_key(gl)
    ir_proc = g["iracing"]["processes"][0]; ac_proc = g["assetto_corsa"]["processes"][0]
    m = e.ok("debug_tray", {"chooser": True}, tok=True)
    print("  menu:", [(i["level"], i["text"], i["checked"]) for i in m["menu"] if not i["separator"]])
    mg = menu_games(m)
    check([k for k, _, _ in mg] == ["assetto_corsa", "cobra27", "iracing"], "the Game submenu lists the real games only (no test / input plugins): %s" % [t for _, t, _ in mg])
    check([k for k, _, c in mg if c] == ["assetto_corsa"] and m["menu"][0]["submenu"] and m["menu"][0]["text"] == "Game: Assetto Corsa",
          "a check mark on the game the rig is set to (the session recipe's, nothing chosen yet); the submenu says it")
    check(not any("running" in t for _, t, _ in mg), "no game marked running (none runs)")
    check(any(i["text"] == "Choose game..." and i["level"] == 1 for i in m["menu"]) and [i["text"] for i in m["menu"] if i["level"] == 0 and not i["separator"]][-1] == "Quit rig software",
          "\"Choose game...\" in the submenu; the menu of before follows")
    check(os.path.normcase(gl["user_dir"]) == os.path.normcase(os.path.join(h, "plugins")), "game_list names the user's plugins folder (the Games page's button): %s" % gl["user_dir"])
    check(gl["chosen_game"] == "" and m["chooser_at_start"], "never chosen: the chooser would open by itself at a start (%s)" % m["chooser_why"])
    check("Assetto Corsa" in m["tooltip"], "the tooltip names the game: %s" % m["tooltip"])
    e.ok("debug_games", {"foreground": "busy"}, tok=True)
    m = e.ok("debug_tray", {"chooser": True}, tok=True)
    check(not m["chooser_at_start"] and "in front" in m["chooser_why"], "a game in front: the chooser never opens by itself (%s)" % m["chooser_why"])
    e.ok("debug_games", {"foreground": "free"}, tok=True)
    # another game runs: marked, ONE quiet note, never a switch
    r = e.ok("debug_games", {"processes": [ir_proc], "watch": True}, tok=True)
    r = e.ok("debug_games", {"watch": True}, tok=True)
    time.sleep(3.5)   # the engine's own watch runs too (every 3 s)
    r = e.ok("debug_games", {"watch": True}, tok=True)
    print("  notes:", r["notes"])
    check(r["notes"] == ["iRacing is running; the rig is set to Assetto Corsa. Right-click the rig icon to change."], "one quiet note, given once")
    m = e.ok("debug_tray", {}, tok=True); mg = menu_games(m)
    check(("iracing", "iRacing   (running now)", False) in mg and [k for k, _, c in mg if c] == ["assetto_corsa"], "iRacing marked \"running now\"; the rig stays on Assetto Corsa")
    gl = e.ok("game_list")
    check(gl["selected_game"] == "assetto_corsa" and gl["chosen_game"] == "" and e.ok("plugin_list")["active"] == -1 and settings_game(h) == "",
          "no automatic switch: nothing activated, nothing stored")
    # the choice through the menu's own path (game_activate)
    c = e.ok("debug_tray", {"command": menu_id(m, "iracing")}, tok=True)
    check(c["activated"] and c["key"] == "iracing" and c["words"] == "The rig is set to iRacing.", "Game > iRacing: %s" % c["words"])
    gl = e.ok("game_list"); g = games_by_key(gl)
    check(g["iracing"]["active"] and gl["selected_game"] == "iracing" and gl["chosen_game"] == "iracing" and e.ok("plugin_list")["active_game"] == 2,
          "iRacing's plugin active (as game_activate), the choice kept")
    check(settings_game(h) == "iracing", "the choice is stored in engine_settings.json (\"game\": \"iracing\")")
    m = e.ok("debug_tray", {"chooser": True}, tok=True)
    check([k for k, _, c in menu_games(m) if c] == ["iracing"] and m["menu"][0]["text"] == "Game: iRacing" and "iRacing" in m["tooltip"] and not m["chooser_at_start"],
          "the check mark moved, the tooltip names iRacing, the chooser no longer opens by itself (%s)" % m["chooser_why"])
    # never while the rig follows
    log = os.path.join(h, "logs", "session-tray.log")
    M.session(e, log, extra={"game": "iracing"})
    c = e.ok("debug_tray", {"command": menu_id(m, "assetto_corsa")}, tok=True)
    check(not c["activated"] and "press STOP first" in c["words"], "while following: refused in plain words (%s)" % c["words"])
    r = e.call("game_activate", {"key": "assetto_corsa"}, tok=True)
    check(not r["ok"] and r["code"] == "REFUSED" and "STOP" in r["error"], "game_activate refuses the same way")
    check(e.ok("game_list")["selected_game"] == "iracing" and settings_game(h) == "iracing" and M.link(e)["state"] == "STREAMING", "the run goes on, the choice unchanged")
    e.call("stop"); M.wait_link(e, ("ENDED", "READY"), 15)
    t0 = time.time()
    while e.ok("engine_state")["state"] in ("streaming", "holding") and time.time() - t0 < 10: time.sleep(0.1)
    c = e.ok("debug_tray", {"command": menu_id(m, "assetto_corsa")}, tok=True)
    check(c["activated"] and settings_game(h) == "assetto_corsa", "after STOP the choice is taken: %s" % c["words"])
    c = e.ok("debug_tray", {"command": menu_id(m, "iracing")}, tok=True)
    check(c["activated"] and settings_game(h) == "iracing", "and back to iRacing")
    r = e.call("debug_tray", {"command": 3}, tok=True)
    check(not r["ok"] and r["code"] == "BAD_ARGS", "a menu command that is not a game entry is not a game choice")
    check(e.stop() == 0, "quit 0")
    # the next start: the same choice; another game running is noted once and never switched to
    e2 = eng("games_tray_2", home=h, env=env).start(); wait_board(e2)
    e2.ok("debug_games", {"processes": [], "foreground": "free"}, tok=True)
    gl = e2.ok("game_list"); m = e2.ok("debug_tray", {"chooser": True}, tok=True)
    check(gl["chosen_game"] == "iracing" and gl["default_game"] == "iracing" and gl["selected_game"] == "iracing" and m["menu"][0]["text"] == "Game: iRacing",
          "after a restart the rig is set to iRacing again (the stored choice)")
    check(not m["chooser_at_start"], "the chooser does not open by itself after a restart (%s)" % m["chooser_why"])
    check(e2.ok("rig_state")["game"]["key"] == "iracing", "rig_state names the chosen game (the game of the next Start)")
    e2.ok("debug_games", {"processes": [ac_proc], "watch": True}, tok=True)
    time.sleep(3.5)
    r = e2.ok("debug_games", {"watch": True}, tok=True)
    check(r["notes"] == ["Assetto Corsa is running; the rig is set to iRacing. Right-click the rig icon to change."], "Assetto Corsa starts: one note: %s" % r["notes"])
    gl = e2.ok("game_list")
    check(gl["selected_game"] == "iracing" and e2.ok("plugin_list")["active"] == -1 and settings_game(h) == "iracing", "never switched to it")
    e2.ok("debug_games", {"processes": [ac_proc, ir_proc], "watch": True}, tok=True)
    e2.ok("debug_games", {"processes": [], "watch": True}, tok=True)
    r = e2.ok("debug_games", {"processes": [ac_proc], "watch": True}, tok=True)
    check(len(r["notes"]) == 2, "noted again only after that game ended and started again (%d notes)" % len(r["notes"]))
    check(e2.stop() == 0, "quit 0")


TESTS = {"games_shipped": t_shipped, "games_legacy_only": t_legacy_only, "games_dropin": t_dropin, "games_bad_packages": t_bad_packages,
         "games_tray": t_tray_choice}
