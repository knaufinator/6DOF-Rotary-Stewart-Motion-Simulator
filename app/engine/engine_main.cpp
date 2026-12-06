/*
 * stewart-engine: the tray engine (ENGINE M0 / M1, docs/ENGINE_ARCHITECTURE.md). No GLFW, no Dear ImGui, no OpenGL.
 *
 *   stewart-engine.exe [--no-tray] [--port N] [--instance NAME] [--no-board] [--test-seams] [--allow-real-port] [--version]
 *
 * Exit codes: 0 clean quit; 2 bad arguments (or port 8770 asked); 3 another engine of this instance runs (it was told to show
 * itself); 4 the control port is taken; 5 the data folder / token / log could not be set up; an exception code after a crash.
 *
 * The main thread owns the tray (or, with --no-tray, nothing but the wait): it sleeps in MsgWaitForMultipleObjects on the quit
 * event, the "second launch" event and window messages, and wakes for nothing else.
 */
#include "engine_core.h"
#include "engine_server.h"
#include "engine_tray.h"
#include "engine_chooser.h"
#include "engine_crash.h"
#include "engine_log.h"
#include "engine_paths.h"
#include "engine_settings.h"
#include "thread_perf.h"
#include "cJSON.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

using namespace eng;

namespace {

enum { EXIT_OK = 0, EXIT_ARGS = 2, EXIT_SECOND = 3, EXIT_PORT = 4, EXIT_SETUP = 5 };

struct Args {
    bool tray = true, board = true, test_seams = false, allow_real_port = false, version = false;
    int port = 0;
    std::string instance;
    std::string test_board_tcp;   // APP48 TEST ONLY: host:port of the spare board's relay (needs --allow-real-port)
    int sim_level = 0;            // APP48: --sim-level 41 | 47 (the simulated board's firmware level; settings otherwise)
};

bool parse(int argc, char** argv, Args& a, std::string& err) {
    for (int i = 1; i < argc; ++i) {
        const std::string s = argv[i];
        if (s == "--no-tray") a.tray = false;
        else if (s == "--tray") a.tray = true;
        else if (s == "--no-board") a.board = false;
        else if (s == "--test-seams") a.test_seams = true;
        else if (s == "--allow-real-port") a.allow_real_port = true;
        else if (s == "--version") a.version = true;
        else if (s == "--test-board-tcp" && i + 1 < argc) {
            a.test_board_tcp = argv[++i];
            const size_t c = a.test_board_tcp.rfind(':');
            if (c == std::string::npos || c == 0 || atoi(a.test_board_tcp.c_str() + c + 1) <= 0) { err = "--test-board-tcp host:port"; return false; }
        }
        else if (s == "--sim-level" && i + 1 < argc) { a.sim_level = atoi(argv[++i]); if (a.sim_level != 41 && a.sim_level != 47) { err = "--sim-level 41 or 47"; return false; } }
        else if (s == "--port" && i + 1 < argc) { a.port = atoi(argv[++i]); if (a.port < 1024 || a.port > 65535) { err = "--port 1024..65535"; return false; } }
        else if (s == "--instance" && i + 1 < argc) {
            a.instance = argv[++i];
            for (char c : a.instance) if (!isalnum((unsigned char)c) && c != '-' && c != '_') { err = "--instance: letters, digits, - and _"; return false; }
            if (a.instance.empty() || a.instance.size() > 40) { err = "--instance: 1..40 characters"; return false; }
        }
        else { err = "unknown argument: " + s; return false; }
    }
    return true;
}

void set_thread_name(const wchar_t* n) {
    typedef HRESULT(WINAPI * SetDesc)(HANDLE, PCWSTR);
    static SetDesc f = (SetDesc)GetProcAddress(GetModuleHandleW(L"kernel32.dll"), "SetThreadDescription");
    if (f) f(GetCurrentThread(), n);
}

}  // namespace

int main(int argc, char** argv) {
    set_thread_name(L"engine-main");
    Args args; std::string err;
    if (!parse(argc, argv, args, err)) { fprintf(stderr, "stewart-engine: %s\n", err.c_str()); return EXIT_ARGS; }
    if (args.version) { printf("stewart-engine 0.1.0-m1\n"); return EXIT_OK; }
    if (args.instance.empty()) { args.instance = getenv_str("STEWART_ENGINE_INSTANCE"); if (args.instance.empty()) args.instance = "default"; }

    // 1. Single instance (per user session and instance name). A second launch tells the first to show itself and ends.
    const std::wstring wi = widen(args.instance);
    HANDLE mtx = CreateMutexW(nullptr, TRUE, (L"Local\\stewart-engine-" + wi).c_str());
    if (!mtx) return EXIT_SETUP;
    if (GetLastError() == ERROR_ALREADY_EXISTS) {
        HANDLE ev = OpenEventW(EVENT_MODIFY_STATE, FALSE, (L"Local\\stewart-engine-" + wi + L"-show").c_str());
        if (ev) { SetEvent(ev); CloseHandle(ev); }
        CloseHandle(mtx);
        return EXIT_SECOND;
    }
    HANDLE show_ev = CreateEventW(nullptr, FALSE, FALSE, (L"Local\\stewart-engine-" + wi + L"-show").c_str());
    HANDLE quit_ev = CreateEventW(nullptr, TRUE, FALSE, nullptr);   // unnamed: only this process can ask itself to quit

    // 2. Paths (never the working directory), settings, the log, the crash handler, the token.
    Paths paths;
    if (!resolve_paths(paths, err)) { fprintf(stderr, "stewart-engine: %s\n", err.c_str()); return EXIT_SETUP; }
    std::string note;
    Settings settings = load_settings(paths.settings_file, note);
    int port = args.port;
    if (!port) { const std::string e = getenv_str("STEWART_CTRL_PORT"); if (!e.empty()) port = atoi(e.c_str()); }
    if (!port) port = settings.control_port;
    if (port == 8770) { fprintf(stderr, "stewart-engine: port 8770 is the app's (a live app may hold it); refused until M4\n"); return EXIT_ARGS; }
    if (port < 1024 || port > 65535) return EXIT_ARGS;
    EngineLog log;
    {
        SYSTEMTIME st; GetLocalTime(&st);
        char b[96]; snprintf(b, sizeof(b), "\\engine-%04d%02d%02d-%02d%02d%02d-%lu.log", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond, (unsigned long)GetCurrentProcessId());
        if (!log.open(paths.log_dir + b)) return EXIT_SETUP;
    }
    install_engine_crash_handler(widen(paths.crash_dir));
    log.write("engine", "stewart-engine 0.1.0-m1 pid %lu instance %s port %d tray %d board-at-start %d test-seams %d real-port %d",
              (unsigned long)GetCurrentProcessId(), args.instance.c_str(), port, args.tray ? 1 : 0, args.board ? 1 : 0, args.test_seams ? 1 : 0, args.allow_real_port ? 1 : 0);
    log.write("engine", "exe %s; data %s", paths.exe_path.c_str(), paths.data_dir.c_str());
    if (!note.empty()) log.write("engine", "%s", note.c_str());
    std::string token; bool created = false;
    if (!load_or_create_token(paths.token_file, token, created, err)) { log.write("engine", "token: %s", err.c_str()); return EXIT_SETUP; }
    log.write("engine", "token %s (%s)", created ? "created" : "read", paths.token_file.c_str());   // never the value

    // 3. The core, the control API, the tray.
    EngineCore core(log);
    EngineOptions opt;
    opt.paths = paths; opt.settings = settings; opt.instance = args.instance; opt.port = port;
    opt.test_seams = args.test_seams; opt.allow_real_port = args.allow_real_port; opt.tray = args.tray;
    if (!args.board) opt.settings.board_open_at_start = false;
    if (args.sim_level) opt.settings.sim_level = args.sim_level;
    if (!args.test_board_tcp.empty()) {
        if (!args.allow_real_port) { fprintf(stderr, "stewart-engine: --test-board-tcp needs --allow-real-port\n"); return EXIT_ARGS; }
        opt.test_board_tcp = args.test_board_tcp;
        log.write("engine", "TEST transport: the board through the relay at %s (dry streams only)", args.test_board_tcp.c_str());
    }
    EngineTray tray;
    ThreadWakeCounter main_wakes;
    core.setMainWakes(&main_wakes);
    core.setQuitHandler([quit_ev] { SetEvent(quit_ev); });
    HWND* tray_hwnd = new HWND(nullptr);
    core.setStateListener([tray_hwnd](TrayState) { if (*tray_hwnd) PostMessageW(*tray_hwnd, WM_ENGINE_STATE, 0, 0); });
    if (!core.start(opt, err)) { log.write("engine", "core start failed: %s", err.c_str()); return EXIT_SETUP; }
    EngineServer server(core, log, token);
    bool bind_failed = false;
    if (!server.start(port, err, bind_failed)) {
        log.write("engine", "control API: %s", err.c_str());
        core.shutdown(); log.close();
        return bind_failed ? EXIT_PORT : EXIT_SETUP;
    }
    // The hidden window always exists (end-of-session); the icon only with the tray.
    if (!tray.create(args.tray, err)) log.write("tray", "%s (the engine runs without an icon)", err.c_str());
    *tray_hwnd = tray.hwnd();
    core.setTrayInfo(tray.added(), tray.adds(), tray.readds());
    if (tray.added()) { tray.setState(core.trayState(), core.tooltip()); log.write("tray", "icon added"); }
    tray.onStateMessage = [&] {
        tray.setState(core.trayState(), core.tooltip()); core.setTrayInfo(tray.added(), tray.adds(), tray.readds());
        const std::string n = core.takeNotify();   // APP48: a problem started (setting "notify"): one balloon
        if (!n.empty() && tray.added()) tray.balloon("6DOF rig software", n);
        // another game than the rig's runs: ONE quiet balloon (EngineCore::gameWatch); never a switch
        const std::string gn = core.takeGameNote();
        if (gn.size() && n.empty() && tray.added()) tray.balloon("6DOF rig software", gn);
    };
    // Choosing the game (the tray's Game menu and the chooser window): the API's game_activate, the same refusals; the result in
    // plain words (a balloon; in the chooser, its own line when refused).
    GameChooser chooser;
    auto choose = [&](const std::string& key, const std::string& name) -> bool {
        std::string args;
        { cJSON* aj = cJSON_CreateObject(); cJSON_AddStringToObject(aj, "key", key.c_str()); cJSON_AddStringToObject(aj, "source", "tray");
          char* t = cJSON_PrintUnformatted(aj); args = t ? t : "{}"; if (t) cJSON_free(t); cJSON_Delete(aj); }
        const Reply r = core.execute("game_activate", args, 5000);
        const std::string words = EngineCore::choiceWords(r, name);
        log.write("tray", "game %s: %s", key.c_str(), words.c_str());
        tray.setState(core.trayState(), core.tooltip());
        if (chooser.open()) { if (r.ok) chooser.close(); else chooser.setMessage(words); }
        if (!r.ok || !chooser.open()) tray.balloon("6DOF rig software", words);
        return r.ok;
    };
    tray.gameEntries = [&] { return core.gameEntries(); };
    tray.onGame = [&](const std::string& key) {
        std::string name = key;
        for (const auto& e : core.gameEntries(false)) if (e.key == key) name = e.name;
        choose(key, name);
    };
    tray.onLeftClick = [&] { chooser.show(core.gameEntries(), true); };
    chooser.onChoose = [&](const std::string& key, const std::string& name) { choose(key, name); };
    chooser.onOpenApp = [&] {
        const Reply r = core.launchUi(false);
        tray.balloon("6DOF rig software", r.ok ? (r.result.find("\"dry_run\":true") != std::string::npos ? "Open full UI: launch hook only (M0)" : "Full UI started") : r.error);
    };
    tray.onEndSession = [&] { log.write("engine", "end of session: quitting"); SetEvent(quit_ev); };
    tray.onCommand = [&](int cmd) {
        switch (cmd) {
            case TRAY_OPEN_UI: {
                const Reply r = core.launchUi(false);
                tray.balloon("6DOF rig software", r.ok ? (r.result.find("\"dry_run\":true") != std::string::npos ? "Open full UI: launch hook only (M0)" : "Full UI started") : r.error);
                break;
            }
            case TRAY_STATUS: tray.balloon("6DOF rig software", core.tooltip()); break;
            case TRAY_CHOOSER: chooser.show(core.gameEntries(), true); break;
            case TRAY_STOP: core.stopAll(StopKind::Stop, "tray"); break;
            case TRAY_ESTOP: core.stopAll(StopKind::EStop, "tray"); break;
            case TRAY_QUIT: log.write("engine", "quit from the tray"); SetEvent(quit_ev); break;
            default: break;
        }
    };

    // The chooser once at the start when no game was ever chosen: only with the tray icon, never in a test (--test-seams), never
    // while the rig follows, never with a game or a full-screen program in front (shown without taking the focus).
    if (tray.added()) {
        std::string why;
        const bool show = !opt.test_seams && core.chooserAtStart(why);
        log.write("tray", "game chooser at start: %s (%s)", show ? "shown" : "not shown", opt.test_seams ? "test seams" : why.c_str());
        if (show) chooser.show(core.gameEntries(), false);
    }

    // 4. The main loop: only events and window messages wake it.
    HANDLE hs[2] = {quit_ev, show_ev};
    for (;;) {
        const DWORD w = MsgWaitForMultipleObjectsEx(2, hs, INFINITE, QS_ALLINPUT, MWMO_INPUTAVAILABLE);
        main_wakes.tick();
        if (w == WAIT_OBJECT_0) break;
        if (w == WAIT_OBJECT_0 + 1) {
            core.noteSecondLaunch();
            log.write("engine", "a second launch asked this engine to show itself");
            tray.balloon("6DOF rig software", "Already running: " + core.tooltip());
        }
        MSG m;
        while (PeekMessageW(&m, nullptr, 0, 0, PM_REMOVE)) {
            if (m.message == WM_QUIT) { SetEvent(quit_ev); break; }
            if (chooser.open() && IsDialogMessageW(chooser.hwnd(), &m)) continue;   // Tab / Enter / Esc in the chooser
            TranslateMessage(&m); DispatchMessageW(&m);
        }
        core.setTrayInfo(tray.added(), tray.adds(), tray.readds());
        if (WaitForSingleObject(quit_ev, 0) == WAIT_OBJECT_0) break;
    }

    // 5. Ordered shutdown: no new commands, the core (ordered stop, link close, stream, plugins), the icon, the mutex.
    log.write("engine", "quitting");
    server.stop();
    core.shutdown();
    *tray_hwnd = nullptr;
    chooser.close();
    tray.destroy();
    log.write("engine", "bye");
    log.close();
    CloseHandle(show_ev); CloseHandle(quit_ev);
    ReleaseMutex(mtx); CloseHandle(mtx);
    delete tray_hwnd;
    return EXIT_OK;
}
