// Build 43: per-game cue profiles (game_profile.h, r14_profile_wire.h, the link's handshake, docs/GAME_PROFILES.md).
//   vectors   the shared digest vectors (profile_vectors.inc, byte-identical to the firmware's) through the app's copy of R14Profile.h
//   defaults  the AC default = the AC runner's values exactly; iRacing placeholders; every refusal; the board would hold them exactly
//   store     JSON round trip, the store on disk, a parameter change kept and saved, a reload
//   plugins   (argv[1] = the plugins dir) the built AC / iRacing DLLs declare their game; the profile restores their parameters
//             at activation; streamRead tags each read with the active plugin's game
//   sim       the handshake against the simulated profile board for AC and iRacing; a plugin switch mid-run ends the stream and
//             no frame of the other game is cued (the board model's cued-frame log); interleaved games; a lying board ->
//             PROFILE_MISMATCH before COM:ARM; refusals; an old board (no profile=1): as before build 43
//   wash      a custom washout goes out as COM:CUEWASH, is digested, and reaches the board's own cue in the replay
#include "game_profile.h"
#include "plugin_manager.h"
#include "r14_link.h"
#include "R14ProfileBoard.h"
#include "R14FixTick.h"
#include "tune_rig.h"
#include "tune_chain.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace fs = std::filesystem;
static long checks = 0;
static void require(bool v, const std::string& why) { ++checks; if (!v) throw std::runtime_error(why); }
static void sleep_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
static bool wait_state(R14Link& l, const char* st, int ms) { for (int i = 0; i < ms; i += 5) { if (l.status().state == st) return true; sleep_ms(5); } return false; }

struct Vec { const char* name; uint32_t game; int32_t f[r14::profile::kFields]; const char* text; uint32_t digest; };
#define PROFILE_VECTOR(n, g, ...) Vec{n, g, __VA_ARGS__},
static const Vec kVecs[] = {
#include "profile_vectors.inc"
};

static void vectors() {
    for (const Vec& v : kVecs) {
        r14::profile::Canon c; for (int i = 0; i < r14::profile::kFields; i++) *r14::profile::field_ptr(c, i) = v.f[i];
        char t[r14::profile::kTextMax + 64]; r14::profile::text(v.game, c, t, sizeof(t));
        require(std::string(t) == v.text, std::string("app text = vector: ") + v.name);
        require(r14::profile::digest(v.game, c) == v.digest, std::string("app digest = vector: ") + v.name);
    }
}

static void defaults() {
    const gp::GameProfile ac = gp::defaults_ac();
    const std::vector<std::string> want = {"MCA:preset:moderate", "COM:CUE 450 100000 0 100",
        "COM:TUNE 20000 10500 40000 707 1 8 0 0 0 0 3000 3000 100 50000 500000", "COM:TILT OFF", "COM:CUEAX RESET"};
    require(gp::lines(ac) == want, "AC default lines = the AC runner's (bench_app_ac36.py defaults)");
    require(gp::digest(ac) == kVecs[0].digest && ac.game_id == 1 && ac.key == "assetto_corsa", "AC default digest = vector ac_default");
    require(ac.plugin_params.at("sway_inv") == 1 && ac.plugin_params.at("roll_inv") == 1 && ac.plugin_params.at("surge_inv") == 0 &&
            ac.plugin_params.at("heave_inv") == 0 && ac.plugin_params.at("pitch_inv") == 0 && ac.plugin_params.at("yaw_inv") == 0, "AC signs = ac_axes.json inv");
    require(ac.verified && gp::refusal(ac) == nullptr, "AC default sendable");
    const gp::GameProfile ir = gp::defaults_iracing();
    require(gp::digest(ir) == kVecs[1].digest && !ir.verified && ir.plugin_params.at("rate_mode") == 1 && ir.hz == 100 && gp::refusal(ir) == nullptr, "iRacing placeholder = vector");
    int32_t f, b, s; gp::tilt_fs(ac, f, b, s); require(f == 1000 && b == 1500 && s == 1500, "tilt full scales from the AC plugin's");
    // tilt on: the line carries the plugin's full scales; changing the plugin's surge max changes it and the digest
    gp::GameProfile t = ac; t.tilt_level = 4; const uint32_t d4 = gp::digest(t);
    require(gp::lines(t)[3] == "COM:TILT 70 70 500 3000 4000 0 1000 1500 1500" && gp::refusal(t) == nullptr, "tilt level 4 line: " + gp::lines(t)[3]);
    t.plugin_params["surge_max"] = 1.2f; require(gp::lines(t)[3] == "COM:TILT 70 70 500 3000 4000 0 1200 1500 1500" && gp::digest(t) != d4, "tilt fs follows the plugin's full scale");
    // refusals
    auto refused = [](gp::GameProfile p, const char* why) { std::string d; const char* r = gp::refusal(p, &d); return r && std::string(r) == why; };
    { gp::GameProfile p = ac; p.hz = 60; require(refused(p, "PROFILE_CUE"), "hz 60 refused (the board takes 50/100/125/200)"); }
    { gp::GameProfile p = ac; p.game_id = 0; require(refused(p, "PROFILE_GAME_ID"), "game 0 refused"); }
    { gp::GameProfile p = ac; p.tune[6] = 4097670; require(refused(p, "PROFILE_NOT_EXACT") || refused(p, "PROFILE_TUNE"), "slew 4097670 (past the board's bound or its exact float range): refused"); }
    { gp::GameProfile p = ac; p.wash = r14::cuewash::of_preset(2); p.wash_custom = true; p.wash.lp_mhz[2] = 40001; require(refused(p, "PROFILE_WASH"), "washout lp out of bounds"); }
    { gp::GameProfile p = ac; p.cueax_gain[1] = 2001; require(refused(p, "PROFILE_CUEAX"), "cueax gain out of bounds"); }
    { gp::GameProfile p = ac; p.tilt_level = 5; require(refused(p, "PROFILE_TILT"), "tilt level out of range"); }
    // Every board-relevant value of the profile flips the digest (cue, tune, tilt, cueax, washout).
    {
        const uint32_t d0 = gp::digest(ac); gp::GameProfile p;
        p = ac; p.preset = 3; require(gp::digest(p) != d0, "preset flips");
        p = ac; p.gain_milli++; require(gp::digest(p) != d0, "gain flips");
        p = ac; p.hz = 125; require(gp::digest(p) != d0, "hz flips");
        for (int i = 0; i < 15; i++) { p = ac; p.tune[i]++; require(gp::digest(p) != d0, "tune flips " + std::to_string(i)); }
        for (int i = 0; i < 6; i++) { p = ac; p.cueax_lp[i] = 1000; require(gp::digest(p) != d0, "cueax flips"); }
        p = ac; p.wash = r14::cuewash::of_preset(2); p.wash_custom = true; require(gp::digest(p) == d0, "the moderate table as an override = the preset's own (same digest)");
        for (int i = 0; i < 6; i++) { gp::GameProfile q = p; q.wash.gain_milli[i]++; require(gp::digest(q) != d0, "wash gain flips"); q = p; q.wash.hp_q_milli[i]++; require(gp::digest(q) != d0, "wash q flips"); }
        p = ac; p.plugin_params["fade_ms"] = 900; require(gp::digest(p) == d0, "a plugin-only parameter is not board content (no flip)");
    }
}

#include <fstream>
static const char* const kAxName[6] = {"surge", "sway", "heave", "roll", "pitch", "yaw"};
static void store() {
    const fs::path dir = fs::temp_directory_path() / "stewart-profile-test";
    std::error_code ec; fs::remove_all(dir, ec);
    gp::GameProfile ac = gp::defaults_ac(); ac.wash = r14::cuewash::of_preset(4); ac.wash_custom = true; ac.wash.gain_milli[2] = 900; ac.tilt_level = 2;
    std::string err;
    gp::GameProfile back; require(gp::from_json(gp::to_json(ac), back, err), "json: " + err);
    require(gp::digest(back) == gp::digest(ac) && back.plugin_params == ac.plugin_params && back.wash == ac.wash && back.tilt_level == 2, "json round trip");
    require(!gp::from_json("{\"format\":\"x\"}", back, err), "wrong format refused");
    {
        gp::ProfileStore s; s.setDir(dir.string());
        require(s.put(ac, err) && s.save(1, err), "put + save: " + err);
        s.ensure(2, "iracing", "iRacing"); require(s.save(2, err), "save iracing");
        const uint64_t r = s.rev(1); s.setParam(1, "surge_max", 1.25f); require(s.rev(1) == r + 1, "a parameter change counts");
        gp::GameProfile x = ac; x.hz = 60; require(!s.put(x, err) && err.find("PROFILE_CUE") == 0, "a bad profile is not taken");
    }
    {
        gp::ProfileStore s; s.setDir(dir.string());
        gp::GameProfile a, b; require(s.get(1, a) && s.get(2, b), "reload both");
        require(a.plugin_params.at("surge_max") == 1.25f && a.wash == ac.wash && b.key == "iracing", "reloaded values (the parameter saved at once)");
        require(fs::exists(dir / "assetto_corsa.json") && fs::exists(dir / "iracing.json"), "one file per game, named by key");
    }
    // Build 46b: a profile saved by builds 43-46 (surge_ch..yaw_ch = 0..5) is repaired at load, saved back, the old file kept.
    {
        const fs::path d2 = fs::temp_directory_path() / "stewart-profile-test-ch46"; fs::remove_all(d2, ec); fs::create_directories(d2, ec);
        gp::GameProfile b = gp::defaults_ac(); for (int i = 0; i < 6; i++) b.plugin_params[std::string(kAxName[i]) + "_ch"] = float(i);
        { std::ofstream f(d2 / "assetto_corsa.json", std::ios::binary); f << gp::to_json(b); }
        { gp::ProfileStore s; s.setDir(d2.string()); gp::GameProfile a; require(s.get(1, a) && s.repaired() == 1, "repaired at load");
          require(a.plugin_params == gp::defaults_ac().plugin_params && gp::digest(a) == gp::digest(b), "repaired to the plugins' channels; digest unchanged"); }
        require(fs::exists(d2 / "assetto_corsa.json.ch46"), "the old file kept as .ch46");
        { gp::ProfileStore s; s.setDir(d2.string()); gp::GameProfile a; require(s.get(1, a) && s.repaired() == 0 && a.plugin_params.at("surge_ch") == 1, "saved back: no repair at the next load"); }
    }
}

static void plugins(const std::string& dir) {
    if (dir.empty() || !fs::exists(dir)) { std::printf("plugins: no plugins dir given, skipped\n"); return; }
    _putenv_s("STEWART_AC_SHM_PREFIX", "Local\\stewart_profile_test_");   // never the real AC pages
    PluginManager pm; pm.scanDirectory(dir);
    int ac = -1, ir = -1;
    for (int i = 0; i < pm.pluginCount(); i++) { const auto& p = pm.plugins()[i]; if (p.game_key == "assetto_corsa") ac = i; if (p.game_key == "iracing") ir = i; }
    require(ac >= 0 && pm.plugins()[ac].game_id == 1, "AC plugin declares game 1");
    require(ir < 0 || pm.plugins()[ir].game_id == 2, "iRacing plugin declares game 2");
    // Build 46b: every plugin parameter of the shipped profiles equals the plugin's OWN declared default, field by field, except
    // the documented overrides (AC: the measured signs of ac_axes.json; iRacing: the 100 Hz grid of a per-frame profile). The
    // builds 43-46 profiles wrote the axis index into surge_ch..yaw_ch: this test would have caught it.
    {
        struct Ovr { const char* name; float value; const char* why; };
        auto check_plugin = [&](int idx, const gp::GameProfile& p, const std::vector<Ovr>& ovr, const char* tag) {
            const StewartPluginInfo* info = pm.plugins()[idx].info; int compared = 0, overridden = 0;
            for (uint32_t k = 0; k < info->param_count; k++) {
                const StewartParamDef& d = info->params[k];
                auto it = p.plugin_params.find(d.name);
                if (it == p.plugin_params.end()) continue;   // not in the profile: the plugin keeps its own default
                const Ovr* o = nullptr; for (const Ovr& x : ovr) if (!strcmp(x.name, d.name)) o = &x;
                if (o) { require(it->second == o->value, std::string(tag) + " documented override " + d.name + " (" + o->why + ")"); ++overridden; continue; }
                require(it->second == d.default_val, std::string(tag) + " profile " + d.name + " = " + std::to_string(it->second) + ", the plugin declares " + std::to_string(d.default_val));
                ++compared;
            }
            for (const auto& kv : p.plugin_params) {   // nothing in the profile the plugin does not declare
                bool known = false; for (uint32_t k = 0; k < info->param_count; k++) if (kv.first == info->params[k].name) known = true;
                require(known, std::string(tag) + " profile parameter " + kv.first + " is not a parameter of the plugin");
            }
            std::printf("plugins: %s profile: %d parameters equal the plugin's declared defaults, %d documented overrides\n", tag, compared, overridden);
            require(compared >= 20, std::string(tag) + ": the six axes' channel / min / max checked");
        };
        check_plugin(ac, gp::defaults_ac(), {{"sway_inv", 1, "ac_axes.json"}, {"roll_inv", 1, "ac_axes.json"}}, "AC");
        if (ir >= 0) check_plugin(ir, gp::defaults_iracing(), {{"rate_mode", 1, "per-frame profile: the 10 ms grid"}}, "iRacing");
        // from_json: exactly {0..5} -> the plugins' channels; any other set kept
        gp::GameProfile b = gp::defaults_ac(); for (int i = 0; i < 6; i++) b.plugin_params[std::string(kAxName[i]) + "_ch"] = float(i);
        bool rep = false; gp::GameProfile back; std::string e2;
        require(gp::from_json(gp::to_json(b), back, e2, &rep) && rep && back.plugin_params == gp::defaults_ac().plugin_params, "from_json repairs {0..5}");
        gp::GameProfile c2 = gp::defaults_ac(); c2.plugin_params["surge_ch"] = 0; rep = true;
        require(gp::from_json(gp::to_json(c2), back, e2, &rep) && !rep && back.plugin_params.at("surge_ch") == 0, "a deliberate other set (surge off) is kept");
    }
    gp::ProfileStore s; s.setDir((fs::temp_directory_path() / "stewart-profile-test-plugins").string());
    gp::GameProfile g = gp::defaults_ac(); g.plugin_params["surge_max"] = 0.75f; g.plugin_params["sway_inv"] = 1; std::string err; require(s.put(g, err), "put");
    int hooked = 0; std::vector<std::pair<std::string, float>> seen;
    pm.setActivateHook([&](PluginInstance& p) {   // as App's hook
        ++hooked; gp::GameProfile q; if (!p.game_id || !s.get(p.game_id, q)) return;
        for (auto& pv : p.param_values) { auto it = q.plugin_params.find(pv.name); if (it != q.plugin_params.end()) pv.value = it->second; }
    });
    pm.setParamHook([&](const PluginInstance& p, const char* n, float v) { s.setParam(p.game_id, n, v); seen.push_back({n, v}); });
    require(pm.activatePlugin(ac, 100.0f), "activate AC");
    float sm = 0, si = 0; for (const auto& pv : pm.plugins()[ac].param_values) { if (pv.name == "surge_max") sm = pv.value; if (pv.name == "sway_inv") si = pv.value; }
    require(hooked == 1 && sm == 0.75f && si == 1, "the profile restored the parameters at activation");
    require(pm.activeGame() == 1, "active game 1");
    StewartStreamSample buf[8]; StewartStreamInfo info; uint32_t ep = 0, game = 99;
    const int n = pm.streamRead(buf, 8, &info, &ep, &game);
    require(n >= 0 && game == 1, "streamRead tags the read with game 1");
    pm.setParam("surge_max", 0.8f);
    gp::GameProfile q; require(s.get(1, q) && q.plugin_params.at("surge_max") == 0.8f && seen.size() == 1, "a parameter change is kept in the profile");
    pm.deactivateActive();
    require(pm.activeGame() == 0, "no game after deactivation");
    game = 99; require(pm.streamRead(buf, 8, &info, &ep, &game) == PluginManager::STREAM_NONE && game == 0, "no plugin: tag 0");
    pm.unloadAll();
}

// ── the simulated profile board ──
static R14ProfileArm arm_of(const gp::GameProfile& p, uint64_t rev = 1) {
    R14ProfileArm a; a.set = true; a.game = p.game_id; a.key = p.key; a.name = p.name; a.digest = gp::digest(p); a.lines = gp::lines(p);
    a.canon = gp::canon_text(p); a.rev = rev; a.hz = p.hz;
    a.cue_mode = p.cue_mode; a.tick_hz = p.tick_hz; a.send_cap = p.send_cap; a.mode_line = gp::mode_line(p);   // build 44 (as App::profileArm)
    std::string d; if (const char* no = gp::refusal(p, &d)) a.refusal = no;
    return a;
}
static R14LinkConfig cfgp(const std::string& log, bool prof = true) {
    R14LinkConfig c; c.token = 11; c.live6 = true; c.port = "capture:" + log; c.expect_build = {36}; c.sim_build = 36; c.sim_profile = prof;
    c.setup = {"MCA:preset:moderate", "COM:CUE 86 100000 4000 100", "COM:TUNE 250000 10500 40000 707 1 2 0 0 0 0 3000 3000 100 50000 500000"};
    c.live.max_s = 60; return c;
}
struct Feeder {   // plugin samples at 100 Hz; game() decides each sample's tag (the plugin that produced it)
    std::atomic<bool> run{true};
    std::atomic<int> mode{1};   // 1 / 2: that game; 3: alternate 1 and 2
    std::atomic<uint64_t> sent1{0}, sent2{0};
    std::thread th;
    explicit Feeder(R14Link& l) {
        th = std::thread([&l, this] {
            uint64_t seq = 1, src = 1000000; int k = 0;
            while (run.load()) {
                const double t = k * 0.01;
                R14Sample s; s.seq = seq++; s.has_src = true; s.src_us = src; s.t_host_s = R14Link::qpcSeconds();
                for (int i = 0; i < 6; ++i) s.pct[i] = float(20.0 * std::sin(2 * M_PI * (0.3 + 0.1 * i) * t));
                const int m = mode.load(); s.game = uint16_t(m == 3 ? (k % 2 ? 2 : 1) : m);
                if (s.game == 1) ++sent1; else ++sent2;
                l.push(s); src += 10000; ++k; sleep_ms(10);
            }
        });
    }
    ~Feeder() { run.store(false); if (th.joinable()) th.join(); }
};
static std::vector<std::string> tx(const std::string& path, const char* prefix) {
    std::vector<std::string> out; FILE* f = fopen(path.c_str(), "r"); if (!f) return out;
    char line[4096];
    while (fgets(line, sizeof(line), f)) {
        std::string r(line); while (!r.empty() && (r.back() == '\n' || r.back() == '\r')) r.pop_back();
        const size_t k = r.find(" TX "); if (k == std::string::npos) continue;
        const size_t c = r.find(' ', k + 4); const std::string cmd = c == std::string::npos ? "" : r.substr(c + 1);
        if (!prefix || cmd.compare(0, strlen(prefix), prefix) == 0) out.push_back(cmd);
    }
    fclose(f); return out;
}
static int index_of(const std::vector<std::string>& v, const std::string& p) { for (int i = 0; i < int(v.size()); i++) if (v[size_t(i)].compare(0, p.size(), p) == 0) return i; return -1; }
static std::string last_field(const std::string& s) { const size_t k = s.rfind(' '); return k == std::string::npos ? s : s.substr(k + 1); }
static int fields(const std::string& s) { int n = 1; for (char c : s) if (c == ' ') ++n; return n; }

static void handshake(const gp::GameProfile& p, const char* tag) {
    const std::string log = std::string("r14-profile-") + tag + ".log";
    std::string err; r14_sim_cued_clear(); r14_sim_profile_corrupt(-1);
    R14Link l; require(l.open(cfgp(log), err) && wait_state(l, "READY", 3000), "open: " + err);
    require(l.status().profile_caps, "the board says profile=1");
    l.setProfile(arm_of(p)); l.setGate(true);
    {
        Feeder f(l); f.mode = p.game_id;
        require(l.arm(err) && wait_state(l, "STREAMING", 5000), std::string(tag) + " streams: " + l.status().state + " " + l.status().why + " " + l.status().profile_why);
        const R14LinkStatus st = l.status();
        require(st.profile_state == "VERIFIED" && st.profile_digest_board == r14wire::hex8(gp::digest(p)) && st.profile_digest_app == st.profile_digest_board, "verified with equal digests: " + st.profile_state);
        require(st.profile_canon_board == gp::canon_text(p), "the board's canonical text = the app's: " + st.profile_canon_board);
        sleep_ms(500); l.stop(); require(wait_state(l, "ENDED", 8000), "ended: " + l.status().why);
    }
    require(l.status().profile_state == "SPENT", "the run's end spends the binding: " + l.status().profile_state);
    l.close();
    const std::vector<std::string> all = tx(log, nullptr);
    const int b = index_of(all, "COM:PROFILE " + std::to_string(11) + " " + std::to_string(p.game_id) + " "), q = index_of(all, "COM:PROFILE?"), a = index_of(all, "COM:ARM ");
    require(b >= 0 && q > b && a > q, "COM:PROFILE, COM:PROFILE?, then COM:ARM");
    for (const auto& l2 : gp::lines(p)) require(index_of(all, l2) >= 0 && index_of(all, l2) < b, "profile line before the bind: " + l2);
    int raws = 0; for (const auto& r : tx(log, "COM:RAW ")) { ++raws; require(fields(r) == 12 && last_field(r) == std::to_string(p.game_id), "every COM:RAW tagged " + std::to_string(p.game_id) + ": " + r); }
    require(raws > 20, "frames sent");
    std::vector<R14SimCued> cued; r14_sim_cued(cued);
    int ok = 0; for (const auto& c : cued) { require(!c.cued || c.tag == c.bound, "a frame cued under another game"); if (c.cued) ++ok; }
    require(ok == raws, "every frame the link sent was cued by the board: " + std::to_string(ok) + " of " + std::to_string(raws));
    std::printf("handshake %s: verified %s, %d tagged frames cued\n", tag, r14wire::hex8(gp::digest(p)).c_str(), ok);
}

static void switch_mid_run() {
    const std::string log = "r14-profile-switch.log";
    std::string err; r14_sim_cued_clear(); r14_sim_profile_corrupt(-1);
    const gp::GameProfile ac = gp::defaults_ac(), ir = gp::defaults_iracing();
    R14Link l; require(l.open(cfgp(log), err) && wait_state(l, "READY", 3000), "open: " + err);
    l.setProfile(arm_of(ac)); l.setGate(true);
    {
        Feeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 5000), "AC run: " + l.status().why);
        sleep_ms(300);
        // Interleaved samples of two games (a switch in flight): the link sends only AC's; the board would drop the others too.
        f.mode = 3; sleep_ms(400);
        require(l.status().profile_dropped > 10, "the other game's samples were not sent: " + std::to_string(l.status().profile_dropped));
        // The plugin switch: the new plugin's samples (game 2) and its profile (as App's activation hook): the run ends.
        f.mode = 2; l.setProfile(arm_of(ir));
        require(wait_state(l, "ENDED", 8000), "the switch ended the run: " + l.status().state + " " + l.status().why);
        // A fresh arm binds iRacing with a new handshake; only game-2 frames go out.
        require(l.arm(err) && wait_state(l, "STREAMING", 5000), "iRacing run: " + l.status().why + " " + l.status().profile_why);
        require(l.status().profile_state == "VERIFIED" && l.status().profile_run_game == 2, "iRacing verified");
        sleep_ms(400); l.stop(); require(wait_state(l, "ENDED", 8000), "ended 2");
    }
    l.close();
    std::vector<R14SimCued> cued; r14_sim_cued(cued);
    int c1 = 0, c2 = 0;
    for (const auto& c : cued) {
        require(!c.cued || c.tag == c.bound, "a frame cued under another game's binding (tag " + std::to_string(c.tag) + " bound " + std::to_string(c.bound) + ")");
        if (c.cued && c.tag == 1) ++c1;
        if (c.cued && c.tag == 2) ++c2;
    }
    require(c1 > 10 && c2 > 10, "both runs cued their own game: " + std::to_string(c1) + " / " + std::to_string(c2));
    // In the TX log: every COM:RAW between the two binds is tagged 1, every one after the second is tagged 2.
    const std::vector<std::string> all = tx(log, nullptr);
    int which = 0, bad = 0;
    for (const auto& c : all) {
        if (c.compare(0, 12, "COM:PROFILE ") == 0) { unsigned long tk = 0, gm = 0; if (sscanf(c.c_str(), "COM:PROFILE %lu %lu", &tk, &gm) == 2) which = int(gm); }
        if (c.compare(0, 8, "COM:RAW ") == 0 && last_field(c) != std::to_string(which)) ++bad;
    }
    require(bad == 0, "a frame sent with another tag than the bound game: " + std::to_string(bad));
    std::printf("switch: AC run ended by the switch, %d AC / %d iRacing frames cued, none across\n", c1, c2);
}

static void refusals() {
    std::string err;
    {   // a lying board: one held value differs -> its digest differs -> PROFILE_MISMATCH before COM:ARM
        const std::string log = "r14-profile-mismatch.log";
        r14_sim_profile_corrupt(5);
        R14Link l; require(l.open(cfgp(log), err) && wait_state(l, "READY", 3000), "open");
        l.setProfile(arm_of(gp::defaults_ac())); l.setGate(true);
        require(l.arm(err) && wait_state(l, "FAULT", 5000) && l.status().why == "PROFILE_MISMATCH", "mismatch refused: " + l.status().why);
        const R14LinkStatus st = l.status();
        require(st.profile_state == "MISMATCH" && st.profile_why.find("app=" + r14wire::hex8(gp::digest(gp::defaults_ac()))) != std::string::npos &&
                st.profile_why.find("board=") != std::string::npos, "named with both digests: " + st.profile_why);
        l.close(); r14_sim_profile_corrupt(-1);
        require(index_of(tx(log, nullptr), "COM:ARM ") < 0 && tx(log, "COM:RAW ").empty(), "no COM:ARM, no frame after a mismatch");
    }
    {   // no profile on a profile board; an invalid one
        R14Link l; require(l.open(cfgp("r14-profile-none.log"), err) && wait_state(l, "READY", 3000), "open");
        l.setGate(true); require(l.arm(err), "arm asked"); sleep_ms(100);
        require(l.status().why == "ARM_REFUSED_PROFILE_NONE" && l.status().state == "READY", "no profile: refused: " + l.status().why);
        gp::GameProfile bad = gp::defaults_ac(); bad.hz = 60; l.setProfile(arm_of(bad));
        require(l.arm(err), "arm 2"); sleep_ms(100); require(l.status().why == "ARM_REFUSED_PROFILE_INVALID", "invalid: " + l.status().why);
        l.close();
        require(tx("r14-profile-none.log", "COM:PROFILE ").empty() && index_of(tx("r14-profile-none.log", nullptr), "COM:ARM ") < 0, "nothing sent");
    }
}

static void old_board() {
    // A board without profile=1 (build 36 here; the 39/40/41 models run their own suites unchanged): exactly as before build 43.
    const std::string log = "r14-profile-old.log";
    std::string err;
    R14Link l; require(l.open(cfgp(log, false), err) && wait_state(l, "READY", 3000), "open old");
    require(!l.status().profile_caps, "no profile=1");
    l.setProfile(arm_of(gp::defaults_ac())); l.setGate(true);
    { Feeder f(l); require(l.arm(err) && wait_state(l, "STREAMING", 5000), "old board streams: " + l.status().why);
      require(l.status().profile_state == "NOT_VERIFIABLE", "says not verifiable: " + l.status().profile_state);
      sleep_ms(300); l.stop(); require(wait_state(l, "ENDED", 8000), "ended"); }
    l.close();
    const std::vector<std::string> all = tx(log, nullptr);
    require(index_of(all, "COM:PROFILE") < 0 && index_of(all, "COM:CUE 86 100000 4000 100") >= 0, "no handshake; the open's setup lines as before");
    for (const auto& r : tx(log, "COM:RAW ")) require(fields(r) == 11, "untagged COM:RAW to an old board: " + r);
}

static void wash() {
    gp::GameProfile p = gp::defaults_ac(); p.wash = r14::cuewash::of_preset(2); p.wash_custom = true; p.wash.gain_milli[2] = 800; p.wash.hp_mhz[0] = 1500;
    require(gp::refusal(p) == nullptr && gp::digest(p) != gp::digest(gp::defaults_ac()), "custom washout sendable, digested");
    const std::vector<std::string> l = gp::lines(p);
    require(index_of(l, "COM:CUEWASH surge 1500 12000 1000 600 707") > 0 && index_of(l, "COM:CUEWASH heave 1000 10000 800 600 707") > 0 && index_of(l, "COM:CUEWASH TILT 1 500 707 150 150") > 0,
            "COM:CUEWASH lines");
    for (const auto& x : l) require(r14wire::verb_allowed_live6(x), "the guard takes " + x);
    // The handshake against the simulated board with the custom washout: verified (the board digests the washout it holds).
    handshake(p, "wash");
    // The replay (the wizard's and the simulated board's own cue) takes the washout: a different output than the preset's.
    tune::RigModel a, b; b.wash = p.wash;
    r14::CueTune ta, tb; tune::cue_tune_of(a, ta); tune::cue_tune_of(b, tb);
    require(tb.wo == p.wash && !ta.wo.set, "the rig model carries the washout into the board's CueTune");
    const float scale[6] = {60, 60, 40, 12, 12, 15};
    r14::CueStage ca, cb; ca.start(ta, scale, 100); cb.start(tb, scale, 100);
    int diff = 0;
    for (uint32_t n = 1; n <= 400; n++) {
        float in[6], oa[6], ob[6]; for (int i = 0; i < 6; i++) in[i] = float(30.0 * std::sin(n * (0.02 + 0.01 * i)));
        ca.feed(n, in, int64_t(n) * 10000, oa); cb.feed(n, in, int64_t(n) * 10000, ob);
        if (std::memcmp(oa, ob, sizeof(oa))) ++diff;
    }
    require(diff > 100, "the custom washout changes the cued output: " + std::to_string(diff));
}

// ── Build 44: the fixed-tick cue (docs/FIXED_TICK_CUE.md) ──
static const Vec* vec(const char* name) { for (const Vec& v : kVecs) if (!strcmp(v.name, name)) return &v; return nullptr; }
static gp::GameProfile ac_tick(int hz = 500) { gp::GameProfile p = gp::defaults_ac(); p.cue_mode = gp::CUE_FIXED_TICK; p.tick_hz = hz; return p; }
static void fixtick_profile() {
    const gp::GameProfile ac = gp::defaults_ac();
    require(gp::digest(ac) == 0xafda4597u && gp::canon_text(ac).compare(0, 3, "P1 ") == 0, "per frame: the build 43 digest and format 1 text");
    require(vec("ac_tick500") && gp::digest(ac_tick(500)) == vec("ac_tick500")->digest && gp::canon_text(ac_tick(500)) == vec("ac_tick500")->text, "AC fixed tick 500 = vector ac_tick500");
    require(vec("ac_tick250") && gp::digest(ac_tick(250)) == vec("ac_tick250")->digest, "AC fixed tick 250 = vector ac_tick250");
    { gp::GameProfile i = gp::defaults_iracing(); i.cue_mode = 1; require(vec("iracing_tick500") && gp::digest(i) == vec("iracing_tick500")->digest, "iRacing fixed tick 500 = vector"); }
    require(gp::mode_line(ac) == "COM:CUEMODE FRAME" && gp::mode_line(ac_tick(250)) == "COM:CUEMODE TICK 250", "mode lines");
    require(r14wire::verb_allowed_live6("COM:CUEMODE TICK 500") && r14wire::verb_allowed_live6("COM:CUEMODE FRAME") && !r14wire::verb_allowed_live6("COM:CUEMODE TICK 1000") &&
            r14wire::verb_allowed_live6("COM:TICK?"), "the guard takes the exact COM:CUEMODE forms only");
    require(gp::lines(ac_tick()) == gp::lines(ac), "the mode is not in the setup lines (the link adds COM:CUEMODE for a fixtick=1 board only)");
    auto refused = [](gp::GameProfile p) { std::string d; const char* r = gp::refusal(p, &d); return r && std::string(r) == "PROFILE_CUE_MODE"; };
    { gp::GameProfile p = ac_tick(); p.tick_hz = 300; require(refused(p), "tick 300 refused"); }
    { gp::GameProfile p = ac_tick(); p.send_cap = 40; require(refused(p), "send cap 40 refused"); }
    { gp::GameProfile p = ac; p.cue_mode = 2; require(refused(p), "mode 2 refused"); }
    require(gp::refusal(ac_tick()) == nullptr && gp::refusal(ac_tick(250)) == nullptr, "fixed tick sendable");
    { gp::GameProfile p = ac_tick(); p.hz = 60; require(gp::refusal(p) != nullptr, "COM:CUE hz is still checked in fixed tick (the board's COM:CUE bounds)"); }
    // JSON version 2 round trip; a version 1 file (build 43) loads as per frame with the same digest and is migrated on disk.
    { gp::GameProfile q; std::string err; gp::GameProfile p = ac_tick(250); p.send_cap = 333;
      require(gp::from_json(gp::to_json(p), q, err) && q.cue_mode == 1 && q.tick_hz == 250 && q.send_cap == 333 && gp::digest(q) == gp::digest(p), "v2 JSON round trip: " + err); }
    {
        const fs::path dir = fs::temp_directory_path() / "stewart-profile-migrate-44";
        std::error_code ec; fs::remove_all(dir, ec); fs::create_directories(dir);
        std::string v1 = gp::to_json(ac);
        const size_t at = v1.find("\"version\":"); require(at != std::string::npos, "version key");
        v1.replace(at, v1.find(',', at) - at, "\"version\": 1");
        const size_t cm = v1.find(",\n\t\t\"cue_mode\""); if (cm != std::string::npos) v1.erase(cm, v1.find('}', cm) - cm + 1);
        require(v1.find("cue_mode") == std::string::npos, "the v1 text has no cue_mode");
        { FILE* f = fopen((dir / "assetto_corsa.json").string().c_str(), "wb"); fwrite(v1.data(), 1, v1.size(), f); fclose(f); }
        gp::ProfileStore s; s.setDir(dir.string());
        gp::GameProfile got; require(s.get(1, got) && got.cue_mode == 0 && gp::digest(got) == 0xafda4597u, "a version 1 file loads as per frame, digest afda4597");
        std::FILE* f = fopen((dir / "assetto_corsa.json").string().c_str(), "rb"); std::string now; char b[4096]; size_t n;
        while ((n = fread(b, 1, sizeof(b), f)) > 0) now.append(b, n); fclose(f);
        require(now.find("\"version\":\t2") != std::string::npos || now.find("\"version\": 2") != std::string::npos, "the file was migrated to version 2");
        require(now.find("per_frame") != std::string::npos && fs::exists(dir / "assetto_corsa.json.v1"), "per_frame written; the version 1 file kept beside it");
        fs::remove_all(dir, ec);
    }
    std::printf("fixtick profile: vectors, refusals, JSON v2, v1 migration\n");
}
struct FastFeeder {   // plugin samples at hz (src clock exact), game 1
    std::atomic<bool> run{true}; std::atomic<uint64_t> sent{0}; std::thread th;
    FastFeeder(R14Link& l, double hz) {
        th = std::thread([&l, this, hz] {
            uint64_t seq = 1; const double t0 = R14Link::qpcSeconds(); long k = 0;
            while (run.load()) {
                const double t = double(k) / hz;
                while (R14Link::qpcSeconds() - t0 < t && run.load()) std::this_thread::yield();   // a spin: Windows sleeps are 1-15 ms (they would push bursts)
                R14Sample s; s.seq = seq++; s.has_src = true; s.src_us = uint64_t(1000000 + t * 1e6); s.t_host_s = R14Link::qpcSeconds(); s.game = 1;
                for (int i = 0; i < 6; ++i) s.pct[i] = float(20.0 * std::sin(2 * M_PI * (0.3 + 0.1 * i) * t));
                l.push(s); ++sent; ++k;
            }
        });
    }
    ~FastFeeder() { run.store(false); if (th.joinable()) th.join(); }
};
static R14LinkConfig cfgt(const std::string& log, bool fix) { R14LinkConfig c = cfgp(log, true); c.sim_fixtick = fix; return c; }
static void fixtick_sim(double hz, int cap, const char* tag) {
    const std::string log = std::string("r14-fixtick-") + tag + ".log";
    std::string err; r14_sim_cued_clear(); r14_sim_profile_corrupt(-1);
    gp::GameProfile p = ac_tick(500); p.send_cap = cap;
    R14Link l; require(l.open(cfgt(log, true), err) && wait_state(l, "READY", 3000), "open: " + err);
    require(l.status().fixtick_caps && l.status().profile_caps, "the board says fixtick=1");
    l.setProfile(arm_of(p)); l.setGate(true);
    uint64_t fed = 0; double secs = 0;
    {
        FastFeeder f(l, hz);
        require(l.arm(err) && wait_state(l, "STREAMING", 5000), std::string(tag) + " streams: " + l.status().why + " " + l.status().profile_why);
        require(l.status().profile_state == "VERIFIED" && l.status().profile_digest_board == r14wire::hex8(gp::digest(p)) && l.status().tick_run, "verified tick run");
        const uint64_t s0 = f.sent.load(); const double t0 = R14Link::qpcSeconds();
        sleep_ms(1500);
        fed = f.sent.load() - s0; secs = R14Link::qpcSeconds() - t0;
        l.stop(); require(wait_state(l, "ENDED", 8000), "ended: " + l.status().why);
    }
    const R14LinkStatus st = l.status();
    l.close();
    const std::vector<std::string> all = tx(log, nullptr);
    const int mode = index_of(all, "COM:CUEMODE TICK 500"), bind = index_of(all, "COM:PROFILE 11 1 "), arm = index_of(all, "COM:ARM ");
    require(mode >= 0 && bind > mode && arm > bind, "COM:CUEMODE TICK 500 before the bind, then COM:ARM");
    require(tx(log, "COM:RAW ").empty(), "no COM:RAW in a fixed-tick run");
    const std::vector<std::string> rt = tx(log, "COM:RAWT ");
    for (const auto& r : rt) require(fields(r) == 12 && last_field(r) == "1", "every COM:RAWT tagged 1: " + r);
    unsigned long dt_min = 99999, dt_max = 0;
    for (size_t i = 1; i < rt.size(); ++i) { unsigned long a, b, dt; if (sscanf(rt[i].c_str(), "COM:RAWT %lu %lu %lu", &a, &b, &dt) == 3) { dt_min = (std::min)(dt_min, dt); dt_max = (std::max)(dt_max, dt); } }
    const double rate = double(st.tick_tx) / (std::max)(secs, 1e-3);
    std::vector<R14SimCued> cued; r14_sim_cued(cued); int ok = 0; for (const auto& c : cued) if (c.cued) ++ok;
    std::printf("fixtick sim %s: fed %.0f/s, sent %zu COM:RAWT (%.0f/s over the measured window, cap %d), capped %llu, dt %lu..%lu us, cued %d\n",
                tag, double(fed) / secs, rt.size(), rate, cap, (unsigned long long)st.tick_capped, dt_min, dt_max, ok);
    require(ok == int(rt.size()) && ok > 50, "every COM:RAWT cued by the board");
    require(dt_min >= 1000 && dt_max <= 20000, "dt_us in 1000..20000");
    if (hz <= cap) require(rate > 0.8 * double(fed) / secs && st.tick_capped < uint64_t(0.05 * double(fed) + 5), "below the cap: every sample sent (the plugin's own rate)");
    else require(rate < 1.1 * cap && st.tick_capped > 0, "above the cap: at most the cap, the rest replaced by newer samples");
}
// Build 44b: iRacing's 360/s path (plugin rate mode 2): six sub-samples at once per 60 Hz row, each with its own source time
// (row - (5 - j) x 2778 us). Every one must reach the board as its own COM:RAWT, in order, none lost, dt = 2777/2778 us.
struct IrBurstFeeder {
    std::atomic<bool> run{true}; std::atomic<uint64_t> sent{0}; std::thread th;
    explicit IrBurstFeeder(R14Link& l) {
        th = std::thread([&l, this] {
            uint64_t seq = 1; const double t0 = R14Link::qpcSeconds(); long row = 0;
            while (run.load()) {
                const double t = double(row) / 60.0;
                while (R14Link::qpcSeconds() - t0 < t && run.load()) std::this_thread::yield();
                const uint64_t row_us = 2000000 + uint64_t(std::llround(double(row) * 1e6 / 60.0));
                for (int j = 0; j < 6 && run.load(); ++j) {
                    R14Sample s; s.seq = seq++; s.has_src = true; s.src_us = row_us - uint64_t(std::llround((5 - j) * 1e6 / 360.0));
                    s.t_host_s = R14Link::qpcSeconds(); s.game = 2;
                    const double ts = double(s.src_us) * 1e-6;
                    for (int i = 0; i < 6; ++i) s.pct[i] = float(20.0 * std::sin(2 * M_PI * (0.3 + 0.1 * i) * ts));
                    l.push(s); ++sent;
                }
                ++row;
            }
        });
    }
    ~IrBurstFeeder() { run.store(false); if (th.joinable()) th.join(); }
};
static void fixtick_iracing360() {
    const std::string log = "r14-fixtick-ir360.log";
    std::string err; r14_sim_cued_clear(); r14_sim_profile_corrupt(-1);
    gp::GameProfile p = gp::defaults_iracing(); p.cue_mode = gp::CUE_FIXED_TICK; p.tick_hz = 500; p.send_cap = 500;
    R14Link l; require(l.open(cfgt(log, true), err) && wait_state(l, "READY", 3000), "open: " + err);
    l.setProfile(arm_of(p)); l.setGate(true);
    uint64_t fed = 0;
    {
        IrBurstFeeder f(l);
        require(l.arm(err) && wait_state(l, "STREAMING", 5000), "iRacing 360 streams: " + l.status().why + " " + l.status().profile_why);
        require(l.status().tick_run && l.status().profile_state == "VERIFIED", "verified tick run (iRacing, fixed tick 500)");
        sleep_ms(2000);
        l.stop(); require(wait_state(l, "ENDED", 8000), "ended: " + l.status().why);
        fed = f.sent.load();
    }
    const R14LinkStatus st = l.status();
    l.close();
    const std::vector<std::string> rt = tx(log, "COM:RAWT ");
    unsigned long prev_n = 0; int bad_n = 0, dt_ok = 0, dt_bad = 0;
    for (size_t i = 0; i < rt.size(); ++i) {
        unsigned long a, b, dt, n;
        if (sscanf(rt[i].c_str(), "COM:RAWT %lu %lu %lu %lu", &a, &b, &dt, &n) != 4) { ++bad_n; continue; }
        if (n != prev_n + 1) ++bad_n;
        prev_n = n;
        if (i > 0) { if (dt == 2777 || dt == 2778) ++dt_ok; else ++dt_bad; }
        require(last_field(rt[i]) == "2", "every COM:RAWT tagged 2 (iRacing): " + rt[i]);
    }
    std::vector<R14SimCued> cued; r14_sim_cued(cued); int ok = 0; for (const auto& c : cued) if (c.cued) ++ok;
    std::printf("fixtick iRacing 360: fed %llu sub-samples, taken %llu, sent %zu COM:RAWT, capped %llu, order errors %llu, n gaps %d, dt 2777/2778 %d of %d, cued %d\n",
                (unsigned long long)fed, (unsigned long long)st.tick_in, rt.size(), (unsigned long long)st.tick_capped, (unsigned long long)st.tick_order_err,
                bad_n, dt_ok, dt_ok + dt_bad, ok);
    require(rt.size() > 600, "about 360 a second for 2 s");
    require(st.tick_in == uint64_t(rt.size()) && st.tick_capped == 0 && st.tick_order_err == 0, "every sub-sample taken is sent: none capped, none out of order");
    require(bad_n == 0, "COM:RAWT n 1, 2, 3 ... (no sub-sample lost or reordered)");
    require(dt_bad == 0, "dt_us from the source clock: 2777/2778 us every frame");
    require(ok == int(rt.size()), "every COM:RAWT cued by the simulated board");
}
static void fixtick_compat() {
    std::string err;
    {   // per frame on a fixtick=1 board: COM:CUEMODE FRAME, then COM:RAW at 10 ms (build 43's run)
        const std::string log = "r14-fixtick-frame.log";
        R14Link l; require(l.open(cfgt(log, true), err) && wait_state(l, "READY", 3000), "open");
        l.setProfile(arm_of(gp::defaults_ac())); l.setGate(true);
        { Feeder f(l); require(l.arm(err) && wait_state(l, "STREAMING", 5000), "per-frame run on a fixtick board: " + l.status().why);
          require(!l.status().tick_run && l.status().profile_state == "VERIFIED", "per frame, verified"); sleep_ms(300); l.stop(); require(wait_state(l, "ENDED", 8000), "end"); }
        l.close();
        require(index_of(tx(log, nullptr), "COM:CUEMODE FRAME") >= 0 && tx(log, "COM:RAWT ").empty() && !tx(log, "COM:RAW ").empty(), "FRAME sent, COM:RAW only");
    }
    {   // a build 43 board (profile=1, no fixtick=1): per frame exactly as build 43 (no COM:CUEMODE); fixed tick refused
        const std::string log = "r14-fixtick-b43.log";
        R14Link l; require(l.open(cfgt(log, false), err) && wait_state(l, "READY", 3000), "open 43");
        require(l.status().profile_caps && !l.status().fixtick_caps, "a build 43 board");
        l.setProfile(arm_of(ac_tick())); l.setGate(true);
        require(l.arm(err), "arm asked"); sleep_ms(150);
        require(l.status().why == "ARM_REFUSED_PROFILE_NEEDS_FIXTICK", "fixed tick on a build 43 board refused: " + l.status().why);
        l.setProfile(arm_of(gp::defaults_ac()));
        { Feeder f(l); require(l.arm(err) && wait_state(l, "STREAMING", 5000), "per frame on 43: " + l.status().why); sleep_ms(300); l.stop(); require(wait_state(l, "ENDED", 8000), "end"); }
        l.close();
        require(index_of(tx(log, nullptr), "COM:CUEMODE") < 0 && tx(log, "COM:RAWT ").empty(), "nothing of build 44 sent to a build 43 board");
    }
    {   // an old board (no profile=1): a fixed-tick profile refused, nothing sent
        const std::string log = "r14-fixtick-old.log";
        R14Link l; require(l.open(cfgp(log, false), err) && wait_state(l, "READY", 3000), "open old");
        l.setProfile(arm_of(ac_tick())); l.setGate(true);
        require(l.arm(err), "arm"); sleep_ms(150); require(l.status().why == "ARM_REFUSED_PROFILE_NEEDS_FIXTICK", "old board: " + l.status().why);
        l.close();
        require(index_of(tx(log, nullptr), "COM:ARM ") < 0, "no COM:ARM");
    }
    std::printf("fixtick compat: per frame on a fixtick board = build 43 + COM:CUEMODE FRAME; build 43 / old boards: fixed tick refused, per frame unchanged\n");
}
// The replay's TICK chain (tune::LiveChain, the simulated board's own) against the firmware's code alone (R14FixTick.h Ticker +
// CueStage + PoseStage at 4 ms): the same frames at the same times give the same cue counts and the same tick count.
static void fixtick_replay() {
    tune::RigModel rig; rig.cue_mode = 1; rig.tick_hz = 500;
    tune::ChainLane L; L.limit = 10500; L.vmax = 500000; L.w20 = 3800; L.acc = 3800; L.w100 = 0; L.stale_ms = 50; L.div_max = 0; L.win = 10500;
    L.cap_w20 = 3800; L.cap_acc = 3800; L.cap_w100 = 3800;
    tune::LiveChain ch; std::string err; require(ch.start(rig, L, err), "chain start: " + err);
    require(ch.tick_mode(), "the chain is in tick mode");
    r14::CueTune ct; tune::cue_tune_of(rig, ct);
    require(ct.mode == r14::CueTune::kModeTick && ct.tick_hz == 500, "the rig's mode reaches the CueTune");
    r14::fixtick::Ticker tk; r14::fixtick::Ring ring;
    const float scale[6] = {1, 1, 1, 1, 1, 1};   // the counts compared, not the poses: the cue frames and ticks
    tk.start(ct, scale, 100, 0);
    int64_t t = 0;
    for (int k = 0; k < 1000; ++k) {
        t = int64_t(std::llround(k * 1e6 / 333.0));
        int32_t raw[6]; float x[6]; for (int i = 0; i < 6; ++i) { raw[i] = int32_t(20000 * std::sin(2 * M_PI * 0.5 * k / 333.0 + i)); x[i] = raw[i] * 1e-3f; }
        ch.frame_at(t, raw);
        // the reference: ticks up to t (before the frame is in the ring), then the frame
        tk.wake(t - 1, ring); ring.put(t, x);
    }
    require(ch.cue_frames() > 0 && ch.tick_ticks() > 1400, "the chain ticked: " + std::to_string(ch.tick_ticks()));
    require(std::abs(int(ch.tick_ticks()) - int(tk.st.ticks)) <= 1, "chain ticks = firmware ticker ticks: " + std::to_string(ch.tick_ticks()) + " / " + std::to_string(tk.st.ticks));
    std::printf("fixtick replay: chain %u ticks, firmware ticker %u ticks over 3 s of 333/s frames\n", ch.tick_ticks(), tk.st.ticks);
}

// STEWART_PROFILE_EXPORT=<file>: the app's own lines / digest / canonical text of the shipped profiles (and AC with a custom
// washout), for the spare-board integration test (b43\spare\spare43.py).
static void export_profiles(const char* path) {
    gp::GameProfile w = gp::defaults_ac(); w.wash = r14::cuewash::of_preset(2); w.wash_custom = true; w.wash.gain_milli[2] = 800; w.wash.hp_mhz[0] = 1500; w.wash.tilt[3] = 100;
    std::vector<std::pair<std::string, gp::GameProfile>> v = {{"assetto_corsa", gp::defaults_ac()}, {"iracing", gp::defaults_iracing()}, {"assetto_corsa_wash", w}};
    FILE* f = fopen(path, "w"); require(f != nullptr, "export");
    fprintf(f, "{\"profiles\":[");
    for (size_t i = 0; i < v.size(); i++) {
        const gp::GameProfile& p = v[i].second;
        fprintf(f, "%s{\"key\":\"%s\",\"game\":%u,\"digest\":\"%s\",\"canon\":\"%s\",\"lines\":[", i ? "," : "", v[i].first.c_str(), unsigned(p.game_id),
                r14wire::hex8(gp::digest(p)).c_str(), gp::canon_text(p).c_str());
        const auto l = gp::lines(p);
        for (size_t k = 0; k < l.size(); k++) fprintf(f, "%s\"%s\"", k ? "," : "", l[k].c_str());
        fprintf(f, "]}");
    }
    fprintf(f, "]}\n"); fclose(f);
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);   // build 44: every line out at once (a crash keeps the log)
    if (const char* ex = getenv("STEWART_PROFILE_EXPORT")) { try { export_profiles(ex); } catch (const std::exception& e) { std::printf("FAIL %s\n", e.what()); return 1; } std::printf("exported %s\n", ex); return 0; }
    try {
        vectors(); defaults(); store(); plugins(argc > 1 ? argv[1] : "");
        handshake(gp::defaults_ac(), "ac"); handshake(gp::defaults_iracing(), "iracing");
        switch_mid_run(); refusals(); old_board(); wash();
        fixtick_profile(); fixtick_sim(333.0, 500, "ac333"); fixtick_sim(60.0, 500, "ir60"); fixtick_sim(1000.0, 500, "cap500"); fixtick_iracing360(); fixtick_compat(); fixtick_replay();   // build 44
    } catch (const std::exception& e) { std::printf("FAIL: %s (after %ld checks)\n", e.what(), checks); return 1; }
    std::printf("game_profile: %ld checks passed\n", checks);
    return 0;
}
