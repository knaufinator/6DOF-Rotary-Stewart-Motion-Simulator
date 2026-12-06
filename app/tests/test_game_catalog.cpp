// Game plugin packages (game_catalog.h, docs/GAME_PLUGIN_FORMAT.md): the container, the manifest, the shipped games.
//
//   stewart-game-catalog-tests <app/games>                 the checks below (ctest game_catalog_unit)
//   stewart-game-catalog-tests <app/games> --dump-defaults write the compiled AC / iRacing defaults as the packages' profile.json
//
//  1. the shipped AC / iRacing default profiles (app/games/<key>/profile.json) ARE the compiled build 43-46b defaults: the same
//     JSON text, the same digests (AC afda4597, iRacing 3b8ab1a4): moving them into packages changed nothing the board sees
//  2. every shipped game.json parses; AC / iRacing keep ids 1 / 2 and their cue-mode parameter rules
//  3. the container: SHA-256 vectors, a zip round trip, a damaged zip, a compressed entry, a bad entry name
//  4. a package: opened, extracted once into its cache folder, the DLL hash checked (in the package and in the cache), a changed
//     package gets a new folder, a wrong format version is refused with a plain reason
//  5. the catalog: a bad package is skipped (the others load), the first of two games with one id / key wins, folders load
#include "game_catalog.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;

static int g_fail = 0, g_ok = 0;
static void check(bool c, const std::string& m) { if (c) { ++g_ok; printf("  ok: %s\n", m.c_str()); } else { ++g_fail; printf("  FAIL: %s\n", m.c_str()); } }
// The condition first, then the message (it may quote err, which the condition's call sets: argument order is unspecified).
#define CHECK_E(cond, msg) do { const bool c_ = (cond); check(c_, std::string(msg)); } while (0)
static std::string slurp(const fs::path& p) { std::ifstream f(p, std::ios::binary); std::stringstream ss; ss << f.rdbuf(); return ss.str(); }
static void spit(const fs::path& p, const std::string& s) { std::error_code ec; if (p.has_parent_path()) fs::create_directories(p.parent_path(), ec); std::ofstream f(p, std::ios::binary | std::ios::trunc); f << s; }
static std::string U(const fs::path& p) { return p.string(); }

static std::string manifest(const std::string& key, int id, const std::string& extra = "", int version = 1, const std::string& dll = "plugin_x.dll", const std::string& sha = "") {
    return "{\"format\":\"stewart-game\",\"version\":" + std::to_string(version) + ",\"kind\":\"game\",\"key\":\"" + key + "\",\"name\":\"Game " + key +
           "\",\"game_id\":" + std::to_string(id) + ",\"package_version\":\"1.0.0\",\"plugin\":{\"name\":\"Test Signal Generator\",\"file\":\"" + dll +
           "\",\"sha256\":\"" + sha + "\",\"rate_hz\":50}" + extra + "}";
}

static void shipped(const fs::path& gdir) {
    printf("1-2. the shipped games (%s)\n", U(gdir).c_str());
    struct { const char* key; gp::GameProfile want; const char* digest; } v[] = {{"assetto_corsa", gp::defaults_ac(), "afda4597"}, {"iracing", gp::defaults_iracing(), "3b8ab1a4"}};
    for (auto& x : v) {
        const fs::path pf = gdir / x.key / "profile.json";
        gp::GameProfile p; std::string err;
        const bool ok = gp::from_json(slurp(pf), p, err);
        check(ok, std::string(x.key) + " profile.json loads (" + err + ")");
        check(ok && gp::to_json(p) == gp::to_json(x.want), std::string(x.key) + " profile.json is exactly the compiled default (same JSON text)");
        char d[9]; r14::profile::hex8(gp::digest(p), d);
        check(std::string(d) == x.digest, std::string(x.key) + " digest " + d + " == " + x.digest);
    }
    for (auto& e : fs::directory_iterator(gdir)) {
        if (!e.is_directory()) continue;
        games::GameManifest m; std::string err;
        const bool ok = games::parse_manifest(slurp(e.path() / "game.json"), U(e.path()), m, err);
        CHECK_E(ok && m.key == e.path().filename().string(), "shipped " + e.path().filename().string() + "/game.json parses, key = folder name (" + err + ")");
        if (ok && m.isGame()) {
            gp::GameProfile d; std::string e2;
            CHECK_E(games::default_profile(m, d, e2), "  its default profile is accepted (" + e2 + ")");
        }
        if (m.key == "assetto_corsa") check(m.game_id == 1 && m.plugin_name == "AC Raw SHM" && m.plugin_rate == 100 && m.cue_mode_params.size() == 1 && m.cue_mode_params[0].name == "raw_emit" &&
                                            m.cue_mode_params[0].value_for(true, 0) == 1 && m.cue_mode_params[0].value_for(false, 1) == 0, "AC: id 1, AC Raw SHM at 100 /s, raw_emit 1 fixed tick / 0 per frame");
        if (m.key == "iracing") {
            const auto& c = m.cue_mode_params;
            check(m.game_id == 2 && m.plugin_name == "iRacing SHM" && c.size() == 1 && c[0].name == "rate_mode" && c[0].value_for(true, 0) == 2 && c[0].value_for(false, 1) == 1 &&
                  c[0].value_for(false, 0) == 0 && c[0].value_for(false, 2) == 0, "iRacing: id 2, rate_mode 2 fixed tick; per frame keeps 0 / 1, 2 -> 0 (as engine_core.cpp did)");
        }
    }
}

static void container(const fs::path& tmp) {
    printf("3. the container\n");
    check(games::sha256_hex("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855", "SHA-256 of \"\"");
    check(games::sha256_hex("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", "SHA-256 of \"abc\"");
    std::string big(1000000, 'a');
    check(games::sha256_hex(big) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0", "SHA-256 of a million 'a'");
    std::map<std::string, std::string> in = {{"game.json", "{}"}, {"sub/x.txt", std::string("\0\1\2binary", 9)}, {"empty", ""}}, out;
    std::string err;
    const fs::path z = tmp / "rt.zip";
    CHECK_E(games::write_zip(U(z), in, err) && games::read_zip(U(z), out, err) && out == in, "zip round trip (" + err + ")");
    std::string bytes = slurp(z);
    spit(tmp / "trunc.zip", bytes.substr(0, bytes.size() / 2));
    CHECK_E(!games::read_zip(U(tmp / "trunc.zip"), out, err), "a truncated zip is refused: " + err);
    { std::string b = bytes; const size_t k = b.find("binary"); b[k] ^= 0x20; spit(tmp / "crc.zip", b); }
    CHECK_E(!games::read_zip(U(tmp / "crc.zip"), out, err) && err.find("CRC") != std::string::npos, "a changed byte is refused: " + err);
    {   // the central directory's method field of the first entry -> 8 (deflate)
        std::string b = bytes; const size_t cd = b.find("PK\x01\x02"); b[cd + 10] = 8; spit(tmp / "deflate.zip", b);
    }
    CHECK_E(!games::read_zip(U(tmp / "deflate.zip"), out, err) && err.find("compressed") != std::string::npos, "a compressed entry is refused: " + err);
    check(!games::write_zip(U(tmp / "bad.zip"), {{"../evil", "x"}}, err), "a name with .. is not written");
    spit(tmp / "notzip.zip", "this is not a zip file at all, just text that is long enough");
    CHECK_E(!games::read_zip(U(tmp / "notzip.zip"), out, err), "a text file is refused: " + err);
}

static bool make_pkg(const fs::path& path, const std::string& man, const std::string& dll_name, const std::string& dll_bytes, std::map<std::string, std::string> more = {}) {
    more["game.json"] = man; if (!dll_name.empty()) more[dll_name] = dll_bytes;
    std::string err; return games::write_zip(U(path), more, err);
}

static void packages(const fs::path& tmp) {
    printf("4. packages\n");
    const fs::path cache = tmp / "cache", dir = tmp / "plugins";
    const std::string dll = "MZ not really a dll";
    const std::string sha = games::sha256_hex(dll);
    make_pkg(dir / "fake.simgame", manifest("fake_rally", 4242, "", 1, "plugin_fake.dll", sha), "plugin_fake.dll", dll);
    games::GameManifest m; std::string err;
    CHECK_E(games::open_package(U(dir / "fake.simgame"), U(cache), m, err), "a good package opens (" + err + ")");
    check(m.packaged && m.game_id == 4242 && m.plugin_rate == 50 && fs::exists(m.pluginPath()) && slurp(m.pluginPath()) == dll, "  its DLL is extracted into " + m.dir);
    check(fs::path(m.dir).parent_path() == cache && fs::path(m.dir).filename().string().rfind("fake_rally-1.0.0-", 0) == 0, "  the cache folder is <key>-<version>-<hash>");
    const std::string first_dir = m.dir;
    { games::GameManifest m2; check(games::open_package(U(dir / "fake.simgame"), U(cache), m2, err) && m2.dir == first_dir, "the same package again: the same cache folder"); }
    spit(fs::path(first_dir) / "plugin_fake.dll", "altered in the cache");
    { games::GameManifest m2; CHECK_E(!games::open_package(U(dir / "fake.simgame"), U(cache), m2, err), "a DLL altered in the cache is refused: " + err); }
    { games::GameManifest m2; check(games::open_package(U(dir / "fake.simgame"), U(cache), m2, err) && slurp(m2.pluginPath()) == dll, "  and extracted afresh at the next open"); }
    make_pkg(dir / "fake.simgame", manifest("fake_rally", 4242, ",\"notes\":\"v2\"", 1, "plugin_fake.dll", sha), "plugin_fake.dll", dll);
    { games::GameManifest m2; check(games::open_package(U(dir / "fake.simgame"), U(cache), m2, err) && m2.dir != first_dir, "a changed package gets a new cache folder"); }
    make_pkg(tmp / "badsha.simgame", manifest("bad_sha", 4243, "", 1, "plugin_b.dll", sha), "plugin_b.dll", dll + "x");
    CHECK_E(!games::open_package(U(tmp / "badsha.simgame"), U(cache), m, err) && err.find("SHA-256") != std::string::npos, "a DLL that does not match its hash: " + err);
    make_pkg(tmp / "v2.simgame", manifest("future", 4244, "", 2, "plugin_f.dll", sha), "plugin_f.dll", dll);
    CHECK_E(!games::open_package(U(tmp / "v2.simgame"), U(cache), m, err) && err.find("version 2") != std::string::npos, "format version 2 is refused: " + err);
    make_pkg(tmp / "nodll.simgame", manifest("nodll", 4245, "", 1, "plugin_n.dll", sha), "", "");
    CHECK_E(!games::open_package(U(tmp / "nodll.simgame"), U(cache), m, err), "a package without its DLL: " + err);
    make_pkg(tmp / "noprof.simgame", manifest("noprof", 4246, ",\"default_profile\":\"profile.json\"", 1, "plugin_p.dll", sha), "plugin_p.dll", dll);
    CHECK_E(!games::open_package(U(tmp / "noprof.simgame"), U(cache), m, err), "a package naming a missing profile.json: " + err);
    {
        games::GameManifest g; std::string e;
        CHECK_E(games::parse_manifest("{\"format\":\"stewart-game\",\"version\":1,\"key\":\"gen\",\"game_id\":4247,\"plugin\":{\"name\":\"X\",\"params\":{\"sway_inv\":1}}}", U(tmp), g, e),
              "a manifest with plugin params (" + e + ")");
        gp::GameProfile d;
        check(games::default_profile(g, d, e) && d.game_id == 4247 && d.key == "gen" && !d.verified && d.plugin_params["sway_inv"] == 1.0f, "  no profile.json: the generic cue set, verified false, its params on top");
        gp::GameProfile ac = gp::defaults_ac(); ac.plugin_params.clear(); ac.game_id = 4247; ac.key = "gen";
        check(d.gain_milli == ac.gain_milli && d.preset == ac.preset, "  the generic cue set is the AC cue set (as defaults_for for an unknown game)");
        spit(tmp / "wrongkey" / "profile.json", gp::to_json(gp::defaults_ac()));
        CHECK_E(games::parse_manifest(manifest("wrongkey", 4248, ",\"default_profile\":\"profile.json\""), U(tmp / "wrongkey"), g, e) && !games::default_profile(g, d, e), "a profile.json of another game is refused: " + e);
    }
    for (const char* bad : {"{\"format\":\"stewart-game\",\"version\":1,\"key\":\"Bad Key\",\"game_id\":5,\"plugin\":{\"name\":\"x\"}}",
                            "{\"format\":\"stewart-game\",\"version\":1,\"key\":\"k\",\"game_id\":0,\"plugin\":{\"name\":\"x\"}}",
                            "{\"format\":\"stewart-game\",\"version\":1,\"key\":\"k\",\"game_id\":5}",
                            "{\"format\":\"stewart-game\",\"version\":1,\"key\":\"k\",\"game_id\":5,\"plugin\":{\"file\":\"../x.dll\"}}",
                            "{\"format\":\"other\",\"version\":1}", "not json"}) {
        games::GameManifest g; std::string e;
        CHECK_E(!games::parse_manifest(bad, U(tmp), g, e), std::string("refused: ") + e);
    }
}

static void catalog(const fs::path& tmp) {
    printf("5. the catalog\n");
    const fs::path a = tmp / "cat_a", b = tmp / "cat_b", cache = tmp / "cat_cache";
    const std::string dll = "dll bytes", sha = games::sha256_hex(dll);
    make_pkg(a / "one.simgame", manifest("one", 3001, "", 1, "plugin_one.dll", sha), "plugin_one.dll", dll);
    spit(a / "broken.simgame", "PK garbage");
    make_pkg(a / "two.simgame", manifest("two", 3002, "", 1, "plugin_two.dll", sha), "plugin_two.dll", dll);
    make_pkg(b / "dup_id.simgame", manifest("other", 3001, "", 1, "plugin_o.dll", sha), "plugin_o.dll", dll);
    make_pkg(b / "dup_key.simgame", manifest("two", 3003, "", 1, "plugin_t.dll", sha), "plugin_t.dll", dll);
    spit(b / "devgame" / "game.json", manifest("devgame", 3004, "", 1, "plugin_dev.dll", ""));
    spit(b / "devgame" / "plugin_dev.dll", dll);
    games::Catalog c; c.scan({{U(a), "shipped"}, {U(b), "user"}}, U(cache));
    check(c.games().size() == 3 && c.byKey("one") && c.byKey("two") && c.byKey("devgame") && c.byKey("two")->game_id == 3002, "one, two (shipped) and the unpacked folder devgame load");
    check(c.problems().size() == 3, "three skipped with a reason:");
    for (const auto& p : c.problems()) printf("      %s: %s\n", fs::path(p.path).filename().string().c_str(), p.error.c_str());
    check(c.claimedDlls().count("plugin_one.dll") && c.claimedDlls().count("plugin_dev.dll"), "the DLL names the packages bring (a loose copy is not loaded)");
    spit(cache / "stale-0-000000000000" / "x", "old");
    c.pruneCache(U(cache));
    check(!fs::exists(cache / "stale-0-000000000000") && fs::exists(c.byKey("one")->dir), "the cache keeps the folders in use and drops the rest");
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    if (argc < 2) { printf("usage: stewart-game-catalog-tests <app/games> [--dump-defaults]\n"); return 2; }
    const fs::path gdir = argv[1];
    if (argc > 2 && !strcmp(argv[2], "--dump-defaults")) {
        spit(gdir / "assetto_corsa" / "profile.json", gp::to_json(gp::defaults_ac()));
        spit(gdir / "iracing" / "profile.json", gp::to_json(gp::defaults_iracing()));
        printf("written\n"); return 0;
    }
    const fs::path tmp = fs::temp_directory_path() / ("stewart-game-catalog-" + std::to_string((unsigned long)std::rand()) + "-" + std::to_string((unsigned long)fs::file_time_type::clock::now().time_since_epoch().count()));
    fs::create_directories(tmp);
    shipped(gdir);
    container(tmp);
    packages(tmp);
    catalog(tmp);
    std::error_code ec; fs::remove_all(tmp, ec);
    printf("%s: %d ok, %d failed\n", g_fail ? "FAIL" : "PASS", g_ok, g_fail);
    return g_fail ? 1 : 0;
}
