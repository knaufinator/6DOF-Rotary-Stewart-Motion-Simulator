// Game plugin packages (game_catalog.h, docs/GAME_PLUGIN_FORMAT.md).
#include "game_catalog.h"
#include "cJSON.h"
#include "plugin_game.h"   // the registry of game ids (65000: the motion test, never a package)
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;

namespace games {

// UTF-8 path <-> std::filesystem (u8path keeps non-ASCII folder names right on Windows).
static fs::path P(const std::string& s) { return fs::u8path(s); }
static std::string U(const fs::path& p) { const auto s = p.u8string(); return std::string(s.begin(), s.end()); }
static bool read_file(const fs::path& p, std::string& out) {
    std::ifstream f(p, std::ios::binary); if (!f) return false;
    std::stringstream ss; ss << f.rdbuf(); out = ss.str(); return bool(f) || f.eof();
}
static std::string lower(std::string s) { for (auto& c : s) c = char(tolower((unsigned char)c)); return s; }

std::string GameManifest::pluginPath() const { return plugin_file.empty() ? std::string() : U(P(dir) / P(plugin_file)); }

std::vector<CueModeParam> default_cue_mode_params() {
    // Build 44 (app.cpp / engine_core.cpp before packages): a plugin with "raw_emit" sends every new sample for a fixed-tick
    // profile, one per 10 ms frame otherwise.
    CueModeParam r; r.name = "raw_emit"; r.fixed_tick = 1; r.per_frame = 0;
    return {r};
}

std::vector<CueModeParam> legacy_cue_mode_params(uint16_t game_id) {
    std::vector<CueModeParam> v = default_cue_mode_params();
    if (game_id == 2) { CueModeParam r; r.name = "rate_mode"; r.fixed_tick = 2; r.per_frame = 0; r.has_keep_below = true; r.keep_below = 1.5f; v.push_back(r); }
    return v;
}

// ── SHA-256 (FIPS 180-4), portable ──
namespace {
struct Sha256 {
    uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    uint8_t buf[64]; size_t n = 0; uint64_t bits = 0;
    static uint32_t ror(uint32_t x, int r) { return (x >> r) | (x << (32 - r)); }
    void block(const uint8_t* p) {
        static const uint32_t k[64] = {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
            0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
            0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
            0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
            0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
            0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
        uint32_t w[64];
        for (int i = 0; i < 16; i++) w[i] = uint32_t(p[4 * i]) << 24 | uint32_t(p[4 * i + 1]) << 16 | uint32_t(p[4 * i + 2]) << 8 | p[4 * i + 3];
        for (int i = 16; i < 64; i++) {
            const uint32_t s0 = ror(w[i - 15], 7) ^ ror(w[i - 15], 18) ^ (w[i - 15] >> 3), s1 = ror(w[i - 2], 17) ^ ror(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (int i = 0; i < 64; i++) {
            const uint32_t S1 = ror(e, 6) ^ ror(e, 11) ^ ror(e, 25), ch = (e & f) ^ (~e & g), t1 = hh + S1 + ch + k[i] + w[i];
            const uint32_t S0 = ror(a, 2) ^ ror(a, 13) ^ ror(a, 22), mj = (a & b) ^ (a & c) ^ (b & c), t2 = S0 + mj;
            hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }
    void add(const uint8_t* p, size_t len) {
        bits += uint64_t(len) * 8;
        while (len) { const size_t t = std::min(len, 64 - n); memcpy(buf + n, p, t); n += t; p += t; len -= t; if (n == 64) { block(buf); n = 0; } }
    }
    std::string hex() {
        const uint64_t b = bits; uint8_t pad = 0x80; add(&pad, 1); pad = 0;
        while (n != 56) add(&pad, 1);
        uint8_t l[8]; for (int i = 0; i < 8; i++) l[i] = uint8_t(b >> (56 - 8 * i));
        add(l, 8);
        static const char* x = "0123456789abcdef"; std::string s;
        for (uint32_t v : h) for (int i = 7; i >= 0; i--) s.push_back(x[(v >> (4 * i)) & 15]);
        return s;
    }
};
uint32_t crc32_of(const std::string& d) {
    static uint32_t t[256]; static bool init = false;
    if (!init) { for (uint32_t i = 0; i < 256; i++) { uint32_t c = i; for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1; t[i] = c; } init = true; }
    uint32_t c = 0xFFFFFFFFu; for (unsigned char ch : d) c = t[(c ^ ch) & 0xFF] ^ (c >> 8); return c ^ 0xFFFFFFFFu;
}
uint32_t rd16(const std::string& s, size_t o) { return uint32_t((unsigned char)s[o]) | uint32_t((unsigned char)s[o + 1]) << 8; }
uint32_t rd32(const std::string& s, size_t o) { return rd16(s, o) | rd16(s, o + 2) << 16; }
void put16(std::string& s, uint32_t v) { s.push_back(char(v & 0xFF)); s.push_back(char((v >> 8) & 0xFF)); }
void put32(std::string& s, uint32_t v) { put16(s, v & 0xFFFF); put16(s, v >> 16); }
// A relative name of letters, digits and . _ - in parts separated by "/", no "..", no empty part.
bool safe_name(const std::string& n) {
    if (n.empty() || n.size() > 200 || n.front() == '/' || n.back() == '/') return false;
    std::stringstream ss(n); std::string part;
    while (std::getline(ss, part, '/')) {
        if (part.empty() || part == "." || part == "..") return false;
        for (char c : part) if (!(isalnum((unsigned char)c) || c == '.' || c == '_' || c == '-')) return false;
    }
    return true;
}
bool key_ok(const std::string& k) {
    if (k.empty() || k.size() > 48) return false;
    for (char c : k) if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) return false;
    return true;
}
bool hex64(const std::string& h) {
    if (h.size() != 64) return false;
    for (char c : h) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}
}  // namespace

std::string sha256_hex(const std::string& data) { Sha256 s; s.add((const uint8_t*)data.data(), data.size()); return s.hex(); }
bool file_sha256(const std::string& path, std::string& hex) { std::string d; if (!read_file(P(path), d)) return false; hex = sha256_hex(d); return true; }

// ── the container: a zip with STORED entries ──
static const size_t kMaxPackage = 64u << 20;   // 64 MB: a plugin package is a DLL and a few text files
bool read_zip(const std::string& path, std::map<std::string, std::string>& files, std::string& err) {
    files.clear();
    std::error_code ec;
    const auto sz = fs::file_size(P(path), ec);
    if (ec) { err = "cannot read the file"; return false; }
    if (sz > kMaxPackage) { err = "larger than 64 MB"; return false; }
    std::string z; if (!read_file(P(path), z)) { err = "cannot read the file"; return false; }
    if (z.size() < 22) { err = "not a package (too short to be a zip file)"; return false; }
    size_t eocd = std::string::npos;
    for (size_t i = z.size() - 22 + 1; i-- > 0 && z.size() - i <= 22 + 65535;) if (rd32(z, i) == 0x06054b50) { eocd = i; break; }
    if (eocd == std::string::npos) { err = "not a package (no zip directory: damaged or not a zip file)"; return false; }
    const uint32_t count = rd16(z, eocd + 10), cd_size = rd32(z, eocd + 12), cd_off = rd32(z, eocd + 16);
    if (size_t(cd_off) + cd_size > eocd) { err = "damaged package (zip directory out of range)"; return false; }
    size_t p = cd_off;
    for (uint32_t i = 0; i < count; i++) {
        if (p + 46 > eocd || rd32(z, p) != 0x02014b50) { err = "damaged package (zip directory entry)"; return false; }
        const uint32_t flags = rd16(z, p + 8), method = rd16(z, p + 10), crc = rd32(z, p + 16), csize = rd32(z, p + 20), usize = rd32(z, p + 24);
        const uint32_t nlen = rd16(z, p + 28), xlen = rd16(z, p + 30), clen = rd16(z, p + 32), loff = rd32(z, p + 42);
        if (p + 46 + nlen > eocd) { err = "damaged package (zip entry name)"; return false; }
        const std::string name = z.substr(p + 46, nlen);
        p += 46 + nlen + xlen + clen;
        if (!name.empty() && name.back() == '/') continue;   // a folder entry
        if (flags & 1) { err = "entry " + name + " is encrypted (not supported)"; return false; }
        if (method != 0) { err = "entry " + name + " is compressed (a package stores its files uncompressed: pack it with tools/games/pack_game.py)"; return false; }
        if (csize != usize) { err = "damaged package (entry " + name + " sizes)"; return false; }
        if (!safe_name(name)) { err = "entry name not allowed: " + name; return false; }
        if (size_t(loff) + 30 > z.size() || rd32(z, loff) != 0x04034b50) { err = "damaged package (entry " + name + ")"; return false; }
        const size_t data = size_t(loff) + 30 + rd16(z, loff + 26) + rd16(z, loff + 28);
        if (data + usize > z.size()) { err = "damaged package (entry " + name + " runs past the end)"; return false; }
        std::string d = z.substr(data, usize);
        if (crc32_of(d) != crc) { err = "damaged package (entry " + name + " CRC mismatch)"; return false; }
        if (files.count(name)) { err = "entry " + name + " twice"; return false; }
        files[name] = std::move(d);
    }
    return true;
}
bool write_zip(const std::string& path, const std::map<std::string, std::string>& files, std::string& err) {
    std::string out, central; uint32_t n = 0;
    for (const auto& kv : files) {
        if (!safe_name(kv.first)) { err = "name not allowed: " + kv.first; return false; }
        const uint32_t c = crc32_of(kv.second), sz = uint32_t(kv.second.size()), off = uint32_t(out.size());
        std::string h; put32(h, 0x04034b50); put16(h, 20); put16(h, 0); put16(h, 0); put16(h, 0); put16(h, 0x21);
        put32(h, c); put32(h, sz); put32(h, sz); put16(h, uint32_t(kv.first.size())); put16(h, 0); h += kv.first;
        out += h; out += kv.second;
        std::string cd; put32(cd, 0x02014b50); put16(cd, 20); put16(cd, 20); put16(cd, 0); put16(cd, 0); put16(cd, 0); put16(cd, 0x21);
        put32(cd, c); put32(cd, sz); put32(cd, sz); put16(cd, uint32_t(kv.first.size())); put16(cd, 0); put16(cd, 0); put16(cd, 0); put16(cd, 0);
        put32(cd, 0); put32(cd, off); cd += kv.first; central += cd; ++n;
    }
    std::string end; put32(end, 0x06054b50); put16(end, 0); put16(end, 0); put16(end, n); put16(end, n);
    put32(end, uint32_t(central.size())); put32(end, uint32_t(out.size())); put16(end, 0);
    { std::error_code ec; if (P(path).has_parent_path()) fs::create_directories(P(path).parent_path(), ec); }
    std::ofstream f(P(path), std::ios::binary | std::ios::trunc);
    if (!f) { err = "cannot write " + path; return false; }
    f << out << central << end;
    if (!f) { err = "write failed " + path; return false; }
    return true;
}

// ── the manifest ──
bool parse_manifest(const std::string& text, const std::string& dir, GameManifest& out, std::string& err) {
    cJSON* r = cJSON_Parse(text.c_str());
    if (!r) { err = "game.json is not JSON"; return false; }
    struct Del { cJSON* r; ~Del() { cJSON_Delete(r); } } del{r};
    GameManifest m; m.dir = dir;
    auto str = [&](cJSON* o, const char* k) -> std::string { cJSON* v = cJSON_GetObjectItemCaseSensitive(o, k); return cJSON_IsString(v) ? v->valuestring : std::string(); };
    cJSON* f = cJSON_GetObjectItemCaseSensitive(r, "format");
    if (!cJSON_IsString(f) || std::string(f->valuestring) != kFormatName) { err = "game.json: format is not \"stewart-game\""; return false; }
    cJSON* v = cJSON_GetObjectItemCaseSensitive(r, "version");
    if (!cJSON_IsNumber(v)) { err = "game.json: no format version"; return false; }
    if (v->valueint != kVersion || v->valuedouble != double(kVersion)) {
        err = "made for package format version " + std::to_string(v->valueint) + "; this rig software reads version " + std::to_string(kVersion) +
              (v->valueint > kVersion ? " (update the rig software)" : "");
        return false;
    }
    m.kind = str(r, "kind"); if (m.kind.empty()) m.kind = "game";
    if (m.kind != "game" && m.kind != "input") { err = "game.json: kind is \"game\" or \"input\""; return false; }
    m.key = str(r, "key"); m.name = str(r, "name"); m.version = str(r, "package_version"); m.notes = str(r, "notes");
    if (m.version.empty()) m.version = "0";
    if (!key_ok(m.key)) { err = "game.json: key must be 1..48 of a-z 0-9 _ (it names the profile file)"; return false; }
    if (m.name.empty()) m.name = m.key;
    for (char c : m.version) if (!(isalnum((unsigned char)c) || c == '.' || c == '-' || c == '_')) { err = "game.json: package_version: letters, digits . - _"; return false; }
    if (m.isGame()) {
        cJSON* g = cJSON_GetObjectItemCaseSensitive(r, "game_id");
        if (!cJSON_IsNumber(g) || g->valuedouble != std::floor(g->valuedouble) || g->valueint < 1 || g->valueint > 65535) { err = "game.json: game_id 1..65535"; return false; }
        m.game_id = uint16_t(g->valueint);
        if (m.game_id == STEWART_GAME_AXIS_TEST) { err = "game.json: game_id 65000 is reserved for the rig software's motion test"; return false; }
    }
    cJSON* pl = cJSON_GetObjectItemCaseSensitive(r, "plugin");
    if (!cJSON_IsObject(pl)) { err = "game.json: plugin {file, sha256, name, rate_hz} missing"; return false; }
    m.plugin_name = str(pl, "name"); m.plugin_file = str(pl, "file"); m.plugin_sha256 = lower(str(pl, "sha256"));
    if (m.plugin_name.empty() && m.plugin_file.empty()) { err = "game.json: plugin needs a file (or the name of an installed plugin)"; return false; }
    if (!m.plugin_file.empty()) {
        if (!safe_name(m.plugin_file) || m.plugin_file.find('/') != std::string::npos || lower(fs::path(m.plugin_file).extension().string()) != ".dll") {
            err = "game.json: plugin.file is a DLL file name in the package (no folders)"; return false;
        }
        if (!m.plugin_sha256.empty() && !hex64(m.plugin_sha256)) { err = "game.json: plugin.sha256 is 64 hex digits"; return false; }
    }
    if (cJSON* rt = cJSON_GetObjectItemCaseSensitive(pl, "rate_hz")) {
        if (!cJSON_IsNumber(rt) || rt->valuedouble < 1 || rt->valuedouble > 1000) { err = "game.json: plugin.rate_hz 1..1000"; return false; }
        m.plugin_rate = float(rt->valuedouble);
    }
    if (cJSON* pp = cJSON_GetObjectItemCaseSensitive(pl, "params")) {
        if (!cJSON_IsObject(pp)) { err = "game.json: plugin.params is an object {name: number}"; return false; }
        for (cJSON* it = pp->child; it; it = it->next) {
            if (!cJSON_IsNumber(it) || !std::isfinite(it->valuedouble)) { err = std::string("game.json: plugin.params.") + it->string + " is not a number"; return false; }
            m.plugin_params[it->string] = float(it->valuedouble);
        }
    }
    if (cJSON* cm = cJSON_GetObjectItemCaseSensitive(r, "cue_mode_params")) {
        if (!cJSON_IsArray(cm)) { err = "game.json: cue_mode_params is a list"; return false; }
        m.cue_mode_params_given = true;
        for (cJSON* it = cm->child; it; it = it->next) {
            CueModeParam c; c.name = str(it, "name");
            cJSON* ft = cJSON_GetObjectItemCaseSensitive(it, "fixed_tick"); cJSON* pf = cJSON_GetObjectItemCaseSensitive(it, "per_frame");
            if (c.name.empty() || !cJSON_IsNumber(ft) || !cJSON_IsNumber(pf)) { err = "game.json: cue_mode_params entry {name, fixed_tick, per_frame[, per_frame_keep_below]}"; return false; }
            c.fixed_tick = float(ft->valuedouble); c.per_frame = float(pf->valuedouble);
            if (cJSON* kb = cJSON_GetObjectItemCaseSensitive(it, "per_frame_keep_below")) {
                if (!cJSON_IsNumber(kb)) { err = "game.json: per_frame_keep_below is a number"; return false; }
                c.has_keep_below = true; c.keep_below = float(kb->valuedouble);
            }
            m.cue_mode_params.push_back(c);
        }
    }
    if (cJSON* d = cJSON_GetObjectItemCaseSensitive(r, "detect")) {
        cJSON* pr = cJSON_GetObjectItemCaseSensitive(d, "process");
        if (pr && !cJSON_IsArray(pr)) { err = "game.json: detect.process is a list of exe names"; return false; }
        if (pr) for (cJSON* it = pr->child; it; it = it->next) if (cJSON_IsString(it)) m.processes.push_back(it->valuestring);
    }
    auto rel = [&](const char* k, std::string& dst) -> bool {
        const std::string s = str(r, k);
        if (s.empty()) return true;
        if (!safe_name(s)) { err = std::string("game.json: ") + k + " is a file name in the package"; return false; }
        dst = U(P(dir) / P(s));
        return true;
    };
    if (!rel("default_profile", m.default_profile) || !rel("session", m.session)) return false;
    if (!m.isGame() && (!m.default_profile.empty() || !m.session.empty())) { err = "game.json: an input plugin (kind input) has no profile or session"; return false; }
    out = m;
    return true;
}

bool default_profile(const GameManifest& m, gp::GameProfile& out, std::string& err) {
    gp::GameProfile p;
    if (!m.default_profile.empty()) {
        std::string text;
        if (!read_file(P(m.default_profile), text)) { err = "cannot read " + m.default_profile; return false; }
        std::string e;
        if (!gp::from_json(text, p, e)) { err = "default profile: " + e; return false; }
        if (p.game_id != m.game_id || p.key != m.key) { err = "default profile is for game " + std::to_string(p.game_id) + " " + p.key + ", not " + std::to_string(m.game_id) + " " + m.key; return false; }
        p.version = gp::kFileVersion;
    } else {
        p = gp::defaults_generic(m.game_id, m.key, m.name);
    }
    p.name = m.name;
    for (const auto& kv : m.plugin_params) p.plugin_params[kv.first] = kv.second;
    std::string why;
    if (const char* no = gp::refusal(p, &why)) { err = std::string("default profile refused: ") + no + ": " + why; return false; }
    out = p;
    return true;
}

bool open_package(const std::string& path, const std::string& cache_root, GameManifest& out, std::string& err) {
    std::map<std::string, std::string> files;
    if (!read_zip(path, files, err)) return false;
    auto it = files.find(kManifestFile);
    if (it == files.end()) { err = "no game.json in the package"; return false; }
    // Parse once against a placeholder folder to learn the key and version, then again against the cache folder.
    GameManifest m;
    if (!parse_manifest(it->second, "", m, err)) return false;
    if (!m.plugin_file.empty()) {
        if (!files.count(m.plugin_file)) { err = "the plugin " + m.plugin_file + " named in game.json is not in the package"; return false; }
        if (m.plugin_sha256.empty()) { err = "game.json: plugin.sha256 missing (a package names its DLL's SHA-256)"; return false; }
        if (sha256_hex(files[m.plugin_file]) != m.plugin_sha256) { err = "the plugin " + m.plugin_file + " does not match its SHA-256 in game.json (damaged or altered package)"; return false; }
    }
    std::string sha;
    if (!file_sha256(path, sha)) { err = "cannot read the file"; return false; }
    const fs::path dir = P(cache_root) / P(m.key + "-" + m.version + "-" + sha.substr(0, 12));
    std::error_code ec;
    const fs::path marker = dir / ".complete";
    if (!fs::exists(marker, ec)) {
        const fs::path tmp = P(U(dir) + ".tmp");
        fs::remove_all(tmp, ec); fs::remove_all(dir, ec);
        fs::create_directories(tmp, ec);
        if (ec) { err = "cannot create the cache folder " + U(tmp); return false; }
        for (const auto& kv : files) {
            const fs::path fp = tmp / P(kv.first);
            fs::create_directories(fp.parent_path(), ec);
            std::ofstream f(fp, std::ios::binary | std::ios::trunc); f << kv.second;
            if (!f) { err = "cannot extract " + kv.first + " into the cache"; return false; }
        }
        { std::ofstream f(tmp / ".complete", std::ios::binary | std::ios::trunc); f << sha << "\n"; }
        fs::rename(tmp, dir, ec);
        if (ec) { err = "cannot finish the cache folder " + U(dir) + ": " + ec.message(); return false; }
    }
    if (!parse_manifest(it->second, U(dir), m, err)) return false;
    // The DLL that will be loaded is the one in the cache: checked again there (the cache could have been altered).
    if (!m.plugin_file.empty()) {
        std::string h;
        if (!file_sha256(m.pluginPath(), h) || h != m.plugin_sha256) {
            fs::remove_all(dir, ec);
            err = "the extracted plugin did not match its SHA-256 (cache folder removed; it is extracted again at the next start)";
            return false;
        }
    }
    for (const std::string* f : {&m.default_profile, &m.session})
        if (!f->empty() && !fs::exists(P(*f), ec)) { err = "game.json names " + U(P(*f).filename()) + ", which is not in the package"; return false; }
    m.packaged = true; m.package_sha256 = sha; m.file = path;
    out = m;
    return true;
}

// ── the catalog ──
const GameManifest* Catalog::byKey(const std::string& key) const { for (const auto& g : m_games) if (g.key == key) return &g; return nullptr; }
const GameManifest* Catalog::byId(uint16_t id) const { for (const auto& g : m_games) if (g.isGame() && g.game_id == id) return &g; return nullptr; }
std::set<std::string> Catalog::claimedDlls() const { std::set<std::string> s; for (const auto& g : m_games) if (!g.plugin_file.empty()) s.insert(lower(g.plugin_file)); return s; }
void Catalog::refuse(const std::string& key, const std::string& err) {
    for (size_t i = 0; i < m_games.size(); ++i) if (m_games[i].key == key) { m_problems.push_back({m_games[i].file, err}); m_games.erase(m_games.begin() + long(i)); return; }
}
bool Catalog::add(GameManifest& m) {
    for (const auto& g : m_games) {
        if (g.key == m.key) { m_problems.push_back({m.file, "the key " + m.key + " is already used by " + g.file + " (the first one found is loaded)"}); return false; }
        if (m.isGame() && g.isGame() && g.game_id == m.game_id) { m_problems.push_back({m.file, "game id " + std::to_string(m.game_id) + " is already used by " + g.file + " (" + g.key + ")"}); return false; }
        if (!m.plugin_file.empty() && lower(g.plugin_file) == lower(m.plugin_file)) { m_problems.push_back({m.file, "the plugin file " + m.plugin_file + " is already brought by " + g.file}); return false; }
    }
    m_games.push_back(m);
    return true;
}
void Catalog::scan(const std::vector<std::pair<std::string, std::string>>& dirs, const std::string& cache_root) {
    for (const auto& d : dirs) {
        m_dirs.push_back(d.first);
        std::error_code ec;
        if (!fs::is_directory(P(d.first), ec)) continue;
        std::vector<fs::path> entries;
        for (auto& e : fs::directory_iterator(P(d.first), ec)) entries.push_back(e.path());
        std::sort(entries.begin(), entries.end());
        for (const auto& p : entries) {
            GameManifest m; std::string err;
            if (fs::is_regular_file(p, ec) && lower(p.extension().string()) == kPackageExt) {
                if (cache_root.empty()) { m_problems.push_back({U(p), "no cache folder to extract into"}); continue; }
                if (!open_package(U(p), cache_root, m, err)) { m_problems.push_back({U(p), err}); continue; }
            } else if (fs::is_directory(p, ec) && fs::is_regular_file(p / kManifestFile, ec)) {
                std::string text;
                if (!read_file(p / kManifestFile, text)) { m_problems.push_back({U(p / kManifestFile), "cannot read"}); continue; }
                if (!parse_manifest(text, U(p), m, err)) { m_problems.push_back({U(p / kManifestFile), err}); continue; }
                m.file = U(p / kManifestFile);
                if (!m.plugin_file.empty()) {
                    std::string h;
                    if (!file_sha256(m.pluginPath(), h)) { m_problems.push_back({m.file, "the plugin " + m.plugin_file + " is not in the folder"}); continue; }
                    if (!m.plugin_sha256.empty() && h != m.plugin_sha256) { m_problems.push_back({m.file, "the plugin " + m.plugin_file + " does not match its SHA-256 in game.json"}); continue; }
                }
            } else continue;
            m.source = d.second;
            add(m);
        }
    }
}
void Catalog::pruneCache(const std::string& cache_root) const {
    std::error_code ec;
    if (cache_root.empty() || !fs::is_directory(P(cache_root), ec)) return;
    std::set<std::string> keep; for (const auto& g : m_games) if (g.packaged) keep.insert(lower(U(P(g.dir).filename())));
    for (auto& e : fs::directory_iterator(P(cache_root), ec)) {
        if (!e.is_directory()) continue;
        if (keep.count(lower(U(e.path().filename())))) continue;
        std::error_code ec2; fs::remove_all(e.path(), ec2);   // a folder whose DLL is loaded elsewhere stays (in use)
    }
}

}  // namespace games
