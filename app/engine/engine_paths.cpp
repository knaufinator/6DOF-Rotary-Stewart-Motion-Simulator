#include "engine_paths.h"
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <bcrypt.h>
#include <shlobj.h>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <vector>

namespace fs = std::filesystem;

namespace eng {

std::wstring widen(const std::string& s) {
    if (s.empty()) return std::wstring();
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), int(s.size()), nullptr, 0);
    std::wstring w(size_t(n), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), int(s.size()), &w[0], n);
    return w;
}
std::string narrow(const std::wstring& w) {
    if (w.empty()) return std::string();
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), int(w.size()), nullptr, 0, nullptr, nullptr);
    std::string s(size_t(n), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.data(), int(w.size()), &s[0], n, nullptr, nullptr);
    return s;
}
std::string getenv_str(const char* name) {
    wchar_t buf[2048];
    const DWORD n = GetEnvironmentVariableW(widen(name).c_str(), buf, 2048);
    if (n == 0 || n >= 2048) return std::string();
    return narrow(std::wstring(buf, n));
}

static bool make_dir(const std::string& d, std::string& err) {
    std::error_code ec;
    fs::create_directories(fs::path(widen(d)), ec);
    if (!fs::is_directory(fs::path(widen(d)), ec)) { err = "cannot create directory " + d; return false; }
    return true;
}

bool resolve_paths(Paths& p, std::string& err) {
    wchar_t buf[32768];
    const DWORD n = GetModuleFileNameW(nullptr, buf, 32768);
    if (n == 0 || n >= 32768) { err = "GetModuleFileNameW failed"; return false; }
    const fs::path exe(std::wstring(buf, n));
    p.exe_path = narrow(exe.wstring());
    p.exe_dir = narrow(exe.parent_path().wstring());
    const std::string plug = getenv_str("STEWART_ENGINE_PLUGIN_DIR");
    p.plugin_dir = !plug.empty() ? plug : narrow((exe.parent_path() / L"plugins").wstring());
    std::string home = getenv_str("STEWART_ENGINE_HOME");
    if (home.empty()) {
        PWSTR la = nullptr;
        if (SHGetKnownFolderPath(FOLDERID_LocalAppData, 0, nullptr, &la) != S_OK || !la) { err = "no %LOCALAPPDATA%"; if (la) CoTaskMemFree(la); return false; }
        home = narrow((fs::path(la) / L"stewart-engine").wstring());
        CoTaskMemFree(la);
    }
    p.data_dir = home;
    const fs::path d(widen(home));
    p.settings_file = narrow((d / L"engine_settings.json").wstring());
    p.token_file = narrow((d / L"token").wstring());
    const std::string pd = getenv_str("STEWART_PROFILE_DIR");
    p.profile_dir = !pd.empty() ? pd : narrow((d / L"profiles").wstring());
    p.user_plugin_dir = narrow((d / L"plugins").wstring());
    p.plugin_cache_dir = narrow((d / L"plugin-cache").wstring());
    p.log_dir = narrow((d / L"logs").wstring());
    p.crash_dir = narrow((d / L"crash").wstring());
    return make_dir(p.data_dir, err) && make_dir(p.log_dir, err) && make_dir(p.crash_dir, err) && make_dir(p.profile_dir, err) &&
           make_dir(p.user_plugin_dir, err) && make_dir(p.plugin_cache_dir, err);
}

static bool hex_token(const std::string& t) {
    if (t.size() != 64) return false;
    for (char c : t) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}

bool load_or_create_token(const std::string& path, std::string& token, bool& created, std::string& err) {
    created = false;
    const std::wstring wp = widen(path);
    for (int attempt = 0; attempt < 2; ++attempt) {
        HANDLE h = CreateFileW(wp.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (h != INVALID_HANDLE_VALUE) {
            char b[128] = {}; DWORD got = 0;
            ReadFile(h, b, sizeof(b) - 1, &got, nullptr);
            CloseHandle(h);
            std::string t(b, got);
            while (!t.empty() && (t.back() == '\n' || t.back() == '\r' || t.back() == ' ')) t.pop_back();
            if (!hex_token(t)) { err = "token file is not 64 lower-case hex characters: " + path + " (delete it to make a new one)"; return false; }
            token = t; return true;
        }
        // Missing: make one (CREATE_NEW: a second engine racing us loses and reads the winner's file on the next pass).
        unsigned char r[32];
        if (BCryptGenRandom(nullptr, r, sizeof(r), BCRYPT_USE_SYSTEM_PREFERRED_RNG) != 0) { err = "BCryptGenRandom failed"; return false; }
        static const char kHex[] = "0123456789abcdef";
        std::string t; for (unsigned char c : r) { t.push_back(kHex[c >> 4]); t.push_back(kHex[c & 15]); }
        h = CreateFileW(wp.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (h == INVALID_HANDLE_VALUE) continue;   // raced: read it
        DWORD put = 0; const BOOL ok = WriteFile(h, t.data(), DWORD(t.size()), &put, nullptr);
        CloseHandle(h);
        if (!ok || put != t.size()) { err = "cannot write the token file " + path; return false; }
        token = t; created = true; return true;
    }
    err = "cannot read or create the token file " + path; return false;
}

bool token_equal(const std::string& a, const std::string& b) {
    if (a.size() != b.size() || a.empty()) return false;
    unsigned char d = 0;
    for (size_t i = 0; i < a.size(); ++i) d |= (unsigned char)(a[i] ^ b[i]);
    return d == 0;
}

}  // namespace eng
