#pragma once
#include <cctype>
#include <cstdlib>
#include <string>
namespace r14wire {
// Build 46 (t46 R14Commission.cpp): COM:SILENCE? / COM:HOMEAFTER? / COM:AUTOHOME? (read-only, any phase), COM:HOMEAFTER <ms> (0 or
// 500..600000), COM:AUTOHOME POWER|BOOT|DRY 0|1 / LOAD unset|unloaded|loaded / CLEAR / SIMPOWER <hex 00..3f>|OFF / PARAMS <5 numbers> [FAR].
// The board refuses them during a run (they are NVS writes); exact forms only.
// Build 47: COM:ESTOP? / MODE ramp|wait|stop|rehome / UNC 0..5000 / NPAUSE 0..1000 / RESUME <token> <arm> / CAL (exact forms).
inline bool b47_line_ok(const std::string& c) {
    if (c == "COM:ESTOP?" || c == "COM:ESTOP CAL") return true;
    if (c == "COM:ESTOP MODE ramp" || c == "COM:ESTOP MODE wait" || c == "COM:ESTOP MODE stop" || c == "COM:ESTOP MODE rehome") return true;
    auto num = [](const std::string& s, long lo, long hi) { if (s.empty() || s.size() > 10) return false; for (char ch : s) if (ch < '0' || ch > '9') return false; const long n = atol(s.c_str()); return n >= lo && n <= hi; };
    if (c.compare(0, 14, "COM:ESTOP UNC ") == 0) return num(c.substr(14), 0, 5000);
    if (c.compare(0, 17, "COM:ESTOP NPAUSE ") == 0) return num(c.substr(17), 0, 1000);
    // Build 47c (estop_fastref=1): the fast re-reference after a pause (t47c R14FastRef.h ranges).
    if (c == "COM:ESTOP FAST fast" || c == "COM:ESTOP FAST full" || c == "COM:ESTOP FAST?") return true;
    if (c.compare(0, 18, "COM:ESTOP FASTCFG ") == 0) {
        static const long lo[5] = {2000, 10000, 5000, 0, 1}, hi[5] = {40000, 200000, 60000, 3000, 3};
        std::string r = c.substr(18); int n = 0; size_t i = 0;
        while (i <= r.size() && n < 6) { size_t j = r.find(' ', i); if (j == std::string::npos) j = r.size(); if (n >= 5 || !num(r.substr(i, j - i), lo[n], hi[n])) return false; ++n; i = j + 1; if (j == r.size()) break; }
        return n == 5;
    }
    if (c.compare(0, 17, "COM:ESTOP RESUME ") == 0) { const std::string t = c.substr(17); const size_t k = t.find(' '); return k != std::string::npos && num(t.substr(0, k), 1, 2147483647L) && num(t.substr(k + 1), 1, 2147483647L); }
    return false;
}
inline bool b46_line_ok(const std::string& c) {
    if (c == "COM:SILENCE?" || c == "COM:HOMEAFTER?" || c == "COM:AUTOHOME?") return true;
    if (b47_line_ok(c)) return true;   // build 47 (the board refuses it without estop_pause=1 only by COM:ERR; the link sends it only to such a board)
    auto digits = [](const std::string& s) { if (s.empty() || s.size() > 7) return false; for (char ch : s) if (ch < '0' || ch > '9') return false; return true; };
    if (c.compare(0, 14, "COM:HOMEAFTER ") == 0) { const std::string v = c.substr(14); if (!digits(v)) return false; const long n = atol(v.c_str()); return n == 0 || (n >= 500 && n <= 600000); }
    if (c.compare(0, 13, "COM:AUTOHOME ") != 0) return false;
    const std::string t = c.substr(13);
    if (t == "POWER 0" || t == "POWER 1" || t == "BOOT 0" || t == "BOOT 1" || t == "DRY 0" || t == "DRY 1" || t == "CLEAR" || t == "SIMPOWER OFF" ||
        t == "LOAD unset" || t == "LOAD unloaded" || t == "LOAD loaded") return true;
    if (t.compare(0, 9, "SIMPOWER ") == 0) { const std::string h = t.substr(9); if (h.empty() || h.size() > 2) return false; for (char ch : h) if (!isxdigit((unsigned char)ch)) return false; return strtol(h.c_str(), nullptr, 16) <= 63; }
    if (t.compare(0, 7, "PARAMS ") == 0) {
        std::string r = t.substr(7); if (r.size() > 4 && r.compare(r.size() - 4, 4, " FAR") == 0) r = r.substr(0, r.size() - 4);
        int n = 0; size_t i = 0;
        while (i < r.size()) { size_t j = r.find(' ', i); if (j == std::string::npos) j = r.size(); if (!digits(r.substr(i, j - i))) return false; ++n; i = j + 1; }
        return n == 5;
    }
    return false;
}}  // namespace r14wire
