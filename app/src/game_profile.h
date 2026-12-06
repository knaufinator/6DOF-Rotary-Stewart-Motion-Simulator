#pragma once
/*
 * Build 43: per-game cue profiles, loaded by the app, checked and verified through a handshake with the
 * R14 board, so that a game's data never runs on another game's profile. docs/GAME_PROFILES.md is the reference.
 *
 * A profile belongs to ONE game, keyed by the game id the plugin declares (plugin_game.h), never by the DLL file name. It
 * holds the plugin's parameters (restored at every plugin load: until build 42 they were lost) and the board's complete cue
 * set: MCA preset, COM:CUE (gain, soft limit, input low-pass, frame rate), COM:TUNE (15 fields), COM:TILT (level and
 * profile; full scales from the plugin's surge / sway full scales), COM:CUEAX per axis, and the washout per axis
 * (COM:CUEWASH; the preset's own table unless custom). Saved as versioned JSON, one file per game (<dir>/<key>.json).
 *
 * The board-relevant content -> r14::profile::Canon (app/src/r14fw/R14Profile.h, a byte copy of the firmware's) -> the
 * canonical text and its FNV-1a 32 digest, computed by the same code on the board from the values it HOLDS.
 */
#include "R14Profile.h"
#include "R14CueWash.h"
#include <cstdint>
#include <functional>
#include <map>
namespace r14 { struct CueTune; }
#include <mutex>
#include <string>
#include <vector>

namespace gp {

// Build 44: version 2 adds "cue_mode" (per frame / fixed tick, tick_hz) and "send_cap" (frames a second the link may send in
// fixed-tick mode). A version 1 file loads as per frame (its build 43 digest unchanged) and is written back as version 2.
constexpr int kFileVersion = 2;
constexpr int kFileVersionMin = 1;
enum CueMode { CUE_PER_FRAME = 0, CUE_FIXED_TICK = 1 };
constexpr const char* kFormatName = "stewart-game-profile";

struct GameProfile {
    int version = kFileVersion;
    uint16_t game_id = 0;               // 1..65535 (plugin_game.h registry)
    std::string key, name;              // "assetto_corsa", "Assetto Corsa"
    bool verified = false;              // the values were measured / run on the rig (false: placeholders)
    std::string note;
    std::map<std::string, float> plugin_params;   // name -> value, restored at plugin load
    int preset = 2;                     // MCA preset 0 off .. 4 race_pro
    int32_t gain_milli = 450, lim_mpct = 100000, in_lp_mhz = 0, hz = 100;   // COM:CUE (hz: the frame rate, 50/100/125/200)
    int32_t tune[15] = {20000, 10500, 40000, 707, 1, 8, 0, 0, 0, 0, 3000, 3000, 100, 50000, 500000};   // COM:TUNE
    // COM:TILT: level 0 = OFF; else k scaled by level / levels (r14wire::tilt_k_at); fs from the plugin's full scales.
    int tilt_level = 0, tilt_levels = 4;
    int32_t tilt_k_surge = 70, tilt_k_sway = 70, tilt_lp_mhz = 500, tilt_rate_mdps = 3000, tilt_max_mdeg = 4000, tilt_hp_mhz = 0;
    int32_t cueax_gain[6] = {1000, 1000, 1000, 1000, 1000, 1000}, cueax_lp[6] = {-1, -1, -1, -1, -1, -1};
    bool wash_custom = false;           // false: the preset's compiled table (nothing sent); true: wash (COM:CUEWASH lines)
    r14::CueWash wash;                  // set == wash_custom
    // Build 44 (docs/FIXED_TICK_CUE.md): how the board steps the cue for this game. Per frame (0, the default and every version
    // 1 file): COM:RAW every 10 ms, one cue step per frame (builds 41 / 43). Fixed tick (1): COM:CUEMODE TICK tick_hz, the board
    // steps on its own clock and the link sends every new sample (COM:RAWT) at the plugin's real rate, at most send_cap a second.
    // cue_mode and tick_hz are part of the digest (R14Profile.h format 2: "P2 ... m=1,<tick>"); send_cap is the app's only.
    int cue_mode = CUE_PER_FRAME;
    int tick_hz = 500;                  // 250 or 500
    // Build 46: fixed tick only: the board plays out every sample (COM:CUEMODE PLAY, digest m=2,<tick>): a board-side delay of
    // about one 60 Hz row (R14FixTick.h kPlayDelayUs 20 ms) and each 360/s sub-sample of iRacing gets its own tick. Default off.
    bool playout = false;
    int send_cap = 500;                 // fixed tick: frames a second at most (50..1000)
};
// Build 44: the COM:CUEMODE line of the profile (sent to a board with fixtick=1 only: FRAME resets an earlier TICK setting).
std::string mode_line(const GameProfile& p);

// The shipped defaults. Assetto Corsa: the AC runner's values exactly (the bench runner bench_app_ac36.py:
// MCA:preset:moderate, COM:CUE 450 100000 0 100, its COM:TUNE, --tilt-level 0, COM:CUEAX unset, the measured signs of
// ac_axes.json: sway_inv 1, roll_inv 1). iRacing: placeholders (verified false): the AC cue set, 360 Hz _ST rows on the 10 ms
// grid (rate_mode 1, 100 Hz: the board takes 50/100/125/200 only), gravity "Heave -1 g".
GameProfile defaults_ac();
GameProfile defaults_iracing();
// A plugin's game without a shipped profile: the AC cue set, the plugin's own parameter defaults (filled at load), verified false.
GameProfile defaults_for(uint16_t game_id, const std::string& key, const std::string& name);
// Game plugin packages (game_catalog.h): the generic default of a game without a profile of its own (the AC cue set, no plugin
// parameters: the plugin's own defaults are filled at load), verified false. Never a per-game value.
GameProfile defaults_generic(uint16_t game_id, const std::string& key, const std::string& name);

// The tilt full scales (milli-g) from the plugin's surge / sway full scales (surge_max, -surge_min, max |sway|), as the
// firmware's COM:TILT fs fields; plugin defaults when a parameter is missing (1.0 / 1.5 / 1.5 g). Clamped to 100..5000.
void tilt_fs(const GameProfile& p, int32_t& fwd, int32_t& back, int32_t& side);
// The washout in force: the custom table, else the preset's compiled table (R14CueWash.h of_preset).
r14::CueWash wash_in_force(const GameProfile& p);
// UI2 round 3: the floats the board holds for the cue stage (R14CueStage.h CueTune), as the board makes them from the lines.
r14::CueTune cue_tune(const GameProfile& p);
// The board-relevant content as the canon, and its digest (R14Profile.h).
r14::profile::Canon canon(const GameProfile& p);
uint32_t digest(const GameProfile& p);
std::string canon_text(const GameProfile& p);
// The setup lines, in the order they go to the board (disarmed, before COM:PROFILE): MCA:preset:<name>, COM:CUE, COM:TUNE,
// COM:TILT, COM:CUEAX RESET + the set axes, and with a custom washout COM:CUEWASH per axis + TILT.
std::vector<std::string> lines(const GameProfile& p);
// nullptr: the profile can be sent and the board will hold exactly its values; else a refusal name (PROFILE_GAME_ID,
// PROFILE_PRESET, PROFILE_CUE, PROFILE_TUNE, PROFILE_TILT, PROFILE_CUEAX, PROFILE_WASH, PROFILE_NOT_EXACT: a value the
// board's float arithmetic does not give back, e.g. COM:TUNE slew past ~4.1e6, so its digest would never match).
const char* refusal(const GameProfile& p, std::string* detail = nullptr);

// JSON (cJSON text). from_json: false and err on a wrong format / version / game id.
std::string to_json(const GameProfile& p);
// Build 46b: channels_repaired (optional): the builds 43-46 channel bug was found and repaired in this text (migrate_channels).
bool from_json(const std::string& text, GameProfile& p, std::string& err, bool* channels_repaired = nullptr);
// Build 46b (= app-ui2 548887f): surge_ch..yaw_ch exactly {0,1,2,3,4,5} (builds 43-46 wrote the axis index) -> the plugins'
// channels {1,2,3,4,5,8}; true when it changed. Any other set is left as it is (a deliberate choice).
bool migrate_channels(GameProfile& p);

// The profiles of every game, one JSON file each in dir. Thread-safe. rev(game) counts the changes of that game's profile.
class ProfileStore {
public:
    void setDir(const std::string& dir);                 // created when missing; loads every <key>.json there
    std::string dir() const;
    bool get(uint16_t game, GameProfile& out) const;
    bool getByKey(const std::string& key, GameProfile& out) const;
    // Make sure a profile exists for the game (the defaults provider's, else defaults_for); returns it.
    GameProfile ensure(uint16_t game, const std::string& key, const std::string& name);
    // Game plugin packages: where a new game's default comes from (the engine: the game's package). false = defaults_for.
    using DefaultsFn = std::function<bool(uint16_t game, const std::string& key, const std::string& name, GameProfile& out)>;
    void setDefaults(DefaultsFn f) { std::lock_guard<std::mutex> g(m_lock); m_defaults = std::move(f); }
    bool put(const GameProfile& p, std::string& err);    // checks refusal(); rev + 1
    bool save(uint16_t game, std::string& err);          // writes <dir>/<key>.json
    bool saveAll(std::string& err);
    std::vector<GameProfile> list() const;
    uint64_t rev(uint16_t game) const;
    // A plugin parameter changed (the UI / API): kept in the profile (rev + 1) and saved at once.
    void setParam(uint16_t game, const std::string& name, float value);
    int repaired() const { std::lock_guard<std::mutex> g(m_lock); return m_repaired; }   // build 46b: profiles repaired at load (channels)
private:
    int m_repaired = 0;
    mutable std::mutex m_lock;
    DefaultsFn m_defaults;
    std::string m_dir;
    std::map<uint16_t, GameProfile> m_p;
    std::map<uint16_t, uint64_t> m_rev;
    bool saveLocked(uint16_t game, std::string& err);
};

// "moderate" -> 2 (-1 unknown); 2 -> "moderate".
int preset_index(const std::string& name);
const char* preset_name(int index);

}  // namespace gp
