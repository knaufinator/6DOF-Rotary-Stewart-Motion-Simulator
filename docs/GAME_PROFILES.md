# Game profiles and the profile handshake (build 43)

Requirements: per-game profiles loaded by the app and verified through a handshake with the board, with no way for one game's
data to reach the board under another game's profile; unit-tested and integration-tested against a real board. The washout is
part of each profile's cue set and is editable in the app's motion cue settings.

The cue engine stays on the board. The app keeps one profile per game, sends it at every arm, and the board proves, with a
digest it computes from the values it actually holds, that it runs exactly that profile. Every game frame carries its game's
tag; the board drops a frame whose tag is not the bound game.

Code: firmware `controller/include/R14Profile.h`, `R14ProfileBoard.h`, `R14CueWash.h`, `controller/main/R14Commission.cpp`;
app `app/src/game_profile.h/.cpp`, `app/src/r14_profile_wire.h`, `app/src/r14_link.cpp`,
`app/src/plugin_game.h`, `app/src/profile_api.cpp`, `app/src/game_profile_panel.cpp`. The app compiles
byte copies of the three firmware headers (`app/src/r14fw/`, sha256 pinned in its README).

## 1. The profile

One per game, keyed by the game id the plugin declares (`stewart_plugin_game`, `plugin_game.h`), never by the DLL file name.

| Game id | Key | Plugin |
|---|---|---|
| 1 | `assetto_corsa` | AC Raw SHM (`plugin_ac_raw.c`) |
| 2 | `iracing` | iRacing SHM (`plugin_iracing.c`) |

A plugin without the export has no game: its samples carry tag 0 and never reach a board with the profile rule.

Stored as JSON, one file per game: `<working dir>/profiles/<key>.json` (environment `STEWART_PROFILE_DIR` overrides the
folder). Format `stewart-game-profile`, `version` 1:

```json
{ "format": "stewart-game-profile", "version": 1, "game_id": 1, "key": "assetto_corsa", "name": "Assetto Corsa",
  "verified": true, "note": "...",
  "plugin_params": { "surge_min": -1.5, "surge_max": 1.0, "sway_inv": 1, "...": 0 },
  "cue": { "preset": "moderate", "gain_milli": 450, "lim_mpct": 100000, "in_lp_mhz": 0, "hz": 100,
           "tune": [20000, 10500, 40000, 707, 1, 8, 0, 0, 0, 0, 3000, 3000, 100, 50000, 500000],
           "tilt": { "level": 0, "levels": 4, "k_surge_milli": 70, "k_sway_milli": 70, "lp_mhz": 500, "rate_mdps": 3000,
                     "max_mdeg": 4000, "hp_mhz": 0 },
           "cueax": { "gain_milli": [1000, 1000, 1000, 1000, 1000, 1000], "lp_mhz": [-1, -1, -1, -1, -1, -1] },
           "washout": { "custom": false, "hp_mhz": [...6], "lp_mhz": [...6], "gain_milli": [...6], "hp_q_milli": [...6],
                        "lp_q_milli": [...6], "tilt": [on, fc_mhz, q_milli, surge_gain_milli, sway_gain_milli] } },
  "digest": "afda4597" }
```

- `plugin_params`: every parameter of the plugin (channel, min / max full scale, inversion, rate mode, gravity mode, stall
  times). Restored into the plugin at every activation (until build 42 they were lost at every load). A change from the UI or
  the API is kept in the profile and saved at once.
- `cue`: the board's complete cue set. `hz` is COM:CUE's frame rate (the link sends a frame every 10 ms: 100 Hz is the only
  rate it arms; another is refused `ARM_REFUSED_PROFILE_RATE`). COM:TILT's full scales are not stored: they are derived from
  the plugin's full scales (fwd = `surge_max`, back = -`surge_min`, side = max |`sway_min`|, `sway_max`, in milli-g).
- `washout.custom` false: the preset's compiled table (nothing extra is sent; the file still lists the table for reading).
  true: the values are sent with COM:CUEWASH.
- `digest` in the file is informative only; it is recomputed at load and never trusted.

Shipped defaults:

- **Assetto Corsa** (`verified` true): exactly the values used for the Assetto Corsa bench runs:
  `MCA:preset:moderate`, `COM:CUE 450 100000 0 100`, `COM:TUNE 20000 10500 40000 707 1 8 0 0 0 0 3000 3000 100 50000 500000`,
  tilt level 0 (`COM:TILT OFF`), COM:CUEAX unset (1000 / -1), the measured signs of `ac_axes.json` (sway and roll inverted),
  the plugin's default full scales. Digest for game 1: `afda4597`.
- **iRacing** (`verified` false, PLACEHOLDER): the AC cue set; `rate_mode` 1 (360 Hz _ST rows on the 10 ms grid = 100 Hz; the
  board takes no 60 Hz); gravity "Heave -1 g"; full scales copied from AC; signs not measured. Digest for game 2: `3b8ab1a4`.

## 2. Canonical text and digest

The board-relevant content as integers, in the units of the board's own query replies, in this order (77 values):

| Key | Values | Board query |
|---|---|---|
| `p` | MCA preset index (0 off, 1 gentle, 2 moderate, 3 aggressive, 4 race_pro) | `MCA?` |
| `c` | COM:CUE gain_milli, lim_mpct, in_lp_mhz, hz | `COM:CUE?` |
| `ag` | COM:CUEAX gain_milli x6 (surge sway heave roll pitch yaw) | `COM:CUEAX?` |
| `al` | COM:CUEAX lp_mhz x6 (-1 follow COM:CUE, 0 off) | `COM:CUEAX?` |
| `t` | COM:TILT on, k_surge, k_sway (milli), lp_mhz, rate_mdps, max_mdeg, hp_mhz, fs_fwd, fs_back, fs_side (mg); off: ten zeros | `COM:TILT?` |
| `u` | COM:TUNE rate, window, lp_mhz, q_milli, interp, div, slew_um_s, slew_urad_s, lead_us, lead_tau_us, in_ms, out_ms, gap_ms, jump_um, jump_urad | `COM:TUNE?` |
| `w` | washout IN FORCE: hp_mhz x6, lp_mhz x6, gain_milli x6, hp_q_milli x6, lp_q_milli x6 | `COM:CUEWASH?` |
| `wt` | preset tilt terms in force: on, fc_mhz, q_milli, surge_gain_milli, sway_gain_milli | `COM:CUEWASH?` |

Text (format 1): `P1 g=<game> p=<p> c=<4> ag=<6> al=<6> t=<10> u=<15> w=<30> wt=<5>`, one line, ASCII, one space between
fields, decimal integers, lists comma-separated. Example (AC default, game 1):

```
P1 g=1 p=2 c=450,100000,0,100 ag=1000,1000,1000,1000,1000,1000 al=-1,-1,-1,-1,-1,-1 t=0,0,0,0,0,0,0,0,0,0 u=20000,10500,40000,707,1,8,0,0,0,0,3000,3000,100,50000,500000 w=800,800,1000,500,500,800,12000,12000,10000,8000,8000,10000,1000,1000,1200,1000,1000,800,600,600,600,500,500,600,707,707,707,707,707,707 wt=1,500,707,150,150
```

Digest: 32-bit FNV-1a over the text's bytes (h = 2166136261; per byte h ^= b, h *= 16777619 mod 2^32), printed as 8 lower-case
hex digits. The game id is part of the text, so two games with identical cue values still have different digests. Shared test
vectors (`profile_vectors.inc`, generated by an independent Python implementation) are checked by the firmware host tests and the
app tests.

The board computes its text from the values it HOLDS (`R14ProfileBoard.h canon_of`: CueTune / PoseTune floats rounded back the
way its query replies round them, the washout in force read through stewart-core's own preset table). A value the board did not
take, took differently, or cannot hold exactly changes its digest. Known case: COM:TUNE slew_um_s above about 4.1e6 does not
survive the float (the app refuses such a profile before sending, `PROFILE_NOT_EXACT`; the board would refuse the run anyway).

## 3. Board commands (firmware build 43)

| Command | Reply | Rules |
|---|---|---|
| `COM:PROFILE <token> <game> <digest>` | `PROFILE:bind ok= token= game= digest= board= match= phase=` + `COM:ACCEPT/REJECT kind=43` | token 1..2^32-1, game 1..65535, digest exactly 8 hex digits. Taken in phase OFF only (disarmed, nothing active, no stream open), after the setup lines queued before it. Binds even on a mismatch (reported `match=0`); the stream start refuses. |
| `COM:PROFILE CLEAR` | `COM:ACCEPT kind=43` | ends a binding |
| `COM:PROFILE?` | `PROFILE:bound= token= game= digest= board= match= at_bind= cleared= gate= binds= clears= frames= rej= untagged= wrong= unbound= last_wrong= refusals= last_refusal=`, `PROFILE:CANON <text up to u=>`, `PROFILE:CANONW <w= ... wt=...>` | read-only, any phase; `board` is the board's own digest now (for the bound game, else game 0) |
| `COM:RAW token arm interval n s0..s5 [tag]` | (none for a dropped frame) | tag 1..65535; 0 or > 65535 is `COM:ERR` (no wrap) |
| `COM:CUEWASH <axis> <hp_mhz> <lp_mhz> <gain_milli> <hp_q_milli> <lp_q_milli>` | `COM:ACCEPT/REJECT kind=12` | axis 0..5 or surge sway heave roll pitch yaw. The first line after a preset starts from that preset's table. Between runs only (as COM:CUE). RAM only. |
| `COM:CUEWASH TILT <on> <fc_mhz> <q_milli> <surge_gain_milli> <sway_gain_milli>` | as above | the preset's MCA tilt terms (COM:TILT on still replaces the MCA tilt, build 26d) |
| `COM:CUEWASH PRESET` | as above | no override: the preset's compiled table again. `MCA:preset:<name>` also drops the override. |
| `COM:CUEWASH?` | `WASH:set= preset= hp= lp= gain= hpq= lpq= tilt=` | the washout in force |
| `COM:BUILD?` | `... homing=41 seek_keep_ms=0 keep_ms=0 [opt=1 ble=0] profile=1` | the capability; the homing tag is not changed |

COM:CUEWASH bounds (checked on the board): hp_mhz 0 (off) or 50..5000; lp_mhz 0 (off) or 500..40000 and at most 400 x the
COM:CUE rate; gain_milli 0..3000; hp / lp Q 300..2000 milli; TILT on 0|1, fc 0 or 100..5000 mHz (and at most 400 x rate),
q 300..2000, gains 0..1000 milli. A rate-bound violation is refused at the request (`COM:REJECT kind=12`), a grammar or fixed
bound one as `COM:ERR`. Unset (the default) the cue stage is build 41 bit for bit (regression vector from build 41; an override
equal to the preset's table is bit-identical too). stewart-core is not changed (the Mini is untouched).

## 4. The handshake (one arm)

| Step | App (r14_link) | Board |
|---|---|---|
| 0 | Plugin activation: the game's profile restores the plugin's parameters; the profile becomes the link's next profile (`setProfile`). | |
| 1 | Arm asked. Board has `profile=1`: refused `ARM_REFUSED_PROFILE_MODE` (not the six-axis LIVE mode), `ARM_REFUSED_PROFILE_NONE` (no game), `ARM_REFUSED_PROFILE_INVALID` (the profile's refusal), `ARM_REFUSED_PROFILE_RATE` (not 100 Hz). No `profile=1`: the arm runs exactly as before build 43, status `NOT_VERIFIABLE` ("profile not verifiable on this board"). | |
| 2 | Disarmed: the profile's lines: `MCA:preset:<p>`, `COM:CUE`, `COM:TUNE` (15 fields), `COM:TILT`, `COM:CUEAX RESET` + set axes, [`COM:CUEWASH` x6 + TILT], each waiting for its accept; then `COM:CUEAX?`, `COM:CUEENV?` (logged) | takes each (kind 12 / 7); any digested change after a bind ends the bind |
| 3 | `COM:PROFILE <token> <game> <digest>` | binds; reports its own digest of what it holds |
| 4 | `COM:PROFILE?`: bound, game, token, digest = the app's, **board = the app's digest** | its readback |
| 5 | Any difference: FAULT `PROFILE_MISMATCH`, status `profile_why` "PROFILE_MISMATCH app=<d> board=<d>", no `COM:ARM`, nothing streams. Equal: `VERIFIED`. | |
| 6 | `COM:ARM`, then `COM:STREAM LIVE ... 1 ...` | refuses the stream `PROFILE:REFUSED reason=PROFILE_NOT_BOUND / PROFILE_TOKEN / PROFILE_MISMATCH` unless bound, same token, and its digest NOW equal to the bound one (link: FAULT `PROFILE_REFUSED_BY_BOARD`) |
| 7 | Every sample sent only if its tag (the producing plugin's game) is the bound game; `COM:RAW ... <game>` | cues only frames whose tag is the bound game; others dropped silently, counted (`rej`, `untagged`, `wrong`), as missing data (build 41 HOLD, no fault) |
| 8 | Run end / fault: status `SPENT`; the next arm repeats 2-6 | binding cleared |

The binding is cleared (`cleared=`): `BOOT` (RAM only), `CLEAR`, a new bind, `CHANGED_AFTER_BIND` (any accepted MCA:preset,
COM:CUE, COM:TILT, COM:CUEAX set / RESET, COM:CUEWASH, COM:TUNE, or a COM:RATEMAX that lowers the COM:TUNE rate), `RUN_END`,
`DISARM` (any return to phase OFF: disarm, the walk home of an ended run, a park), `FAULT`, `HELD`, `SEEK`, `STOP` (COM:STOP).

App side, during a run: a change of the next profile (another plugin activated, a profile edit, a plugin parameter change: a new
revision or digest) ends the run in order (as STOP); the next arm needs a fresh handshake. A plugin switch also bumps the stop
epoch as before.

## 5. Refusal names

App (link `why` / status): `ARM_REFUSED_PROFILE_MODE`, `ARM_REFUSED_PROFILE_NONE`, `ARM_REFUSED_PROFILE_INVALID`,
`ARM_REFUSED_PROFILE_RATE`, `PROFILE_MISMATCH`, `PROFILE_REFUSED_BY_BOARD`. Profile check (`gp::refusal`): `PROFILE_GAME_ID`,
`PROFILE_PRESET`, `PROFILE_CUE`, `PROFILE_TUNE`, `PROFILE_TILT`, `PROFILE_CUEAX`, `PROFILE_WASH`, `PROFILE_NOT_EXACT`.
Board: `PROFILE:REFUSED reason=PROFILE_NOT_BOUND | PROFILE_TOKEN | PROFILE_MISMATCH`, `PROFILE:bind ok=0` (not phase OFF).

## 6. What the digest covers, and what it does not

Covered (the board's values in force): preset, overall gain, soft limit, input low-pass, frame rate, COM:TUNE (all 15),
COM:TILT (all ten incl. full scales), COM:CUEAX per axis, the washout per axis (corners, Q, channel gain) and the preset tilt
terms, the game id.

Not covered, and why:
- **COM:CUELIVE** (live glide inside the stored envelope during a run): it changes only the running run's live values, never the
  held arm values (`cue_tune`), starts from the bound values at every run, and the binding ends with the run. Excluded.
- **COM:CUEENV** (the envelope): a rig setting in NVS, not per game; read back and logged at every arm.
- Motion bounds (COM:LIMIT, COM:GEAR, LIVE limit / vmax / w20 / acc / w100, div_max, win, css, LIVECFG, PADSEL): safety bounds of
  the rig, not the game's cue; unchanged and checked as before.
- The axis scales (geometry, compiled) and the cue structure (soft-limit knee, pose bounds): compiled in.
- The plugin parameters: app-side (the board never sees them). They are in the profile and restored at load; the tilt full
  scales derived from them ARE digested. A plugin parameter change makes a new profile revision, which ends a bound run.

## 7. Control API and UI

Verbs: `profile_list`, `profile_get {game|key}`, `profile_set {game|key, profile | fields: preset, gain_milli, lim_mpct,
in_lp_mhz, hz, tune, tilt_level, cueax_gain, cueax_lp, wash_preset, wash_custom, wash_axis {axis, hp_mhz, lp_mhz, gain_milli,
hp_q_milli, lp_q_milli}, wash_tilt, note, verified, save}`, `profile_save {game|key|all}`, `profile_state` (the handshake:
state, digests app / board, both canonical texts, frames of another game dropped). `r14_status` carries `profile_*` too.

UI: the **Game Profile** window (the active game's profile: state, cue fields, the washout per axis with "Load from preset"
buttons and "Use the preset's own table"); the R14 Board panel shows the profile name and `[VERIFIED] / [MISMATCH] /
[profile not verifiable on this board]`.

## 8. Tests

Firmware (host): `commission_profile_unit` (vectors, every field flips, the board readback of the firmware's parse arithmetic,
the refusal matrix, tags, grammar, washout bounds and bit-identity, the build-41 regression vector); `plant_profile_handshake`,
`plant_profile_frames`, `plant_profile_clears`, `plant_profile_dry`, `plant_profile_wash`, `plant_profile_six` through the unchanged
`R14Commission.cpp`. App: `game_profile_unit`. Dry checks on a spare R14 board (no motion) pass.

## 9. Build 44: the cue mode (format 2, file version 2)

A profile also says how the board steps its cue ([FIXED_TICK_CUE.md](FIXED_TICK_CUE.md)): `cue_mode` per frame (the default; every version 1
file) or fixed tick (`tick_hz` 250 / 500), and `send_cap` (fixed tick: frames a second the link may send, 50..1000; the app's
only, not digested). JSON: version 2 adds `"cue": {"cue_mode": {"mode": "per_frame" | "fixed_tick", "tick_hz": 500, "send_cap": 500}}`.
A version 1 file loads as per frame with its build 43 digest unchanged, is rewritten as version 2 at once, and the old file is kept
beside it as `<key>.json.v1`.

The canon gains `mode` (fields 77 and 78: mode, tick_hz). Per frame, the canonical text is format 1 exactly (`P1 ...`, no `m=`),
so every build 43 digest stays (AC afda4597, iRacing 3b8ab1a4) and a build 43 board still verifies it. Fixed tick: `P2 ...` +
` m=1,<tick_hz>` (AC tick 500: b55d1416, tick 250: 9454496a; vectors `ac_tick500`, `ac_tick250`, `iracing_tick500`). The board's
own readback (R14ProfileBoard.h) carries the mode it holds (`COM:CUEMODE`), so a mode the board does not hold is a mismatch.

The link sends the profile's `COM:CUEMODE FRAME | TICK <hz>` line with the setup, before COM:PROFILE, to a board whose
`COM:BUILD?` says `fixtick=1`; a build 43 board gets build 43's lines exactly. A fixed-tick profile on a board without
`fixtick=1` is refused `ARM_REFUSED_PROFILE_NEEDS_FIXTICK`. The Game Profile window has the mode, the tick rate and the cap;
`profile_set` takes `cue_mode`, `tick_hz`, `send_cap`; `profile_state` reports `board_fixtick_caps`, `tick_run`, `tick_tx`,
`tick_capped` and the board's `COM:TICK?` lines.
Build 44b: the active plugin follows the profile's mode. AC Raw: `raw_emit` 1 (every physics packet, about 333/s) for fixed
tick, 0 for per frame. iRacing: `rate_mode` 2 (every 360 Hz `_ST` sub-sample, six per 60 Hz row, each at its own source time;
[IRACING.md](IRACING.md)) for fixed tick; a per-frame profile never runs mode 2 (it falls back to 60 Hz rows). The link sends every
sample of the bound game in order (a token bucket: `send_cap` a second on average, bursts of up to 8 at once, so iRacing's six
leave together; above the cap the oldest waiting sample is dropped and counted `tick_capped`). `profile_state` / `r14_status`
also report `tick_in` (samples taken) and `tick_order_err` (must stay 0). iRacing's plugin also has `grav_mode` (exact
gravity removal by default, [IRACING.md](IRACING.md)); it is a plugin parameter saved in the profile, not a digested cue field.
