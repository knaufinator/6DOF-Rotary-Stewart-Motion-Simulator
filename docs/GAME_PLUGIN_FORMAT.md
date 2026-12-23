# Game plugin package format (`.simgame`, format version 1)

A game (or a plain input plugin) is **one file** that the rig software picks up at its start. No installer, no rebuild: drop the
file into a plugins folder, restart the rig software (the tray engine), done. How to make one: [ADDING_A_GAME.md](ADDING_A_GAME.md).
Code: `app/src/game_catalog.*` (reader), `app/src/game_loader.*` (loading), `app/engine/engine_games.cpp` (the engine),
`tools/games/pack_game.py` (the packer).

## 1. The container

A `.simgame` file is a plain **zip** file with these rules:

- every entry is **stored** (zip method 0, no compression). A compressed entry is refused (the engine has no inflater on
  purpose: one simple reader). `pack_game.py` writes it that way; any zip tool with "store only" works too;
- no encryption, no zip64, at most 64 MB in total;
- entry names: letters, digits, `.`, `_`, `-`, separated by `/`; no `..`, no absolute path;
- every entry's CRC-32 is checked.

The layout:

| entry | required | what |
|---|---|---|
| `game.json` | yes | the manifest (section 2) |
| `<plugin>.dll` | yes (when the manifest names `plugin.file`) | the precompiled input plugin (`app/src/plugin_api.h`, API 1), 64-bit Windows |
| `profile.json` | no | the game's default motion profile (`stewart-game-profile`, [GAME_PROFILES.md](GAME_PROFILES.md)) |
| `session.json` | no | the game's own session recipe (`stewart-engine-session`); without it the engine's `config\game_session_ac.json` (the rig's link recipe) is used |
| anything else | no | extracted beside the DLL (data files the plugin reads from its own folder) |

## 2. The manifest `game.json`

```json
{
  "format": "stewart-game",
  "version": 1,
  "kind": "game",
  "key": "assetto_corsa",
  "name": "Assetto Corsa",
  "game_id": 1,
  "package_version": "1.0.0",
  "plugin": { "name": "AC Raw SHM", "file": "plugin_ac_raw.dll", "sha256": "<64 hex>", "rate_hz": 100, "params": {} },
  "detect": { "process": ["acs.exe"] },
  "default_profile": "profile.json",
  "session": "",
  "cue_mode_params": [ { "name": "raw_emit", "per_frame": 0, "fixed_tick": 1 } ],
  "notes": "free text"
}
```

| field | rule |
|---|---|
| `format`, `version` | exactly `"stewart-game"` and `1`. Another version is skipped with "made for package format version N; this rig software reads version 1" |
| `kind` | `"game"` (default): a game with its own id and profile. `"input"`: a plain input plugin without a game (test signal, sine, sliders, SimTools UDP); its samples carry no game, so a profile-checking board refuses them, exactly as before |
| `key` | 1..48 of `a-z 0-9 _`; unique; names the profile file (`<profiles>\<key>.json`). Never change it once released |
| `name` | what the app shows |
| `game_id` | kind game: 1..65535, unique, never reused (the board's profile digest includes it and every sample carries it). Shipped: 1 Assetto Corsa, 2 iRacing, 27 Cobra 27. Pick 1000 or above for your own |
| `package_version` | the package's own version (letters, digits `. - _`); part of the cache folder's name |
| `plugin.file` | the DLL's file name inside the package (no folders). Name it uniquely (`plugin_<key>.dll`): a loose DLL of the same name in a plugins folder is treated as an old copy and not loaded |
| `plugin.sha256` | the DLL's SHA-256, lower-case hex. Required in a package; `pack_game.py` fills it in |
| `plugin.name` | optional check: the plugin's `StewartPluginInfo.name` must be exactly this. Without `file`: the name (a substring) of an already installed plugin the game uses |
| `plugin.rate_hz` | 1..1000 (default 100): the rate given to `stewart_plugin_init` when the game is started |
| `plugin.params` | `{name: number}`: plugin parameter values on top of the default profile's (axis signs `*_inv`, full scales `*_min`/`*_max`, channels ...) |
| `detect.process` | exe names of the running game. Reported by `game_list` (`running`); nothing switches automatically yet |
| `default_profile` | an entry of the package: the game's default profile (its `game_id` and `key` must equal the manifest's; the board's refusal rules apply). Without it: the generic cue set (the AC cue set, "not tested on the rig"), the plugin's own parameter defaults, `plugin.params` on top |
| `session` | an entry of the package: the game's session recipe (used by `session_arm {game}`) |
| `cue_mode_params` | the plugin parameters that follow the profile's cue mode (per frame / fixed tick, [FIXED_TICK_CUE.md](FIXED_TICK_CUE.md)): `fixed_tick` value, `per_frame` value, optional `per_frame_keep_below` (per frame keeps a current value below it). Applied only if the plugin declares the parameter. Missing: `raw_emit` 1 / 0 (the old built-in rule) |

## 3. What the engine does with a package

At every start, in this order (`game_loader.cpp`):

1. It reads every `*.simgame` file (and every unpacked package folder: a sub-folder holding `game.json`, for developing) of the
   **shipped** plugins folder `<exe_dir>\plugins` and then the **user** plugins folder `<data_dir>\plugins`
   (`%LOCALAPPDATA%\stewart-engine\plugins`). The first package of a key, game id or DLL name wins; a later one is skipped.
2. It extracts a package into `<data_dir>\plugin-cache\<key>-<package_version>-<first 12 hex of the package's SHA-256>\`, once
   (a finished folder has a `.complete` marker and is reused). A changed package has another hash, so it gets a new folder; the
   folders of packages no longer present are deleted at the start. Files are never overwritten while a DLL may be loaded.
3. It checks the DLL's SHA-256 against the manifest, in the package **and again in the cache folder** just before loading.
4. It loads the loose DLLs of both folders the old way (legacy), except a DLL whose file name a package brings.
5. It loads each package's DLL from its cache folder and checks it: it must be a rig plugin of API 1, `plugin.name` must match,
   and a DLL that exports its own game (`plugin_game.h`) must declare the same id and key as the manifest. The game's samples
   then carry the manifest's game id.
6. A new game gets its profile from its package (`default_profile`), saved in `<data_dir>\profiles\<key>.json`; an existing
   profile file is kept (user settings survive a package update).

A package that fails any step is **skipped with a plain reason**: in the engine log, in `game_list.skipped`, and on the app's
Games page. It never stops the engine or another game.

Nothing of this touches the board side: the profile lines, the digest handshake (`COM:PROFILE`), the game tag of every frame,
the refusal rules and every safety check are those of build 43 / APP48, unchanged.

## 4. The API

- `game_list` (read): `games[]` (key, name, kind, game_id, version, source shipped/user/loose plugin, file, plugin {name, file,
  index, stream, rate_hz}, processes, running, active, default), `loose_plugins[]`, `skipped[]` ({file, name, reason}), `dirs`,
  `cache_dir`, `format_version`, `default_game`, `chosen_game` ("" never chosen), `selected_game` (the game the rig is set to:
  the active one, else the chosen / default one).
- `game_activate {key}` (state): choosing the game. Refused while the rig follows ("press STOP first"); starts the game's plugin
  at its rate (its profile becomes the next arm's) and stores the choice in `engine_settings.json` `"game"` (the key: keys are
  stable, so the choice survives package updates and restarts).
- `session_arm {game, ...}`: as before, for that game (its package's session recipe if it has one); it does not store a choice.
- The default game (what the rig follows when nothing is active) is the stored choice, else the session recipe's `"game"`
  (`config\game_session_ac.json`: `assetto_corsa`). A stored choice of a game that is no longer installed is kept in the file
  but not used.

### Choosing the game from the tray

The game is chosen by the driver; the rig never switches by itself.

- Right-click on the tray icon: **Game: <name>** submenu, one entry per game (kind `game`; the test and input plugins are not
  listed), a check mark on the game the rig is set to, `(running now)` on each game whose process runs, then **Choose game...**.
  Choosing an entry is `game_activate` (the same refusals; the result as a balloon in plain words).
- Left-click on the icon (or **Choose game...**): a small window with one large button per game (the same marks), a line for a
  refusal, **Open the full app** and **Close**; it closes itself after a choice the rig took.
- At the engine's start, the window opens once by itself only when no game was ever chosen, the rig is not following, and no
  game or full-screen program is in front; it is then shown without taking the focus. Never in a test (`--test-seams`).
- When another game than the rig's runs (and the rig's own does not), one quiet balloon: "iRacing is running; the rig is set to
  Assetto Corsa. Right-click the rig icon to change." Once per game, until that game ends; nothing is switched.
- The tooltip names the game the rig is set to.

## 5. Trust

A plugin is **native code**: it runs inside the rig software with the rights of the user who runs it, and can do anything that
user can do. The SHA-256 check finds a damaged or altered file, not a malicious author. Only drop in packages from people you
trust.

## 6. Compatibility

- Loose plugin DLLs (the old way) still load from both plugins folders; a loose DLL that exports a game is still a game.
- The ids and keys of the shipped games are unchanged (1 `assetto_corsa`, 2 `iracing`), so saved profiles, the rig model's
  `last_game` and undo history keep working.
- A future format version 2 package is skipped by this engine with a reason; this engine's version 1 packages must stay
  readable by later engines.
