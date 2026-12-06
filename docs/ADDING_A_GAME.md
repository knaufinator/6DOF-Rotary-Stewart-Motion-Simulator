# Adding a game

The rig software has no built-in list of games. Every game, Assetto Corsa and iRacing included, is one **game plugin package**:
a `.simgame` file in a plugins folder. To add a game you make such a file and drop it in. You do not rebuild or reinstall the
rig software. The exact format is in [GAME_PLUGIN_FORMAT.md](GAME_PLUGIN_FORMAT.md).

> **Only install packages you trust.** A package holds a plugin DLL, which is a program. It runs inside the rig software with
> your Windows user's rights and can do anything you can do.

## Installing a package someone gave you

1. Copy the `.simgame` file into `%LOCALAPPDATA%\stewart-engine\plugins\` (create the folder if it is not there).
2. Restart the rig software: right-click the tray icon, Quit, then start it again.
3. Open the app's **Games** page. The game is listed as "Not tested on the rig yet". If the package could not be loaded, the
   page lists it under "Game plugins that were not loaded" with the reason (also in the engine log).

To remove a game, delete its file and restart. Its saved motion settings stay in `%LOCALAPPDATA%\stewart-engine\profiles\<key>.json`
and come back if you install it again.

## Making a package for a new sim

You need:

- a **plugin DLL** that reads the sim's telemetry and hands over six motion values. Start from
  `app/plugins/plugin_test_signal.c` (simplest: it shows the functions every plugin exports, including the stream function the
  engine reads) or `app/plugins/plugin_ac_raw.c` (a real one: shared memory, its own thread, the stream export).
  The functions are described in `app/src/plugin_api.h` and `app/src/plugin_stream.h`. The engine reads only plugins that
  export `stewart_plugin_stream_read`. Build it as a 64-bit Windows DLL, for example with the repo's CMake (copy the
  `plugin_test_signal` lines in `app/games/games.cmake`) or `cl /LD /I app\src plugin_mysim.c`.
- Python 3 (for the packer).

Steps:

1. Make a folder, for example `mysim\`, with a `game.json`:

   ```json
   {
     "format": "stewart-game",
     "version": 1,
     "kind": "game",
     "key": "my_sim",
     "name": "My Sim",
     "game_id": 1001,
     "package_version": "1.0.0",
     "plugin": { "name": "My Sim Telemetry", "file": "plugin_my_sim.dll", "rate_hz": 100,
                 "params": { "sway_inv": 1 } },
     "detect": { "process": ["mysim.exe"] }
   }
   ```

   - `key`: lower case, digits and `_`. It names the settings file, so never change it later.
   - `game_id`: a number of your own, **1000 or above**, that no other package uses (1 and 2 are Assetto Corsa and iRacing).
     The rig controller checks it with every motion frame; never reuse one for another game.
   - `plugin.name`: exactly the name your DLL reports in its `StewartPluginInfo`. `plugin.file`: the DLL's file name; give it a
     name of its own (`plugin_<key>.dll`).
   - `plugin.params`: start values for your plugin's parameters, typically which axes to invert (`surge_inv`, `sway_inv`, ...).
2. Optional: a `profile.json` beside it with your game's starting motion settings (copy one from the app's support export or
   from `app/games/assetto_corsa/profile.json`, then change `game_id`, `key` and `name` to your game's) and
   `"default_profile": "profile.json"` in `game.json`. Without it your game starts from the same settings Assetto Corsa ships
   with, marked "not tested".
3. Pack it:

   ```
   python tools\games\pack_game.py mysim --dll path\to\plugin_my_sim.dll --out my_sim.simgame
   ```

   The packer checks `game.json`, puts the DLL in, writes its SHA-256 into the manifest and makes one file. `--show` lists a
   package.
4. Install it as above and restart the rig software. Check the **Games** page (or `game_list` on the API).
5. Try it on the rig carefully: start with low Motion strength, check that each motion goes the right way (if one is mirrored,
   flip its `*_inv` parameter), then mark the game as tested on its page.

While you work on the plugin you can skip packing: put the folder itself (with `game.json` and the DLL inside) into
`%LOCALAPPDATA%\stewart-engine\plugins\`. The engine loads an unpacked folder the same way (the hash is checked only when
`plugin.sha256` is filled in).

## Updating a package

Raise `package_version`, pack again, replace the file, restart. The engine extracts the new version into a new cache folder
and keeps your saved motion settings for the game.

## When a package is not loaded

The reason is on the Games page, in `game_list.skipped`, and in the engine log (`%LOCALAPPDATA%\stewart-engine\logs`). The
usual ones:

| reason | fix |
|---|---|
| "made for package format version N" | the package needs another version of the rig software |
| "is compressed" | pack with `pack_game.py` (entries must be stored, not compressed) |
| "does not match its SHA-256" | the file was damaged or changed: pack it again |
| "game id N is already used" / "the key ... is already used" | choose another `game_id` / `key` |
| "the DLL did not load: ..." | a 32-bit build, or a DLL it needs is missing: build it 64-bit and self-contained |
| "not a rig plugin" / "made for plugin API N" | the DLL is not a rig plugin, or for another plugin API |
| "its DLL is the plugin X, game.json names Y" | `plugin.name` must be the exact name the DLL reports |
| "its plugin declares game N" | the DLL exports its own game (`plugin_game.h`) and it differs from `game.json` |
