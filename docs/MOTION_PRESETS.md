# Motion presets

Named sets of the four values the owner switched with `C:\6dof\tools\tune_apply.py`, now inside the engine and the app.
No engine restart: a preset is taken at the next Start.

| Value | Where it goes | Checked by |
|---|---|---|
| lane speed cap `lane.vmax / w20 / w100` | every arm's `COM:STREAM LIVE` line (and `COM:GOV ... vmax` when the recipe's governor has vmax 0) | never above the session recipe's values; `r14wire::live_refusal` with the recipe's LIVECFG ceilings (vmax 2000..500000 in whole steps of 2000 pps); again in the link at every arm (`ARM_REFUSED_LANE_RATES`) |
| pose filter `pose_lp_mhz` | the game profile's COM:TUNE field 3 | 100..40000 mHz; `gp::refusal` (the board must hold it exactly); the profile digest handshake at the next arm |
| arm travel `run_window_deg` | engine setting `run_window_deg` | 1..60 in the file; at most the board's travel limit at its gear when applied |
| strength `gain_milli` | the game profile's COM:CUE gain | 0..1000 (100 %); `gp::refusal` |

Files: `<exe>\config\motion_presets.json` (shipped: soft, gentle, big-slow, big-moderate, moderate, lively, bare) and
`<data_dir>\motion_presets.json` (the user's own, same format, names must be new). A bad preset is left out and named in
`motion_presets.problems`.

Bench only: `bare` is marked `bench_only`; any preset above the loaded-rig envelope (vmax 130000, pose filter 2000 mHz, strength
80 %, travel 28.8 deg) counts as bench-only too. Such a preset is applied only while the board's rig setup is "arms bare (bench
test)"; while one is in force on any other rig setup, rig_state shows the `bench_preset` card and Start is refused
(`BENCH_PRESET_ON_LOADED_RIG`).

API (engine, JSON lines):
- `motion_presets` (read): the presets with words, speed cap in deg/s at the board's gear, travel, strength, filter, offline
  figures, `bench_only`, `allowed_now` / `why_not`; `active` (name, `matches`, `changed_since`).
- `motion_preset_apply {name, key?}` (token): refused while following; the profile part is one undo step of the game.
- `motion_preset_clear` (token): back to the session recipe's lane rules (strength, filter, travel stay).
- `rig_state.settings.motion_preset`, `motion_preset_bench`, `lane_vmax`.

Stored in `engine_settings.json`: `motion_preset`, `motion_preset_bench`, `lane {vmax, w20, w100}` (vmax 0 = the recipe's).

`tune_apply.py` and this build: `tune_apply.py files` writes the session recipe's vmax; a preset's lane rules (when one was applied
in the app) take precedence over the recipe at every arm. After `tune_apply.py use <name>` on this build, run
`motion_preset_clear` (or choose the same preset in the app) so the two do not disagree. The equivalent of
`tune_apply.py use gentle` is now `motion_preset_apply {"name": "gentle"}` with no stop of the engine.
