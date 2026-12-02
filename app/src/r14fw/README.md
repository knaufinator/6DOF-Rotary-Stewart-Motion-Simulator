# r14fw: R14 firmware headers compiled into the app (do not edit here)

The desktop app, the rig software (engine) and their tests compile a few of the R14 firmware's own headers, so that the
simulated board, the tuning wizard's replay and the link's parsers run the same code as the board:

- the cue stage, the per-axis cue settings, live cue tuning and the washout override (`R14CueStage.h`, `R14CueAxes.h`,
  `R14CueLive.h`, `R14CueWash.h`), the fixed-tick cue and play-out (`R14FixTick.h`);
- the per-game profile canon, digest and handshake grammar (`R14Profile.h`, `R14ProfileBoard.h`);
- the gear and travel-limit arithmetic (`R14Gear.h`), the homing seek and its start guard (`R14Homing.h`);
- the E-stop pause settings and books (`R14EStopPause.h`) and the fast re-reference after a pause (`R14FastRef.h`).

stewart-core (IK, motion cueing, axis scaling) comes from the app's own submodule, the same commit as the firmware's.

## Pins

Every file below except the three tuning-wizard pins is a byte copy of `controller/include/<file>` on this branch (the
firmware that reports `estop_pause=1 estop_fastref=1` in `COM:BUILD?`). Check with
`sha256sum app/src/r14fw/<file> controller/include/<file>`; re-copy and update this table whenever the firmware changes one.

| File | Source | sha256 |
|---|---|---|
| R14CueAxes.h | controller/include | b96a29ea53091cf441e7e9a6fe127f83a026b5164c054dbd957de779451302fd |
| R14CueLive.h | controller/include | b89d2c07de12e6906534998aedd44510c58b9cfddb266965d9724a3121d26c6d |
| R14CueStage.h | controller/include | 6feed502ecfddf558730e3d8a57832c474c75902e0210aede1ccd1e983ba91b5 |
| R14CueWash.h | controller/include | 8a92dc1192d73a0f9189a03e7b4cef83d0c4eb7d5ec0e2a8b01c4333e694bcf7 |
| R14EStopPause.h | controller/include | d0e50df60552713527bb140597885b19b5199febe2a9a9c654d520302d894304 |
| R14FastRef.h | controller/include | ad433febf140b28011fc913039cdb3431f1dab35c9e9c033a28f55fa3584862d |
| R14FixTick.h | controller/include | d6d1defd57e62af47ffeb76733616e5c4031ef0237d3ade52cd77595212dde32 |
| R14Gear.h | controller/include | 81ddbbf1c07c6b0bf38e0c9aa00f96be4050db11434cba74d91203a2ccc842d6 |
| R14Homing.h | controller/include | 4e793268ab99afe35bbc3c14089c647cdf212d5647aa8b1f1a98eebb255a2986 |
| R14Profile.h | controller/include | cdd60ded9693a73046c3ca433f22b17de5bb8194cfea6621ffa3769a9ed88a5d |
| R14ProfileBoard.h | controller/include | ee5bcb46ea1e8bc75cd2c07ba2028de4df39b5b2e901b56f039294249b9c48d1 |

Tuning-wizard pins (build 34, on purpose not the current firmware): `R14PoseStage.h`, `R14PoseGovernor.h` and
`R14StreamM0Model.h` are the build-34 pose stage, pose governor and lane model the wizard's offline replay was validated
against. The board's later additions to them (walk home on silence, the resumed session after a pause, the run-time limit
removal) are simulated in `r14_link.cpp` where the app needs them.

| File | Source | sha256 |
|---|---|---|
| R14PoseStage.h | build 34 (tuning wizard) | 947f23281a6f3714ee2e0fbca5613905443a7922aa081e092ae86fcee1102720 |
| R14PoseGovernor.h | build 34 (tuning wizard) | 576e4591591787b7dc5144176a5c477a3539571023b473da9a0fc7be5db8e9e4 |
| R14StreamM0Model.h | build 34 (tuning wizard) | 89d39383c11bce6169a70146f87bf78e20cd63d5b18caef7d08acb489ab61a4f |

`reasons.txt` lists the board's reason and refusal codes (extracted from `R14Commission.cpp`, `R14CommissionModel.h`,
`R14Homing.h`, `R14Gear.h` and `R14StreamM0Model.h`); the app's tests check that every code has a plain-English line
(`r14_pcb.h`). `app/tests/profile_vectors.inc` is byte-identical to `controller/tests/profile_vectors.inc` (vectors from an
independent Python implementation of the profile canon and digest).

What the copies do in the app, by firmware build:

- **33b-36**: cue stage `lim 0` = no soft limit; per-axis gain and low-pass on the board (`COM:CUEAX`); live cue tuning
  inside a stored envelope (`COM:CUELIVE`, `COM:CUEENV`).
- **37-42b**: homing seek (`COM:SEEK` / `COM:SEEK6`), six axes at once, the start guard (hints, `BELOW` / `ABOVE`, the
  10 degree ceiling on unconfirmed downward moves, torque-drop homing).
- **43-44**: per-game profiles with a digest handshake, washout per axis (`COM:CUEWASH`), the fixed-tick cue.
- **45-46**: no live run-time limit; walk home on silence, auto-home and play-out (see
  [R14 firmware behaviour](../../../docs/R14_FIRMWARE_BEHAVIOUR.md)).
- **47-47c**: the E-stop button as a pause, every reset re-references all six; the fast re-reference.
