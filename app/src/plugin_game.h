/*
 * Stewart Platform Input Plugin: optional game identity export (build 43, per-game cue profiles)
 * ===========================================================================================
 *
 * plugin_api.h is unchanged and STEWART_PLUGIN_API_VERSION stays 1. A plugin that feeds one game exports
 * stewart_plugin_game(); the host keys that game's profile (docs/GAME_PROFILES.md) by game_id / key, never by the DLL's
 * file name, and tags every sample the plugin produces with game_id. A plugin without the export has no game: its samples
 * carry tag 0 and never reach an R14 board that checks profiles (the arm is refused PROFILE_NO_GAME).
 *
 * Registry of game ids (16 bits, 1..65535; never reuse one):
 *     1  assetto_corsa   AC Raw SHM (plugin_ac_raw.c)
 *     2  iracing         iRacing SHM (plugin_iracing.c)
 *    27  cobra27         Cobra 27 simulator (plugin_cobra27.c)
 * 65000  axis_test       RESERVED: the rig software's own motion test (docs/AXIS_TEST.md); never a plugin or a package
 */
#ifndef STEWART_PLUGIN_GAME_H
#define STEWART_PLUGIN_GAME_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STEWART_SYM_GAME "stewart_plugin_game"
#define STEWART_GAME_ASSETTO_CORSA 1
#define STEWART_GAME_IRACING       2
#define STEWART_GAME_COBRA27       27
#define STEWART_GAME_AXIS_TEST     65000   /* reserved: the engine's motion test profile (no plugin declares it) */

typedef struct {
    uint32_t    struct_size;   /* sizeof(StewartGameInfo) as the plugin compiled it                          */
    uint16_t    game_id;       /* 1..65535, from the registry above                                          */
    uint16_t    reserved;
    const char* key;           /* stable lower-case key, e.g. "assetto_corsa": the profile file's name        */
    const char* name;          /* display name                                                                */
} StewartGameInfo;

/* Return the plugin's game identity; the pointer stays valid for the plugin's lifetime. */
typedef const StewartGameInfo* (*StewartPluginGameFn)(void);

#ifdef __cplusplus
}
#endif

#endif /* STEWART_PLUGIN_GAME_H */
