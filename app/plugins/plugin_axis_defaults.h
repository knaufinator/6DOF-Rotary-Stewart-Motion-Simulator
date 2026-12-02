/* Build 46b: the ONE table of the game plugins' axis defaults (channel, -100 % value, +100 % value, the slider limit).
 * plugin_ac_raw.c and plugin_iracing.c declare their surge_ch .. yaw_max parameter defaults from it (AXIS_PARAMS), and the
 * app's shipped game profiles (src/game_profile.cpp defaults_ac) take their channels and full scales from it, so the two can
 * no longer drift. The bug this closes: builds 43-46 wrote the AXIS INDEX {0,1,2,3,4,5} into surge_ch .. yaw_ch (surge read
 * channel 0 = none, every other axis its neighbour's channel). Plain C, macros only (they initialise static tables). */
#ifndef PLUGIN_AXIS_DEFAULTS_H
#define PLUGIN_AXIS_DEFAULTS_H

/* Channel numbers 0..8 and 10 (the app's profile channel numbers); 9 (yaw rate from heading) does not exist and reads 0. */
#define AC_CH_NONE        0
#define AC_CH_SURGE_G     1
#define AC_CH_SWAY_G      2
#define AC_CH_HEAVE_G     3
#define AC_CH_ROLL        4
#define AC_CH_PITCH       5
#define AC_CH_ROLL_RATE   6
#define AC_CH_PITCH_RATE  7
#define AC_CH_YAW_RATE    8
#define AC_CH_UNUSED_9    9
#define AC_CH_SPEED       10
#define AC_CH_COUNT       11

/*                     channel          min     max    slider limit */
#define PAD_SURGE_CH   AC_CH_SURGE_G
#define PAD_SURGE_MIN  (-1.5f)
#define PAD_SURGE_MAX  (1.0f)
#define PAD_SURGE_LIM  (50.0f)
#define PAD_SWAY_CH    AC_CH_SWAY_G
#define PAD_SWAY_MIN   (-1.5f)
#define PAD_SWAY_MAX   (1.5f)
#define PAD_SWAY_LIM   (50.0f)
#define PAD_HEAVE_CH   AC_CH_HEAVE_G
#define PAD_HEAVE_MIN  (-1.0f)
#define PAD_HEAVE_MAX  (1.0f)
#define PAD_HEAVE_LIM  (50.0f)
#define PAD_ROLL_CH    AC_CH_ROLL
#define PAD_ROLL_MIN   (-0.5f)
#define PAD_ROLL_MAX   (0.5f)
#define PAD_ROLL_LIM   (10.0f)
#define PAD_PITCH_CH   AC_CH_PITCH
#define PAD_PITCH_MIN  (-0.5f)
#define PAD_PITCH_MAX  (0.5f)
#define PAD_PITCH_LIM  (10.0f)
#define PAD_YAW_CH     AC_CH_YAW_RATE
#define PAD_YAW_MIN    (-1.5f)
#define PAD_YAW_MAX    (1.5f)
#define PAD_YAW_LIM    (10.0f)

/* The same, as arrays in axis order surge sway heave roll pitch yaw (for C++ code: the app's profiles and tests). */
#define PAD_CH_LIST   { PAD_SURGE_CH, PAD_SWAY_CH, PAD_HEAVE_CH, PAD_ROLL_CH, PAD_PITCH_CH, PAD_YAW_CH }
#define PAD_MIN_LIST  { PAD_SURGE_MIN, PAD_SWAY_MIN, PAD_HEAVE_MIN, PAD_ROLL_MIN, PAD_PITCH_MIN, PAD_YAW_MIN }
#define PAD_MAX_LIST  { PAD_SURGE_MAX, PAD_SWAY_MAX, PAD_HEAVE_MAX, PAD_ROLL_MAX, PAD_PITCH_MAX, PAD_YAW_MAX }

#endif
