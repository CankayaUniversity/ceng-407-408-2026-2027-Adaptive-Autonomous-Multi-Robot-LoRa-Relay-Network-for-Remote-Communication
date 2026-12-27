/* Weather presets and the "vehicle parks in front of RV2" disturbance, used by
 * both the browser page and the command-line experiments. */
#ifndef SCENARIO_H
#define SCENARIO_H
#include "sim.h"

enum { WX_CLEAR, WX_HOT, WX_RAIN, WX_STORM, WX_SNOW, WX_FOG, WX_COUNT };
extern const char *const WX_NAME[WX_COUNT];
extern const char *const MAP_NAME[MAP_COUNT];
extern const weather_t WX[WX_COUNT];
/* A truck stops `gap` metres from `from` across the path to `to`. */
int scenario_truck(env_t *e, lrn_vec2_t from, lrn_vec2_t to, float gap);
#endif
