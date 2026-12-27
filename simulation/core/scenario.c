#include "scenario.h"
#include <math.h>

const char *const WX_NAME[WX_COUNT] = { "clear", "hot", "rain", "storm", "snow", "fog" };
const char *const MAP_NAME[MAP_COUNT] = { "city", "forest", "field" };
/* temperature C, rain mm/h, snow mm/h water equivalent, wind m/s, fog 0..1 */
const weather_t WX[WX_COUNT] = {
    { 20, 0, 0, 1, 0 }, { 40, 0, 0, 2, 0 }, { 13, 8, 0, 6, 0.1f },
    { 11, 40, 0, 16, 0.25f }, { -6, 0, 3, 5, 0.3f }, { 6, 0, 0, 1, 1 },
};

int scenario_truck(env_t *e, lrn_vec2_t from, lrn_vec2_t to, float gap)
{
    float a = atan2f(to.y - from.y, to.x - from.x);
    return env_add(e, OB_TRUCK, from.x + gap * cosf(a), from.y + gap * sinf(a), a + LRN_PI / 2);
}
