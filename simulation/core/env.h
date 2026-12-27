/* Environment shared by all simulated fleets: map, obstacles, weather and the
 * 869.5 MHz propagation model. Sources and assumptions: simulation/MODEL.md */
#ifndef ENV_H
#define ENV_H
#include "lrn_types.h"

typedef enum { MAP_CITY, MAP_FOREST, MAP_FIELD, MAP_COUNT } map_t;
typedef enum { OB_BUILDING, OB_RUBBLE, OB_FOREST, OB_TRUCK, OB_WALL } ob_kind_t;

typedef struct { float x, y, hx, hy, h, rot; int kind; bool user; } obstacle_t;
typedef struct { float x, y, amp, radius; } hill_t;

typedef struct {
    float temp_c, rain_mmh, snow_mmh, wind_ms, fog; /* fog 0..1 */
} weather_t;

#define MAX_OB 220
#define MAX_HILL 10

typedef struct {
    int map;
    uint32_t seed;
    float half_w, half_h;
    obstacle_t ob[MAX_OB];
    int n_ob;
    hill_t hill[MAX_HILL];
    int n_hill;
    weather_t w;
    float antenna_m, tx_dbm, shadow_sigma, shadow_corr_m;
    lrn_vec2_t ev1, ev3, rv2; /* where the operator deploys the vehicles */
    uint32_t version;         /* changes whenever a link has to be recomputed */
} env_t;

/* All losses in dB, for the information panel. */
typedef struct {
    float distance, path, terrain, obstacles, foliage, weather, shadow, clutter;
    float rx_dbm, noise_dbm, snr;
    bool los;
} budget_t;

/* How the weather changes the vehicles and the radio. */
typedef struct {
    float rain_db_km, wet_antenna_db, foliage_factor, temp_db;
    float slip, gps_factor, battery_factor, coherence_s;
} effects_t;

void env_init(env_t *e, int map, uint32_t seed);
float env_height(const env_t *e, float x, float y);
effects_t env_effects(const env_t *e);
/* Mean link budget (without fast fading) between two antennas. */
void env_budget(const env_t *e, int id_a, lrn_vec2_t a, int id_b, lrn_vec2_t b, budget_t *out);
int env_add(env_t *e, int kind, float x, float y, float rot);
bool env_remove_at(env_t *e, float x, float y);
/* True if a vehicle cannot stand here (forest patches are passable). */
bool env_blocked(const env_t *e, float x, float y, float clearance);
bool env_in_forest(const env_t *e, float x, float y);

uint32_t hash32(uint32_t x);
float hash01(uint32_t x);      /* uniform 0..1 */
#endif
