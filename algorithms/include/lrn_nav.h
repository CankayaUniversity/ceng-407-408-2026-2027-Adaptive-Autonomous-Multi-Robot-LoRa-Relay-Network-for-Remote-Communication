/* Navigation: GPS projection, position estimate, fixed-length steps and
 * waypoints for a differential-drive vehicle. */
#ifndef LRN_NAV_H
#define LRN_NAV_H
#include "lrn_config.h"

typedef struct { int32_t lat_e7, lon_e7; } lrn_geo_t;
/* Local flat map around a reference point; error is below 1 cm within 2 km. */
lrn_vec2_t lrn_geo_to_local(lrn_geo_t ref, lrn_geo_t p);
lrn_geo_t lrn_local_to_geo(lrn_geo_t ref, lrn_vec2_t v);

float lrn_wrap_pi(float a);
float lrn_dist(lrn_vec2_t a, lrn_vec2_t b);

typedef enum { LRN_NAV_IDLE, LRN_NAV_STEP, LRN_NAV_GOTO } lrn_nav_mode_t;

typedef struct {
    lrn_nav_mode_t mode;
    bool blocked;              /* last motion ended at an obstacle */
    bool timed_out;            /* last waypoint was not reached in time */
    bool has_fix;
    uint32_t fix_ms;
    lrn_vec2_t est;            /* dead reckoning corrected by GPS */
    float heading;             /* radians, 0 = east, counter-clockwise */
    float target_heading, length, travelled;
    lrn_vec2_t target;
    float radius;
    uint32_t deadline;
    float left_mps, right_mps; /* output: wheel speeds */
    float odometer_m;
} lrn_nav_t;

typedef struct {
    bool gps_new;              /* a new fix arrived since the last call */
    lrn_vec2_t gps;
    bool heading_valid;
    float heading;
    bool obstacle;             /* something is less than 0.5 m ahead (HR-18) */
} lrn_nav_input_t;

void lrn_nav_init(lrn_nav_t *n);
void lrn_nav_step(lrn_nav_t *n, float heading, float length, uint32_t now, const lrn_config_t *c);
void lrn_nav_goto(lrn_nav_t *n, lrn_vec2_t target, float radius, uint32_t now, const lrn_config_t *c);
void lrn_nav_stop(lrn_nav_t *n);
void lrn_nav_update(lrn_nav_t *n, const lrn_config_t *c, const lrn_nav_input_t *in, uint32_t now, float dt);
#endif
