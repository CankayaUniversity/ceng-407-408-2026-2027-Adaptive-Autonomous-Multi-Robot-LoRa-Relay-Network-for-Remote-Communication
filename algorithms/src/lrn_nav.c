#include "lrn_nav.h"
#include <math.h>
#include <string.h>

#define M_PER_E7 0.0111319491f /* metres per 1e-7 degree of latitude */
#define FIX_MAX_AGE_MS 5000u

float lrn_wrap_pi(float a)
{
    while (a > LRN_PI) a -= 2 * LRN_PI;
    while (a < -LRN_PI) a += 2 * LRN_PI;
    return a;
}

float lrn_dist(lrn_vec2_t a, lrn_vec2_t b)
{
    float dx = a.x - b.x, dy = a.y - b.y;
    return sqrtf(dx * dx + dy * dy);
}

static float cos_lat(lrn_geo_t ref) { return cosf((float)ref.lat_e7 * 1e-7f * LRN_PI / 180); }

lrn_vec2_t lrn_geo_to_local(lrn_geo_t ref, lrn_geo_t p)
{
    /* Subtract as integers: a float cannot hold a full latitude precisely. */
    lrn_vec2_t v = { (float)(p.lon_e7 - ref.lon_e7) * M_PER_E7 * cos_lat(ref),
                     (float)(p.lat_e7 - ref.lat_e7) * M_PER_E7 };
    return v;
}

lrn_geo_t lrn_local_to_geo(lrn_geo_t ref, lrn_vec2_t v)
{
    lrn_geo_t g = { ref.lat_e7 + (int32_t)lroundf(v.y / M_PER_E7),
                    ref.lon_e7 + (int32_t)lroundf(v.x / (M_PER_E7 * cos_lat(ref))) };
    return g;
}

void lrn_nav_init(lrn_nav_t *n) { memset(n, 0, sizeof *n); }

void lrn_nav_step(lrn_nav_t *n, float heading, float length, uint32_t now, const lrn_config_t *c)
{
    n->mode = LRN_NAV_STEP;
    n->blocked = n->timed_out = false;
    n->target_heading = lrn_wrap_pi(heading);
    n->length = length;
    n->travelled = 0;
    n->deadline = now + 15000u + (uint32_t)(length / c->speed_mps * 2000);
}

void lrn_nav_goto(lrn_nav_t *n, lrn_vec2_t target, float radius, uint32_t now, const lrn_config_t *c)
{
    n->mode = LRN_NAV_GOTO;
    n->blocked = n->timed_out = false;
    n->target = target;
    n->radius = radius;
    n->travelled = 0;
    n->deadline = now + 20000u + (uint32_t)(lrn_dist(n->est, target) / c->speed_mps * 2500);
}

void lrn_nav_stop(lrn_nav_t *n)
{
    n->mode = LRN_NAV_IDLE;
    n->left_mps = n->right_mps = 0;
}

void lrn_nav_update(lrn_nav_t *n, const lrn_config_t *c, const lrn_nav_input_t *in, uint32_t now, float dt)
{
    if (in->heading_valid) n->heading = in->heading;

    /* Dead reckoning with the speeds commanded in the last period. */
    float v = (n->left_mps + n->right_mps) / 2;
    if (v > 0) {
        n->est.x += v * dt * cosf(n->heading);
        n->est.y += v * dt * sinf(n->heading);
        n->travelled += v * dt;
        n->odometer_m += v * dt;
    }
    if (in->gps_new) {
        if (!n->has_fix || lrn_dist(in->gps, n->est) > 25) n->est = in->gps;
        else {
            n->est.x += 0.1f * (in->gps.x - n->est.x);
            n->est.y += 0.1f * (in->gps.y - n->est.y);
        }
        n->has_fix = true;
        n->fix_ms = now;
    }
    if (n->has_fix && now - n->fix_ms > FIX_MAX_AGE_MS) n->has_fix = false;

    if (n->mode == LRN_NAV_IDLE) { n->left_mps = n->right_mps = 0; return; }
    if (in->obstacle && v > 0) { lrn_nav_stop(n); n->blocked = true; return; }
    if (lrn_time_reached(now, n->deadline) || (n->mode == LRN_NAV_GOTO && !n->has_fix)) {
        lrn_nav_stop(n);
        n->timed_out = true;
        return;
    }
    if (n->mode == LRN_NAV_STEP) {
        if (n->travelled >= n->length) { lrn_nav_stop(n); return; }
    } else {
        if (lrn_dist(n->est, n->target) <= n->radius) { lrn_nav_stop(n); return; }
        n->target_heading = atan2f(n->target.y - n->est.y, n->target.x - n->est.x);
    }

    float err = lrn_wrap_pi(n->target_heading - n->heading);
    float speed = c->speed_mps;
    if (fabsf(err) > 0.45f) { /* turn on the spot first */
        float turn = err > 0 ? 0.6f * speed : -0.6f * speed;
        n->left_mps = -turn;
        n->right_mps = turn;
    } else {
        float k = 0.8f * err;
        n->left_mps = speed * (1 - k);
        n->right_mps = speed * (1 + k);
    }
}
