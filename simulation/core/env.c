#include "env.h"
#include <math.h>
#include <string.h>

#define LAMBDA 0.3448f         /* metres at 869.525 MHz */
#define FREQ_GHZ 0.8695f

uint32_t hash32(uint32_t x)
{
    x ^= x >> 16; x *= 0x7feb352du;
    x ^= x >> 15; x *= 0x846ca68bu;
    return x ^ (x >> 16);
}
float hash01(uint32_t x) { return (float)(hash32(x) >> 8) / 16777216.0f; }

static float gauss_hash(uint32_t x)
{
    float u = hash01(x) * 0.999999f + 5e-7f, v = hash01(x ^ 0x9e3779b9u);
    return sqrtf(-2 * logf(u)) * cosf(2 * LRN_PI * v);
}

/* ---------- shadowing field ---------- */

/* Unit-variance noise, correlated over about one lattice cell. */
static float noise_field(uint32_t seed, float x, float y)
{
    float fx = floorf(x), fy = floorf(y), tx = x - fx, ty = y - fy;
    int ix = (int)fx, iy = (int)fy;
    float sum = 0, norm = 0;
    tx = tx * tx * (3 - 2 * tx);
    ty = ty * ty * (3 - 2 * ty);
    for (int j = 0; j < 2; j++)
        for (int i = 0; i < 2; i++) {
            float w = (i ? tx : 1 - tx) * (j ? ty : 1 - ty);
            uint32_t h = seed ^ hash32((uint32_t)(ix + i) * 73856093u ^ hash32((uint32_t)(iy + j) * 19349663u));
            sum += w * gauss_hash(h);
            norm += w * w;
        }
    return sum / sqrtf(norm);
}

/* ---------- weather ---------- */

static float clamp(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

effects_t env_effects(const env_t *e)
{
    const weather_t *w = &e->w;
    float wet = clamp(w->rain_mmh / 10, 0, 1), snow = clamp(w->snow_mmh / 4, 0, 1);
    effects_t f;
    /* ITU-R P.838-3, 1 GHz row, vertical polarisation: tiny at this frequency. */
    f.rain_db_km = w->rain_mmh > 0 ? 3.08e-5f * powf(w->rain_mmh, 0.8592f) : 0;
    f.wet_antenna_db = 1.5f * wet + 1.0f * snow;            /* assumption */
    f.foliage_factor = 1 + 0.35f * wet + 0.25f * snow;      /* assumption */
    f.temp_db = 0.10f * (w->temp_c - 20);                   /* Boano et al. 2018 */
    f.slip = clamp(0.03f + 0.15f * wet + 0.30f * snow, 0, 0.6f);          /* assumption */
    f.gps_factor = 1 + 0.3f * wet + 0.3f * snow + 0.1f * w->fog;          /* assumption */
    f.battery_factor = w->temp_c < 20 ? clamp(1 - 0.0085f * (20 - w->temp_c), 0.55f, 1) : 1;
    f.coherence_s = 40 / (1 + w->wind_ms);                  /* assumption */
    return f;
}

/* ---------- propagation ---------- */

/* Single knife-edge diffraction loss, ITU-R P.526. h > 0: edge above the ray. */
static float knife(float h, float d1, float d2)
{
    if (d1 < 0.5f) d1 = 0.5f;
    if (d2 < 0.5f) d2 = 0.5f;
    float v = h * sqrtf(2 * (d1 + d2) / (LAMBDA * d1 * d2));
    if (v < -0.78f) return 0;
    float t = v - 0.1f;
    return 6.9f + 20 * log10f(sqrtf(t * t + 1) + t);
}

float env_height(const env_t *e, float x, float y)
{
    float h = 0;
    for (int i = 0; i < e->n_hill; i++) {
        float dx = x - e->hill[i].x, dy = y - e->hill[i].y, r = e->hill[i].radius;
        h += e->hill[i].amp * expf(-(dx * dx + dy * dy) / (2 * r * r));
    }
    return h;
}

/* Length of the segment a-b inside an oriented box. */
static float inside_length(const obstacle_t *o, lrn_vec2_t a, lrn_vec2_t b, float d)
{
    float c = cosf(o->rot), s = sinf(o->rot);
    float ax = (a.x - o->x) * c + (a.y - o->y) * s, ay = -(a.x - o->x) * s + (a.y - o->y) * c;
    float bx = (b.x - o->x) * c + (b.y - o->y) * s, by = -(b.x - o->x) * s + (b.y - o->y) * c;
    float lo = 0, hi = 1, p[2] = { ax, ay }, q[2] = { bx - ax, by - ay }, half[2] = { o->hx, o->hy };
    for (int k = 0; k < 2; k++) {
        if (fabsf(q[k]) < 1e-6f) { if (fabsf(p[k]) > half[k]) return 0; continue; }
        float t0 = (-half[k] - p[k]) / q[k], t1 = (half[k] - p[k]) / q[k];
        if (t0 > t1) { float t = t0; t0 = t1; t1 = t; }
        if (t0 > lo) lo = t0;
        if (t1 < hi) hi = t1;
        if (lo >= hi) return 0;
    }
    return (hi - lo) * d;
}

/* A solid box lets power pass through, over the top and around both sides.
 * The four contributions add up; the strongest one dominates. */
static float box_loss(const env_t *e, const obstacle_t *o, lrn_vec2_t a, lrn_vec2_t b,
                      float d, float za, float zb, bool *blocks)
{
    float ux = (b.x - a.x) / d, uy = (b.y - a.y) / d;
    float rx = o->x - a.x, ry = o->y - a.y;
    float along = rx * ux + ry * uy, reach = o->hx + o->hy;
    if (along < -reach || along > d + reach) return 0;
    float across = -rx * uy + ry * ux;
    float d1 = clamp(along, 0.5f, d - 0.5f), d2 = d - d1;
    float fresnel = sqrtf(LAMBDA * d1 * d2 / d);
    if (fabsf(across) > reach + fresnel) return 0;

    /* Only corners between the two antennas can shade the path. */
    float c = cosf(o->rot), s = sinf(o->rot), smin = 1e9f, smax = -1e9f;
    int between = 0;
    for (int k = 0; k < 4; k++) {
        float lx = (k & 1 ? 1.0f : -1.0f) * o->hx, ly = (k & 2 ? 1.0f : -1.0f) * o->hy;
        float px = rx + lx * c - ly * s, py = ry + lx * s + ly * c;
        float t = px * ux + py * uy, side = -px * uy + py * ux;
        if (t > 0 && t < d) between++;
        if (side < smin) smin = side;
        if (side > smax) smax = side;
    }
    if (!between) return 0;
    if (smin >= 0 || smax <= 0) { /* the ray passes beside the box */
        float gap = fminf(fabsf(smin), fabsf(smax));
        float top = env_height(e, o->x, o->y) + o->h, ray = za + (zb - za) * d1 / d;
        return top > ray ? knife(-gap, d1, d2) : 0;
    }
    float inside = inside_length(o, a, b, d);
    if (inside <= 0) return 0;
    *blocks = true;
    float through;
    switch (o->kind) { /* penetration: outer walls plus the interior */
    case OB_RUBBLE: through = 8 + 1.2f * inside; break;
    case OB_TRUCK: through = 40; break; /* metal */
    case OB_WALL: through = 12; break;
    default: through = 20 + 0.6f * inside; break;
    }
    float top = env_height(e, o->x, o->y) + o->h - (za + (zb - za) * d1 / d);
    float p = powf(10, -through / 10) + powf(10, -knife(smax, d1, d2) / 10) +
              powf(10, -knife(-smin, d1, d2) / 10) + powf(10, -knife(top, d1, d2) / 10);
    float l = -10 * log10f(p);
    return l > 0 ? l : 0;
}

void env_budget(const env_t *e, int id_a, lrn_vec2_t a, int id_b, lrn_vec2_t b, budget_t *o)
{
    memset(o, 0, sizeof *o);
    if (id_a > id_b) { int t = id_a; lrn_vec2_t v = a; id_a = id_b; id_b = t; a = b; b = v; }
    float dx = b.x - a.x, dy = b.y - a.y;
    float d = sqrtf(dx * dx + dy * dy);
    if (d < 1) d = 1;
    effects_t f = env_effects(e);
    o->distance = d;

    /* Free space near the vehicle, plane earth beyond the breakpoint. h0 is the
     * minimum effective height over soil for vertical polarisation (Bullington). */
    float h0 = 0.22f, h2 = e->antenna_m * e->antenna_m + h0 * h0;
    float free_space = 20 * log10f(4 * LRN_PI * d / LAMBDA);
    float plane = 40 * log10f(d) - 20 * log10f(h2);
    o->path = plane > free_space ? plane : free_space;

    float za = env_height(e, a.x, a.y) + e->antenna_m, zb = env_height(e, b.x, b.y) + e->antenna_m;
    if (e->n_hill) {
        float worst = 0;
        for (int i = 1; i < 24; i++) {
            float t = (float)i / 24;
            float ground = env_height(e, a.x + dx * t, a.y + dy * t);
            float above = ground - (za + (zb - za) * t);
            /* The flat-ground part is already inside the plane-earth loss. */
            float l = knife(above, t * d, (1 - t) * d) - knife(-e->antenna_m, t * d, (1 - t) * d);
            if (l > worst) worst = l;
        }
        o->terrain = worst;
    }

    float biggest = 0, sum = 0, leaves = 0;
    bool blocks = false;
    for (int i = 0; i < e->n_ob; i++) {
        const obstacle_t *q = &e->ob[i];
        if (q->kind == OB_FOREST) { leaves += inside_length(q, a, b, d); continue; }
        float l = box_loss(e, q, a, b, d, za, zb, &blocks);
        sum += l;
        if (l > biggest) biggest = l;
    }
    /* Consecutive obstacles do not add linearly. */
    o->obstacles = fminf(biggest + 0.35f * (sum - biggest), 45);
    if (leaves > 0) { /* Weissberger, valid to 400 m of foliage */
        float g = powf(FREQ_GHZ, 0.284f), m = leaves > 400 ? 400 : leaves;
        o->foliage = (m <= 14 ? 0.45f * g * m : 1.33f * g * powf(m, 0.588f)) * f.foliage_factor;
    }
    o->clutter = e->map == MAP_CITY ? 5 * d / 1000 : 0;
    o->weather = f.rain_db_km * d / 1000 + f.wet_antenna_db + f.temp_db;

    /* Each end contributes half of the shadowing variance, so a vehicle that
     * drives changes only its own half. */
    float c = e->shadow_corr_m;
    uint32_t pair = hash32(e->seed * 31u + (uint32_t)(id_a * 8 + id_b));
    o->shadow = e->shadow_sigma * 0.7071f *
                (noise_field(pair, a.x / c, a.y / c) + noise_field(pair ^ 0x5bd1e995u, b.x / c, b.y / c));

    /* 2 dBi antennas, 1 dB pigtail loss at each end; noise figure 6 dB. */
    o->rx_dbm = e->tx_dbm + 2 * (2.0f - 1.0f) - o->path - o->terrain - o->obstacles - o->foliage -
                o->clutter - o->weather + o->shadow;
    o->noise_dbm = -174 + 53.98f + 6 + (e->map == MAP_CITY ? 2 : 0);
    o->snr = o->rx_dbm - o->noise_dbm;
    o->los = !blocks && leaves <= 0 && o->terrain < 6;
}

/* ---------- map ---------- */

static float rnd(env_t *e, uint32_t *k, float lo, float hi)
{
    return lo + (hi - lo) * hash01(hash32(e->seed) + (*k)++ * 2654435761u);
}

static void put(env_t *e, int kind, float x, float y, float hx, float hy, float h, float rot)
{
    if (e->n_ob >= MAX_OB) return;
    obstacle_t o = { x, y, hx, hy, h, rot, kind, false };
    e->ob[e->n_ob++] = o;
}

static void make_city(env_t *e, uint32_t *k)
{
    e->half_w = 700; e->half_h = 400;
    const float pitch = 88;
    for (int i = -7; i <= 7; i++)
        for (int j = -4; j <= 3; j++) {
            float x = (float)i * pitch, y = ((float)j + 0.5f) * pitch, r = rnd(e, k, 0, 1);
            if (fabsf(x) > 660 || fabsf(y) > 380) continue;
            if (r < 0.13f) continue;                              /* empty lot */
            if (r < 0.21f) { put(e, OB_FOREST, x, y, 30, 28, 8, 0); continue; } /* park */
            float rubble = rnd(e, k, 0, 1);
            if (r < 0.60f) { /* two buildings on the block */
                for (int s = -1; s <= 1; s += 2) {
                    float hx = rnd(e, k, 9, 14), hy = rnd(e, k, 14, 28);
                    bool down = rnd(e, k, 0, 1) < 0.22f;
                    put(e, down ? OB_RUBBLE : OB_BUILDING, x + (float)s * 18, y + rnd(e, k, -5, 5), hx, hy,
                        down ? rnd(e, k, 2, 5) : rnd(e, k, 7, 24), rnd(e, k, -0.06f, 0.06f));
                }
            } else {
                bool down = rubble < 0.2f;
                put(e, down ? OB_RUBBLE : OB_BUILDING, x, y, rnd(e, k, 18, 32), rnd(e, k, 16, 30),
                    down ? rnd(e, k, 3, 7) : rnd(e, k, 9, 32), rnd(e, k, -0.06f, 0.06f));
            }
        }
}

static void make_forest(env_t *e, uint32_t *k)
{
    e->half_w = 800; e->half_h = 450;
    for (int i = 0; i < 7; i++) {
        hill_t h = { rnd(e, k, -700, 700), rnd(e, k, -400, 400), rnd(e, k, 4, 15), rnd(e, k, 110, 230) };
        e->hill[e->n_hill++] = h;
    }
    for (int i = 0; i < 26; i++)
        put(e, OB_FOREST, rnd(e, k, -720, 720), rnd(e, k, -400, 400), rnd(e, k, 14, 48), rnd(e, k, 14, 44),
            rnd(e, k, 7, 13), rnd(e, k, 0, 3.1f));
    for (int i = 0; i < 9; i++) /* rocks and huts */
        put(e, OB_RUBBLE, rnd(e, k, -650, 650), rnd(e, k, -360, 360), rnd(e, k, 3, 8), rnd(e, k, 3, 8),
            rnd(e, k, 2, 5), rnd(e, k, 0, 3.1f));
}

static void make_field(env_t *e, uint32_t *k)
{
    e->half_w = 1300; e->half_h = 700;
    for (int i = 0; i < 9; i++)
        put(e, OB_BUILDING, rnd(e, k, -900, 900), rnd(e, k, -450, 450), rnd(e, k, 12, 35), rnd(e, k, 8, 18),
            rnd(e, k, 4, 10), rnd(e, k, 0, 3.1f));
    for (int i = 0; i < 6; i++)
        put(e, OB_FOREST, rnd(e, k, -1000, 1000), rnd(e, k, -500, 500), rnd(e, k, 15, 50), rnd(e, k, 15, 40), 9,
            rnd(e, k, 0, 3.1f));
}

/* Keeps a circle around a deployment site free of solid obstacles. */
static void clear_site(env_t *e, float x, float y, float r)
{
    for (int i = 0; i < e->n_ob; i++) {
        obstacle_t *o = &e->ob[i];
        float reach = sqrtf(o->hx * o->hx + o->hy * o->hy);
        float dx = o->x - x, dy = o->y - y;
        if (sqrtf(dx * dx + dy * dy) < reach + r) e->ob[i--] = e->ob[--e->n_ob];
    }
}

static float worst_snr(const env_t *e, lrn_vec2_t p)
{
    budget_t a, b;
    env_budget(e, 1, e->ev1, 2, p, &a);
    env_budget(e, 2, p, 3, e->ev3, &b);
    return a.snr < b.snr ? a.snr : b.snr;
}

/* The operator walks outward from the middle and stops at the first place where
 * both links are clearly GOOD (3 dB above the GOOD limit at SF11). */
static float deploy_relay(env_t *e)
{
    lrn_vec2_t mid = { (e->ev1.x + e->ev3.x) / 2, (e->ev1.y + e->ev3.y) / 2 };
    float best = -1e9f;
    for (int ring = 0; ring < 14; ring++)
        for (int k = 0; k < (ring ? 12 : 1); k++) {
            float t = (float)k * LRN_PI / 6 + (float)ring * 0.3f;
            lrn_vec2_t p = { mid.x + (float)ring * 14 * cosf(t), mid.y + (float)ring * 14 * sinf(t) };
            if (env_blocked(e, p.x, p.y, 3) || env_in_forest(e, p.x, p.y)) continue;
            float s = worst_snr(e, p);
            if (s > best) { best = s; e->rv2 = p; }
            if (s > -10.5f + 3) return s;
        }
    return best;
}

void env_init(env_t *e, int map, uint32_t seed)
{
    /* Try seeds until the site fits the project's assumption: no usable direct
     * link between the end vehicles (architecture 2.1), but a relay can help. */
    for (int attempt = 0; attempt < 60; attempt++) {
        memset(e, 0, sizeof *e);
        e->map = map;
        e->seed = seed + (uint32_t)attempt * 7919u;
        e->w.temp_c = 20;
        e->w.wind_ms = 1;
        e->antenna_m = 0.5f;
        e->tx_dbm = 22;
        e->shadow_sigma = map == MAP_FIELD ? 3 : 5;
        e->shadow_corr_m = 15;
        e->version = 1;
        uint32_t k = 1;
        float reach = 0;
        if (map == MAP_CITY) { make_city(e, &k); reach = 572; }
        else if (map == MAP_FOREST) { make_forest(e, &k); reach = 650; }
        else { make_field(e, &k); reach = 1150; }
        /* In the city the sites are street crossings on two different streets,
         * otherwise the street itself would be a free line of sight. */
        float side = rnd(e, &k, 0, 1) < 0.5f ? 88.0f : -88.0f;
        e->ev1.x = -reach; e->ev1.y = map == MAP_CITY ? side : rnd(e, &k, -120, 120);
        e->ev3.x = reach;  e->ev3.y = map == MAP_CITY ? -side : rnd(e, &k, -120, 120);
        clear_site(e, e->ev1.x, e->ev1.y, 6);
        clear_site(e, e->ev3.x, e->ev3.y, 6);
        float s = deploy_relay(e);
        budget_t direct;
        env_budget(e, 1, e->ev1, 3, e->ev3, &direct);
        if (s > -9 && (map == MAP_FIELD || direct.snr < -20)) return;
    }
}

int env_add(env_t *e, int kind, float x, float y, float rot)
{
    static const float SIZE[][3] = { {16, 10, 12}, {9, 7, 3}, {22, 18, 9}, {6, 1.3f, 3.8f}, {14, 0.4f, 3} };
    if (e->n_ob >= MAX_OB || kind < 0 || kind > OB_WALL) return -1;
    put(e, kind, x, y, SIZE[kind][0], SIZE[kind][1], SIZE[kind][2], rot);
    e->ob[e->n_ob - 1].user = true;
    e->version++;
    return e->n_ob - 1;
}

static bool within(const obstacle_t *o, float x, float y, float margin)
{
    float c = cosf(o->rot), s = sinf(o->rot), dx = x - o->x, dy = y - o->y;
    return fabsf(dx * c + dy * s) < o->hx + margin && fabsf(-dx * s + dy * c) < o->hy + margin;
}

bool env_remove_at(env_t *e, float x, float y)
{
    for (int i = e->n_ob - 1; i >= 0; i--)
        if (within(&e->ob[i], x, y, 2)) {
            e->ob[i] = e->ob[--e->n_ob];
            e->version++;
            return true;
        }
    return false;
}

bool env_blocked(const env_t *e, float x, float y, float clearance)
{
    if (fabsf(x) > e->half_w - 5 || fabsf(y) > e->half_h - 5) return true;
    for (int i = 0; i < e->n_ob; i++)
        if (e->ob[i].kind != OB_FOREST && within(&e->ob[i], x, y, clearance)) return true;
    return false;
}

bool env_in_forest(const env_t *e, float x, float y)
{
    for (int i = 0; i < e->n_ob; i++)
        if (e->ob[i].kind == OB_FOREST && within(&e->ob[i], x, y, 0)) return true;
    return false;
}
