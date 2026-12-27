/* Functions the browser page calls. Three fleets run side by side in the same
 * environment and differ only in the strategy of RV2. */
#include <math.h>
#include <string.h>
#include "scenario.h"

#define API(name) __attribute__((export_name(#name))) name
#define FLEETS 3

void *memcpy(void *d, const void *s, size_t n) { char *a = d; const char *b = s; while (n--) *a++ = *b++; return d; }
void *memset(void *d, int v, size_t n) { char *a = d; while (n--) *a++ = (char)v; return d; }
int memcmp(const void *x, const void *y, size_t n)
{
    const unsigned char *a = x, *b = y;
    for (; n--; a++, b++) if (*a != *b) return *a - *b;
    return 0;
}
int strcmp(const char *a, const char *b) { while (*a && *a == *b) { a++; b++; } return *(const unsigned char *)a - *(const unsigned char *)b; }

static env_t E;
static sim_t S[FLEETS];
static lrn_config_t C;
static float out[256];
static char text[LRN_MAX_PAYLOAD + 8];

void API(reset)(int map, uint32_t seed)
{
    if (C.sf == 0) lrn_config_defaults(&C);
    env_init(&E, map, seed);
    for (int k = 0; k < FLEETS; k++) {
        lrn_config_t c = C;
        c.strategy = k;
        sim_init(&S[k], &E, &c, seed);
    }
}
int API(set_param)(float value)
{
    text[23] = 0;
    if (C.sf == 0) lrn_config_defaults(&C);
    bool ok = lrn_config_set(&C, text, value);
    for (int k = 0; ok && k < FLEETS; k++)
        for (int i = 1; i < 4; i++) lrn_config_set(&S[k].v[i].cfg, text, value);
    E.version++;
    return ok;
}
void API(step)(uint32_t ms) { for (int k = 0; k < FLEETS; k++) sim_step(&S[k], ms); }
void API(weather)(float temp, float rain, float snow, float wind, float fog)
{
    weather_t w = { temp, rain, snow, wind, fog };
    E.w = w;
    E.version++;
}
void API(radio_setup)(float antenna_m, float tx_dbm) { E.antenna_m = antenna_m; E.tx_dbm = tx_dbm; E.version++; }
void API(traffic)(uint32_t every_ms)
{
    for (int k = 0; k < FLEETS; k++) { S[k].chat_every_ms = every_ms; S[k].next_chat = S[k].now + every_ms; }
}

int API(add)(int kind, float x, float y, float rot) { return env_add(&E, kind, x, y, rot); }
int API(truck)(int fleet, int toward, float gap)
{
    lrn_vec2_t p = { S[fleet].body[2].x, S[fleet].body[2].y }, q = { S[fleet].body[toward].x, S[fleet].body[toward].y };
    return scenario_truck(&E, p, q, gap);
}
int API(remove_at)(float x, float y) { return env_remove_at(&E, x, y); }
int API(blocked)(float x, float y) { return env_blocked(&E, x, y, 0.4f); }
float API(height)(float x, float y) { return env_height(&E, x, y); }

void API(place)(int id, float x, float y) { for (int k = 0; k < FLEETS; k++) sim_place(&S[k], id, x, y); }
void API(power)(int id, int on) { for (int k = 0; k < FLEETS; k++) sim_power(&S[k], id, on); }
void API(command)(int target, int cmd, float x, float y) { for (int k = 0; k < FLEETS; k++) sim_command(&S[k], target, cmd, x, y); }
void API(charge)(int id, float soc) { for (int k = 0; k < FLEETS; k++) S[k].body[id].soc = soc; }
char *API(text_buffer)(void) { return text; }
/* Sends the UTF-8 text in text_buffer. Returns the message ID in `fleet`. */
int API(chat)(int from, int len, int fleet)
{
    int id = -1;
    for (int k = 0; k < FLEETS; k++) {
        int r = sim_chat(&S[k], from, text, (size_t)len);
        if (k == fleet) id = r;
    }
    return id;
}

/* Layout is mirrored in web/app.js (readFleet). */
/* The link calculation keeps a cache that is renewed after 0.15 m of driving. The page must
 * not renew it, or the result would depend on how often the screen is drawn. */
typedef struct { uint32_t version; lrn_vec2_t at[4]; budget_t link[4][4]; } cache_t;
_Static_assert(sizeof(((sim_t *)0)->link) == sizeof(((cache_t *)0)->link) && sizeof(((sim_t *)0)->link_at) == sizeof(((cache_t *)0)->at), "cache size");
static cache_t saved;
static void cache_save(const sim_t *s) { saved.version = s->link_version; memcpy(saved.at, s->link_at, sizeof saved.at); memcpy(saved.link, s->link, sizeof saved.link); }
static void cache_restore(sim_t *s) { s->link_version = saved.version; memcpy(s->link_at, saved.at, sizeof saved.at); memcpy(s->link, saved.link, sizeof saved.link); }

float *API(snapshot)(int fleet)
{
    sim_t *s = &S[fleet];
    cache_save(s);
    float *o = out;
    *o++ = (float)s->now / 1000;
    for (int i = 1; i < 4; i++) {
        const lrn_vehicle_t *v = &s->v[i];
        const body_t *b = &s->body[i];
        *o++ = b->x; *o++ = b->y; *o++ = b->heading;
        *o++ = (float)(v->nav.mode != LRN_NAV_IDLE); *o++ = (float)v->pos.state;
        *o++ = b->soc; *o++ = b->volts; *o++ = (float)b->powered; *o++ = b->odometer;
        *o++ = (float)lrn_duty_used(&s->v[i].proto.duty, s->now) / 1000;
        *o++ = v->nav.est.x; *o++ = v->nav.est.y; *o++ = (float)v->nav.has_fix;
        *o++ = (float)v->batt; *o++ = b->on_s >= 60 ? b->energy_wh * 3600 / b->on_s : 0; /* mean W */ 
        /* Seconds until RV2 may search again, while a link is not good. */
        const lrn_position_t *q = &v->pos;
        bool wants = i == LRN_RV2 && v->cfg.strategy != LRN_STRAT_FIXED && q->state == LRN_ST_HOLD &&
                     (v->link[0].state > LRN_LINK_GOOD || v->link[1].state > LRN_LINK_GOOD);
        *o++ = wants && !lrn_time_reached(s->now, q->cooldown_until) ? (float)(q->cooldown_until - s->now) / 1000 : 0;
    }
    static const int PAIR[3][2] = { {1, 2}, {2, 3}, {1, 3} };
    float floor_db = lrn_snr_floor(C.sf);
    for (int k = 0; k < 3; k++) {
        const budget_t *l = sim_link(s, PAIR[k][0], PAIR[k][1]);
        bool on = s->body[PAIR[k][0]].powered && s->body[PAIR[k][1]].powered;
        *o++ = l->snr; *o++ = l->rx_dbm; *o++ = (float)l->los;
        *o++ = on ? sim_packet_success(l->snr, C.sf) : 0;
        const lrn_link_t *m = &s->v[2].link[k < 2 ? k : 0];
        *o++ = k < 2 ? lrn_link_snr(m) : 0; *o++ = k < 2 ? lrn_link_rssi(m) : 0;
        *o++ = k < 2 ? (float)m->state : 0; *o++ = l->snr - floor_db;
    }
    const metrics_t *m = &s->m;
    *o++ = (float)m->sent; *o++ = (float)m->done; *o++ = (float)m->delivered; *o++ = (float)m->direct_ok;
    *o++ = m->latency_n ? (float)(m->latency_sum / m->latency_n) : 0;
    *o++ = m->t_total ? (float)m->t_connected / (float)m->t_total : 1;
    *o++ = m->t_total ? (float)m->t_degraded / (float)m->t_total : 0;
    *o++ = (float)m->repairs; *o++ = (float)m->repairs_120; *o++ = m->repair_max;
    *o++ = sim_lambda2(s);
    *o++ = s->v[2].pos.good.x; *o++ = s->v[2].pos.good.y; *o++ = (float)s->v[2].pos.has_good;
    *o++ = floor_db;
    *o++ = s->degraded ? (float)(s->now - s->degraded_since) / 1000 : 0;
    cache_restore(s);
    return out;
}
float *API(link_budget)(int fleet, int a, int b)
{
    cache_save(&S[fleet]);
    static budget_t now;
    now = *sim_link(&S[fleet], a, b);
    cache_restore(&S[fleet]);
    const budget_t *l = &now;
    memcpy(out, l, 11 * sizeof(float));
    return out;
}
float *API(weather_effects)(void)
{
    effects_t f = env_effects(&E);
    memcpy(out, &f, sizeof f);
    return out;
}
float *API(site)(void)
{
    out[0] = E.half_w; out[1] = E.half_h; out[2] = (float)E.n_ob;
    out[3] = E.antenna_m; out[4] = E.tx_dbm; out[5] = (float)E.n_hill;
    return out;
}
float *API(obstacle)(int i)
{
    const obstacle_t *o = &E.ob[i];
    out[0] = o->x; out[1] = o->y; out[2] = o->hx; out[3] = o->hy; out[4] = o->h; out[5] = o->rot;
    out[6] = (float)o->kind; out[7] = (float)o->user;
    return out;
}
/* Margin of the weaker link if RV2 stood at each of nx points of one row. */
float *API(heat_row)(int fleet, float x0, float dx, float y, int nx)
{
    static float row[256];
    const sim_t *s = &S[fleet];
    lrn_vec2_t a = { s->body[1].x, s->body[1].y }, b = { s->body[3].x, s->body[3].y };
    for (int i = 0; i < nx && i < 256; i++) {
        lrn_vec2_t p = { x0 + dx * (float)i, y };
        budget_t u, v;
        env_budget(&E, 1, a, 2, p, &u);
        env_budget(&E, 2, p, 3, b, &v);
        row[i] = (u.snr < v.snr ? u.snr : v.snr) - lrn_snr_floor(C.sf);
    }
    return row;
}

uint32_t API(event_count)(int fleet) { return S[fleet].n_event; }
sim_event_t *API(event_at)(int fleet, uint32_t n) { return &S[fleet].event[n % SIM_EVENTS]; }
uint32_t API(air_count)(int fleet) { return S[fleet].n_air; }
sim_air_t *API(air_at)(int fleet, uint32_t n) { return &S[fleet].airlog[n % SIM_AIR_LOG]; }
uint32_t API(msg_count)(int fleet) { return S[fleet].n_msg; }
msg_t *API(msg_at)(int fleet, uint32_t n) { return &S[fleet].msg[n % SIM_MSGS]; }
