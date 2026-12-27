#include "sim.h"
#include "lrn_graph.h"
#include <math.h>
#include <string.h>

#define TRACK_M 0.15f          /* distance between the wheels */

static const lrn_geo_t REF = { 390000000, 320000000 }; /* example position of the design document */
static const uint8_t KEY[16] = { 's','i','m','-','o','n','l','y','-','k','e','y','-','0','0','1' };

lrn_geo_t sim_geo(float x, float y) { lrn_vec2_t v = { x, y }; return lrn_local_to_geo(REF, v); }

/* ---------- random numbers ---------- */

static uint32_t next32(uint32_t *s) { *s = *s * 1664525u + 1013904223u; return hash32(*s); }
static float uniform(uint32_t *s) { return (float)(next32(s) >> 8) / 16777216.0f; }
static float gauss(uint32_t *s)
{
    float u = uniform(s) * 0.999999f + 5e-7f, v = uniform(s);
    return sqrtf(-2 * logf(u)) * cosf(2 * LRN_PI * v);
}

/* ---------- links ---------- */

const budget_t *sim_link(sim_t *s, int a, int b)
{
    if (a > b) { int t = a; a = b; b = t; }
    if (s->link_version != s->env->version) {
        s->link_version = s->env->version;
        for (int i = 1; i < 4; i++) s->link_at[i].x = 1e9f;
    }
    for (int i = 1; i < 4; i++) {
        lrn_vec2_t p = { s->body[i].x, s->body[i].y };
        if (lrn_dist(p, s->link_at[i]) < 0.15f) continue;
        s->link_at[i] = p;
        for (int j = 1; j < 4; j++) {
            if (j == i) continue;
            lrn_vec2_t q = { s->body[j].x, s->body[j].y };
            env_budget(s->env, i, p, j, q, &s->link[i < j ? i : j][i < j ? j : i]);
        }
    }
    return &s->link[a][b];
}

/* Rician fading: one steady component plus scattered waves. dB. */
static float fading_db(sim_t *s, int a, int b)
{
    if (a > b) { int t = a; a = b; b = t; }
    const budget_t *l = sim_link(s, a, b);
    float k = l->los ? 10.0f : 3.0f; /* power ratio steady : scattered */
    float sc = sqrtf(1 / (2 * (k + 1)));
    float re = sqrtf(k / (k + 1)) + sc * s->fade_i[a][b], im = sc * s->fade_q[a][b];
    return 10 * log10f(re * re + im * im + 1e-6f);
}

static void update_fading(sim_t *s, float dt)
{
    float tau = env_effects(s->env).coherence_s, moved[4] = {0};
    for (int i = 1; i < 4; i++) {
        lrn_vec2_t p = { s->body[i].x, s->body[i].y };
        moved[i] = lrn_dist(p, s->fade_at[i]);
        s->fade_at[i] = p;
    }
    for (int a = 1; a < 4; a++)
        for (int b = a + 1; b < 4; b++) {
            /* The pattern changes with time and with every half wavelength driven. */
            float rho = expf(-dt / tau - (moved[a] + moved[b]) / 0.17f), g = sqrtf(1 - rho * rho);
            s->fade_i[a][b] = rho * s->fade_i[a][b] + g * gauss(&s->rng);
            s->fade_q[a][b] = rho * s->fade_q[a][b] + g * gauss(&s->rng);
        }
}

float sim_packet_success(float snr, int sf)
{
    return 1 / (1 + expf(-(snr - lrn_snr_floor(sf)) / 0.5f));
}

float sim_lambda2(sim_t *s)
{
    float w[3];
    int n = 0;
    for (int a = 1; a < 4; a++)
        for (int b = a + 1; b < 4; b++) {
            float p = s->body[a].powered && s->body[b].powered ?
                      sim_packet_success(sim_link(s, a, b)->snr, s->v[1].cfg.sf) : 0;
            w[n++] = p < 0.1f ? 0 : p;
        }
    return lrn_lambda2(w[0], w[1], w[2]);
}

/* ---------- hardware layer seen by the firmware ---------- */

/* The vehicle's index in the array gives its sim_t. */
typedef struct { sim_t *s; int id; } who_t;
static who_t who(void *user)
{
    lrn_vehicle_t *v = user;
    who_t w = { NULL, v->id };
    w.s = (sim_t *)(void *)((char *)(v - v->id) - offsetof(sim_t, v));
    return w;
}

static bool hal_transmit(void *user, const uint8_t *f, size_t len)
{
    who_t w = who(user);
    sim_t *s = w.s;
    memcpy(s->air[w.id].f, f, len);
    s->air[w.id].len = len;
    s->air[w.id].on = true;
    s->air[w.id].t0 = s->now;
    s->air[w.id].t1 = s->now + lrn_airtime_us(&s->v[w.id].cfg, len) / 1000;
    s->air[w.id].log = (int)(s->n_air % SIM_AIR_LOG);
    sim_air_t *a = &s->airlog[s->n_air++ % SIM_AIR_LOG];
    memset(a, 0, sizeof *a);
    a->t0 = s->now; a->t1 = s->air[w.id].t1;
    a->src = w.id; a->type = f[0] & 15; a->hops = f[5] >> 4; a->len = (int)len;
    a->origin = f[1]; a->dest = f[2];
    return true;
}

static bool hal_busy(void *user)
{
    who_t w = who(user);
    for (int i = 1; i < 4; i++)
        if (i != w.id && w.s->air[i].on && sim_link(w.s, i, w.id)->snr > lrn_snr_floor(w.s->v[w.id].cfg.sf)) return true;
    return false;
}

static uint32_t hal_random(void *user) { who_t w = who(user); return next32(&w.s->body[w.id].rng); }

static msg_t *find_msg(sim_t *s, int src, uint16_t id)
{
    for (uint32_t k = 0; k < SIM_MSGS && k < s->n_msg; k++) {
        msg_t *m = &s->msg[(s->n_msg - 1 - k) % SIM_MSGS];
        if (m->src == src && m->id == id) return m;
    }
    return NULL;
}

static void hal_event(void *user, lrn_event_t e, int32_t a, int32_t b, const void *d, size_t n)
{
    who_t w = who(user);
    sim_t *s = w.s;
    msg_t *m;
    if (e == LRN_EV_CHAT_RECEIVED && (m = find_msg(s, b, (uint16_t)a)) != NULL && m->latency < 0) {
        m->latency = (float)(s->now - m->t) / 1000;
        s->m.received++;
        s->m.latency_n++;
        s->m.latency_sum += m->latency;
        if (m->latency > 10) s->m.latency_over_10s++;
    }
    if ((e == LRN_EV_CHAT_DELIVERED || e == LRN_EV_CHAT_FAILED) && (m = find_msg(s, w.id, (uint16_t)a)) != NULL) {
        m->state = e == LRN_EV_CHAT_DELIVERED ? 2 : 3;
        s->m.done++;
        /* An ACK can be lost although the message arrived: count arrival (PDR). */
        if (m->latency >= 0) s->m.delivered++;
    }
    sim_event_t *ev = &s->event[s->n_event++ % SIM_EVENTS];
    ev->t = s->now; ev->node = w.id; ev->type = e; ev->a = a; ev->b = b;
    ev->len = d && n <= LRN_MAX_PAYLOAD ? (int)n : 0;
    if (ev->len) memcpy(ev->text, d, n);
    ev->text[ev->len] = 0;
}

/* ---------- radio medium ---------- */

static void finish(sim_t *s, int i)
{
    s->air[i].on = false;
    sim_air_t *log = &s->airlog[s->air[i].log];
    bool mine = log->src == i && log->t0 == s->air[i].t0;
    int sf = s->v[i].cfg.sf;
    for (int r = 1; r < 4; r++) {
        if (r == i || !s->body[r].powered || !s->body[i].powered) continue;
        float fade = fading_db(s, i, r), snr = sim_link(s, i, r)->snr + fade;
        float rx = sim_link(s, i, r)->rx_dbm + fade;
        rx_result_t res = RX_OK;
        for (int o = 1; o < 4; o++) { /* anything that overlapped this packet */
            if (o == i || s->air[o].t1 <= s->air[i].t0 || s->air[o].t0 >= s->air[i].t1 || s->air[o].t1 == 0) continue;
            if (o == r) res = RX_BUSY; /* half duplex */
            else if (res == RX_OK && sim_link(s, o, r)->rx_dbm + fading_db(s, o, r) > rx - 6 &&
                     sim_link(s, o, r)->snr > lrn_snr_floor(sf) - 6) res = RX_COLLISION;
        }
        uint32_t h = hash32(s->env->seed ^ hash32(s->air[i].t0 * 16u + (uint32_t)(i * 4 + r)));
        if (res == RX_OK && hash01(h) > sim_packet_success(snr, sf)) res = RX_WEAK;
        if (mine) { log->result[r] = res; log->snr[r] = snr; }
        if (res != RX_OK) continue;
        /* What the SX1262 reports: quarter-dB steps, saturating near +10 dB. */
        float rep = snr + 0.7f * gauss(&s->rng);
        if (rep > 10) rep = 10 + 0.1f * (rep - 10);
        rep = roundf(rep * 4) / 4;
        float noise = sim_link(s, i, r)->noise_dbm;
        float rssi = 10 * log10f(powf(10, rx / 10) + powf(10, noise / 10));
        lrn_vehicle_rx(&s->v[r], s->air[i].f, s->air[i].len, roundf(rssi * 2) / 2, rep, s->now);
    }
    if (s->body[i].powered) lrn_vehicle_tx_done(&s->v[i], s->now);
}

/* ---------- vehicle body and sensors ---------- */

static float pack_voltage(float soc, float load_w)
{
    static const float V[] = { 6.0f, 6.7f, 7.0f, 7.15f, 7.25f, 7.35f, 7.5f, 7.7f, 7.9f, 8.1f, 8.35f };
    float p = soc * 10;
    if (p < 0) p = 0;
    if (p > 9.999f) p = 9.999f;
    int i = (int)p;
    return V[i] + (V[i + 1] - V[i]) * (p - (float)i) - 0.012f * load_w;
}

static void move_body(sim_t *s, int i, float dt)
{
    body_t *b = &s->body[i];
    lrn_vehicle_t *v = &s->v[i];
    effects_t fx = env_effects(s->env);
    float l = 0, r = 0;
    if (b->powered && lrn_vehicle_motors_enabled(v)) { l = v->nav.left_mps; r = v->nav.right_mps; }
    float grip = (1 - fx.slip) * (env_in_forest(s->env, b->x, b->y) ? 0.8f : 1);
    b->heading = lrn_wrap_pi(b->heading + (r - l) / TRACK_M * grip * dt);
    float d = (l + r) / 2 * grip * dt;
    float nx = b->x + d * cosf(b->heading), ny = b->y + d * sinf(b->heading);
    if (d != 0 && !env_blocked(s->env, nx, ny, 0.2f)) { b->x = nx; b->y = ny; b->odometer += fabsf(d); }

    float drive = l != 0 || r != 0 ? s->motor_w : 0;
    float load = (i == LRN_RV2 ? 0.65f : 1.0f) + drive + (s->air[i].on ? 0.45f : 0);
    if (b->powered) b->on_s += dt;
    else load = 0;
    b->energy_wh += load * dt / 3600;
    b->drive_wh += drive * dt / 3600;
    b->soc -= load * dt / 3600 / (PACK_WH * fx.battery_factor);
    if (b->soc < 0) b->soc = 0;
    b->volts = pack_voltage(b->soc, load);
    if (b->soc <= 0 && b->powered) sim_power(s, i, false); /* the BMS disconnects the empty pack */
}

static void sense(sim_t *s, int i, lrn_sensors_t *o)
{
    body_t *b = &s->body[i];
    memset(o, 0, sizeof *o);
    o->batt_v = b->volts;
    /* Heading sensor: slowly drifting error of a few degrees (HR-16: <= 5). */
    b->heading_bias = 0.999f * b->heading_bias + 0.0016f * gauss(&b->rng);
    o->heading_valid = true;
    o->heading = lrn_wrap_pi(b->heading + b->heading_bias);
    if (s->now % 1000 == 0) { /* GPS: correlated error, about 5 m in total */
        float sigma = 2.5f * env_effects(s->env).gps_factor, rho = 0.983f, g = sigma * sqrtf(1 - rho * rho);
        b->gx = rho * b->gx + g * gauss(&b->rng);
        b->gy = rho * b->gy + g * gauss(&b->rng);
        o->gps_new = true;
        o->gps = sim_geo(b->x + b->gx, b->y + b->gy);
    }
    float ahead = 0.7f;
    o->obstacle = env_blocked(s->env, b->x + ahead * cosf(b->heading), b->y + ahead * sinf(b->heading), 0.2f);
}

/* ---------- public ---------- */

static void boot(sim_t *s, int i)
{
    lrn_hal_t hal = { hal_transmit, hal_busy, hal_random, hal_event, &s->v[i] };
    lrn_config_t cfg = s->v[i].cfg;
    /* A new boot epoch, as the firmware keeps it in flash (NFR-12). */
    uint16_t first = (uint16_t)(s->v[i].proto.next_id + 1000);
    lrn_vehicle_init(&s->v[i], &cfg, &hal, (uint8_t)i, KEY, first, REF, s->now);
    if (i == LRN_RV2) {
        lrn_vehicle_set_peer(&s->v[2], LRN_EV1, sim_geo(s->env->ev1.x, s->env->ev1.y));
        lrn_vehicle_set_peer(&s->v[2], LRN_EV3, sim_geo(s->env->ev3.x, s->env->ev3.y));
    }
}

void sim_init(sim_t *s, env_t *env, const lrn_config_t *cfg, uint32_t seed)
{
    memset(s, 0, sizeof *s);
    s->env = env;
    s->rng = hash32(seed ^ 0xA5A5u);
    s->chat_every_ms = 36000; /* 100 messages per hour, NFR-01 */
    s->next_chat = 60000;
    s->chat_size = 64;
    s->motor_w = 2.4f;        /* System Architecture 3.3; the motor current is an assumption there */
    const lrn_vec2_t start[4] = { {0, 0}, env->ev1, env->rv2, env->ev3 };
    for (int i = 1; i < 4; i++) {
        body_t *b = &s->body[i];
        b->x = start[i].x; b->y = start[i].y;
        b->soc = 1; b->volts = 8.3f; b->powered = true;
        b->rng = hash32(seed * 977u + (uint32_t)i);
        b->gx = 2.5f * gauss(&b->rng); b->gy = 2.5f * gauss(&b->rng);
        s->fade_at[i] = start[i];
        s->v[i].cfg = *cfg;
        boot(s, i);
    }
    s->link_version = 0;
    update_fading(s, 1e6f);
}

int32_t sim_chat(sim_t *s, int from, const char *text, size_t len)
{
    if (!s->body[from].powered) return -1;
    int32_t id = lrn_vehicle_chat(&s->v[from], text, len, s->now);
    msg_t *m = &s->msg[s->n_msg++ % SIM_MSGS];
    m->t = s->now; m->src = (uint8_t)from; m->id = (uint16_t)id; m->state = 1; m->latency = -1;
    if (len > LRN_MAX_PAYLOAD) len = LRN_MAX_PAYLOAD;
    memcpy(m->text, text, len);
    m->text[len] = 0;
    s->m.sent++;
    if (id < 0) { m->state = 3; s->m.done++; return -1; } /* queue full: counted as lost */

    /* Counterfactual: the same three attempts over the direct link only. */
    float snr = sim_link(s, 1, 3)->snr;
    uint32_t h = hash32(s->now ^ 0xD1Eu ^ s->env->seed);
    for (int k = 0; k < 1 + s->v[from].cfg.max_retry; k++) {
        float re = 0.866f + 0.354f * gauss(&h), im = 0.354f * gauss(&h);
        if (uniform(&h) < sim_packet_success(snr + 10 * log10f(re * re + im * im + 1e-6f), s->v[from].cfg.sf)) {
            s->m.direct_ok++;
            break;
        }
    }
    return id;
}

void sim_place(sim_t *s, int id, float x, float y)
{
    if (env_blocked(s->env, x, y, 0.4f)) return;
    s->body[id].x = x;
    s->body[id].y = y;
    lrn_vehicle_t *v = &s->v[id];
    /* Carried by the operator: the vehicle starts a new deployment there. */
    lrn_nav_stop(&v->nav);
    v->nav.has_fix = false;
    v->deployed = false;
    if (v->pos.state != LRN_ST_SAFE_STOP) v->pos.state = LRN_ST_HOLD;
    if (id == LRN_RV2) lrn_position_restart(&v->pos, true, s->now);
    else lrn_position_restart(&s->v[2].pos, false, s->now);
    for (int i = 0; i < v->n_links; i++) lrn_link_discard(&v->link[i]);
    if (id != LRN_RV2) lrn_vehicle_set_peer(&s->v[2], (uint8_t)id, sim_geo(x, y));
}

void sim_power(sim_t *s, int id, bool on)
{
    if (s->body[id].powered == on) return;
    s->body[id].powered = on;
    s->air[id].on = false;
    if (on) boot(s, id);
}

void sim_command(sim_t *s, int target, int cmd, float x, float y)
{
    if (s->body[3].powered) lrn_vehicle_command(&s->v[3], (uint8_t)target, (lrn_cmd_t)cmd, sim_geo(x, y), s->now);
}

static void measure(sim_t *s, uint32_t dt)
{
    metrics_t *m = &s->m;
    if (s->now < 60000) return; /* deployment phase */
    float floor_db = lrn_snr_floor(s->v[2].cfg.sf), good = s->v[2].cfg.snr_margin_db;
    float a = sim_link(s, 1, 2)->snr - floor_db, b = sim_link(s, 2, 3)->snr - floor_db;
    bool on = s->body[1].powered && s->body[2].powered && s->body[3].powered;
    m->t_total += dt;
    if (sim_lambda2(s) > 0.001f) m->t_connected += dt;
    if (!on || a < good || b < good) m->t_degraded += dt;

    /* Repair time as RV2 itself sees it. */
    lrn_link_state_t l0 = s->v[2].link[0].state, l1 = s->v[2].link[1].state;
    bool bad = l0 == LRN_LINK_WEAK || l0 == LRN_LINK_LOST || l1 == LRN_LINK_WEAK || l1 == LRN_LINK_LOST;
    if (bad && !s->degraded) { s->degraded = true; s->degraded_since = s->now; m->open_repairs = 1; }
    if (!bad && s->degraded) {
        float t = (float)(s->now - s->degraded_since) / 1000;
        s->degraded = false;
        m->open_repairs = 0;
        m->repairs++;
        m->repair_sum += t;
        if (t <= 120) m->repairs_120++;
        if (t > m->repair_max) m->repair_max = t;
    }
}

void sim_step(sim_t *s, uint32_t ms)
{
    for (uint32_t end = s->now + ms; s->now < end;) {
        s->now += SIM_STEP_MS;
        for (int i = 1; i < 4; i++)
            if (s->air[i].on && lrn_time_reached(s->now, s->air[i].t1)) finish(s, i);
        if (s->now % 200 == 0) {
            update_fading(s, 0.2f);
            for (int i = 1; i < 4; i++) {
                move_body(s, i, 0.2f);
                lrn_sensors_t in;
                sense(s, i, &in);
                if (s->body[i].powered) lrn_vehicle_tick(&s->v[i], &in, s->now);
            }
        }
        for (int i = 1; i < 4; i++)
            if (s->body[i].powered) lrn_vehicle_radio(&s->v[i], s->now);
        if (s->now % 1000 == 0) measure(s, 1000);
        if (s->chat_every_ms && lrn_time_reached(s->now, s->next_chat)) {
            char text[LRN_MAX_PAYLOAD];
            memset(text, ' ', sizeof text);
            text[0] = 1; /* marks an automatic message; the page shows a sample text */
            text[1] = (char)('0' + s->chat_count % 10);
            sim_chat(s, s->chat_count % 2 ? 3 : 1, text, (size_t)s->chat_size);
            s->chat_count++;
            s->next_chat = s->now + s->chat_every_ms;
        }
    }
}
