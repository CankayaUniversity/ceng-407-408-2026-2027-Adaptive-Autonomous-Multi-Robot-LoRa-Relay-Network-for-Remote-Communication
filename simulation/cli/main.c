/* Repeats an experiment over many maps and compares the relay strategies.
 *   ./build/lora_sim --map city --weather rain --seeds 100 --hours 1 */
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "scenario.h"

#define MAX_SEEDS 1000
static int map = MAP_CITY, wx = WX_CLEAR, seeds = 40, truck = 1, jobs = 8, csv, retries_fixed = 1, first_seed = 1;
static float hours = 1, corr = 15, sigma = -1, motor_w = -1;
static int endurance;
static lrn_config_t cfg;
typedef struct { metrics_t m; float odo, wh, duty; int ok; float ev_h, low_h, empty_h, drive_wh; } result_t;
static result_t R[3][MAX_SEEDS];
static int next_job;
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;

static void run(int strat, int k)
{
    env_t *e = malloc(sizeof *e);
    sim_t *s = malloc(sizeof *s);
    if (!e || !s) abort();
    uint32_t seed = (uint32_t)(first_seed + k);
    env_init(e, map, seed);
    e->shadow_corr_m = corr;
    if (sigma >= 0) e->shadow_sigma = sigma;
    lrn_config_t c = cfg;
    c.strategy = strat;
    sim_init(s, e, &c, seed);
    if (motor_w >= 0) s->motor_w = motor_w;
    result_t *r = &R[strat][k];
    uint32_t end = (uint32_t)((endurance ? 200 : hours) * 3600000), peak = 0;
    for (uint32_t t = 0; t < end; t += 60000) {
        if (t == 300000) { e->w = WX[wx]; e->version++; }
        if (t == 600000 && truck) {
            float gap = 6 + 10 * hash01(seed * 77u);
            lrn_vec2_t p = { s->body[2].x, s->body[2].y };
            /* Same truck for every strategy: relative to the deployment point. */
            int k2 = scenario_truck(e, e->rv2, seed % 2 ? e->ev1 : e->ev3, gap);
            if (env_blocked(e, p.x, p.y, 1.5f) && k2 >= 0) { /* never on top of RV2 */
                e->n_ob--;
                scenario_truck(e, p, seed % 2 ? e->ev1 : e->ev3, gap);
            }
        }
        sim_step(s, 60000);
        for (int i = 1; i < 4; i++) {
            uint32_t u = lrn_duty_used(&s->v[i].proto.duty, s->now);
            if (u > peak) peak = u;
        }
        if (endurance) { /* until RV2 is empty; the end vehicles are recharged, their own runtime is noted */
            float h = (float)s->now / 3600000;
            for (int i = 1; i < 4; i += 2) {
                if (r->ev_h == 0 && s->body[i].energy_wh >= PACK_WH * env_effects(e).battery_factor) r->ev_h = h;
                s->body[i].soc = 1;
            }
            if (r->low_h == 0 && s->v[2].batt != LRN_BATT_OK) r->low_h = h;
            if (!s->body[2].powered) { r->empty_h = h; r->drive_wh = s->body[2].drive_wh; break; }
        }
    }
    r->m = s->m;
    r->odo = s->body[2].odometer;
    r->wh = s->body[2].energy_wh;
    r->duty = (float)peak / 36000;
    free(s);
    free(e);
}

static void *worker(void *u)
{
    for (;;) {
        pthread_mutex_lock(&lock);
        int j = next_job++;
        pthread_mutex_unlock(&lock);
        if (j >= 3 * seeds) return u;
        run(j % 3, j / 3);
    }
}

typedef float (*metric_fn)(const result_t *);
static float f_pdr(const result_t *r) { return r->m.done ? 100.0f * (float)r->m.delivered / (float)r->m.done : 0; }
static float f_direct(const result_t *r) { return r->m.sent ? 100.0f * (float)r->m.direct_ok / (float)r->m.sent : 0; }
static float f_con(const result_t *r) { return 100.0f * (float)r->m.t_connected / (float)r->m.t_total; }
static float f_deg(const result_t *r) { return 100.0f * (float)r->m.t_degraded / (float)r->m.t_total; }
static float f_odo(const result_t *r) { return r->odo; }
static float f_wh(const result_t *r) { return r->wh; }
static float f_duty(const result_t *r) { return r->duty; }
static float f_low(const result_t *r) { return r->low_h; }
static float f_empty(const result_t *r) { return r->empty_h; }
static float f_drive(const result_t *r) { return r->drive_wh; }
static float f_lat(const result_t *r) { return r->m.latency_n ? (float)(r->m.latency_sum / r->m.latency_n) : 0; }

static void mean_ci(int st, metric_fn f, float *mean, float *ci)
{
    double a = 0, b = 0;
    for (int k = 0; k < seeds; k++) { double x = f(&R[st][k]); a += x; b += x * x; }
    a /= seeds;
    *mean = (float)a;
    *ci = seeds > 1 ? (float)(1.96 * sqrt(fmax(0, (b / seeds - a * a)) / (seeds - 1))) : 0;
}

static int find(const char *v, const char *const *names, int n)
{
    for (int i = 0; i < n; i++) if (!strcmp(v, names[i])) return i;
    fprintf(stderr, "unknown value: %s\n", v);
    exit(2);
}

int main(int argc, char **argv)
{
    lrn_config_defaults(&cfg);
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i], *v = i + 1 < argc ? argv[i + 1] : "";
        if (!strcmp(a, "--csv")) { csv = 1; continue; }
        if (!strcmp(a, "--endurance")) { endurance = 1; continue; }
        if (!strcmp(a, "--no-truck")) { truck = 0; continue; }
        if (!strcmp(a, "--documented-dedup")) { retries_fixed = 0; cfg.relay_dedup_ms = 0; continue; }
        i++;
        if (!strcmp(a, "--map")) map = find(v, MAP_NAME, MAP_COUNT);
        else if (!strcmp(a, "--weather")) wx = find(v, WX_NAME, WX_COUNT);
        else if (!strcmp(a, "--seeds")) seeds = atoi(v);
        else if (!strcmp(a, "--first-seed")) first_seed = atoi(v);
        else if (!strcmp(a, "--hours")) hours = (float)atof(v);
        else if (!strcmp(a, "--jobs")) jobs = atoi(v);
        else if (!strcmp(a, "--shadow-corr")) corr = (float)atof(v);
        else if (!strcmp(a, "--shadow-sigma")) sigma = (float)atof(v);
        else if (!strcmp(a, "--motor-w")) motor_w = (float)atof(v);
        else if (!strcmp(a, "--set")) { if (lrn_config_parse(&cfg, v)) { fprintf(stderr, "bad parameter: %s\n", v); return 2; } }
        else {
            fprintf(stderr, "usage: lora_sim [--map city|forest|field] [--weather clear|hot|rain|storm|snow|fog]\n"
                            "  [--seeds N] [--first-seed N] [--hours H] [--jobs N] [--no-truck] [--csv]\n"
                            "  [--shadow-corr M] [--shadow-sigma DB] [--documented-dedup] [--set KEY=VALUE]\n"
                            "  [--endurance] [--motor-w W]   until the battery of RV2 is empty\n");
            return 2;
        }
    }
    if (seeds < 1 || seeds > MAX_SEEDS || jobs < 1 || jobs > 64 || hours <= 0) return 2;
    pthread_t t[64];
    for (int i = 0; i < jobs; i++) pthread_create(&t[i], NULL, worker, NULL);
    for (int i = 0; i < jobs; i++) pthread_join(t[i], NULL);

    static const char *const NAME[3] = { "fixed", "documented", "adaptive" };
    if (endurance) {
        printf("map=%s weather=%s seeds=%d\n%-11s %10s %10s %10s %12s %10s\n", MAP_NAME[map], WX_NAME[wx], seeds,
               "strategy", "RV2 low h", "RV2 empty", "+-", "driving Wh", "EV empty");
        for (int s = 0; s < 3; s++) {
            float l, m, mc, d, v, x;
            mean_ci(s, f_low, &l, &x); mean_ci(s, f_empty, &m, &mc); mean_ci(s, f_drive, &d, &x);
            int n = 0; /* RV2 may be empty before the end vehicles */
            v = 0;
            for (int k = 0; k < seeds; k++) if (R[s][k].ev_h > 0) { v += R[s][k].ev_h; n++; }
            v = n ? v / (float)n : 0;
            printf("%-11s %10.1f %10.1f %10.1f %12.2f %10.1f\n", NAME[s], l, m, mc, d, v);
        }
        return 0;
    }
    if (csv) {
        printf("map,weather,strategy,seed,pdr,direct_pdr,connected,degraded,latency_s,repairs,repairs_120,driven_m,energy_wh,peak_duty\n");
        for (int s = 0; s < 3; s++)
            for (int k = 0; k < seeds; k++) {
                const result_t *r = &R[s][k];
                printf("%s,%s,%s,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%.1f,%.3f,%.2f\n", MAP_NAME[map], WX_NAME[wx], NAME[s],
                       first_seed + k, f_pdr(r), f_direct(r), f_con(r), f_deg(r), f_lat(r), r->m.repairs, r->m.repairs_120, r->odo, r->wh, r->duty);
            }
        return 0;
    }
    printf("map=%s weather=%s seeds=%d hours=%g truck=%s retries=%s shadow_corr=%g m\n", MAP_NAME[map], WX_NAME[wx], seeds,
           hours, truck ? "yes" : "no", retries_fixed ? "fixed" : "as documented", corr);
    printf("%-11s %13s %8s %11s %13s %8s %9s %8s %9s\n", "strategy", "PDR %", "direct%", "connected%", "degraded %",
           "latency", "driven m", "Wh", "peakduty%");
    for (int s = 0; s < 3; s++) {
        float p, pc, d, dc, c, x, o, w, u, l, pass = 0;
        mean_ci(s, f_pdr, &p, &pc); mean_ci(s, f_deg, &d, &dc); mean_ci(s, f_con, &c, &x);
        mean_ci(s, f_odo, &o, &x); mean_ci(s, f_wh, &w, &x); mean_ci(s, f_duty, &u, &x); mean_ci(s, f_lat, &l, &x);
        float dir; mean_ci(s, f_direct, &dir, &x);
        for (int k = 0; k < seeds; k++) pass += f_pdr(&R[s][k]) >= 90;
        printf("%-11s %6.1f +-%4.1f %8.1f %11.1f %6.1f +-%4.1f %7.2fs %9.1f %8.2f %9.2f   runs with PDR>=90: %.0f%%\n", NAME[s],
               p, pc, dir, c, d, dc, l, o, w, u, 100 * pass / (float)seeds);
    }
    return 0;
}
