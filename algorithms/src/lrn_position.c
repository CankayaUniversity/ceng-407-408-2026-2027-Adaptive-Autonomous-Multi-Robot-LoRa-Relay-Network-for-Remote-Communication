#include "lrn_position.h"
#include <math.h>
#include <string.h>

#define NO_SIGNAL (-6.0f)      /* score of a neighbour that is not heard */
#define GAIN_DB 2.0f           /* smaller improvements are measurement noise */
#define CHANGED_DB 5.0f        /* a drop this large means the surroundings changed */
#define HOLD_MEMORY 12.0f      /* packets in the long average */
#define SPREAD_DB 4.5f         /* typical spread of single packets (fading) */
#define STABLE_MS 600000u      /* links good this long: the problem is solved */
#define MAX_SEARCHES 3         /* then RV2 parks for ADAPT_PAUSE */

void lrn_position_init(lrn_position_t *p)
{
    memset(p, 0, sizeof *p);
    p->state = LRN_ST_DEPLOY;
}

void lrn_position_restart(lrn_position_t *p, bool keep_good, uint32_t now)
{
    p->searches = 0;
    p->cooldown_until = now;
    p->parked_known = p->was_bad = p->was_good = false;
    p->hold_n[0] = p->hold_n[1] = 0;
    p->n_places = 0;
    p->driving = p->homing = p->goto_active = false;
    p->carried = true;
    if (!keep_good) p->has_good = false;
}

static bool good(const lrn_link_t *l) { return l->state == LRN_LINK_GOOD; }
static bool bad(const lrn_link_t *l) { return l->state == LRN_LINK_WEAK || l->state == LRN_LINK_LOST; }

static float quality(const lrn_link_t *l, const lrn_config_t *c)
{
    if (l->state == LRN_LINK_LOST || l->state == LRN_LINK_UNKNOWN || l->count == 0) return NO_SIGNAL;
    return lrn_link_margin(l, c);
}

/* The chain is as good as its weaker link; the sum only breaks ties. */
static float score(const lrn_position_input_t *in, const lrn_config_t *c)
{
    float a = quality(in->link[0], c), b = quality(in->link[1], c);
    return (a < b ? a : b) + 0.05f * (a + b);
}

static int weaker(const lrn_position_input_t *in, const lrn_config_t *c)
{
    bool l0 = in->link[0]->state == LRN_LINK_LOST, l1 = in->link[1]->state == LRN_LINK_LOST;
    if (l0 != l1) return l0 ? 0 : 1;
    return quality(in->link[0], c) <= quality(in->link[1], c) ? 0 : 1;
}

static void discard(const lrn_position_input_t *in)
{
    lrn_link_discard(in->link[0]);
    lrn_link_discard(in->link[1]);
}

static void enter(lrn_position_t *p, lrn_state_t s, lrn_position_event_t ev, void *user)
{
    lrn_state_t old = p->state;
    p->state = s;
    if (old != s) ev(user, LRN_EV_STATE, old, s);
}

static float heading_to(const lrn_nav_t *nav, lrn_vec2_t t)
{
    return atan2f(t.y - nav->est.y, t.x - nav->est.x);
}

/* ---- documented search ---- */

static void documented_step(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav,
                            const lrn_position_input_t *in, uint32_t now)
{
    p->weak = weaker(in, c);
    if (!in->peer_known[p->weak]) { p->budget_used = c->max_search_m; return; }
    p->driving = true;
    p->sidesteps = 0;
    p->step_start_odo = nav->odometer_m;
    lrn_nav_step(nav, heading_to(nav, in->peer[p->weak]), c->step_m, now, c);
}

/* ---- adaptive search ---- */

/* Mean margin minus its uncertainty: few samples earn little trust. */
static float trust(const lrn_place_t *q) { return q->mean - SPREAD_DB / sqrtf(q->n); }

static void remember_place(lrn_position_t *p, lrn_vec2_t at, float mean, float n)
{
    lrn_place_t *slot = NULL;
    for (int i = 0; i < p->n_places; i++)
        if (lrn_dist(p->place[i].at, at) < 1.5f) { slot = &p->place[i]; break; }
    if (slot) { /* same place: merge */
        slot->mean = (slot->mean * slot->n + mean * n) / (slot->n + n);
        slot->n = slot->n + n > HOLD_MEMORY ? HOLD_MEMORY : slot->n + n;
        return;
    }
    if (p->n_places < LRN_PLACES) slot = &p->place[p->n_places++];
    else {
        slot = &p->place[0];
        for (int i = 1; i < LRN_PLACES; i++) if (trust(&p->place[i]) < trust(slot)) slot = &p->place[i];
        if (mean - SPREAD_DB / sqrtf(n) < trust(slot)) return;
    }
    slot->at = at; slot->mean = mean; slot->n = n;
}

static void hold_reset(lrn_position_t *p, const lrn_position_input_t *in)
{
    for (int i = 0; i < 2; i++) { p->hold_n[i] = 0; p->hold_total[i] = in->link[i]->total; }
}

/* Long average of each link while the vehicle stands still. */
static void hold_update(lrn_position_t *p, const lrn_config_t *c, const lrn_position_input_t *in)
{
    for (int i = 0; i < 2; i++) {
        if (in->link[i]->total == p->hold_total[i]) continue;
        p->hold_total[i] = in->link[i]->total;
        if (p->hold_n[i] < HOLD_MEMORY) p->hold_n[i]++;
        float m = in->link[i]->last_snr - lrn_snr_floor(c->sf);
        p->hold_mean[i] += (m - p->hold_mean[i]) / p->hold_n[i];
    }
}

static void drive_to(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav, float heading, float length, uint32_t now)
{
    p->driving = true;
    p->discarded = false;
    p->step_start_odo = nav->odometer_m;
    lrn_nav_step(nav, heading, length, now, c);
}

static const float PROBES[] = { 0, 90, -90, 45, -45, 135, -135, 180 };
#define N_PROBES ((int)(sizeof PROBES / sizeof *PROBES))

static bool adaptive_step(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav, uint32_t now)
{
    for (int tries = 0; tries < 2 * N_PROBES; tries++) {
        if (p->probe >= N_PROBES) { p->probe = 0; p->radius *= 1.8f; }
        float a = p->base_heading + PROBES[p->probe++] * LRN_PI / 180;
        lrn_vec2_t t = { p->centre.x + p->radius * cosf(a), p->centre.y + p->radius * sinf(a) };
        if (lrn_dist(t, p->home) > c->adapt_leash_m) continue;
        drive_to(p, c, nav, heading_to(nav, t), lrn_dist(nav->est, t), now);
        return true;
    }
    return false;
}

static void begin_adaptive(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav,
                           const lrn_position_input_t *in, uint32_t now)
{
    if (p->searches == 0) p->home = nav->est;
    if (p->searches < MAX_SEARCHES) p->searches++;
    p->centre = nav->est;
    p->base_heading = in->peer_known[p->weak] ? heading_to(nav, in->peer[p->weak]) : nav->heading;
    p->radius = c->adapt_step_m;
    p->probe = 0;

    float now_q = score(in, c), longer = NO_SIGNAL, n = 1;
    if (!p->lost_search && p->hold_n[0] >= 1 && p->hold_n[1] >= 1) {
        longer = p->hold_mean[0] < p->hold_mean[1] ? p->hold_mean[0] : p->hold_mean[1];
        n = p->hold_n[0] < p->hold_n[1] ? p->hold_n[0] : p->hold_n[1];
    }
    /* A sudden drop (truck parked, storm) makes everything learned so far stale. */
    if (p->lost_search || now_q < longer - CHANGED_DB) {
        p->n_places = 0;
        p->centre_score = now_q;
        n = p->lost_search ? 1 : (float)c->avg_window;
    } else p->centre_score = longer;
    remember_place(p, nav->est, p->centre_score, n);

    p->verifying = true;
    drive_to(p, c, nav, p->base_heading, 1.0f, now);
}

/* One probe is finished: keep what was learned and choose what to do next.
 * Returns false when the search is over. */
static bool adaptive_evaluate(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav,
                              const lrn_position_input_t *in, uint32_t now)
{
    uint8_t na = in->link[0]->fresh, nb = in->link[1]->fresh;
    float n = (float)(na < nb ? na : nb), s = n > 0 ? score(in, c) : NO_SIGNAL;
    if (n > (float)c->avg_window) n = (float)c->avg_window;
    remember_place(p, nav->est, s, n > 0 ? n : 1);
    if (p->verifying) {
        p->verifying = false;
        p->centre = nav->est;
        if (p->n_places) p->centre_score = p->place[0].mean;
        for (int i = 0; i < p->n_places; i++)
            if (lrn_dist(p->place[i].at, nav->est) < 1.5f) p->centre_score = p->place[i].mean;
        /* Only a fade: this place is good on average, or a full window is clearly good. */
        if (p->centre_score >= c->snr_margin_db + 1 ||
            (n >= (float)c->avg_window && s >= c->snr_margin_db + c->hysteresis_db + 1)) return false;
    } else if (s > p->centre_score + GAIN_DB) { /* better: go on from here, same direction */
        p->centre_score = s;
        p->centre = nav->est;
        p->base_heading = nav->target_heading;
        p->probe = 0;
    }
    return p->budget_used < c->adapt_max_m && adaptive_step(p, c, nav, now);
}

/* Waits longer after every search: driving costs far more than the radio. */
static void pause_after_search(lrn_position_t *p, const lrn_config_t *c, uint32_t now)
{
    uint32_t wait = p->searches >= MAX_SEARCHES ? c->adapt_pause_ms : p->searches == 2 ? 3 * c->cooldown_ms : c->cooldown_ms;
    p->cooldown_until = now + wait;
    p->parked_known = false;
    p->was_bad = p->was_good = false;
}

static void forget_searches(lrn_position_t *p, uint32_t now)
{
    p->searches = 0;
    p->cooldown_until = now;
    p->parked_known = false;
}

/* While holding: is there a lasting problem that is worth driving for? */
static bool worth_searching(lrn_position_t *p, const lrn_config_t *c, const lrn_position_input_t *in, uint32_t now)
{
    bool ok = good(in->link[0]) && good(in->link[1]), lost = false, is_bad = false;
    for (int i = 0; i < 2; i++) { lost |= in->link[i]->state == LRN_LINK_LOST; is_bad |= bad(in->link[i]); }
    if (ok && !p->was_good) p->good_since = now;
    if (is_bad && !p->was_bad) p->bad_since = now;
    p->was_good = ok; p->was_bad = is_bad;
    if (ok && p->searches && now - p->good_since >= STABLE_MS) forget_searches(p, now);

    /* Parked: a clearly worse long average means that something new happened. */
    if (p->searches && p->hold_n[0] >= 6 && p->hold_n[1] >= 6) {
        float m = p->hold_mean[0] < p->hold_mean[1] ? p->hold_mean[0] : p->hold_mean[1];
        if (!p->parked_known) {
            if (p->hold_n[0] >= HOLD_MEMORY && p->hold_n[1] >= HOLD_MEMORY) { p->parked_mean = m; p->parked_known = true; }
        } else if (m < p->parked_mean - CHANGED_DB) forget_searches(p, now);
    }
    /* The same if a link that worked from here has been silent for a while. */
    if (p->searches && p->parked_known && p->parked_mean >= 3)
        for (int i = 0; i < 2; i++)
            if (now - in->link[i]->last_rx_ms >= c->beacon_timeout_ms + 60000) { forget_searches(p, now); break; }
    return is_bad && (lost || p->carried || now - p->bad_since >= c->adapt_confirm_ms);
}

/* ---- the way back after being carried ---- */

#define HOME_LEG_M 5.0f        /* length of one sidestep along an obstacle */
#define HOME_DETOURS 60

/* Drives far only after being carried, with a lost link and a place worth going to. */
static bool begin_homing(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav, const lrn_position_input_t *in,
                         uint32_t now, lrn_position_event_t ev, void *user)
{
    if (!p->carried || p->strategy != LRN_STRAT_ADAPTIVE) return false;
    if (in->link[0]->state != LRN_LINK_LOST && in->link[1]->state != LRN_LINK_LOST) return false;
    if (p->has_good) p->target = p->good;
    else if (in->peer_known[0] && in->peer_known[1]) {
        p->target.x = (in->peer[0].x + in->peer[1].x) / 2;
        p->target.y = (in->peer[0].y + in->peer[1].y) / 2;
    } else return false;
    if (lrn_dist(p->target, nav->est) <= c->adapt_leash_m) return false; /* the search covers it */
    p->carried = p->driving = p->sidestepping = false;
    p->homing = true;
    p->detours = 0;
    p->detour_side = 1;
    discard(in);
    lrn_nav_goto(nav, p->target, 3.0f, now, c);
    enter(p, LRN_ST_RETURN, ev, user);
    return true;
}

/* Called while driving home. Returns false when RV2 has arrived or gives up. */
static bool homing_tick(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav, const lrn_position_input_t *in, uint32_t now)
{
    /* Both links clearly good on the way: this place will do. */
    if (in->link[0]->fresh >= c->avg_window && in->link[1]->fresh >= c->avg_window &&
        good(in->link[0]) && good(in->link[1]) && score(in, c) >= c->snr_margin_db + CHANGED_DB) {
        lrn_nav_stop(nav);
        return false;
    }
    if (nav->mode != LRN_NAV_IDLE) return true;
    if (!nav->has_fix || p->detours >= HOME_DETOURS || lrn_dist(p->target, nav->est) <= 5) return false;
    if (p->sidestepping) { /* past the obstacle? try the direct way again */
        p->sidestepping = false;
        if (nav->blocked && nav->travelled < 1) p->detour_side = -p->detour_side;
        lrn_nav_goto(nav, p->target, 3.0f, now, c);
        return true;
    }
    p->detours++;
    if (nav->blocked) {
        p->sidestepping = true;
        lrn_nav_step(nav, heading_to(nav, p->target) + p->detour_side * 1.7f, HOME_LEG_M, now, c);
    } else lrn_nav_goto(nav, p->target, 3.0f, now, c); /* took longer than planned */
    return true;
}

static void begin_search(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav,
                         const lrn_position_input_t *in, uint32_t now)
{
    p->weak = weaker(in, c);
    p->lost_search = in->link[p->weak]->state == LRN_LINK_LOST;
    p->other_was_good = good(in->link[1 - p->weak]);
    p->budget_used = 0;
    p->strategy = (lrn_strategy_t)c->strategy;
    if (p->strategy == LRN_STRAT_ADAPTIVE) begin_adaptive(p, c, nav, in, now);
    else documented_step(p, c, nav, in, now);
}

static void begin_return(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav, uint32_t now,
                         const lrn_position_input_t *in, lrn_position_event_t ev, void *user)
{
    /* Tell the operator: the link is still lost, or RV2 now gives up and parks. */
    if ((p->lost_search && in->link[p->weak]->state == LRN_LINK_LOST) ||
        (p->strategy == LRN_STRAT_ADAPTIVE && p->searches >= MAX_SEARCHES))
        ev(user, LRN_EV_RECOVERY_FAILED, in->link[p->weak]->peer, 0);
    p->driving = false;
    if (begin_homing(p, c, nav, in, now, ev, user)) return;
    p->carried = false;
    enter(p, LRN_ST_RETURN, ev, user);
    if (p->strategy == LRN_STRAT_ADAPTIVE) {
        const lrn_place_t *best = &p->place[0]; /* the origin is always stored */
        for (int i = 1; i < p->n_places; i++) if (trust(&p->place[i]) > trust(best)) best = &p->place[i];
        if (lrn_dist(best->at, nav->est) > 1.5f) lrn_nav_goto(nav, best->at, 1.0f, now, c);
        else lrn_nav_stop(nav);
    } else if (p->has_good) lrn_nav_goto(nav, p->good, c->arrive_m, now, c);
    else lrn_nav_stop(nav); /* nothing stored: hold here and report */
}

static void search_tick(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav,
                        const lrn_position_input_t *in, uint32_t now,
                        lrn_position_event_t ev, void *user)
{
    bool adaptive = p->strategy == LRN_STRAT_ADAPTIVE;
    lrn_link_t *a = in->link[0], *b = in->link[1];

    if (p->driving) {
        /* Adaptive: keep what is heard in the second half of the drive. */
        if (adaptive && !p->discarded && nav->travelled > 0.5f * nav->length) {
            discard(in);
            p->discarded = true;
        }
        if (nav->mode != LRN_NAV_IDLE) return;
        if (nav->blocked && !adaptive && p->sidesteps < 2) { /* FR-09 */
            float side = p->sidesteps++ == 0 ? LRN_PI / 2 : -LRN_PI / 2;
            lrn_nav_step(nav, nav->target_heading + side, 1.0f, now, c);
            return;
        }
        p->budget_used += nav->odometer_m - p->step_start_odo;
        p->driving = false;
        p->listen_since = now;
        if (!adaptive || !p->discarded) discard(in);
    }

    if (good(a) && good(b) && a->fresh >= c->avg_window && b->fresh >= c->avg_window) {
        if (adaptive) {
            remember_place(p, nav->est, score(in, c), (float)c->avg_window);
            hold_reset(p, in);
            pause_after_search(p, c, now);
        }
        enter(p, LRN_ST_HOLD, ev, user);
        return;
    }

    uint32_t waited = now - p->listen_since;
    uint8_t need = adaptive ? 3 : 1;
    bool enough = a->fresh >= need && b->fresh >= need;
    bool confirming = good(a) && good(b) && a->fresh > 0 && b->fresh > 0;
    uint32_t limit = c->beacon_interval_ms * (confirming ? (uint32_t)c->avg_window : 1) + 2500;
    if (waited < limit && (!enough || confirming)) return;

    if (adaptive) {
        if (!adaptive_evaluate(p, c, nav, in, now)) begin_return(p, c, nav, now, in, ev, user);
        return;
    }
    bool other_failed = p->other_was_good && bad(in->link[1 - p->weak]);
    if (p->budget_used < c->max_search_m - 0.1f && !other_failed) {
        int before = p->weak;
        documented_step(p, c, nav, in, now);
        if (p->weak != before) p->other_was_good = good(in->link[1 - p->weak]);
        if (p->driving) return;
    }
    begin_return(p, c, nav, now, in, ev, user);
}

void lrn_position_tick(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav,
                       const lrn_position_input_t *in, uint32_t now,
                       lrn_position_event_t ev, void *user)
{
    lrn_link_t *a = in->link[0], *b = in->link[1];

    if (p->state != LRN_ST_DEPLOY && p->state != LRN_ST_SAFE_STOP &&
        (in->batt != LRN_BATT_OK || p->stopped_by_operator)) {
        lrn_nav_stop(nav);
        p->goto_active = p->driving = p->homing = false;
        enter(p, LRN_ST_SAFE_STOP, ev, user);
    }

    switch (p->state) {
    case LRN_ST_DEPLOY:
        if (a->heard && b->heard && p->stopped_by_operator == false) enter(p, LRN_ST_HOLD, ev, user);
        break;

    case LRN_ST_SAFE_STOP:
        lrn_nav_stop(nav);
        if (!p->stopped_by_operator && in->batt == LRN_BATT_OK) enter(p, LRN_ST_HOLD, ev, user);
        break;

    case LRN_ST_HOLD:
        /* Never chase a neighbour that is still driving (architecture 6.3). */
        if (in->peer_moving[0] || in->peer_moving[1]) { p->neighbour_moved = true; break; }
        if (p->neighbour_moved) {
            p->neighbour_moved = false;
            discard(in); hold_reset(p, in);
            p->n_places = 0;
            forget_searches(p, now);
        }
        hold_update(p, c, in);
        bool worth = c->strategy != LRN_STRAT_ADAPTIVE || worth_searching(p, c, in, now);
        if (good(a) && good(b)) {
            /* After being carried the states are still those of the old place. */
            if (p->carried && (a->fresh < c->avg_window || b->fresh < c->avg_window)) break;
            p->carried = false;
            if (nav->has_fix) { p->good = nav->est; p->has_good = true; }
            break;
        }
        if (c->strategy == LRN_STRAT_FIXED || !(bad(a) || bad(b)) || !worth) break;
        if (!lrn_time_reached(now, p->cooldown_until)) break;
        /* Decide on a full window, unless the link is silent. */
        if ((a->state != LRN_LINK_LOST && a->count < c->avg_window) ||
            (b->state != LRN_LINK_LOST && b->count < c->avg_window)) break;
        if (!nav->has_fix) {
            ev(user, LRN_EV_NO_FIX, 0, 0);
            p->cooldown_until = now + c->cooldown_ms;
            break;
        }
        p->strategy = (lrn_strategy_t)c->strategy;
        if (begin_homing(p, c, nav, in, now, ev, user)) break;
        enter(p, LRN_ST_SEARCH, ev, user);
        begin_search(p, c, nav, in, now);
        break;

    case LRN_ST_SEARCH:
        search_tick(p, c, nav, in, now, ev, user);
        break;

    case LRN_ST_RETURN:
        if (p->homing && homing_tick(p, c, nav, in, now)) break;
        if (nav->mode != LRN_NAV_IDLE) break;
        discard(in);
        hold_reset(p, in);
        if (p->homing) { p->homing = false; p->n_places = 0; forget_searches(p, now); }
        else if (p->goto_active) { p->goto_active = false; p->n_places = 0; forget_searches(p, now); }
        else if (p->strategy == LRN_STRAT_ADAPTIVE) pause_after_search(p, c, now);
        else p->cooldown_until = now + c->cooldown_ms;
        enter(p, LRN_ST_HOLD, ev, user);
        break;
    }
}
