/* Relay positioning controller for RV2 (System Architecture 6, FR-03, 07-13).
 *
 * LRN_STRAT_DOCUMENTED is the state machine of the design: 2 m steps toward the
 * weaker neighbour, at most 12 m, then back to the last good point.
 *
 * LRN_STRAT_ADAPTIVE keeps the same states but decides differently:
 *   - It verifies first. Fading changes every half wavelength (17 cm), so a
 *     vehicle can stand in a dead spot of a healthy link. It drives 1 m while
 *     listening; if the link is fine on average, no search is started.
 *   - It tries several directions around the best place, because a step toward
 *     the weak neighbour cannot leave the shadow of an obstacle straight ahead.
 *   - It uses packets heard while driving, which averages out the fading, and
 *     the end vehicles beacon faster while RV2 reports SEARCH.
 *   - It remembers the visited places with their mean margin and number of
 *     samples, and finishes at the one it can trust most (FR-08). A place that
 *     looked good for one or two packets does not win against a proven one.
 *   - It stops. A link must stay weak for ADAPT_CONFIRM before RV2 moves. After
 *     each search it waits longer (1, 3, then ADAPT_PAUSE = 30 minutes), and all
 *     searches stay within ADAPT_LEASH of the first one. The count starts again
 *     after 10 stable minutes, or when the surroundings or a neighbour change.
 *   - After somebody carried a vehicle it starts again at once. If a link is lost
 *     and the last good place (or the middle between the neighbours) is outside
 *     the leash, RV2 drives there first and goes around obstacles.
 */
#ifndef LRN_POSITION_H
#define LRN_POSITION_H
#include "lrn_link.h"
#include "lrn_nav.h"

#define LRN_PLACES 12
typedef struct { lrn_vec2_t at; float mean, n; } lrn_place_t; /* margin of the weaker link */

typedef struct {
    lrn_state_t state;
    lrn_strategy_t strategy;
    bool stopped_by_operator;
    bool has_good;
    lrn_vec2_t good;           /* last position with both links GOOD */
    uint32_t cooldown_until;
    bool goto_active;
    /* search */
    bool driving, lost_search, other_was_good;
    int weak;                  /* index of the link being repaired */
    uint32_t listen_since;
    float budget_used, step_start_odo;
    uint8_t sidesteps;
    bool discarded;
    /* adaptive search */
    lrn_vec2_t centre;
    float centre_score, base_heading, radius;
    int probe;
    bool verifying;
    lrn_place_t place[LRN_PLACES];
    int n_places;
    float hold_mean[2], hold_n[2]; /* long average at the holding position */
    uint32_t hold_total[2];
    bool neighbour_moved;
    /* adaptive: when to stop trying */
    uint8_t searches;          /* since the links were last stable */
    lrn_vec2_t home;           /* where the first of them began; the leash is tied here */
    bool was_bad, was_good;
    uint32_t bad_since, good_since;
    float parked_mean;         /* long average of the weaker link after parking */
    bool parked_known;
    /* adaptive: after a vehicle was carried */
    bool carried;              /* no need to wait: the link did not just fade */
    bool homing, sidestepping;
    lrn_vec2_t target;
    int detours;
    float detour_side;
} lrn_position_t;

typedef struct {
    lrn_link_t *link[2];       /* to EV1 and EV3 */
    bool peer_known[2];
    lrn_vec2_t peer[2];
    bool peer_moving[2];
    lrn_batt_t batt;
} lrn_position_input_t;

typedef void (*lrn_position_event_t)(void *user, lrn_event_t e, int32_t a, int32_t b);

void lrn_position_init(lrn_position_t *p);
/* A vehicle was carried to another place. keep_good: the last good position of RV2
 * still counts, which is not the case after an end vehicle was moved. */
void lrn_position_restart(lrn_position_t *p, bool keep_good, uint32_t now);
void lrn_position_tick(lrn_position_t *p, const lrn_config_t *c, lrn_nav_t *nav,
                       const lrn_position_input_t *in, uint32_t now,
                       lrn_position_event_t ev, void *user);
#endif
