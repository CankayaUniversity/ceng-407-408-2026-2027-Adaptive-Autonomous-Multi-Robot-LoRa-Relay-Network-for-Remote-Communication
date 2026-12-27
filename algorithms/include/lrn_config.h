/* Run-time parameters (System Architecture 4.4). Defaults are the documented
 * values; every field can be changed from a text file without recompiling. */
#ifndef LRN_CONFIG_H
#define LRN_CONFIG_H
#include "lrn_types.h"

typedef struct {
    /* radio */
    int sf;                    /* 7..12 */
    int bw_hz;
    int cr;                    /* 5..8, meaning 4/5..4/8 */
    int preamble;
    /* link monitor */
    float snr_margin_db;       /* SNR_MARGIN: WEAK below floor + margin */
    float hysteresis_db;       /* HYSTERESIS: GOOD above WEAK + hysteresis */
    int avg_window;            /* LINK_AVG_WINDOW, 1..8 */
    uint32_t beacon_interval_ms;
    uint32_t beacon_timeout_ms;
    uint32_t fast_beacon_ms;   /* beacon interval while RV2 searches (adaptive) */
    /* positioning */
    int strategy;              /* lrn_strategy_t */
    float step_m;              /* STEP_LENGTH */
    float max_search_m;        /* MAX_SEARCH_DIST */
    float ev_max_m;            /* EV_MAX_DIST */
    float arrive_m;            /* arrival radius of RETURN */
    uint32_t cooldown_ms;      /* SEARCH_COOLDOWN */
    float adapt_step_m;        /* first probe distance of the adaptive search */
    float adapt_max_m;         /* driving budget of one adaptive search */
    float adapt_leash_m;       /* largest distance from where the search began */
    uint32_t adapt_confirm_ms; /* a link must stay weak this long before RV2 moves */
    uint32_t adapt_pause_ms;   /* pause after the third search without lasting success */
    float speed_mps;           /* driving speed used to time a step (<= 0.5) */
    /* relay protocol */
    uint32_t telemetry_interval_ms;
    uint32_t ack_timeout_ms;
    int max_retry;
    uint32_t relay_dedup_ms;   /* RV2 forgets a forwarded ID after this time, so
                                * a retry passes. 0 = never (as documented). */
    float duty_limit;          /* 0.10 = 360 s per hour */
    /* battery */
    float batt_low_v, batt_critical_v;
} lrn_config_t;

void lrn_config_defaults(lrn_config_t *c);
/* Sets one parameter by name. False if the name is unknown or out of range. */
bool lrn_config_set(lrn_config_t *c, const char *key, float value);
/* Parses "KEY=VALUE" lines; '#' starts a comment. Returns rejected lines. */
int lrn_config_parse(lrn_config_t *c, const char *text);
/* Lowest SNR at which the spreading factor can be demodulated. */
float lrn_snr_floor(int sf);
#endif
