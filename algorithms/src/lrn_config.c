#include "lrn_config.h"
#include <string.h>

void lrn_config_defaults(lrn_config_t *c)
{
    memset(c, 0, sizeof *c);
    c->sf = 11; c->bw_hz = 250000; c->cr = 5; c->preamble = 8;
    c->snr_margin_db = 5.0f; c->hysteresis_db = 2.0f; c->avg_window = 3;
    c->beacon_interval_ms = 10000; c->beacon_timeout_ms = 30000; c->fast_beacon_ms = 3000;
    c->strategy = LRN_STRAT_DOCUMENTED;
    c->step_m = 2.0f; c->max_search_m = 12.0f; c->ev_max_m = 20.0f; c->arrive_m = 5.0f;
    c->cooldown_ms = 60000;
    c->adapt_step_m = 4.0f; c->adapt_max_m = 45.0f; c->adapt_leash_m = 30.0f;
    c->adapt_confirm_ms = 45000; c->adapt_pause_ms = 1800000;
    c->speed_mps = 0.3f;
    c->telemetry_interval_ms = 25000; c->ack_timeout_ms = 5000; c->max_retry = 2;
    c->relay_dedup_ms = 3000; c->duty_limit = 0.10f;
    c->batt_low_v = 6.8f; c->batt_critical_v = 6.4f;
}

typedef struct { const char *key; char type; size_t off; float scale, lo, hi; } entry_t;
#define E(k, t, f, s, lo, hi) { k, t, offsetof(lrn_config_t, f), s, lo, hi }
static const entry_t TABLE[] = {
    E("SF", 'i', sf, 1, 7, 12),
    E("BW_KHZ", 'i', bw_hz, 1000, 125, 500),
    E("CR", 'i', cr, 1, 5, 8),
    E("PREAMBLE", 'i', preamble, 1, 6, 64),
    E("SNR_MARGIN", 'f', snr_margin_db, 1, 0, 20),
    E("HYSTERESIS", 'f', hysteresis_db, 1, 0, 10),
    E("LINK_AVG_WINDOW", 'i', avg_window, 1, 1, 8),
    E("BEACON_INTERVAL", 'u', beacon_interval_ms, 1000, 1, 300),
    E("BEACON_TIMEOUT", 'u', beacon_timeout_ms, 1000, 3, 900),
    E("FAST_BEACON", 'u', fast_beacon_ms, 1000, 1, 300),
    E("STRATEGY", 'i', strategy, 1, 0, 2),
    E("STEP_LENGTH", 'f', step_m, 1, 0.2f, 20),
    E("MAX_SEARCH_DIST", 'f', max_search_m, 1, 1, 200),
    E("EV_MAX_DIST", 'f', ev_max_m, 1, 0, 100),
    E("ARRIVE_RADIUS", 'f', arrive_m, 1, 0.5f, 20),
    E("SEARCH_COOLDOWN", 'u', cooldown_ms, 1000, 0, 3600),
    E("ADAPT_STEP", 'f', adapt_step_m, 1, 0.5f, 20),
    E("ADAPT_MAX_DIST", 'f', adapt_max_m, 1, 1, 300),
    E("ADAPT_LEASH", 'f', adapt_leash_m, 1, 1, 200),
    E("ADAPT_CONFIRM", 'u', adapt_confirm_ms, 1000, 0, 600),
    E("ADAPT_PAUSE", 'u', adapt_pause_ms, 1000, 60, 36000),
    E("SPEED", 'f', speed_mps, 1, 0.05f, 0.5f), /* NFR-08: <= 0.5 m/s */
    E("TELEMETRY_INTERVAL", 'u', telemetry_interval_ms, 1000, 5, 600),
    E("ACK_TIMEOUT", 'u', ack_timeout_ms, 1000, 1, 60),
    E("MAX_RETRY", 'i', max_retry, 1, 0, 8),
    E("RELAY_DEDUP", 'u', relay_dedup_ms, 1000, 0, 3600),
    E("DUTY_LIMIT", 'f', duty_limit, 1, 0.001f, 0.10f), /* C-02 */
    E("BATT_LOW", 'f', batt_low_v, 1, 6.0f, 8.4f),
    E("BATT_CRITICAL", 'f', batt_critical_v, 1, 6.0f, 8.4f),
};

bool lrn_config_set(lrn_config_t *c, const char *key, float value)
{
    for (size_t i = 0; i < sizeof TABLE / sizeof *TABLE; i++) {
        const entry_t *e = &TABLE[i];
        if (strcmp(e->key, key) != 0) continue;
        if (!(value >= e->lo && value <= e->hi)) return false;
        char *p = (char *)c + e->off;
        float v = value * e->scale;
        if (e->type == 'f') *(float *)(void *)p = v;
        else if (e->type == 'i') *(int *)(void *)p = (int)(v + 0.5f);
        else *(uint32_t *)(void *)p = (uint32_t)(v + 0.5f);
        return true;
    }
    return false;
}

static bool parse_number(const char *s, const char *end, float *out)
{
    float v = 0, frac = 0, sign = 1;
    bool any = false;
    if (s < end && *s == '-') { sign = -1; s++; }
    for (; s < end; s++) {
        if (*s >= '0' && *s <= '9') {
            any = true;
            if (frac > 0) { v += (float)(*s - '0') * frac; frac *= 0.1f; }
            else v = v * 10 + (float)(*s - '0');
        } else if (*s == '.' && frac == 0) frac = 0.1f;
        else return false;
    }
    *out = sign * v;
    return any;
}

int lrn_config_parse(lrn_config_t *c, const char *text)
{
    int bad = 0;
    while (*text) {
        const char *eol = text;
        while (*eol && *eol != '\n') eol++;
        const char *a = text, *b = a;
        while (b < eol && *b != '#') b++;
        while (a < b && (*a == ' ' || *a == '\t')) a++;
        while (b > a && (b[-1] == ' ' || b[-1] == '\t' || b[-1] == '\r')) b--;
        if (a < b) {
            const char *eq = a;
            while (eq < b && *eq != '=') eq++;
            const char *ke = eq, *vs = eq < b ? eq + 1 : b;
            while (ke > a && (ke[-1] == ' ' || ke[-1] == '\t')) ke--;
            while (vs < b && (*vs == ' ' || *vs == '\t')) vs++;
            char key[24];
            size_t n = (size_t)(ke - a);
            float v;
            if (eq == b || n == 0 || n >= sizeof key || !parse_number(vs, b, &v)) bad++;
            else {
                memcpy(key, a, n);
                key[n] = 0;
                if (!lrn_config_set(c, key, v)) bad++;
            }
        }
        text = *eol ? eol + 1 : eol;
    }
    return bad;
}

float lrn_snr_floor(int sf) { return -7.5f - 2.5f * (float)(sf - 7); }
