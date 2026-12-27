#include "lrn_link.h"
#include <string.h>

void lrn_link_init(lrn_link_t *l, uint8_t peer)
{
    memset(l, 0, sizeof *l);
    l->peer = peer;
}

static void push(lrn_link_t *l, const lrn_config_t *c, float rssi, float snr)
{
    uint8_t w = (uint8_t)c->avg_window;
    if (l->head >= w || l->count > w) l->head = l->count = 0; /* window was reconfigured */
    l->rssi[l->head] = rssi;
    l->snr[l->head] = snr;
    l->head = (uint8_t)((l->head + 1) % w);
    if (l->count < w) l->count++;
}

static float mean(const float *v, uint8_t n)
{
    float s = 0;
    for (uint8_t i = 0; i < n; i++) s += v[i];
    return n ? s / (float)n : 0;
}

float lrn_link_rssi(const lrn_link_t *l) { return mean(l->rssi, l->count); }
float lrn_link_snr(const lrn_link_t *l) { return mean(l->snr, l->count); }

float lrn_link_margin(const lrn_link_t *l, const lrn_config_t *c)
{
    return lrn_link_snr(l) - lrn_snr_floor(c->sf);
}

bool lrn_link_rx(lrn_link_t *l, const lrn_config_t *c, float rssi, float snr, uint32_t now)
{
    lrn_link_state_t before = l->state;
    if (before == LRN_LINK_LOST) lrn_link_discard(l); /* old samples are stale */
    push(l, c, rssi, snr);
    if (l->fresh < 255) l->fresh++;
    l->heard = true;
    l->last_rx_ms = now;
    l->last_snr = snr;
    l->total++;

    float m = lrn_link_margin(l, c);
    if (m < c->snr_margin_db) l->state = LRN_LINK_WEAK;
    else if (m > c->snr_margin_db + c->hysteresis_db) l->state = LRN_LINK_GOOD;
    else if (before != LRN_LINK_GOOD) l->state = LRN_LINK_WEAK; /* inside the band: keep */
    return l->state != before;
}

void lrn_link_beacon(lrn_link_t *l, const lrn_config_t *c, uint8_t seq, float rssi, bool penalise)
{
    if (l->seq_valid) {
        uint8_t gap = (uint8_t)(seq - l->last_seq);
        if (gap > 1 && gap < 32) { /* larger: the neighbour restarted */
            l->beacons_missed += (uint32_t)(gap - 1);
            for (uint8_t i = 1; penalise && i < gap && i < c->avg_window; i++)
                push(l, c, l->count ? lrn_link_rssi(l) : rssi, lrn_snr_floor(c->sf));
        }
    }
    l->seq_valid = true;
    l->last_seq = seq;
    l->beacons_seen++;
}

bool lrn_link_tick(lrn_link_t *l, const lrn_config_t *c, uint32_t now)
{
    if (!l->heard || l->state == LRN_LINK_LOST) return false;
    if (now - l->last_rx_ms < c->beacon_timeout_ms) return false;
    l->state = LRN_LINK_LOST;
    return true;
}

void lrn_link_discard(lrn_link_t *l) { l->head = l->count = l->fresh = 0; }
