/* Link monitor: filtered RSSI/SNR per neighbour and GOOD / WEAK / LOST state
 * with hysteresis (FR-01, FR-02, FR-10, FR-13). */
#ifndef LRN_LINK_H
#define LRN_LINK_H
#include "lrn_config.h"

#define LRN_WINDOW_MAX 8

typedef struct {
    uint8_t peer;
    lrn_link_state_t state;
    float rssi[LRN_WINDOW_MAX], snr[LRN_WINDOW_MAX];
    uint8_t head, count;       /* ring buffer of the averaging window */
    uint8_t fresh;             /* packets heard since the last discard */
    bool heard;                /* heard at least once since start-up */
    uint32_t last_rx_ms;
    uint32_t total;            /* packets heard since start-up */
    float last_snr;
    bool seq_valid;
    uint8_t last_seq;
    uint32_t beacons_seen, beacons_missed;
} lrn_link_t;

void lrn_link_init(lrn_link_t *l, uint8_t peer);
/* Adds one measured packet. Returns true if the link state changed. */
bool lrn_link_rx(lrn_link_t *l, const lrn_config_t *c, float rssi, float snr, uint32_t now);
/* Beacon sequence tracking. With penalise=true every missed beacon counts as a
 * sample at the demodulation floor: averaging only the packets that survived
 * makes a dying link look better than it is. */
void lrn_link_beacon(lrn_link_t *l, const lrn_config_t *c, uint8_t seq, float rssi, bool penalise);
/* Checks the beacon timeout. Returns true if the link has just become LOST. */
bool lrn_link_tick(lrn_link_t *l, const lrn_config_t *c, uint32_t now);
/* Drops samples taken at an earlier position; the state is kept. */
void lrn_link_discard(lrn_link_t *l);
float lrn_link_rssi(const lrn_link_t *l);
float lrn_link_snr(const lrn_link_t *l);
/* Filtered SNR above the demodulation floor. */
float lrn_link_margin(const lrn_link_t *l, const lrn_config_t *c);
#endif
