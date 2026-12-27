/* Relay protocol: queueing, listen-before-talk, forwarding, duplicate
 * suppression, end-to-end ACK with retries, duty cycle (FR-04, 21-23, 34-36). */
#ifndef LRN_PROTOCOL_H
#define LRN_PROTOCOL_H
#include "lrn_airtime.h"
#include "lrn_packet.h"

#define LRN_SEEN 32
#define LRN_TXQ 12
#define LRN_PENDING 8

/* What the platform provides. On the ESP32 these wrap RadioLib. */
typedef struct {
    bool (*transmit)(void *user, const uint8_t *frame, size_t len); /* non-blocking */
    bool (*channel_busy)(void *user);                               /* CAD */
    uint32_t (*random)(void *user);
    void (*event)(void *user, lrn_event_t ev, int32_t a, int32_t b, const void *data, size_t len);
    void *user;
} lrn_hal_t;

typedef struct {
    uint8_t frame[LRN_MAX_FRAME];
    uint8_t len, type;
    int8_t pending;            /* index of the message waiting for an ACK, or -1 */
    bool used, forwarded, reported;
    uint32_t not_before, queued_at;
} lrn_tx_t;

typedef struct {
    bool used, on_air;
    uint8_t frame[LRN_MAX_FRAME];
    uint8_t len, type, attempts;
    uint16_t id;
    uint32_t deadline;
} lrn_pending_t;

typedef struct {
    const lrn_config_t *cfg;
    const lrn_hal_t *hal;
    lrn_keys_t keys;
    uint8_t id;
    bool relay;
    uint16_t next_id;
    struct { uint8_t src; uint16_t id; uint32_t at; bool used; } seen[LRN_SEEN];
    uint8_t seen_head;
    lrn_tx_t txq[LRN_TXQ];
    lrn_pending_t pending[LRN_PENDING];
    lrn_duty_t duty;
    bool transmitting;
    uint32_t tx_until, next_try;
    uint32_t n_invalid, n_duplicate, n_forwarded, n_retry, n_dropped;
} lrn_proto_t;

typedef enum { LRN_RX_INVALID, LRN_RX_DUPLICATE, LRN_RX_OTHER, LRN_RX_FOR_ME } lrn_rx_t;

/* first_id: boot-epoch offset kept in NVS, so IDs do not restart after a reset. */
void lrn_proto_init(lrn_proto_t *p, const lrn_config_t *cfg, const lrn_hal_t *hal,
                    uint8_t id, bool relay, const uint8_t key[16], uint16_t first_id);
/* Queues a packet. Returns its message ID, or -1 if there is no room. */
int32_t lrn_proto_send(lrn_proto_t *p, uint8_t type, uint8_t dst, const void *payload, size_t len, uint32_t now);
/* Handles a received frame: validates, forwards and acknowledges. */
lrn_rx_t lrn_proto_rx(lrn_proto_t *p, const uint8_t *frame, size_t len, uint32_t now, lrn_packet_t *out);
void lrn_proto_tx_done(lrn_proto_t *p, uint32_t now);
void lrn_proto_tick(lrn_proto_t *p, uint32_t now);
#endif
