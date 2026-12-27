#include "lrn_protocol.h"
#include <string.h>

void lrn_proto_init(lrn_proto_t *p, const lrn_config_t *cfg, const lrn_hal_t *hal,
                    uint8_t id, bool relay, const uint8_t key[16], uint16_t first_id)
{
    memset(p, 0, sizeof *p);
    p->cfg = cfg; p->hal = hal; p->id = id; p->relay = relay; p->next_id = first_id;
    lrn_keys_init(&p->keys, key);
    lrn_duty_init(&p->duty);
}

static void event(lrn_proto_t *p, lrn_event_t e, int32_t a, int32_t b)
{
    if (p->hal->event) p->hal->event(p->hal->user, e, a, b, NULL, 0);
}

static uint32_t rnd(lrn_proto_t *p, uint32_t lo, uint32_t hi)
{
    return lo + p->hal->random(p->hal->user) % (hi - lo + 1);
}

static uint32_t airtime_ms(const lrn_proto_t *p, size_t len)
{
    return (lrn_airtime_us(p->cfg, len) + 999) / 1000;
}

/* Lower value = sent first. */
static int priority(const lrn_tx_t *t)
{
    switch (t->type) {
    case LRN_PKT_COMMAND: return 0;
    case LRN_PKT_ACK: return 1;
    case LRN_PKT_DATA: return t->forwarded ? 2 : 3;
    case LRN_PKT_BEACON: return 4;
    default: return 5;
    }
}

/* Share of the duty-cycle limit each class may fill. Routine traffic stops
 * first, so user messages and stop commands still have airtime. */
static float duty_share(uint8_t type)
{
    switch (type) {
    case LRN_PKT_COMMAND: case LRN_PKT_ACK: return 1.0f;
    case LRN_PKT_DATA: return 0.97f;
    case LRN_PKT_BEACON: return 0.93f;
    default: return 0.85f;
    }
}

static bool enqueue(lrn_proto_t *p, const uint8_t *frame, size_t len, int pending, bool forwarded,
                    uint32_t now, uint32_t delay)
{
    lrn_tx_t *slot = NULL;
    for (int i = 0; i < LRN_TXQ && !slot; i++)
        if (!p->txq[i].used) slot = &p->txq[i];
    if (!slot) { /* full: replace the least important packet */
        lrn_tx_t probe = { .type = (uint8_t)(frame[0] & 15), .forwarded = forwarded };
        for (int i = 0; i < LRN_TXQ; i++)
            if (p->txq[i].pending < 0 && priority(&p->txq[i]) > priority(&probe) &&
                (!slot || priority(&p->txq[i]) > priority(slot))) slot = &p->txq[i];
        p->n_dropped++;
        if (!slot) return false;
    }
    memcpy(slot->frame, frame, len);
    slot->len = (uint8_t)len;
    slot->type = frame[0] & 15;
    slot->pending = (int8_t)pending;
    slot->forwarded = forwarded;
    slot->reported = false;
    slot->used = true;
    slot->queued_at = now;
    slot->not_before = now + delay;
    return true;
}

int32_t lrn_proto_send(lrn_proto_t *p, uint8_t type, uint8_t dst, const void *payload, size_t len, uint32_t now)
{
    if (len > LRN_MAX_PAYLOAD) return -1;
    lrn_packet_t pk;
    memset(&pk, 0, sizeof pk);
    pk.type = type; pk.src = p->id; pk.dst = dst;
    pk.ttl = type == LRN_PKT_BEACON ? 0 : 1;
    pk.id = p->next_id;
    pk.len = (uint8_t)len;
    if (len) memcpy(pk.payload, payload, len);

    int slot = -1;
    if (type == LRN_PKT_DATA || type == LRN_PKT_COMMAND) {
        for (int i = 0; i < LRN_PENDING && slot < 0; i++)
            if (!p->pending[i].used) slot = i;
        if (slot < 0) return -1;
    }
    uint8_t frame[LRN_MAX_FRAME];
    size_t n = lrn_frame_build(&p->keys, &pk, frame);
    if (!enqueue(p, frame, n, slot, false, now, 0)) return -1;
    if (slot >= 0) {
        lrn_pending_t *w = &p->pending[slot];
        memcpy(w->frame, frame, n);
        w->len = (uint8_t)n; w->type = type; w->id = pk.id;
        w->used = true; w->on_air = false; w->attempts = 0;
    }
    p->next_id++;
    return pk.id;
}

/* Remembers a packet. Returns true if it was new; *age is the time since the
 * last copy that was accepted. */
static bool remember(lrn_proto_t *p, uint8_t src, uint16_t id, uint32_t now, uint32_t *age)
{
    for (int i = 0; i < LRN_SEEN; i++)
        if (p->seen[i].used && p->seen[i].src == src && p->seen[i].id == id) {
            *age = now - p->seen[i].at;
            if (p->cfg->relay_dedup_ms && *age >= p->cfg->relay_dedup_ms) p->seen[i].at = now;
            return false;
        }
    p->seen[p->seen_head].used = true;
    p->seen[p->seen_head].src = src;
    p->seen[p->seen_head].id = id;
    p->seen[p->seen_head].at = now;
    p->seen_head = (uint8_t)((p->seen_head + 1) % LRN_SEEN);
    *age = 0;
    return true;
}

static void acknowledge(lrn_proto_t *p, const lrn_packet_t *pk, uint8_t status, uint32_t now)
{
    uint8_t body[3] = { (uint8_t)(pk->id >> 8), (uint8_t)pk->id, status };
    lrn_packet_t a;
    memset(&a, 0, sizeof a);
    a.type = LRN_PKT_ACK; a.src = p->id; a.dst = pk->src; a.ttl = 1; a.id = p->next_id++;
    a.len = pk->type == LRN_PKT_COMMAND ? 3 : 2;
    memcpy(a.payload, body, a.len);
    uint8_t frame[LRN_MAX_FRAME];
    size_t n = lrn_frame_build(&p->keys, &a, frame);
    uint32_t delay = rnd(p, 20, 80);
    /* Heard directly: RV2 is about to repeat the same packet, let it finish. */
    if (pk->hops == 0 && !p->relay && pk->src != LRN_RV2)
        delay += airtime_ms(p, (size_t)LRN_HEADER + pk->len + LRN_TAG) + 150;
    enqueue(p, frame, n, -1, false, now, delay);
}

lrn_rx_t lrn_proto_rx(lrn_proto_t *p, const uint8_t *frame, size_t len, uint32_t now, lrn_packet_t *out)
{
    if (!lrn_frame_parse(&p->keys, frame, len, out)) { p->n_invalid++; return LRN_RX_INVALID; }
    if (out->src == p->id) return LRN_RX_OTHER; /* our own packet, repeated by RV2 */
    if (out->type == LRN_PKT_BEACON) return LRN_RX_FOR_ME;

    uint32_t age;
    bool fresh = remember(p, out->src, out->id, now, &age);
    if (out->dst != p->id) {
        /* A copy that arrives this late is a retry by the source, not an echo.
         * It has to pass, otherwise retries can never reach the destination. */
        bool retry = !fresh && p->cfg->relay_dedup_ms && age >= p->cfg->relay_dedup_ms;
        if (!fresh && !retry) { p->n_duplicate++; return LRN_RX_DUPLICATE; }
        if (p->relay && out->ttl > 0) {
            uint8_t copy[LRN_MAX_FRAME];
            memcpy(copy, frame, len);
            lrn_frame_hop(copy);
            if (enqueue(p, copy, len, -1, true, now, rnd(p, 10, 60))) p->n_forwarded++;
        }
        return LRN_RX_OTHER;
    }

    /* A repeated DATA packet means that the ACK was lost: acknowledge again.
     * Commands are acknowledged by the vehicle, which knows the result. */
    if (out->type == LRN_PKT_DATA && (fresh || age >= 2000)) acknowledge(p, out, 1, now);
    if (!fresh) { p->n_duplicate++; return LRN_RX_DUPLICATE; }

    if (out->type == LRN_PKT_ACK && out->len >= 2) {
        uint16_t id = (uint16_t)(out->payload[0] << 8 | out->payload[1]);
        for (int i = 0; i < LRN_PENDING; i++) {
            lrn_pending_t *w = &p->pending[i];
            if (!w->used || w->id != id) continue;
            w->used = false;
            for (int q = 0; q < LRN_TXQ; q++) /* cancel a retry that is still queued */
                if (p->txq[q].used && p->txq[q].pending == i) p->txq[q].used = false;
            if (w->type == LRN_PKT_DATA) event(p, LRN_EV_CHAT_DELIVERED, id, 0);
            else event(p, LRN_EV_CMD_ACKED, id, out->len > 2 ? out->payload[2] : 1);
        }
    }
    return LRN_RX_FOR_ME;
}

void lrn_proto_tx_done(lrn_proto_t *p, uint32_t now)
{
    p->transmitting = false;
    p->next_try = now + rnd(p, 20, 60);
}

static void check_pending(lrn_proto_t *p, uint32_t now)
{
    for (int i = 0; i < LRN_PENDING; i++) {
        lrn_pending_t *w = &p->pending[i];
        if (!w->used || !w->on_air || !lrn_time_reached(now, w->deadline)) continue;
        if (w->attempts > p->cfg->max_retry) {
            w->used = false;
            event(p, w->type == LRN_PKT_DATA ? LRN_EV_CHAT_FAILED : LRN_EV_CMD_FAILED, w->id, 0);
        } else if (enqueue(p, w->frame, w->len, i, false, now, rnd(p, 0, 400))) {
            w->on_air = false;
            p->n_retry++;
        }
    }
}

void lrn_proto_tick(lrn_proto_t *p, uint32_t now)
{
    if (p->transmitting) {
        if (!lrn_time_reached(now, p->tx_until)) return;
        p->transmitting = false; /* the radio never reported TX done */
    }
    check_pending(p, now);
    if (!lrn_time_reached(now, p->next_try)) return;

    lrn_tx_t *best = NULL;
    for (int i = 0; i < LRN_TXQ; i++) {
        lrn_tx_t *t = &p->txq[i];
        if (!t->used || !lrn_time_reached(now, t->not_before)) continue;
        if (!lrn_duty_allows(&p->duty, p->cfg, now, airtime_ms(p, t->len), duty_share(t->type))) {
            if (!t->reported) event(p, LRN_EV_DUTY_DEFERRED, t->type, 0);
            t->reported = true;
            /* Old beacons and telemetry are useless; the rest waits for airtime. */
            if (t->type == LRN_PKT_BEACON || t->type == LRN_PKT_TELEMETRY) t->used = false;
            continue;
        }
        if (!best || priority(t) < priority(best) ||
            (priority(t) == priority(best) && (int32_t)(t->queued_at - best->queued_at) < 0)) best = t;
    }
    if (!best) return;
    if (p->hal->channel_busy(p->hal->user)) { p->next_try = now + rnd(p, 60, 260); return; }
    if (!p->hal->transmit(p->hal->user, best->frame, best->len)) { p->next_try = now + 200; return; }

    uint32_t air = airtime_ms(p, best->len);
    lrn_duty_add(&p->duty, now, air);
    p->transmitting = true;
    p->tx_until = now + 2 * air + 500;
    best->used = false;
    if (best->pending >= 0) {
        lrn_pending_t *w = &p->pending[best->pending];
        w->on_air = true;
        w->attempts++;
        w->deadline = now + air + p->cfg->ack_timeout_ms;
        if (w->type == LRN_PKT_DATA) event(p, LRN_EV_CHAT_SENT, w->id, w->attempts);
    }
}
