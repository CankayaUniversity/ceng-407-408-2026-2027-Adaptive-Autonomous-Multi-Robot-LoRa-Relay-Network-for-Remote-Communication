#include "lrn_vehicle.h"
#include <string.h>

static void event(lrn_vehicle_t *v, lrn_event_t e, int32_t a, int32_t b, const void *d, size_t n)
{
    if (v->hal.event) v->hal.event(v->hal.user, e, a, b, d, n);
}

/* A state change is announced with an immediate beacon, so the neighbours
 * learn quickly that RV2 is searching or that an end vehicle has moved. */
static void position_event(void *user, lrn_event_t e, int32_t a, int32_t b)
{
    lrn_vehicle_t *v = user;
    if (e == LRN_EV_STATE) v->next_beacon = v->now;
    event(v, e, a, b, NULL, 0);
}

void lrn_vehicle_init(lrn_vehicle_t *v, const lrn_config_t *cfg, const lrn_hal_t *hal, uint8_t id,
                      const uint8_t key[16], uint16_t first_msg_id, lrn_geo_t map_ref, uint32_t now)
{
    memset(v, 0, sizeof *v);
    v->cfg = *cfg;
    v->hal = *hal;
    v->id = id;
    v->map_ref = map_ref;
    v->now = v->last_tick = now;
    lrn_proto_init(&v->proto, &v->cfg, &v->hal, id, id == LRN_RV2, key, first_msg_id);
    if (id == LRN_RV2) {
        lrn_link_init(&v->link[0], LRN_EV1);
        lrn_link_init(&v->link[1], LRN_EV3);
        v->n_links = 2;
    } else {
        lrn_link_init(&v->link[0], LRN_RV2);
        v->n_links = 1;
    }
    lrn_nav_init(&v->nav);
    lrn_position_init(&v->pos);
    v->batt_v = 8.4f;
    /* Spread the first transmissions, the vehicles may start together. */
    v->next_beacon = now + 300 + 900u * id;
    v->next_telemetry = now + 5000 + 4000u * id;
}

static int link_index(const lrn_vehicle_t *v, uint8_t peer)
{
    for (int i = 0; i < v->n_links; i++)
        if (v->link[i].peer == peer) return i;
    return -1;
}

void lrn_vehicle_set_peer(lrn_vehicle_t *v, uint8_t peer, lrn_geo_t where)
{
    int i = link_index(v, peer);
    if (i < 0) return;
    v->peer[i] = lrn_geo_to_local(v->map_ref, where);
    v->peer_known[i] = true;
}

bool lrn_vehicle_moving(const lrn_vehicle_t *v) { return v->nav.mode != LRN_NAV_IDLE; }
bool lrn_vehicle_motors_enabled(const lrn_vehicle_t *v) { return v->batt != LRN_BATT_CRITICAL; }

/* ---- battery (FR-27..29) ---- */

static void battery(lrn_vehicle_t *v, float volts)
{
    v->batt_v += 0.1f * (volts - v->batt_v); /* motor current causes short dips */
    lrn_batt_t s = v->batt;
    if (v->batt_v < v->cfg.batt_critical_v) s = LRN_BATT_CRITICAL;
    else if (v->batt_v < v->cfg.batt_low_v) { if (s != LRN_BATT_CRITICAL) s = LRN_BATT_LOW; }
    else if (v->batt_v > v->cfg.batt_low_v + 0.2f) s = LRN_BATT_OK;
    if (s != v->batt) {
        v->batt = s;
        event(v, LRN_EV_BATTERY, s, 0, NULL, 0);
    }
}

/* ---- commands ---- */

static bool execute(lrn_vehicle_t *v, uint8_t cmd, lrn_geo_t where)
{
    bool ok = false;
    lrn_position_t *p = &v->pos;
    switch (cmd) {
    case LRN_CMD_STOP:
        lrn_nav_stop(&v->nav); /* at once, not at the next control tick (NFR-08) */
        p->stopped_by_operator = true;
        ok = true;
        break;
    case LRN_CMD_RESUME:
        p->stopped_by_operator = false;
        if (p->state != LRN_ST_SEARCH && p->state != LRN_ST_RETURN)
            lrn_position_restart(p, true, v->now); /* try again now, also after RV2 was carried */
        ok = v->batt == LRN_BATT_OK;
        break;
    case LRN_CMD_GOTO: {
        lrn_vec2_t t = lrn_geo_to_local(v->map_ref, where);
        bool allowed = v->id == LRN_RV2 || lrn_dist(t, v->deploy) <= v->cfg.ev_max_m;
        if (v->deployed && v->nav.has_fix && allowed && v->batt == LRN_BATT_OK && !p->stopped_by_operator) {
            lrn_nav_goto(&v->nav, t, 1.5f, v->now, &v->cfg);
            p->goto_active = true;
            p->driving = p->homing = false;
            lrn_state_t old = p->state;
            p->state = LRN_ST_RETURN;
            position_event(v, LRN_EV_STATE, old, LRN_ST_RETURN);
            ok = true;
        }
        break;
    }
    default: break;
    }
    event(v, LRN_EV_CMD_EXECUTED, cmd, ok, NULL, 0);
    return ok;
}

int32_t lrn_vehicle_command(lrn_vehicle_t *v, uint8_t target, lrn_cmd_t cmd, lrn_geo_t where, uint32_t now)
{
    v->now = now;
    if (target == v->id) { execute(v, (uint8_t)cmd, where); return 0; }
    uint8_t body[9];
    body[0] = (uint8_t)cmd;
    lrn_put32(body + 1, (uint32_t)where.lat_e7);
    lrn_put32(body + 5, (uint32_t)where.lon_e7);
    return lrn_proto_send(&v->proto, LRN_PKT_COMMAND, target, body, sizeof body, now);
}

int32_t lrn_vehicle_chat(lrn_vehicle_t *v, const char *text, size_t len, uint32_t now)
{
    if (v->id == LRN_RV2) return -1;
    return lrn_proto_send(&v->proto, LRN_PKT_DATA, v->id == LRN_EV1 ? LRN_EV3 : LRN_EV1, text, len, now);
}

/* ---- telemetry ---- */

void lrn_vehicle_telemetry(const lrn_vehicle_t *v, lrn_telemetry_t *t)
{
    memset(t, 0, sizeof *t);
    t->has_fix = v->nav.has_fix;
    if (t->has_fix) {
        lrn_geo_t g = lrn_local_to_geo(v->map_ref, v->nav.est);
        t->lat_e7 = g.lat_e7;
        t->lon_e7 = g.lon_e7;
    }
    t->batt_v = v->batt_v;
    t->uptime_s = v->now / 1000;
    t->state = (uint8_t)v->pos.state;
    t->batt = (uint8_t)v->batt;
    for (int i = 0; i < v->n_links; i++) {
        t->link[i].peer = v->link[i].peer;
        t->link[i].state = (uint8_t)v->link[i].state;
        t->link[i].rssi = lrn_link_rssi(&v->link[i]);
        t->link[i].snr = lrn_link_snr(&v->link[i]);
    }
}

/* ---- receive ---- */

void lrn_vehicle_rx(lrn_vehicle_t *v, const uint8_t *frame, size_t len, float rssi, float snr, uint32_t now)
{
    lrn_packet_t pk;
    v->now = now;
    lrn_rx_t r = lrn_proto_rx(&v->proto, frame, len, now, &pk);
    if (r == LRN_RX_INVALID) return;

    /* Only an unforwarded packet was transmitted by its source, so only then
     * does the measured RSSI/SNR belong to that neighbour. */
    int i = pk.hops == 0 ? link_index(v, pk.src) : -1;
    if (i >= 0) {
        lrn_link_t *l = &v->link[i];
        bool was_lost = l->state == LRN_LINK_LOST;
        uint32_t silence = now - l->last_rx_ms;
        if (pk.type == LRN_PKT_BEACON && pk.len == 4)
            lrn_link_beacon(l, &v->cfg, pk.payload[3], rssi, v->cfg.strategy == LRN_STRAT_ADAPTIVE && !was_lost);
        if (lrn_link_rx(l, &v->cfg, rssi, snr, now)) event(v, LRN_EV_LINK, l->peer, l->state, NULL, 0);
        if (was_lost) event(v, LRN_EV_LINK_RECOVERED, l->peer, (int32_t)(silence / 1000), NULL, 0);
        if (pk.type == LRN_PKT_BEACON && pk.len == 4) {
            v->peer_moving[i] = pk.payload[2] & 1;
            if (pk.src == LRN_RV2) v->rv2_searching = pk.payload[1] == LRN_ST_SEARCH;
        }
    }
    if (pk.type == LRN_PKT_TELEMETRY && pk.len == LRN_TELEMETRY_LEN && r != LRN_RX_DUPLICATE) {
        lrn_telemetry_t t;
        lrn_telemetry_unpack(pk.payload, &t);
        lrn_geo_t g = { t.lat_e7, t.lon_e7 };
        if (t.has_fix) lrn_vehicle_set_peer(v, pk.src, g); /* RV2 overhears EV1 */
        if (r == LRN_RX_FOR_ME) event(v, LRN_EV_TELEMETRY, pk.src, 0, &t, sizeof t);
    }
    if (pk.dst != v->id) return;
    if (pk.type == LRN_PKT_DATA && r == LRN_RX_FOR_ME)
        event(v, LRN_EV_CHAT_RECEIVED, pk.id, pk.src, pk.payload, pk.len);
    if (pk.type == LRN_PKT_COMMAND && pk.len == 9) {
        if (r == LRN_RX_FOR_ME) {
            lrn_geo_t g = { (int32_t)lrn_get32(pk.payload + 1), (int32_t)lrn_get32(pk.payload + 5) };
            v->last_cmd_status = execute(v, pk.payload[0], g);
        }
        uint8_t body[3] = { (uint8_t)(pk.id >> 8), (uint8_t)pk.id, v->last_cmd_status };
        lrn_proto_send(&v->proto, LRN_PKT_ACK, pk.src, body, 3, now);
    }
}

void lrn_vehicle_tx_done(lrn_vehicle_t *v, uint32_t now) { v->now = now; lrn_proto_tx_done(&v->proto, now); }

/* ---- periodic work ---- */

void lrn_vehicle_radio(lrn_vehicle_t *v, uint32_t now)
{
    v->now = now;
    if (lrn_time_reached(now, v->next_beacon)) {
        /* 4 bytes: role, state, flags (moving, battery), sequence. */
        uint8_t body[4] = { v->id, (uint8_t)v->pos.state,
                            (uint8_t)((lrn_vehicle_moving(v) ? 1 : 0) | v->batt << 1), v->beacon_seq++ };
        lrn_proto_send(&v->proto, LRN_PKT_BEACON, LRN_BROADCAST, body, 4, now);
        bool fast = v->cfg.strategy == LRN_STRAT_ADAPTIVE && v->rv2_searching && v->id != LRN_RV2 &&
                    v->link[0].state != LRN_LINK_LOST;
        uint32_t t = fast ? v->cfg.fast_beacon_ms : v->cfg.beacon_interval_ms;
        /* +-10 % jitter: EV1 and EV3 cannot hear each other, so without it their
         * beacons could collide at RV2 again and again. */
        v->next_beacon = now + t - t / 10 + v->hal.random(v->hal.user) % (t / 5 + 1);
    }
    if (lrn_time_reached(now, v->next_telemetry)) {
        v->next_telemetry = now + v->cfg.telemetry_interval_ms;
        lrn_telemetry_t t;
        lrn_vehicle_telemetry(v, &t);
        if (v->id == LRN_EV3) event(v, LRN_EV_TELEMETRY, v->id, 0, &t, sizeof t);
        else {
            uint8_t body[LRN_TELEMETRY_LEN];
            lrn_telemetry_pack(&t, body);
            lrn_proto_send(&v->proto, LRN_PKT_TELEMETRY, LRN_EV3, body, sizeof body, now);
        }
    }
    lrn_proto_tick(&v->proto, now);
}

/* End vehicles never search: HOLD, RETURN (operator goto) and SAFE_STOP only. */
static void end_vehicle_tick(lrn_vehicle_t *v)
{
    lrn_position_t *p = &v->pos;
    lrn_state_t old = p->state, s = old;
    if (old == LRN_ST_DEPLOY) { if (v->link[0].heard && v->nav.has_fix) s = LRN_ST_HOLD; }
    else if (v->batt != LRN_BATT_OK || p->stopped_by_operator) s = LRN_ST_SAFE_STOP;
    else if (old == LRN_ST_SAFE_STOP) s = LRN_ST_HOLD;
    else if (old == LRN_ST_RETURN) {
        if (v->nav.mode == LRN_NAV_IDLE) { s = LRN_ST_HOLD; p->goto_active = false; }
        else if (lrn_dist(v->nav.est, v->deploy) > v->cfg.ev_max_m) { lrn_nav_stop(&v->nav); s = LRN_ST_HOLD; }
    }
    if (s == LRN_ST_SAFE_STOP) lrn_nav_stop(&v->nav);
    if (s != old) { p->state = s; position_event(v, LRN_EV_STATE, old, s); }
}

void lrn_vehicle_tick(lrn_vehicle_t *v, const lrn_sensors_t *s, uint32_t now)
{
    float dt = (float)(now - v->last_tick) / 1000;
    v->now = v->last_tick = now;
    battery(v, s->batt_v);

    for (int i = 0; i < v->n_links; i++)
        if (lrn_link_tick(&v->link[i], &v->cfg, now)) {
            v->peer_moving[i] = false;
            if (v->link[i].peer == LRN_RV2) v->rv2_searching = false;
            event(v, LRN_EV_LINK, v->link[i].peer, LRN_LINK_LOST, NULL, 0);
        }

    lrn_nav_input_t in = { s->gps_new, {0, 0}, s->heading_valid, s->heading, s->obstacle };
    if (s->gps_new) in.gps = lrn_geo_to_local(v->map_ref, s->gps);
    lrn_nav_update(&v->nav, &v->cfg, &in, now, dt);

    if (v->id == LRN_RV2) {
        lrn_position_input_t pi = { { &v->link[0], &v->link[1] },
                                    { v->peer_known[0], v->peer_known[1] },
                                    { v->peer[0], v->peer[1] },
                                    { v->peer_moving[0], v->peer_moving[1] }, v->batt };
        lrn_position_tick(&v->pos, &v->cfg, &v->nav, &pi, now, position_event, v);
    } else end_vehicle_tick(v);

    if (!v->deployed && v->pos.state != LRN_ST_DEPLOY && v->nav.has_fix) {
        v->deployed = true;
        v->deploy = v->nav.est;
    }
}
