/* Unit and integration tests. Run with: make -C algorithms test
 * Test names carry the related test ID of the System Architecture document. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lrn_graph.h"
#include "lrn_vehicle.h"

static int checks, failures;
#define CHECK(x) do { checks++; if (!(x)) { failures++; printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #x); } } while (0)
#define NEAR(a, b, tol) CHECK(fabs((double)(a) - (double)(b)) <= (tol))

static const uint8_t KEY[17] = "test-network-key";
static const lrn_geo_t REF = { 390000000, 320000000 };

static void unhex(const char *s, uint8_t *o) { for (; s[0]; s += 2) { unsigned v; sscanf(s, "%2x", &v); *o++ = (uint8_t)v; } }

/* ---------- T-12 crypto and packet validation ---------- */
static void test_crypto(void)
{
    uint8_t k[16], in[64], out[16], want[64];
    lrn_aes_t a;
    unhex("000102030405060708090a0b0c0d0e0f", k); /* FIPS-197 C.1 */
    unhex("00112233445566778899aabbccddeeff", in);
    unhex("69c4e0d86a7b0430d8cdb78070b4c55a", want);
    lrn_aes_init(&a, k);
    lrn_aes_encrypt(&a, in, out);
    CHECK(!memcmp(out, want, 16));

    unhex("2b7e151628aed2a6abf7158809cf4f3c", k); /* SP 800-38A F.5.1 */
    lrn_aes_init(&a, k);
    uint8_t ctr[16];
    unhex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff", ctr);
    unhex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51", in);
    unhex("874d6191b620e3261bef6864990db6ce9806f66b7970fdff8617187bb9fffdff", want);
    lrn_aes_ctr(&a, ctr, in, 32);
    CHECK(!memcmp(in, want, 32));

    lrn_aes_cmac(&a, in, 0, out); /* RFC 4493 */
    unhex("bb1d6929e95937287fa37d129b756746", want);
    CHECK(!memcmp(out, want, 16));
    unhex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e5130c81c46a35ce411", in);
    lrn_aes_cmac(&a, in, 16, out);
    unhex("070a16b46b4d4144f79bdd9dd04a287c", want);
    CHECK(!memcmp(out, want, 16));
    lrn_aes_cmac(&a, in, 40, out);
    unhex("dfa66747de9ae63030ca32611497c827", want);
    CHECK(!memcmp(out, want, 16));
}

static void test_packet(void)
{
    lrn_keys_t k, other;
    lrn_keys_init(&k, KEY);
    lrn_keys_init(&other, (const uint8_t *)"another-net-key!");
    lrn_packet_t p = { .type = LRN_PKT_DATA, .src = 1, .dst = 3, .ttl = 1, .id = 0xBEEF, .len = 12 }, q;
    memcpy(p.payload, "merhaba EV3!", 12);
    uint8_t f[LRN_MAX_FRAME];
    size_t n = lrn_frame_build(&k, &p, f);
    CHECK(n == 23);
    CHECK(memcmp(f + LRN_HEADER, "merhaba EV3!", 12) != 0);
    CHECK(lrn_frame_parse(&k, f, n, &q) && q.id == 0xBEEF && q.len == 12 && !memcmp(q.payload, "merhaba EV3!", 12));
    CHECK(!lrn_frame_parse(&other, f, n, &q));
    CHECK(lrn_frame_hop(f)); /* the hop update must not break the tag */
    CHECK(lrn_frame_parse(&k, f, n, &q) && q.ttl == 0 && q.hops == 1);
    CHECK(!lrn_frame_hop(f));
    int accepted = 0;
    for (size_t bit = 0; bit < n * 8; bit++) { /* every single-bit error outside the hop byte */
        if (bit / 8 == 5) continue;
        f[bit / 8] ^= (uint8_t)(1u << bit % 8);
        accepted += lrn_frame_parse(&k, f, n, &q);
        f[bit / 8] ^= (uint8_t)(1u << bit % 8);
    }
    CHECK(accepted == 0);
    CHECK(!lrn_frame_parse(&k, f, n - 1, &q) && !lrn_frame_parse(&k, f, 3, &q));
    p.len = 201;
    CHECK(lrn_frame_build(&k, &p, f) == 0);

    lrn_telemetry_t t = { .has_fix = true, .lat_e7 = -390000123, .lon_e7 = 320000456, .batt_v = 7.612f,
                          .uptime_s = 100000, .state = LRN_ST_SEARCH, .batt = LRN_BATT_LOW }, u;
    t.link[0].peer = 1; t.link[0].state = LRN_LINK_WEAK; t.link[0].rssi = -121.4f; t.link[0].snr = -13.25f;
    uint8_t b[LRN_TELEMETRY_LEN];
    lrn_telemetry_pack(&t, b);
    lrn_telemetry_unpack(b, &u);
    CHECK(u.has_fix && u.lat_e7 == t.lat_e7 && u.lon_e7 == t.lon_e7 && u.uptime_s == 100000);
    CHECK(u.state == LRN_ST_SEARCH && u.batt == LRN_BATT_LOW && u.link[0].snr == -13.25f && u.link[0].rssi == -121);
    NEAR(u.batt_v, 7.612, 0.001);
}

/* ---------- T-13 airtime and duty cycle ---------- */
static void test_airtime(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    NEAR(lrn_airtime_us(&c, 75) / 1e6, 0.74, 0.005);  /* values of architecture 5.1 */
    NEAR(lrn_airtime_us(&c, 211) / 1e6, 1.76, 0.005);
    NEAR(lrn_airtime_us(&c, 15) / 1e6, 0.29, 0.005);
    NEAR(lrn_airtime_us(&c, 13) / 1e6, 0.29, 0.005);
    NEAR(lrn_airtime_us(&c, 35) / 1e6, 0.45, 0.005);
    static lrn_duty_t d;
    lrn_duty_init(&d);
    for (uint32_t s = 0; s < 3600; s += 10) lrn_duty_add(&d, s * 1000, 1000);
    CHECK(lrn_duty_used(&d, 3599000) == 360000);
    CHECK(!lrn_duty_allows(&d, &c, 3599000, 1, 1.0f));
    CHECK(lrn_duty_used(&d, 3599000 + 1800000) == 181000); /* old slots expire, never early */
    CHECK(lrn_duty_used(&d, 3u * 3600000) == 0);
}

/* ---------- T-28 configuration ---------- */
static void test_config(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    CHECK(lrn_config_parse(&c, "# field test\nSTEP_LENGTH = 3.5\r\nBEACON_INTERVAL=5 # s\nSF=10\n\nSTRATEGY=2") == 0);
    CHECK(c.step_m == 3.5f && c.beacon_interval_ms == 5000 && c.sf == 10 && c.strategy == 2);
    CHECK(lrn_config_parse(&c, "SPEED=0.9\nDUTY_LIMIT=0.5\nWHAT=1\nSF\nSF=abc") == 5); /* unsafe or invalid */
    CHECK(c.speed_mps == 0.3f && c.duty_limit == 0.10f && c.sf == 10);
    CHECK(lrn_snr_floor(7) == -7.5f && lrn_snr_floor(11) == -17.5f && lrn_snr_floor(12) == -20.0f);
}

/* ---------- T-03 link monitor ---------- */
static void test_link(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    lrn_link_t l;
    lrn_link_init(&l, 1);
    CHECK(!lrn_link_tick(&l, &c, 999999)); /* never heard: not LOST (FR-25) */
    for (int i = 0; i < 3; i++) lrn_link_rx(&l, &c, -110, -6, 1000);
    CHECK(l.state == LRN_LINK_GOOD);
    lrn_link_rx(&l, &c, -120, -20, 2000); /* one bad packet must not change the state */
    CHECK(l.state == LRN_LINK_GOOD);
    for (int i = 0; i < 3; i++) lrn_link_rx(&l, &c, -110, -6, 2500);
    for (int i = 0; i < 3; i++) lrn_link_rx(&l, &c, -118, -11.5f, 3000); /* inside the band */
    CHECK(l.state == LRN_LINK_GOOD);
    for (int i = 0; i < 3; i++) lrn_link_rx(&l, &c, -119, -13, 4000);
    CHECK(l.state == LRN_LINK_WEAK);
    for (int i = 0; i < 3; i++) lrn_link_rx(&l, &c, -118, -11.5f, 5000);
    CHECK(l.state == LRN_LINK_WEAK);
    for (int i = 0; i < 3; i++) lrn_link_rx(&l, &c, -115, -10, 6000);
    CHECK(l.state == LRN_LINK_GOOD);
    CHECK(!lrn_link_tick(&l, &c, 35999) && lrn_link_tick(&l, &c, 36000) && l.state == LRN_LINK_LOST);
    lrn_link_rx(&l, &c, -110, -5, 40000);
    CHECK(l.state == LRN_LINK_GOOD);
    float before = lrn_link_snr(&l);
    lrn_link_beacon(&l, &c, 250, -100, true);
    lrn_link_beacon(&l, &c, 1, -100, true); /* wraps, six missed */
    CHECK(l.beacons_missed == 6 && lrn_link_snr(&l) < before);
    lrn_link_discard(&l); /* a miss with an empty window must not average in 0 dBm */
    lrn_link_beacon(&l, &c, 3, -110, true);
    CHECK(lrn_link_rssi(&l) == -110);
}

/* ---------- navigation ---------- */
static void test_nav(void)
{
    lrn_vec2_t v = { 512.3f, -871.9f }, w = lrn_geo_to_local(REF, lrn_local_to_geo(REF, v));
    NEAR(v.x, w.x, 0.02);
    NEAR(v.y, w.y, 0.02);
    lrn_config_t c;
    lrn_config_defaults(&c);
    lrn_nav_t n;
    lrn_nav_init(&n);
    lrn_nav_input_t in = { .gps_new = true, .heading_valid = true };
    lrn_nav_update(&n, &c, &in, 0, 0.2f);
    lrn_vec2_t t = { 10, 10 };
    lrn_nav_goto(&n, t, 0.5f, 0, &c);
    in.gps_new = false;
    uint32_t now = 0;
    float x = 0, y = 0, max = 0;
    while (n.mode != LRN_NAV_IDLE && now < 200000) {
        now += 200;
        in.heading = lrn_wrap_pi(in.heading + (n.right_mps - n.left_mps) / 0.15f * 0.2f);
        float s = (n.left_mps + n.right_mps) / 2;
        if (s > max) max = s;
        x += s * 0.2f * cosf(in.heading);
        y += s * 0.2f * sinf(in.heading);
        in.gps_new = now % 1000 == 0;
        in.gps.x = x; in.gps.y = y;
        lrn_nav_update(&n, &c, &in, now, 0.2f);
    }
    CHECK(!n.timed_out && hypotf(x - 10, y - 10) < 1.0f && max <= 0.5f);
    lrn_nav_step(&n, 0, 2, now, &c);
    in.gps_new = false;
    in.heading = 0;
    lrn_nav_update(&n, &c, &in, now += 200, 0.2f);
    in.obstacle = true;
    lrn_nav_update(&n, &c, &in, now += 200, 0.2f);
    CHECK(n.blocked && n.left_mps == 0 && n.right_mps == 0);
}

static void test_graph(void)
{
    NEAR(lrn_lambda2(1, 1, 1), 3, 1e-5);
    NEAR(lrn_lambda2(1, 1, 0), 1, 1e-5);
    NEAR(lrn_lambda2(1, 0, 0), 0, 1e-5);
    NEAR(lrn_lambda2(0.5f, 0.2f, 0), 0.7 - sqrt(0.49 - 0.3), 1e-5);
}

/* ---------- three vehicles on a scripted radio channel ---------- */
typedef struct { uint8_t f[LRN_MAX_FRAME]; size_t len; uint32_t start, end; bool on; } air_t;
static struct net {
    lrn_vehicle_t v[4];
    lrn_hal_t hal[4];
    air_t air[4];
    float snr[4][4];           /* SNR per direction; below -17.5 = not received */
    float x[4], y[4], h[4];
    lrn_sensors_t s[4];
    uint32_t now, seed;
    bool gps_on;
    int drop_type, drop_from, drop_to, drop_count; /* scripted packet loss */
    int received[4], delivered, failed, sent, deferred, recovered, recovery_failed, cmd_acked, cmd_ok, cmd_failed;
    int tx_type[4][8];
    uint32_t stopped_at;
    char last[LRN_MAX_PAYLOAD + 1];
} N;

static bool h_tx(void *u, const uint8_t *f, size_t len)
{
    int i = (int)(intptr_t)u;
    air_t *a = &N.air[i];
    memcpy(a->f, f, len);
    a->len = len; a->start = N.now; a->on = true;
    a->end = N.now + lrn_airtime_us(&N.v[i].cfg, len) / 1000;
    N.tx_type[i][f[0] & 7]++;
    return true;
}
static bool h_busy(void *u)
{
    int me = (int)(intptr_t)u;
    for (int i = 1; i < 4; i++) if (i != me && N.air[i].on && N.snr[i][me] > -17.5f) return true;
    return false;
}
static uint32_t h_rnd(void *u) { (void)u; N.seed = N.seed * 1664525u + 1013904223u; return N.seed >> 8; }
static void h_ev(void *u, lrn_event_t e, int32_t a, int32_t b, const void *d, size_t n)
{
    int me = (int)(intptr_t)u;
    (void)a;
    switch (e) {
    case LRN_EV_CHAT_RECEIVED: N.received[me]++; memcpy(N.last, d, n); N.last[n] = 0; break;
    case LRN_EV_CHAT_DELIVERED: N.delivered++; break;
    case LRN_EV_CHAT_FAILED: N.failed++; break;
    case LRN_EV_DUTY_DEFERRED: N.deferred++; break;
    case LRN_EV_LINK_RECOVERED: N.recovered++; break;
    case LRN_EV_RECOVERY_FAILED: N.recovery_failed++; break;
    case LRN_EV_CMD_ACKED: N.cmd_acked++; N.cmd_ok += b; break;
    case LRN_EV_CMD_FAILED: N.cmd_failed++; break;
    default: break;
    }
}
static lrn_geo_t at(float x, float y) { lrn_vec2_t v = { x, y }; return lrn_local_to_geo(REF, v); }

static void net_init(const lrn_config_t *cfg)
{
    memset(&N, 0, sizeof N);
    N.seed = 7;
    N.gps_on = true;
    N.x[1] = 0; N.x[2] = 400; N.x[3] = 800;
    for (int i = 1; i < 4; i++) {
        lrn_hal_t h = { h_tx, h_busy, h_rnd, h_ev, (void *)(intptr_t)i };
        N.hal[i] = h;
        lrn_vehicle_init(&N.v[i], cfg, &N.hal[i], (uint8_t)i, KEY, 100, REF, 0);
        N.s[i].batt_v = 8.0f;
    }
    lrn_vehicle_set_peer(&N.v[2], LRN_EV1, at(0, 0));
    lrn_vehicle_set_peer(&N.v[2], LRN_EV3, at(800, 0));
    for (int a = 1; a < 4; a++) for (int b = 1; b < 4; b++) N.snr[a][b] = 0;
    N.snr[1][3] = N.snr[3][1] = -40; /* no direct link */
}
static void link_snr(int a, int b, float v) { N.snr[a][b] = N.snr[b][a] = v; }

static void (*net_hook)(void);
static void net_run(uint32_t ms)
{
    for (uint32_t end = N.now + ms; N.now < end; N.now += 20) {
        if (net_hook) net_hook();
        for (int i = 1; i < 4; i++) {
            air_t *a = &N.air[i];
            if (!a->on || N.now < a->end) continue;
            a->on = false;
            lrn_vehicle_tx_done(&N.v[i], N.now);
            for (int r = 1; r < 4; r++) {
                if (r == i || N.snr[i][r] <= -17.5f || N.air[r].on) continue;
                bool hit = false;
                for (int o = 1; o < 4; o++) /* collision: another audible transmitter overlaps */
                    hit |= o != i && o != r && N.air[o].on && N.snr[o][r] > -17.5f;
                if (N.drop_count && (a->f[0] & 15) == N.drop_type && i == N.drop_from && r == N.drop_to) { N.drop_count--; hit = true; }
                if (!hit) lrn_vehicle_rx(&N.v[r], a->f, a->len, -100 + N.snr[i][r], N.snr[i][r], N.now);
            }
        }
        for (int i = 1; i < 4; i++) {
            if (N.now % 200 == 0) {
                float l = N.v[i].nav.left_mps, r = N.v[i].nav.right_mps;
                N.h[i] = lrn_wrap_pi(N.h[i] + (r - l) / 0.15f * 0.2f);
                N.x[i] += (l + r) / 2 * 0.2f * cosf(N.h[i]);
                N.y[i] += (l + r) / 2 * 0.2f * sinf(N.h[i]);
                N.s[i].gps_new = N.gps_on && N.now % 1000 == 0;
                N.s[i].gps = at(N.x[i], N.y[i]);
                N.s[i].heading_valid = true;
                N.s[i].heading = N.h[i];
                lrn_vehicle_tick(&N.v[i], &N.s[i], N.now);
            }
            lrn_vehicle_radio(&N.v[i], N.now);
        }
    }
}
static void chat(int from, const char *t) { if (lrn_vehicle_chat(&N.v[from], t, strlen(t), N.now) >= 0) N.sent++; }

/* T-02, T-21, T-22: start-up, two-hop delivery, ACK */
static void test_relay(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    net_init(&c);
    net_run(40000);
    CHECK(N.v[1].pos.state == LRN_ST_HOLD && N.v[2].pos.state == LRN_ST_HOLD && N.v[3].pos.state == LRN_ST_HOLD);
    for (int i = 0; i < 20; i++) { chat(i % 2 ? 1 : 3, "Yardim gerekiyor"); net_run(15000); }
    CHECK(N.sent == 20 && N.delivered == 20 && N.received[1] == 10 && N.received[3] == 10 && N.failed == 0);
    CHECK(!strcmp(N.last, "Yardim gerekiyor"));
    /* A message that both EV3 and RV2 can hear is shown once. */
    link_snr(1, 3, 0);
    chat(1, "x");
    net_run(20000);
    CHECK(N.received[3] == 11 && N.delivered == 21);
}

/* A missing neighbour keeps the vehicle in DEPLOY (T-22) */
static void test_missing_neighbour(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    net_init(&c);
    link_snr(2, 3, -40);
    net_run(120000);
    CHECK(N.v[2].pos.state == LRN_ST_DEPLOY && N.v[2].nav.odometer_m == 0);
}

/* T-21: what happens to a retry when RV2 -> EV3 or an ACK is lost */
static void test_retry(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    for (int fixed = 0; fixed < 2; fixed++) {
        c.relay_dedup_ms = fixed ? 3000 : 0;
        net_init(&c);
        net_run(40000);
        N.drop_type = LRN_PKT_DATA; N.drop_from = 2; N.drop_to = 3; N.drop_count = 1;
        chat(1, "retry me");
        net_run(40000);
        /* As documented, RV2 drops the retry as a duplicate and delivery fails. */
        CHECK(N.received[3] == fixed && N.delivered == fixed && N.failed == !fixed);
        N.drop_type = LRN_PKT_ACK; N.drop_count = 1; N.drop_from = 2; N.drop_to = 1;
        int r = N.received[3];
        chat(1, "ack lost");
        net_run(40000);
        CHECK(N.received[3] == r + 1);          /* never shown twice */
        CHECK(N.delivered == fixed * 2);
    }
    net_init(&c);
    net_run(40000);
    link_snr(1, 2, -40);
    chat(1, "nobody hears this");
    net_run(40000);
    CHECK(N.failed == 1 && N.delivered == 0);
}

/* T-13, FR-23: overload is deferred, the legal limit is never exceeded */
static void test_duty(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    net_init(&c);
    char big[201];
    memset(big, 'a', 200);
    big[200] = 0;
    uint32_t worst = 0;
    for (int i = 0; i < 500; i++) {
        chat(1, big);
        chat(3, big);
        net_run(10000);
        for (int k = 1; k < 4; k++) {
            uint32_t u = lrn_duty_used(&N.v[k].proto.duty, N.now);
            if (u > worst) worst = u;
        }
    }
    CHECK(worst <= 360000 && worst > 330000 && N.deferred > 0);
}

/* Idle load of RV2 has to match the 234 s/h estimate of architecture 5.1 */
static void test_background_load(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    net_init(&c);
    net_run(3600000);
    NEAR(lrn_duty_used(&N.v[2].proto.duty, N.now) / 1000.0, 234, 12);
}

/* T-09, T-10: operator commands and safety */
static void test_commands(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    net_init(&c);
    net_run(60000);
    lrn_vehicle_command(&N.v[3], LRN_EV1, LRN_CMD_GOTO, at(0, 30), N.now); /* beyond 20 m */
    net_run(15000);
    CHECK(N.cmd_acked == 1 && N.cmd_ok == 0 && fabsf(N.y[1]) < 0.1f);
    lrn_vehicle_command(&N.v[3], LRN_EV1, LRN_CMD_GOTO, at(0, 15), N.now);
    net_run(15000);
    CHECK(N.cmd_acked == 2 && N.cmd_ok == 1 && lrn_vehicle_moving(&N.v[1]));
    lrn_vehicle_command(&N.v[3], LRN_EV1, LRN_CMD_STOP, REF, N.now);
    for (int i = 0; i < 300 && lrn_vehicle_moving(&N.v[1]); i++) net_run(20);
    CHECK(N.v[1].nav.left_mps == 0 && N.v[1].nav.right_mps == 0);
    float y = N.y[1];
    net_run(30000);
    CHECK(N.v[1].pos.state == LRN_ST_SAFE_STOP && fabsf(N.y[1] - y) < 0.2f);
    chat(1, "still relaying");
    lrn_vehicle_command(&N.v[3], LRN_RV2, LRN_CMD_STOP, REF, N.now);
    net_run(15000);
    chat(1, "still relaying");
    net_run(15000);
    CHECK(N.delivered == 2 && N.v[2].pos.state == LRN_ST_SAFE_STOP);
    link_snr(1, 2, -14); /* weak, but the operator stopped RV2 */
    net_run(60000);
    CHECK(N.v[2].nav.odometer_m == 0);
    lrn_vehicle_command(&N.v[3], LRN_RV2, LRN_CMD_RESUME, REF, N.now);
    net_run(40000);
    CHECK(N.v[2].nav.odometer_m > 0);
    link_snr(1, 2, -40);
    link_snr(2, 3, -40);
    lrn_vehicle_command(&N.v[3], LRN_RV2, LRN_CMD_STOP, REF, N.now);
    net_run(40000);
    CHECK(N.cmd_failed == 1); /* "command not delivered" */
}

/* T-23 battery, T-17 no GPS */
static void test_battery_and_gps(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    net_init(&c);
    net_run(60000);
    N.s[2].batt_v = 6.7f;
    net_run(10000);
    CHECK(N.v[2].pos.state == LRN_ST_SAFE_STOP && lrn_vehicle_motors_enabled(&N.v[2]));
    chat(1, "low battery relay");
    net_run(10000);
    CHECK(N.delivered == 1);
    N.s[2].batt_v = 6.3f;
    net_run(20000);
    CHECK(!lrn_vehicle_motors_enabled(&N.v[2]));

    net_init(&c);
    net_run(60000);
    N.gps_on = false;
    net_run(10000);
    link_snr(1, 2, -14);
    net_run(120000);
    CHECK(N.v[2].nav.odometer_m == 0 && !N.v[2].nav.has_fix && N.v[2].pos.state == LRN_ST_HOLD);
    chat(1, "no gps");
    net_run(10000);
    CHECK(N.delivered == 1);
}

/* T-04, T-20: search. The hook makes SNR depend on RV2's true position. */
static float wall_x;           /* EV1 link is shadowed while RV2 is east of this */
static void hook_forward(void) { link_snr(1, 2, N.x[2] > wall_x ? -14 : -5); }
static float gap_y;            /* the shadow is left sideways only */
static void hook_sideways(void) { link_snr(1, 2, fabsf(N.y[2]) < gap_y ? -14 : -5); }
static void hook_lost(void) { link_snr(1, 2, N.x[2] > wall_x ? -40 : -5); }

/* Runs until RV2 has searched and is back in HOLD. */
static void run_one_search(void)
{
    uint32_t t0 = N.now;
    while (N.v[2].pos.state != LRN_ST_SEARCH && N.now - t0 < 120000) net_run(200);
    while (N.v[2].pos.state != LRN_ST_HOLD && N.now - t0 < 400000) net_run(200);
}

static void test_search(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    net_hook = NULL;
    net_init(&c);
    net_run(60000);
    wall_x = 395;                                    /* recover 5 m ahead */
    net_hook = hook_forward;
    net_run(180000);
    CHECK(N.v[2].pos.state == LRN_ST_HOLD && N.x[2] < 395 && N.v[2].link[0].state == LRN_LINK_GOOD);
    CHECK(N.v[2].nav.odometer_m <= 12.5f);

    net_hook = NULL;                                 /* hopeless: return after 12 m */
    net_init(&c);
    net_run(60000);
    wall_x = 0;
    net_hook = hook_forward;
    run_one_search();
    CHECK(N.v[2].nav.odometer_m > 12 && fabsf(N.x[2] - 400) < 8);

    net_hook = NULL;                                 /* lost link, 5 m away */
    net_init(&c);
    net_run(60000);
    wall_x = 395;
    net_hook = hook_lost;
    uint32_t t0 = N.now;
    while (!N.recovered && N.now - t0 < 300000) net_run(200);
    CHECK(N.recovered == 1 && N.now - t0 < 120000);

    net_hook = NULL;                                 /* lost and out of reach: alert */
    net_init(&c);
    net_run(60000);
    wall_x = 0;
    net_hook = hook_lost;
    run_one_search();
    CHECK(N.recovery_failed >= 1 && fabsf(N.x[2] - 400) < 8);

    /* Obstacle straight ahead: only the adaptive search looks sideways. */
    for (int s = LRN_STRAT_FIXED; s <= LRN_STRAT_ADAPTIVE; s++) {
        c.strategy = s;
        net_hook = NULL;
        net_init(&c);
        net_run(60000);
        gap_y = 3;
        net_hook = hook_sideways;
        net_run(200000);
        CHECK((N.v[2].link[0].state == LRN_LINK_GOOD) == (s == LRN_STRAT_ADAPTIVE));
        if (s == LRN_STRAT_FIXED) CHECK(N.v[2].nav.odometer_m == 0);
        if (s == LRN_STRAT_ADAPTIVE) CHECK(N.v[2].nav.odometer_m <= c.adapt_max_m + 20);
    }
    net_hook = NULL;
}

/* The adaptive search must come to rest, whatever the radio does. */
static void test_search_ends(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    c.strategy = LRN_STRAT_ADAPTIVE;
    for (int lost = 0; lost < 2; lost++) {
        net_hook = NULL;
        net_init(&c);
        net_run(60000);
        link_snr(1, 2, lost ? -40 : -14);            /* nothing RV2 does can help */
        float far = 0;
        for (int i = 0; i < 1500; i++) {             /* 25 minutes */
            net_run(1000);
            far = fmaxf(far, hypotf(N.x[2] - 400, N.y[2]));
        }
        float used = N.v[2].nav.odometer_m;
        CHECK(used > 0 && used < 3 * (c.adapt_max_m + 35) && far < c.adapt_leash_m + 5);
        CHECK(N.v[2].pos.state == LRN_ST_HOLD && N.recovery_failed >= 1);
        N.v[2].nav.odometer_m = 0;
        net_run(600000);                             /* parked: it does not move at all */
        CHECK(N.v[2].nav.odometer_m == 0);
        lrn_vehicle_command(&N.v[3], LRN_RV2, LRN_CMD_RESUME, REF, N.now);
        net_run(90000);                              /* the operator can ask for another try */
        CHECK(N.v[2].nav.odometer_m > 0);
    }

    net_init(&c);                                    /* fades of 20 s do not start a full search */
    net_run(120000);
    for (int i = 0; i < 10; i++) {
        link_snr(1, 2, -14); net_run(20000);
        link_snr(1, 2, 3); net_run(60000);
    }
    CHECK(N.v[2].nav.odometer_m < 3);               /* at most the 1 m verification */

    net_init(&c);                                    /* parked, then a new obstacle cuts the link */
    net_run(60000);
    link_snr(1, 2, -13);
    net_run(1500000);
    N.v[2].nav.odometer_m = 0;
    link_snr(1, 2, -40);
    net_run(150000);
    CHECK(N.v[2].nav.odometer_m > 0);                /* it does not wait for 30 minutes */
}

/* Carried by hand to a dead place: RV2 starts at once and drives back to the last good one. */
static void test_carried(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    c.strategy = LRN_STRAT_ADAPTIVE;
    net_init(&c);
    net_run(60000);
    link_snr(1, 2, -13);                             /* searches in vain, then parks for 30 minutes */
    net_run(1500000);
    link_snr(1, 2, 3);
    net_run(120000);
    lrn_vec2_t good = N.v[2].pos.good;
    CHECK(N.v[2].pos.has_good && N.v[2].pos.state == LRN_ST_HOLD);

    N.x[2] += 100;
    link_snr(1, 2, -40); link_snr(2, 3, -40);
    lrn_position_restart(&N.v[2].pos, true, N.now);
    lrn_link_discard(&N.v[2].link[0]); lrn_link_discard(&N.v[2].link[1]);
    net_run(60000);
    CHECK(N.v[2].pos.homing && N.v[2].pos.state == LRN_ST_RETURN);
    CHECK(lrn_dist(N.v[2].pos.good, good) < 0.1f);   /* the dead place is not stored as good */
    net_run(400000);
    CHECK(hypotf(N.x[2] - good.x, N.y[2] - good.y) < 35 && !N.v[2].pos.homing);
}

/* Architecture 6.3: RV2 does not search while an end vehicle is driving. */
static void test_coordination(void)
{
    lrn_config_t c;
    lrn_config_defaults(&c);
    net_init(&c);
    net_run(60000);
    lrn_vehicle_command(&N.v[3], LRN_EV1, LRN_CMD_GOTO, at(0, 18), N.now);
    net_run(8000);
    CHECK(lrn_vehicle_moving(&N.v[1]));
    link_snr(1, 2, -14);
    while (lrn_vehicle_moving(&N.v[1]) && N.now < 400000) {
        net_run(200);
        if (N.v[2].pos.state == LRN_ST_SEARCH) break;
    }
    CHECK(!lrn_vehicle_moving(&N.v[1]) && N.v[2].pos.state == LRN_ST_HOLD);
    net_run(60000);
    CHECK(N.v[2].nav.odometer_m > 0);
}

/* The millisecond counter wraps after 49.7 days. */
static void test_clock_wrap(void)
{
    CHECK(lrn_time_reached(5, 0xFFFFFFF0u) && !lrn_time_reached(0xFFFFFFF0u, 5));
}

#define RUN(f) do { int b = failures; f(); printf("%-26s %s\n", #f, failures == b ? "ok" : "FAILED"); } while (0)
int main(void)
{
    RUN(test_crypto); RUN(test_packet); RUN(test_airtime); RUN(test_config); RUN(test_link);
    RUN(test_nav); RUN(test_graph); RUN(test_relay); RUN(test_missing_neighbour); RUN(test_retry);
    RUN(test_duty); RUN(test_background_load); RUN(test_commands); RUN(test_battery_and_gps);
    RUN(test_search); RUN(test_search_ends); RUN(test_carried); RUN(test_coordination); RUN(test_clock_wrap);
    printf("%d checks, %d failed\nsizeof(lrn_vehicle_t) = %zu bytes\n", checks, failures, sizeof(lrn_vehicle_t));
    return failures != 0;
}
