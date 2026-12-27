/* Runs esp32/src/main.cpp on the PC with fake hardware (test/stubs). */
#include "../esp32/src/main.cpp"

static int checks, failed;
#define CHECK(x) do { checks++; if (!(x)) { failed++; printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)

/* A second, simulated board that talks to the firmware. */
static lrn_vehicle_t other;
static std::deque<std::string> other_tx;
static uint32_t other_event[32], other_done;
static bool o_tx(void *, const uint8_t *f, size_t n) { other_tx.emplace_back((const char *)f, n); other_done = fake_ms + 300; return true; }
static bool o_busy(void *) { return false; }
static void o_event(void *, lrn_event_t e, int32_t, int32_t, const void *, size_t) { other_event[e]++; }

static uint32_t tx_start;
static void run(uint32_t ms)
{
    for (uint32_t end = fake_ms + ms; (int32_t)(end - fake_ms) > 0;) {
        loop();
        if (!fake_tx.empty()) { /* our frame is on the air for 300 ms */
            if (!tx_start) tx_start = fake_ms;
            if (fake_ms - tx_start >= 300) {
                std::string f = fake_tx;
                tx_start = 0; fake_isr();
                lrn_vehicle_rx(&other, (const uint8_t *)f.data(), f.size(), -100, 3, fake_ms);
            }
        }
        if (!other.id) continue; /* not switched on yet */
        lrn_vehicle_radio(&other, fake_ms);
        if (other_done && fake_ms >= other_done) {
            other_done = 0;
            lrn_vehicle_tx_done(&other, fake_ms);
            if (fake_listening && fake_rx.empty()) { fake_rx = other_tx.front(); fake_isr(); }
            other_tx.pop_front();
        }
    }
}
static bool said(const char *s) { bool r = Serial.out.find(s) != std::string::npos; return r; }
static void reboot() { fake_restart = running = sending = false; dio1 = false; fake_tx.clear(); Serial.out.clear(); setup(); }
static uint16_t sent_id(const std::string &f) { return (uint16_t)((uint8_t)f[3] << 8 | (uint8_t)f[4]); }

int main()
{
    setup();
    CHECK(said("Not configured"));
    run(500);
    CHECK(fake_sent.empty()); /* silent until it is configured */
    Serial.out.clear();
    Serial.type("key 0011"); Serial.type("role 9"); Serial.type("set STEP_LENGTH 999"); run(100);
    CHECK(fake_flash.empty() && said("not accepted") && !said("ok"));

    Serial.type("role 1"); Serial.type("key 000102030405060708090a0b0c0d0e0f");
    Serial.type("ref 39.8195 32.5630"); Serial.type("set MAX_RETRY 1"); Serial.type("reboot"); run(100);
    CHECK(fake_restart);
    reboot();
    CHECK(running && role == LRN_EV1 && vehicle.cfg.max_retry == 1);
    CHECK(vehicle.map_ref.lat_e7 == 398195000);

    /* The other board is RV2 with the same key. */
    lrn_config_t c; lrn_config_defaults(&c);
    static const lrn_hal_t h = { o_tx, o_busy, rnd, o_event, NULL };
    uint8_t key[16]; for (int i = 0; i < 16; i++) key[i] = (uint8_t)i;
    lrn_geo_t ref = { 398195000, 325630000 };
    lrn_vehicle_init(&other, &c, &h, LRN_RV2, key, 7, ref, fake_ms);
    run(40000);
    CHECK(fake_sent.size() >= 3);
    CHECK(vehicle.link[0].state == LRN_LINK_GOOD && other.link[0].state == LRN_LINK_GOOD);
    CHECK(fabsf(lrn_link_snr(&vehicle.link[0]) - 2) < 0.1f && fabsf(vehicle.batt_v - 8.29f) < 0.05f);

    size_t before = other.proto.n_forwarded;
    Serial.type("send Hello"); run(3000);
    CHECK(other.proto.n_forwarded > before && said("chat sent"));

    fake_channel_busy = true; before = fake_sent.size(); run(15000);
    CHECK(fake_sent.size() == before && fake_listening); /* waits, and keeps listening */
    fake_channel_busy = false;
    for (int i = 0; i < 4; i++) { /* never scans over a frame that is arriving */
        fake_header = true; CHECK(radio_busy(NULL) && fake_listening);
        fake_header = false; header_seen = false; fake_ms++;
    }

    /* No message ID may repeat after a reset: it is the nonce. */
    run(5000);
    uint16_t last = vehicle.proto.next_id;
    reboot();
    CHECK((int16_t)(vehicle.proto.next_id - last) >= 0);
    fake_sent.clear(); run(15000);
    CHECK(!fake_sent.empty() && (int16_t)(sent_id(fake_sent[0]) - last) >= 0);

    /* Driving: compass 84 + 6 declination = true east; the goal lies east. */
    fake_fix = true; fake_lat = 39.8195; fake_lon = 32.5630; fake_compass = 84;
    run(12000);
    CHECK(fabsf(vehicle.nav.heading) < 0.01f);
    lrn_nav_goto(&vehicle.nav, lrn_vec2_t{ vehicle.nav.est.x + 15, vehicle.nav.est.y }, 5, fake_ms, &vehicle.cfg);
    run(900);
    CHECK(fake_duty[0] > 60 && fake_duty[2] > 60 && fake_duty[1] == 0 && fake_duty[3] == 0);
    fake_compass = 354; run(400); /* now facing north: turn right */
    CHECK(fake_duty[0] > 0 && fake_duty[1] == 0 && fake_duty[2] == 0 && fake_duty[3] > 0);
    fake_bno = false; run(400); /* heading sensor fails: wheels stop */
    CHECK(fake_duty[0] + fake_duty[1] + fake_duty[2] + fake_duty[3] == 0);

    Serial.type("role 2"); run(50); reboot();
    CHECK(vehicle.cfg.strategy == LRN_STRAT_FIXED && said("will not move"));

    printf("%d checks, %d failed (ESP32 glue code, fake hardware)\n", checks, failed);
    return failed != 0;
}
