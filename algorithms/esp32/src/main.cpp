/* ESP32 firmware skeleton around the tested algorithms (System Architecture 3.2, 4).
 *
 * It connects lrn_vehicle_*() to the E22-900M22S (RadioLib), NEO-6M, BNO055,
 * DRV8833 and the battery divider. The Wi-Fi chat page and MQTT are not here:
 * call lrn_vehicle_chat() / lrn_vehicle_command() from them, through a FreeRTOS
 * queue read in loop(), because the vehicle object belongs to this task only.
 *
 * First start, on the serial monitor (115200):
 *   role 2                  1 = EV1, 2 = RV2, 3 = EV3
 *   key 00112233...         32 hex digits, the same on all vehicles, kept secret
 *   ref 39.819500 32.563000 common origin of the local map, near the test site
 *   peer 3 39.8200 32.5700  RV2 only: position of an end vehicle
 *   set STRATEGY 2          any key from lrn_config.c; "set" alone lists them
 *   reboot
 * While running: send TEXT | stop N | resume N | goto N LAT LON | status
 *
 * NOT TESTED ON HARDWARE. Values marked CALIBRATE must be measured. */
#include <Arduino.h>
#include <Preferences.h>
#include <RadioLib.h>
#include <TinyGPSPlus.h>
#include <Wire.h>
extern "C" {
#include "lrn_vehicle.h"
}

/* ---- pins, System Architecture table 3.1 ---- */
enum { PIN_NSS = 5, PIN_BUSY = 4, PIN_DIO1 = 26, PIN_NRST = 15, PIN_RXEN = 32, PIN_TXEN = 33,
       PIN_GPS_RX = 16, PIN_GPS_TX = 17, PIN_SDA = 21, PIN_SCL = 14, PIN_BATT = 34 };
static const int PIN_MOTOR[4] = { 25, 27, 13, 22 }; /* AIN1 AIN2 BIN1 BIN2; A = left */

static const float BATT_DIVIDER = 47.0f / 147.0f; /* CALIBRATE with a multimeter */
static const float MPS_AT_FULL_PWM = 0.45f;       /* CALIBRATE: drive 5 m and time it */
static const float MIN_DUTY = 0.25f;              /* CALIBRATE: wheels just start to turn */
static const float DECLINATION_DEG = 6.0f;        /* CHECK for the site: magnetic to true north */

static SX1262 radio = new Module(PIN_NSS, PIN_DIO1, PIN_NRST, PIN_BUSY);
static TinyGPSPlus gps;
static Preferences store;
static lrn_vehicle_t vehicle;
static uint8_t role;
static bool running, heading_sensor;

/* ---- radio ---- */

static volatile bool dio1;
static bool sending, header_seen;
static uint32_t sending_since, header_since;
static void IRAM_ATTR on_dio1() { dio1 = true; }

/* A valid header without "receive done" means a frame is arriving right now.
 * A channel scan at that moment would destroy it. */
static bool receiving()
{
    if (!(radio.getIrqFlags() & RADIOLIB_SX126X_IRQ_HEADER_VALID)) { header_seen = false; return false; }
    if (!header_seen) { header_seen = true; header_since = millis(); }
    return millis() - header_since < 4000; /* longer than any frame */
}

static bool radio_busy(void *)
{
    if (sending || dio1 || receiving()) return true;
    int16_t r = radio.scanChannel(); /* CAD, about 30 ms at SF11 / 250 kHz */
    dio1 = false;                    /* the scan also raises DIO1 */
    if (r == RADIOLIB_CHANNEL_FREE) return false; /* radio_transmit() follows at once */
    radio.startReceive();
    return true;
}

static bool radio_transmit(void *, const uint8_t *frame, size_t len)
{
    if (radio.startTransmit(frame, len) != RADIOLIB_ERR_NONE) { radio.startReceive(); return false; }
    sending = true;
    sending_since = millis();
    return true;
}

static void radio_poll()
{
    if (sending && !dio1 && millis() - sending_since > 6000) { /* the interrupt was lost */
        Serial.println("radio: transmit timeout");
        dio1 = true;
    }
    if (!dio1) return;
    dio1 = false;
    if (sending) {
        sending = false;
        radio.finishTransmit();
        radio.startReceive();
        lrn_vehicle_tx_done(&vehicle, millis());
        return;
    }
    uint8_t frame[256];
    size_t len = radio.getPacketLength();
    int16_t err = len > 0 && len <= 255 ? radio.readData(frame, len) : RADIOLIB_ERR_UNKNOWN;
    float rssi = radio.getRSSI(), snr = radio.getSNR();
    header_seen = false;
    radio.startReceive();
    if (err == RADIOLIB_ERR_NONE) lrn_vehicle_rx(&vehicle, frame, len, rssi, snr, millis());
}

static bool radio_begin(const lrn_config_t *c)
{
    /* 869.525 MHz, 22 dBm: sub-band with 10 % duty cycle. The E22 has a 1.8 V TCXO. */
    int16_t err = radio.begin(869.525f, c->bw_hz / 1000.0f, c->sf, c->cr, 0x42, 22, c->preamble, 1.8f, false);
    if (err == RADIOLIB_ERR_NONE) err = radio.setCurrentLimit(140.0f); /* 22 dBm needs more than the default 60 mA */
    if (err != RADIOLIB_ERR_NONE) { Serial.printf("radio: error %d\n", err); return false; }
    radio.setRfSwitchPins(PIN_RXEN, PIN_TXEN);
    radio.setDio1Action(on_dio1);
    return radio.startReceive() == RADIOLIB_ERR_NONE;
}

static uint32_t rnd(void *) { return esp_random(); }

static void on_event(void *, lrn_event_t ev, int32_t a, int32_t b, const void *data, size_t len)
{
    static const char *const NAME[] = { "state", "link", "link recovered", "recovery failed", "battery", "chat sent",
        "chat received", "chat delivered", "chat failed", "command executed", "command acked", "command failed",
        "telemetry", "duty limit, deferred", "no GPS fix" };
    Serial.printf("[%lu] %s %ld %ld", (unsigned long)millis(), NAME[ev], (long)a, (long)b);
    if (ev == LRN_EV_CHAT_RECEIVED) { Serial.print(": "); Serial.write((const uint8_t *)data, len); }
    if (ev == LRN_EV_TELEMETRY) { /* EV3: publish this over MQTT */
        const lrn_telemetry_t *t = (const lrn_telemetry_t *)data;
        Serial.printf(": state %u, %.2f V", t->state, t->batt_v);
    }
    Serial.println();
}

/* ---- sensors ---- */

static void bno_write(uint8_t reg, uint8_t v)
{
    Wire.beginTransmission(0x28); Wire.write(reg); Wire.write(v); Wire.endTransmission();
}

static bool bno_read(uint8_t reg, uint8_t *out, uint8_t n)
{
    Wire.beginTransmission(0x28); Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom((uint8_t)0x28, n) != n) return false;
    for (uint8_t i = 0; i < n; i++) out[i] = (uint8_t)Wire.read();
    return true;
}

static bool heading_begin()
{
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setTimeOut(20);
    uint8_t id = 0;
    for (int i = 0; i < 10 && id != 0xA0; i++) { delay(100); bno_read(0x00, &id, 1); }
    if (id != 0xA0) return false;
    bno_write(0x3D, 0x0C); /* NDOF: absolute orientation */
    delay(20);
    return true;
}

static void read_sensors(lrn_sensors_t *s)
{
    memset(s, 0, sizeof *s);
    uint32_t mv = 0;
    for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_BATT);
    s->batt_v = mv / 16000.0f / BATT_DIVIDER;

    if (gps.location.isUpdated() && gps.location.isValid() && gps.hdop.hdop() < 5) {
        s->gps_new = true;
        s->gps.lat_e7 = (int32_t)lround(gps.location.lat() * 1e7);
        s->gps.lon_e7 = (int32_t)lround(gps.location.lng() * 1e7);
    }
    uint8_t cal = 0, h[2];
    if (heading_sensor && bno_read(0x35, &cal, 1) && (cal & 3) >= 2 && bno_read(0x1A, h, 2)) {
        float deg = (int16_t)(h[0] | h[1] << 8) / 16.0f + DECLINATION_DEG; /* clockwise from north */
        s->heading = lrn_wrap_pi((90 - deg) * LRN_PI / 180);               /* counter-clockwise from east */
        s->heading_valid = true;
    }
    s->obstacle = false; /* HR-18: connect a front sensor here */
}

/* ---- motors ---- */

static void motor_begin()
{
    for (int i = 0; i < 4; i++) {
        ledcSetup(i, 20000, 8); /* Arduino core 2.x API, fixed in platformio.ini */
        ledcAttachPin(PIN_MOTOR[i], i);
        ledcWrite(i, 0);
    }
}

static void motor(int channel, float mps)
{
    float d = fabsf(mps) / MPS_AT_FULL_PWM;
    d = d < 0.01f ? 0 : constrain(MIN_DUTY + d * (1 - MIN_DUTY), 0.0f, 1.0f);
    ledcWrite(channel, mps > 0 ? (uint32_t)(d * 255) : 0);
    ledcWrite(channel + 1, mps < 0 ? (uint32_t)(d * 255) : 0);
}

/* ---- settings in flash ---- */

/* The message ID is also the encryption nonce, so an ID must never be used
 * twice with the same key. A block of IDs is reserved in flash before use. */
static uint16_t reserved;
static void reserve_ids()
{
    if ((uint16_t)(reserved - vehicle.proto.next_id) > 64) return;
    uint16_t next = (uint16_t)(reserved + 512);
    if (next < reserved) Serial.println("WARNING: message IDs wrapped, load a new key on all vehicles");
    reserved = next;
    store.putUShort("ids", reserved);
}

static bool parse_key(const char *hex, uint8_t key[16])
{
    if (strlen(hex) != 32) return false;
    for (int i = 0; i < 16; i++) {
        char b[3] = { hex[2 * i], hex[2 * i + 1], 0 }, *end;
        key[i] = (uint8_t)strtoul(b, &end, 16);
        if (*end) return false;
    }
    return true;
}

static bool parse_geo(const char *text, lrn_geo_t *g)
{
    double lat, lon;
    if (sscanf(text, "%lf %lf", &lat, &lon) != 2 || fabs(lat) > 90 || fabs(lon) > 180) return false;
    g->lat_e7 = (int32_t)lround(lat * 1e7);
    g->lon_e7 = (int32_t)lround(lon * 1e7);
    return true;
}

static void console(char *line)
{
    char *arg = strchr(line, ' ');
    if (arg) *arg++ = 0; else arg = line + strlen(line);
    int n = atoi(arg);
    const char *rest = strchr(arg, ' ');
    lrn_geo_t g = { 0, 0 };
    uint8_t key[16];
    bool ok = true;

    if (!strcmp(line, "role")) { ok = n >= 1 && n <= 3; if (ok) store.putUChar("role", (uint8_t)n); }
    else if (!strcmp(line, "key")) { /* new key: IDs may start again */
        ok = parse_key(arg, key);
        if (ok) { store.putBytes("key", key, 16); store.putUShort("ids", 0); }
    }
    else if (!strcmp(line, "ref")) { ok = parse_geo(arg, &g); if (ok) store.putBytes("ref", &g, sizeof g); }
    else if (!strcmp(line, "peer")) {
        ok = (n == LRN_EV1 || n == LRN_EV3) && rest && parse_geo(rest, &g);
        if (ok) store.putBytes(n == LRN_EV1 ? "peer1" : "peer3", &g, sizeof g);
    }
    else if (!strcmp(line, "set") && !*arg) Serial.println(store.getString("cfg", ""));
    else if (!strcmp(line, "set")) {
        lrn_config_t probe;
        lrn_config_defaults(&probe);
        String entry(arg);
        entry.replace(' ', '=');
        ok = rest && lrn_config_parse(&probe, entry.c_str()) == 0;
        if (ok) store.putString("cfg", store.getString("cfg", "") + entry + "\n"); /* the last value wins */
    }
    else if (!strcmp(line, "forget")) store.remove("cfg");
    else if (!strcmp(line, "reboot")) ESP.restart();
    else if (!running) ok = false;
    else if (!strcmp(line, "send")) ok = lrn_vehicle_chat(&vehicle, arg, strlen(arg), millis()) >= 0;
    else if (!strcmp(line, "stop")) ok = lrn_vehicle_command(&vehicle, (uint8_t)n, LRN_CMD_STOP, g, millis()) >= 0;
    else if (!strcmp(line, "resume")) ok = lrn_vehicle_command(&vehicle, (uint8_t)n, LRN_CMD_RESUME, g, millis()) >= 0;
    else if (!strcmp(line, "goto"))
        ok = rest && parse_geo(rest, &g) && lrn_vehicle_command(&vehicle, (uint8_t)n, LRN_CMD_GOTO, g, millis()) >= 0;
    else if (!strcmp(line, "status")) {
        for (int i = 0; i < vehicle.n_links; i++)
            Serial.printf("link %u: state %u, SNR %.1f dB, RSSI %.0f dBm\n", vehicle.link[i].peer, vehicle.link[i].state,
                          lrn_link_snr(&vehicle.link[i]), lrn_link_rssi(&vehicle.link[i]));
        Serial.printf("state %u, battery %.2f V, GPS satellites %lu, heading %s\n", vehicle.pos.state, vehicle.batt_v,
                      (unsigned long)gps.satellites.value(), heading_sensor ? "present" : "missing");
    }
    else ok = false;
    Serial.println(ok ? "ok" : "not accepted");
}

/* ---- Arduino ---- */

void setup()
{
    motor_begin(); /* first of all: motors off */
    Serial.begin(115200);
    Serial2.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    analogSetPinAttenuation(PIN_BATT, ADC_11db);
    store.begin("lrn", false);
    heading_sensor = heading_begin();

    lrn_config_t cfg;
    lrn_config_defaults(&cfg);
    int bad = lrn_config_parse(&cfg, store.getString("cfg", "").c_str());
    if (bad) Serial.printf("config: %d lines ignored\n", bad);
    if (!heading_sensor) {
        Serial.println("No heading sensor: RV2 will not move");
        cfg.strategy = LRN_STRAT_FIXED;
    }
    role = store.getUChar("role", 0);
    uint8_t key[16];
    lrn_geo_t ref, peer;
    if (!role || store.getBytes("key", key, 16) != 16 || store.getBytes("ref", &ref, sizeof ref) != sizeof ref) {
        Serial.println("Not configured: enter role, key and ref, then reboot");
        return;
    }
    static const lrn_hal_t hal = { radio_transmit, radio_busy, rnd, on_event, NULL };
    reserved = store.getUShort("ids", 0);
    lrn_vehicle_init(&vehicle, &cfg, &hal, role, key, reserved, ref, millis());
    reserve_ids();
    if (role == LRN_RV2) {
        if (store.getBytes("peer1", &peer, sizeof peer) == sizeof peer) lrn_vehicle_set_peer(&vehicle, LRN_EV1, peer);
        if (store.getBytes("peer3", &peer, sizeof peer) == sizeof peer) lrn_vehicle_set_peer(&vehicle, LRN_EV3, peer);
    }
    running = radio_begin(&cfg);
    Serial.println(running ? "running" : "radio failed, check the wiring");
    enableLoopWDT(); /* a stuck loop resets the board, which also stops the motors */
}

void loop()
{
    static char line[240];
    static size_t used;
    static uint32_t next_tick;

    while (Serial2.available()) gps.encode((char)Serial2.read());
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') { line[used] = 0; if (used) console(line); used = 0; }
        else if (used < sizeof line - 1) line[used++] = c;
    }
    if (running) {
        radio_poll();
        lrn_vehicle_radio(&vehicle, millis());
        reserve_ids();
        if (lrn_time_reached(millis(), next_tick)) {
            next_tick = millis() + 200;
            lrn_sensors_t s;
            read_sensors(&s);
            lrn_vehicle_tick(&vehicle, &s, millis());
            bool drive = lrn_vehicle_motors_enabled(&vehicle) && s.heading_valid;
            motor(0, drive ? vehicle.nav.left_mps : 0);
            motor(2, drive ? vehicle.nav.right_mps : 0);
        }
    }
    delay(2);
}
