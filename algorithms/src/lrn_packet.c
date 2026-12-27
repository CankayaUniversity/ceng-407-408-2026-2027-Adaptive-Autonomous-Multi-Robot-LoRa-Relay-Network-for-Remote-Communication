#include "lrn_packet.h"
#include <string.h>

void lrn_put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
uint32_t lrn_get32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

void lrn_keys_init(lrn_keys_t *k, const uint8_t network_key[16])
{
    lrn_aes_t root;
    uint8_t label[16] = {0}, sub[16];
    lrn_aes_init(&root, network_key);
    label[0] = 1;
    lrn_aes_encrypt(&root, label, sub);
    lrn_aes_init(&k->enc, sub);
    label[0] = 2;
    lrn_aes_encrypt(&root, label, sub);
    lrn_aes_init(&k->mac, sub);
}

/* A (source, ID, type) triple must never repeat with a different payload. */
static void crypt(const lrn_keys_t *k, uint8_t *buf, size_t len)
{
    uint8_t nonce[16] = {0};
    nonce[0] = buf[0]; nonce[1] = buf[1]; nonce[2] = buf[3]; nonce[3] = buf[4];
    lrn_aes_ctr(&k->enc, nonce, buf + LRN_HEADER, len);
}

static void tag(const lrn_keys_t *k, const uint8_t *buf, size_t payload, uint8_t out[LRN_TAG])
{
    uint8_t m[LRN_HEADER + LRN_MAX_PAYLOAD], mac[16];
    memcpy(m, buf, LRN_HEADER + payload);
    m[5] = 0; /* hop count and TTL change on the way */
    lrn_aes_cmac(&k->mac, m, LRN_HEADER + payload, mac);
    memcpy(out, mac, LRN_TAG);
}

size_t lrn_frame_build(const lrn_keys_t *k, const lrn_packet_t *p, uint8_t *out)
{
    if (p->len > LRN_MAX_PAYLOAD) return 0;
    out[0] = (uint8_t)(LRN_VERSION << 4 | p->type);
    out[1] = p->src;
    out[2] = p->dst;
    out[3] = (uint8_t)(p->id >> 8);
    out[4] = (uint8_t)p->id;
    out[5] = (uint8_t)(p->hops << 4 | (p->ttl & 15));
    out[6] = p->len;
    memcpy(out + LRN_HEADER, p->payload, p->len);
    crypt(k, out, p->len);
    tag(k, out, p->len, out + LRN_HEADER + p->len);
    return (size_t)LRN_HEADER + p->len + LRN_TAG;
}

bool lrn_frame_parse(const lrn_keys_t *k, const uint8_t *buf, size_t len, lrn_packet_t *out)
{
    if (len < LRN_HEADER + LRN_TAG || len > LRN_MAX_FRAME) return false;
    if (buf[0] >> 4 != LRN_VERSION || buf[6] != len - LRN_HEADER - LRN_TAG) return false;
    uint8_t type = buf[0] & 15;
    if (type < LRN_PKT_DATA || type > LRN_PKT_COMMAND) return false;
    uint8_t t[LRN_TAG], diff = 0;
    tag(k, buf, buf[6], t);
    for (int i = 0; i < LRN_TAG; i++) diff |= t[i] ^ buf[LRN_HEADER + buf[6] + i];
    if (diff) return false;

    uint8_t plain[LRN_HEADER + LRN_MAX_PAYLOAD];
    memcpy(plain, buf, (size_t)LRN_HEADER + buf[6]);
    crypt(k, plain, buf[6]);
    out->type = type;
    out->src = buf[1];
    out->dst = buf[2];
    out->id = (uint16_t)(buf[3] << 8 | buf[4]);
    out->hops = buf[5] >> 4;
    out->ttl = buf[5] & 15;
    out->len = buf[6];
    memcpy(out->payload, plain + LRN_HEADER, buf[6]);
    return true;
}

bool lrn_frame_hop(uint8_t *buf)
{
    if ((buf[5] & 15) == 0) return false;
    buf[5] = (uint8_t)(buf[5] - 1 + 16);
    return true;
}

static int8_t quarter_db(float v)
{
    float q = v * 4;
    if (q > 127) q = 127;
    if (q < -128) q = -128;
    return (int8_t)(q < 0 ? q - 0.5f : q + 0.5f);
}

void lrn_telemetry_pack(const lrn_telemetry_t *t, uint8_t o[LRN_TELEMETRY_LEN])
{
    memset(o, 0, LRN_TELEMETRY_LEN);
    if (t->has_fix) { lrn_put32(o, (uint32_t)t->lat_e7); lrn_put32(o + 4, (uint32_t)t->lon_e7); }
    uint16_t mv = (uint16_t)(t->batt_v * 1000 + 0.5f);
    o[8] = (uint8_t)(mv >> 8); o[9] = (uint8_t)mv;
    lrn_put32(o + 10, t->uptime_s);
    o[14] = (uint8_t)(t->state | t->batt << 4 | (t->has_fix ? 0x80 : 0));
    for (int i = 0; i < 2; i++) {
        uint8_t *p = o + 15 + 4 * i;
        float r = -t->link[i].rssi;
        p[0] = t->link[i].peer; p[1] = t->link[i].state;
        p[2] = (uint8_t)(r < 0 ? 0 : r > 255 ? 255 : r + 0.5f);
        p[3] = (uint8_t)quarter_db(t->link[i].snr);
    }
}

void lrn_telemetry_unpack(const uint8_t o[LRN_TELEMETRY_LEN], lrn_telemetry_t *t)
{
    memset(t, 0, sizeof *t);
    t->has_fix = o[14] >> 7;
    if (t->has_fix) { t->lat_e7 = (int32_t)lrn_get32(o); t->lon_e7 = (int32_t)lrn_get32(o + 4); }
    t->batt_v = (float)(o[8] << 8 | o[9]) / 1000;
    t->uptime_s = lrn_get32(o + 10);
    t->state = o[14] & 15;
    t->batt = (o[14] >> 4) & 7;
    for (int i = 0; i < 2; i++) {
        const uint8_t *p = o + 15 + 4 * i;
        t->link[i].peer = p[0]; t->link[i].state = p[1];
        t->link[i].rssi = -(float)p[2];
        t->link[i].snr = (float)(int8_t)p[3] / 4;
    }
}
