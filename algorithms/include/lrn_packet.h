/* Frame codec (System Architecture 5.2): 7-byte header, encrypted payload,
 * 4-byte CMAC tag. The hop/TTL byte is outside the tag, so RV2 can update it
 * without re-encrypting. */
#ifndef LRN_PACKET_H
#define LRN_PACKET_H
#include "lrn_crypto.h"

#define LRN_VERSION 1
#define LRN_HEADER 7
#define LRN_TAG 4
#define LRN_MAX_PAYLOAD 200
#define LRN_MAX_FRAME (LRN_HEADER + LRN_MAX_PAYLOAD + LRN_TAG)

typedef enum {
    LRN_PKT_DATA = 1, LRN_PKT_ACK = 2, LRN_PKT_BEACON = 3, LRN_PKT_TELEMETRY = 4, LRN_PKT_COMMAND = 5
} lrn_pkt_type_t;

typedef struct {
    uint8_t type, src, dst, hops, ttl, len;
    uint16_t id;
    uint8_t payload[LRN_MAX_PAYLOAD];
} lrn_packet_t;

typedef struct { lrn_aes_t enc, mac; } lrn_keys_t;

/* 24-byte TELEMETRY payload. */
typedef struct {
    bool has_fix;
    int32_t lat_e7, lon_e7;
    float batt_v;
    uint32_t uptime_s;
    uint8_t state, batt;
    struct { uint8_t peer, state; float rssi, snr; } link[2];
} lrn_telemetry_t;
#define LRN_TELEMETRY_LEN 24

/* Separate encryption and authentication keys are derived from the network key. */
void lrn_keys_init(lrn_keys_t *k, const uint8_t network_key[16]);
/* Returns the frame length, or 0 if the payload is too long. */
size_t lrn_frame_build(const lrn_keys_t *k, const lrn_packet_t *p, uint8_t *out);
/* Checks version, type, length and tag, then decrypts (FR-35). */
bool lrn_frame_parse(const lrn_keys_t *k, const uint8_t *buf, size_t len, lrn_packet_t *out);
/* Applies one hop to a raw frame: TTL - 1, hop count + 1. */
bool lrn_frame_hop(uint8_t *buf);

void lrn_telemetry_pack(const lrn_telemetry_t *t, uint8_t out[LRN_TELEMETRY_LEN]);
void lrn_telemetry_unpack(const uint8_t in[LRN_TELEMETRY_LEN], lrn_telemetry_t *t);
void lrn_put32(uint8_t *p, uint32_t v);
uint32_t lrn_get32(const uint8_t *p);
#endif
