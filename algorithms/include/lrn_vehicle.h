/* One complete vehicle: protocol + link monitor + navigation + positioning.
 * The firmware calls lrn_vehicle_tick() every 200 ms (controlTask) and passes
 * every received frame to lrn_vehicle_rx(). The simulator does exactly the same. */
#ifndef LRN_VEHICLE_H
#define LRN_VEHICLE_H
#include "lrn_position.h"
#include "lrn_protocol.h"

typedef struct {
    float batt_v;
    bool gps_new;              /* new valid fix since the last tick */
    lrn_geo_t gps;
    bool heading_valid;
    float heading;             /* radians, 0 = east, counter-clockwise */
    bool obstacle;
} lrn_sensors_t;

typedef struct {
    lrn_config_t cfg;
    lrn_hal_t hal;
    uint8_t id;
    lrn_proto_t proto;
    lrn_link_t link[2];        /* RV2: EV1, EV3. End vehicles: RV2, unused */
    uint8_t n_links;
    lrn_nav_t nav;
    lrn_position_t pos;
    lrn_geo_t map_ref;         /* origin of the local map, same on all vehicles */
    lrn_vec2_t deploy;         /* recorded when autonomous mode starts (FR-31) */
    bool deployed;
    bool peer_known[2], peer_moving[2];
    lrn_vec2_t peer[2];
    lrn_batt_t batt;
    float batt_v;
    uint32_t now, last_tick;
    uint32_t next_beacon, next_telemetry;
    uint8_t beacon_seq;
    bool rv2_searching;
    uint8_t last_cmd_status;
} lrn_vehicle_t;

void lrn_vehicle_init(lrn_vehicle_t *v, const lrn_config_t *cfg, const lrn_hal_t *hal, uint8_t id,
                      const uint8_t key[16], uint16_t first_msg_id, lrn_geo_t map_ref, uint32_t now);
/* RV2 only: configured position of an end vehicle (EV3 sends no telemetry). */
void lrn_vehicle_set_peer(lrn_vehicle_t *v, uint8_t peer, lrn_geo_t where);
/* Every 200 ms. Read v->nav.left_mps / right_mps afterwards for the motors;
 * lrn_vehicle_motors_enabled() tells whether the motor supply may be on. */
void lrn_vehicle_tick(lrn_vehicle_t *v, const lrn_sensors_t *s, uint32_t now);
/* Call often (radioTask loop): sends what is due. */
void lrn_vehicle_radio(lrn_vehicle_t *v, uint32_t now);
void lrn_vehicle_rx(lrn_vehicle_t *v, const uint8_t *frame, size_t len, float rssi, float snr, uint32_t now);
void lrn_vehicle_tx_done(lrn_vehicle_t *v, uint32_t now);
/* End vehicles: sends a chat text to the other site. Returns message ID or -1. */
int32_t lrn_vehicle_chat(lrn_vehicle_t *v, const char *text, size_t len, uint32_t now);
/* EV3: operator command for any vehicle, itself included. */
int32_t lrn_vehicle_command(lrn_vehicle_t *v, uint8_t target, lrn_cmd_t cmd, lrn_geo_t where, uint32_t now);
void lrn_vehicle_telemetry(const lrn_vehicle_t *v, lrn_telemetry_t *t);
bool lrn_vehicle_motors_enabled(const lrn_vehicle_t *v);
bool lrn_vehicle_moving(const lrn_vehicle_t *v);
#endif
