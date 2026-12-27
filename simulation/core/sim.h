/* One fleet of three vehicles in an environment. The vehicles run the code in
 * algorithms/ unchanged; this file only plays the role of the physical world. */
#ifndef SIM_H
#define SIM_H
#include "env.h"
#include "lrn_vehicle.h"

#define SIM_STEP_MS 20
#define SIM_EVENTS 128
#define SIM_AIR_LOG 64
#define SIM_MSGS 512

#define PACK_WH 47.0f          /* 2S2P INR18650-32HE */

typedef struct { uint32_t t; int node, type, a, b, len; char text[LRN_MAX_PAYLOAD + 1]; } sim_event_t;

/* Result of one transmission at each receiver. */
typedef enum { RX_NONE, RX_OK, RX_WEAK, RX_COLLISION, RX_BUSY } rx_result_t;
typedef struct { uint32_t t0, t1; int src, type, hops, len, origin, dest; int result[4]; float snr[4]; } sim_air_t;

typedef struct {
    float x, y, heading;       /* true pose */
    float heading_bias, gx, gy; /* sensor errors */
    float soc, volts, energy_wh, drive_wh, on_s, odometer; /* drive_wh: the motors' part */
    bool powered;
    uint32_t rng;
} body_t;

/* state: 1 sending, 2 delivered (ACK received), 3 not delivered. latency < 0: not arrived. */
typedef struct { uint32_t t; uint16_t id; uint8_t src, state; float latency; char text[LRN_MAX_PAYLOAD + 4]; } msg_t;

typedef struct {
    int sent, done, delivered, received; /* done = delivered or given up */
    int direct_ok;             /* would have arrived without a relay */
    double latency_sum;
    int latency_over_10s, latency_n;
    uint32_t t_total, t_connected, t_degraded; /* ms */
    int repairs, repairs_120;  /* a link became WEAK/LOST and later GOOD again */
    double repair_sum;
    float repair_max;
    int open_repairs;
} metrics_t;

typedef struct {
    env_t *env;
    uint32_t now;
    lrn_vehicle_t v[4];        /* 1..3 */
    body_t body[4];
    struct { bool on; uint32_t t0, t1; uint8_t f[LRN_MAX_FRAME]; size_t len; int log; } air[4];
    float fade_i[4][4], fade_q[4][4]; /* complex fading per pair (a < b) */
    lrn_vec2_t fade_at[4];
    budget_t link[4][4];
    lrn_vec2_t link_at[4];
    uint32_t link_version;
    uint32_t rng;
    float motor_w;             /* both motors while driving */
    /* traffic */
    uint32_t chat_every_ms, next_chat;
    int chat_count, chat_size;
    msg_t msg[SIM_MSGS];
    uint32_t n_msg;
    metrics_t m;
    bool degraded;
    uint32_t degraded_since;
    /* logs for the user interface */
    sim_event_t event[SIM_EVENTS];
    uint32_t n_event;
    sim_air_t airlog[SIM_AIR_LOG];
    uint32_t n_air;
} sim_t;

void sim_init(sim_t *s, env_t *env, const lrn_config_t *cfg, uint32_t seed);
void sim_step(sim_t *s, uint32_t ms);
int32_t sim_chat(sim_t *s, int from, const char *text, size_t len);
void sim_place(sim_t *s, int id, float x, float y); /* moved by hand */
void sim_power(sim_t *s, int id, bool on);
void sim_command(sim_t *s, int target, int cmd, float x, float y);
float sim_lambda2(sim_t *s);
float sim_packet_success(float snr, int sf);
const budget_t *sim_link(sim_t *s, int a, int b);
lrn_geo_t sim_geo(float x, float y);
#endif
