/* Shared types of the LoRa Relay Network algorithms.
 * Portable C99: no heap, no OS calls, no Arduino headers. The same files are
 * compiled into the ESP32 firmware, the unit tests and the simulator. */
#ifndef LRN_TYPES_H
#define LRN_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LRN_PI 3.14159265f

/* Node IDs (System Architecture 5.2). */
#define LRN_EV1 1
#define LRN_RV2 2
#define LRN_EV3 3
#define LRN_BROADCAST 0xFF

typedef struct { float x, y; } lrn_vec2_t; /* metres: x = east, y = north */

typedef enum { LRN_LINK_UNKNOWN, LRN_LINK_GOOD, LRN_LINK_WEAK, LRN_LINK_LOST } lrn_link_state_t;

typedef enum {
    LRN_ST_DEPLOY,    /* waiting for all neighbours (FR-25) */
    LRN_ST_HOLD,
    LRN_ST_SEARCH,
    LRN_ST_RETURN,    /* also used for an operator goto */
    LRN_ST_SAFE_STOP
} lrn_state_t;

typedef enum { LRN_BATT_OK, LRN_BATT_LOW, LRN_BATT_CRITICAL } lrn_batt_t;

/* How RV2 reacts to a weak link. */
typedef enum {
    LRN_STRAT_FIXED,     /* never moves: the baseline for evaluation */
    LRN_STRAT_DOCUMENTED,/* state machine of System Architecture section 6 */
    LRN_STRAT_ADAPTIVE   /* pattern search around the best observed point */
} lrn_strategy_t;

typedef enum { LRN_CMD_STOP = 1, LRN_CMD_RESUME = 2, LRN_CMD_GOTO = 3 } lrn_cmd_t;

typedef enum {
    LRN_EV_STATE,             /* a = old state, b = new state */
    LRN_EV_LINK,              /* a = peer, b = new link state */
    LRN_EV_LINK_RECOVERED,    /* a = peer, b = seconds since last packet */
    LRN_EV_RECOVERY_FAILED,   /* a = peer (FR-12) */
    LRN_EV_BATTERY,           /* a = lrn_batt_t */
    LRN_EV_CHAT_SENT,         /* a = message id, b = attempt */
    LRN_EV_CHAT_RECEIVED,     /* a = message id, b = source */
    LRN_EV_CHAT_DELIVERED,    /* a = message id */
    LRN_EV_CHAT_FAILED,       /* a = message id */
    LRN_EV_CMD_EXECUTED,      /* a = command, b = accepted */
    LRN_EV_CMD_ACKED,         /* a = message id, b = accepted */
    LRN_EV_CMD_FAILED,        /* a = message id */
    LRN_EV_TELEMETRY,         /* a = source; data = lrn_telemetry_t */
    LRN_EV_DUTY_DEFERRED,     /* a = packet type */
    LRN_EV_NO_FIX             /* wants to move but has no GPS fix */
} lrn_event_t;

static inline bool lrn_time_reached(uint32_t now, uint32_t when) { return (int32_t)(now - when) >= 0; }

#endif
