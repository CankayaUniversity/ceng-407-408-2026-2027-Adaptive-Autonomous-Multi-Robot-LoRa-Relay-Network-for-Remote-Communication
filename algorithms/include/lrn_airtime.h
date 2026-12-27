/* LoRa time on air and the one-hour duty-cycle window (FR-23, C-02). */
#ifndef LRN_AIRTIME_H
#define LRN_AIRTIME_H
#include "lrn_config.h"

#define LRN_DUTY_SLOT_MS 10000u
#define LRN_DUTY_SLOTS 361 /* one hour plus the slot being filled */

typedef struct {
    uint16_t slot[LRN_DUTY_SLOTS]; /* transmitted ms in each 10 s slot */
    uint32_t current;              /* index of the current slot since boot */
    uint32_t used_ms;
} lrn_duty_t;

/* Semtech SX126x formula, explicit header and CRC on. Microseconds. */
uint32_t lrn_airtime_us(const lrn_config_t *c, size_t total_bytes);
void lrn_duty_init(lrn_duty_t *d);
void lrn_duty_add(lrn_duty_t *d, uint32_t now, uint32_t airtime_ms);
/* Airtime of the last hour. Never underestimates: the oldest slot counts fully. */
uint32_t lrn_duty_used(lrn_duty_t *d, uint32_t now);
/* May a packet be sent if this traffic class may use `share` of the limit? */
bool lrn_duty_allows(lrn_duty_t *d, const lrn_config_t *c, uint32_t now, uint32_t airtime_ms, float share);
#endif
