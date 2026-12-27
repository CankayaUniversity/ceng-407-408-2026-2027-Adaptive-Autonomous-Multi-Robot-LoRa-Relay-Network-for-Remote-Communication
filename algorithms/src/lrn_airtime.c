#include "lrn_airtime.h"
#include <string.h>

uint32_t lrn_airtime_us(const lrn_config_t *c, size_t bytes)
{
    uint32_t tsym_us = (uint32_t)(((uint64_t)1000000 << c->sf) / (uint32_t)c->bw_hz);
    int ldro = tsym_us >= 16380 ? 1 : 0;
    int num = 8 * (int)bytes - 4 * c->sf + 28 + 16;
    int den = 4 * (c->sf - 2 * ldro);
    int blocks = num > 0 ? (num + den - 1) / den : 0;
    uint32_t quarter_symbols = (uint32_t)(4 * c->preamble + 17 + 4 * (8 + blocks * c->cr));
    return quarter_symbols * tsym_us / 4;
}

void lrn_duty_init(lrn_duty_t *d) { memset(d, 0, sizeof *d); }

static void advance(lrn_duty_t *d, uint32_t now)
{
    uint32_t target = now / LRN_DUTY_SLOT_MS;
    if (target - d->current >= LRN_DUTY_SLOTS) {
        memset(d->slot, 0, sizeof d->slot);
        d->used_ms = 0;
        d->current = target;
    }
    while (d->current != target) {
        d->current++;
        uint16_t *s = &d->slot[d->current % LRN_DUTY_SLOTS];
        d->used_ms -= *s;
        *s = 0;
    }
}

void lrn_duty_add(lrn_duty_t *d, uint32_t now, uint32_t airtime_ms)
{
    advance(d, now);
    d->slot[d->current % LRN_DUTY_SLOTS] += (uint16_t)airtime_ms;
    d->used_ms += airtime_ms;
}

uint32_t lrn_duty_used(lrn_duty_t *d, uint32_t now)
{
    advance(d, now);
    return d->used_ms;
}

bool lrn_duty_allows(lrn_duty_t *d, const lrn_config_t *c, uint32_t now, uint32_t airtime_ms, float share)
{
    return (float)(lrn_duty_used(d, now) + airtime_ms) <= 3600000.0f * c->duty_limit * share;
}
