#include "imu_conv.h"

#include <string.h>

static int16_t be16(const uint8_t *b) { return (int16_t)((b[0] << 8) | b[1]); }

void icm_unpack(const uint8_t b[ICM_BURST_LEN], icm_raw_t *o)
{
    o->temp = be16(b + 0);
    o->ax = be16(b + 2);
    o->ay = be16(b + 4);
    o->az = be16(b + 6);
    o->gx = be16(b + 8);
    o->gy = be16(b + 10);
    o->gz = be16(b + 12);
}

void icm_accum_add(icm_accum_t *a, const icm_raw_t *r)
{
    a->sum[0] += r->temp;
    a->sum[1] += r->ax; a->sum[2] += r->ay; a->sum[3] += r->az;
    a->sum[4] += r->gx; a->sum[5] += r->gy; a->sum[6] += r->gz;
    a->n++;
}

static int16_t mean(int32_t sum, uint16_t n)
{
    /* round half away from zero */
    int32_t h = (int32_t)n / 2;
    return (int16_t)((sum >= 0 ? sum + h : sum - h) / (int32_t)n);
}

uint16_t icm_accum_take(icm_accum_t *a, icm_raw_t *m)
{
    uint16_t n = a->n;
    if (n == 0) { memset(m, 0, sizeof(*m)); return 0; }
    m->temp = mean(a->sum[0], n);
    m->ax = mean(a->sum[1], n); m->ay = mean(a->sum[2], n); m->az = mean(a->sum[3], n);
    m->gx = mean(a->sum[4], n); m->gy = mean(a->sum[5], n); m->gz = mean(a->sum[6], n);
    memset(a, 0, sizeof(*a));
    return n;
}
