#include "baro.h"

#include <math.h>

uint8_t ms5611_crc4(const uint16_t prom[8])
{
    /* TE application note AN520. The CRC covers all 128 PROM bits with the
     * low byte of word 7 (which holds the CRC) treated as zero. */
    uint16_t words[8];
    for (int i = 0; i < 8; i++) words[i] = prom[i];
    words[7] &= 0xFF00;
    uint16_t rem = 0;
    for (int cnt = 0; cnt < 16; cnt++) {
        if (cnt & 1) rem ^= (uint16_t)(words[cnt >> 1] & 0x00FF);
        else rem ^= (uint16_t)(words[cnt >> 1] >> 8);
        for (int bit = 8; bit > 0; bit--) {
            if (rem & 0x8000) rem = (uint16_t)((rem << 1) ^ 0x3000);
            else rem = (uint16_t)(rem << 1);
        }
    }
    return (uint8_t)((rem >> 12) & 0x0F);
}

bool ms5611_prom_valid(const uint16_t prom[8])
{
    bool all_zero = true, all_ones = true;
    for (int i = 0; i < 8; i++) {
        if (prom[i] != 0x0000) all_zero = false;
        if (prom[i] != 0xFFFF) all_ones = false;
    }
    if (all_zero || all_ones) return false; /* no device / bus stuck */
    return ms5611_crc4(prom) == (prom[7] & 0x0F);
}

ms5611_result_t ms5611_compensate(const uint16_t prom[8], uint32_t d1, uint32_t d2)
{
    const int64_t C1 = prom[1], C2 = prom[2], C3 = prom[3];
    const int64_t C4 = prom[4], C5 = prom[5], C6 = prom[6];

    int64_t dT = (int64_t)d2 - C5 * 256;
    int64_t temp = 2000 + (dT * C6) / 8388608;          /* 2^23 */
    int64_t off = C2 * 65536 + (C4 * dT) / 128;         /* 2^16, 2^7 */
    int64_t sens = C1 * 32768 + (C3 * dT) / 256;        /* 2^15, 2^8 */

    if (temp < 2000) { /* second-order compensation */
        int64_t t2 = (dT * dT) / 2147483648LL;          /* 2^31 */
        int64_t d = temp - 2000;
        int64_t off2 = 5 * d * d / 2;
        int64_t sens2 = 5 * d * d / 4;
        if (temp < -1500) {
            int64_t e = temp + 1500;
            off2 += 7 * e * e;
            sens2 += 11 * e * e / 2;
        }
        temp -= t2;
        off -= off2;
        sens -= sens2;
    }
    int64_t p = (((int64_t)d1 * sens) / 2097152 - off) / 32768; /* 2^21, 2^15 */

    ms5611_result_t r = { (int32_t)temp, (int32_t)p };
    return r;
}

float baro_altitude_m(float p_pa, float p0_pa)
{
    if (p_pa <= 0.0f || p0_pa <= 0.0f) return 0.0f;
    return 44330.0f * (1.0f - powf(p_pa / p0_pa, 0.190295f)); /* 1/5.255 */
}

void altfilt_init(altfilt_t *f, float alpha, float beta)
{
    f->alpha = alpha;
    f->beta = beta;
    f->alt = 0.0f;
    f->vs = 0.0f;
    f->primed = false;
}

void altfilt_update(altfilt_t *f, float z, float dt)
{
    if (!f->primed) { f->alt = z; f->vs = 0.0f; f->primed = true; return; }
    if (dt <= 0.0f) return;
    float pred = f->alt + f->vs * dt;
    float r = z - pred;
    f->alt = pred + f->alpha * r;
    f->vs += (f->beta / dt) * r;
}
