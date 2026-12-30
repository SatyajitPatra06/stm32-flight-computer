#include <string.h>

#include "logfmt.h"
#include "test.h"

struct collect { log_frame_t f[64]; int n; };
static void on_frame(void *ctx, const log_frame_t *f)
{
    struct collect *c = ctx;
    if (c->n < 64) c->f[c->n] = *f;
    c->n++;
}

TEST(test_logfmt_round_trip)
{
    uint8_t buf[LOG_MAX_FRAME * 4];
    size_t n = 0;
    log_imu_t imu = {1, -2, 2048, 3, -4, 5, 600};
    log_baro_t baro = {10132500, 2150, -123};
    uint8_t big[LOG_MAX_PAYLOAD]; memset(big, 0x5A, sizeof(big)); /* sync bytes inside payload */
    n += logfmt_encode(LOG_IMU, 1000, &imu, sizeof(imu), buf + n);
    n += logfmt_encode(LOG_BARO, 0xFFFFFFF0u, &baro, sizeof(baro), buf + n);
    n += logfmt_encode(LOG_EVENT, 7, big, sizeof(big), buf + n);
    CHECK_EQ(logfmt_encode(LOG_EVENT, 7, big, LOG_MAX_PAYLOAD + 1, buf), 0);

    logfmt_decoder_t d; logfmt_decoder_init(&d);
    struct collect c = {.n = 0};
    CHECK_EQ(logfmt_decode(&d, buf, n, on_frame, &c), 3);
    CHECK_EQ(c.n, 3);
    CHECK_EQ(c.f[0].type, LOG_IMU); CHECK_EQ(c.f[0].t_ms, 1000);
    CHECK(memcmp(c.f[0].payload, &imu, sizeof(imu)) == 0);
    CHECK_EQ(c.f[1].t_ms, 0xFFFFFFF0u);
    CHECK_EQ(c.f[2].len, LOG_MAX_PAYLOAD);
    CHECK_EQ(d.crc_errors, 0);
    CHECK_EQ(d.bytes_skipped, 0);
}

TEST(test_logfmt_resync_after_corruption)
{
    uint8_t buf[512];
    size_t n = 0;
    const char junk[] = "\xA5garbage\xA5\x5A\x01";
    memcpy(buf, junk, sizeof(junk) - 1); n += sizeof(junk) - 1;
    for (uint32_t i = 0; i < 10; i++) {
        uint32_t v = i * 3;
        n += logfmt_encode(LOG_HEALTH, i, &v, sizeof(v), buf + n);
    }
    buf[11 + 14 + 9] ^= 0xFF; /* payload of the second frame: 11 bytes of junk, 14 per frame */
    logfmt_decoder_t d; logfmt_decoder_init(&d);
    struct collect c = {.n = 0};
    logfmt_decode(&d, buf, n, on_frame, &c);
    CHECK_EQ(c.n, 9);
    CHECK(d.crc_errors >= 1);
    CHECK_EQ(c.f[c.n - 1].t_ms, 9);
}

TEST(test_logfmt_byte_at_a_time)
{
    uint8_t s[512];
    size_t n = 0;
    uint8_t pl[24] = {0};
    for (uint32_t i = 0; i < 8; i++) n += logfmt_encode(LOG_GPS, i, pl, (uint8_t)(i * 3), s + n);
    logfmt_decoder_t d; logfmt_decoder_init(&d);
    struct collect c = {.n = 0};
    for (size_t i = 0; i < n; i++) logfmt_decode(&d, s + i, 1, on_frame, &c);
    CHECK_EQ(c.n, 8);
    CHECK_EQ(c.f[7].len, 21);
}
