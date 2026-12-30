#include <stdint.h>
#include <string.h>

#include "crc.h"
#include "dmarx.h"
#include "gps_parser.h"
#include "test.h"

static int feed_str(gps_parser_t *p, const char *s, gps_solution_t *out)
{
    int n = 0;
    while (*s) n += gps_parser_feed(p, (uint8_t)*s++, out);
    return n;
}

static int feed_buf(gps_parser_t *p, const uint8_t *b, size_t len, gps_solution_t *out)
{
    int n = 0;
    for (size_t i = 0; i < len; i++) n += gps_parser_feed(p, b[i], out);
    return n;
}

/* Wrap a body as "$body*CS\r\n". */
static void nmea(char *out, const char *body)
{
    uint8_t cs = 0;
    for (const char *c = body; *c; c++) cs ^= (uint8_t)*c;
    snprintf(out, 128, "$%s*%02X\r\n", body, cs);
}

TEST(test_crc_known_vectors)
{
    CHECK_EQ(crc32("123456789", 9), 0xCBF43926u);
    CHECK_EQ(crc16_ccitt(0xFFFF, "123456789", 9), 0x29B1);
    CHECK_EQ(crc32("", 0), 0);
}

TEST(test_nmea_numbers)
{
    int32_t v;
    CHECK(nmea_parse_fixed("545.4", 3, &v)); CHECK_EQ(v, 545400);
    CHECK(nmea_parse_fixed("-12.3456", 2, &v)); CHECK_EQ(v, -1234);
    CHECK(nmea_parse_fixed("7", 2, &v)); CHECK_EQ(v, 700);
    CHECK(!nmea_parse_fixed("", 2, &v));
    CHECK(!nmea_parse_fixed("1.2x", 2, &v));
    CHECK(nmea_parse_coord("4807.038", 'N', &v)); CHECK_EQ(v, 481173000);
    CHECK(nmea_parse_coord("01131.000", 'E', &v)); CHECK_EQ(v, 115166666);
    CHECK(nmea_parse_coord("3352.12345", 'S', &v)); CHECK_EQ(v, -338687241);
    CHECK(!nmea_parse_coord("4807.038", 'X', &v));
    CHECK(!nmea_parse_coord("4875.000", 'N', &v)); /* 75 minutes */
}

TEST(test_nmea_gga_rmc_reference_sentences)
{
    /* The textbook examples, with their published checksums. */
    gps_parser_t p; gps_solution_t s; memset(&s, 0, sizeof(s));
    gps_parser_init(&p);
    CHECK_EQ(feed_str(&p, "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n", &s), 0);
    CHECK_EQ(feed_str(&p, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n", &s), 1);
    CHECK_EQ(p.stats.nmea_ok, 2);
    CHECK_EQ(s.lat_e7, 481173000);
    CHECK_EQ(s.lon_e7, 115166666);
    CHECK_EQ(s.alt_msl_mm, 545400);
    CHECK_EQ(s.num_sv, 8);
    CHECK_EQ(s.hdop_e2, 90);
    CHECK_EQ(s.fix_type, 3);
    CHECK_EQ(s.hour, 12); CHECK_EQ(s.min, 35); CHECK_EQ(s.sec, 19);
    CHECK_EQ(s.year, 2094); CHECK_EQ(s.month, 3); CHECK_EQ(s.day, 23);
    CHECK_EQ(s.ground_speed_mm_s, 11523); /* 22.4 kn */
    CHECK_EQ(s.course_e5, 8440000);
    CHECK_EQ(s.source, GPS_SRC_NMEA);
}

TEST(test_nmea_bad_checksum_rejected)
{
    gps_parser_t p; gps_solution_t s;
    gps_parser_init(&p);
    CHECK_EQ(feed_str(&p, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48\r\n", &s), 0);
    CHECK_EQ(feed_str(&p, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,\r\n", &s), 0);
    CHECK_EQ(p.stats.nmea_bad_checksum, 2);
    CHECK_EQ(p.stats.nmea_ok, 0);
}

TEST(test_nmea_gsa_sets_2d_fix)
{
    gps_parser_t p; gps_solution_t s; char line[128];
    gps_parser_init(&p);
    nmea(line, "GNGSA,A,2,01,02,03,,,,,,,,,,2.5,1.3,2.1"); feed_str(&p, line, &s);
    nmea(line, "GNGGA,000001.00,0100.000,S,00200.000,W,1,05,1.3,10.0,M,0.0,M,,"); 
    CHECK_EQ(feed_str(&p, line, &s), 1);
    CHECK_EQ(s.fix_type, 2);
    CHECK_EQ(s.lat_e7, -10000000);
    CHECK_EQ(s.lon_e7, -20000000);
}

TEST(test_nmea_no_fix)
{
    gps_parser_t p; gps_solution_t s; char line[128];
    gps_parser_init(&p);
    nmea(line, "GPGGA,000001.00,,,,,0,00,99.99,,,,,,");
    CHECK_EQ(feed_str(&p, line, &s), 1);
    CHECK_EQ(s.fix_type, 0);
    CHECK_EQ(s.num_sv, 0);
}

static void put32(uint8_t *b, uint32_t v) { b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); b[2] = (uint8_t)(v >> 16); b[3] = (uint8_t)(v >> 24); }

static size_t make_pvt(uint8_t *frame, int32_t lat, int32_t lon, int32_t hmsl, uint8_t fix, uint8_t flags, uint8_t sv)
{
    uint8_t pl[92]; memset(pl, 0, sizeof(pl));
    pl[4] = 0xEA; pl[5] = 0x07; /* 2026 */
    pl[6] = 12; pl[7] = 22; pl[8] = 10; pl[9] = 30; pl[10] = 45; pl[11] = 0x03;
    pl[20] = fix; pl[21] = flags; pl[23] = sv;
    put32(pl + 24, (uint32_t)lon); put32(pl + 28, (uint32_t)lat); put32(pl + 36, (uint32_t)hmsl);
    put32(pl + 60, 1500); put32(pl + 64, 9000000);
    pl[76] = 0x8C; pl[77] = 0x00; /* pDOP 1.40 */
    return gps_ubx_build(0x01, 0x07, pl, sizeof(pl), frame, 128);
}

TEST(test_ubx_nav_pvt)
{
    gps_parser_t p; gps_solution_t s; uint8_t f[128];
    gps_parser_init(&p);
    size_t n = make_pvt(f, 204512345, 859876543, 123456, 3, 0x01, 14);
    CHECK_EQ(n, 100);
    CHECK_EQ(feed_buf(&p, f, n, &s), 1);
    CHECK_EQ(s.lat_e7, 204512345);
    CHECK_EQ(s.lon_e7, 859876543);
    CHECK_EQ(s.alt_msl_mm, 123456);
    CHECK_EQ(s.fix_type, 3);
    CHECK_EQ(s.num_sv, 14);
    CHECK_EQ(s.hdop_e2, 140);
    CHECK_EQ(s.year, 2026); CHECK_EQ(s.month, 12); CHECK_EQ(s.sec, 45);
    CHECK_EQ(s.ground_speed_mm_s, 1500);
    CHECK_EQ(s.source, GPS_SRC_UBX);
    /* gnssFixOK clear: fix must read as none even though fixType says 3D */
    n = make_pvt(f, 1, 2, 3, 3, 0x00, 4);
    CHECK_EQ(feed_buf(&p, f, n, &s), 1);
    CHECK_EQ(s.fix_type, 0);
}

TEST(test_ubx_bad_checksum_and_resync)
{
    gps_parser_t p; gps_solution_t s; uint8_t f[128], g[128];
    gps_parser_init(&p);
    size_t n = make_pvt(f, 10, 20, 30, 3, 1, 9);
    memcpy(g, f, n);
    g[50] ^= 0x40; /* corrupt payload */
    CHECK_EQ(feed_buf(&p, g, n, &s), 0);
    CHECK_EQ(p.stats.ubx_bad_checksum, 1);
    CHECK_EQ(feed_buf(&p, f, n, &s), 1);
    CHECK_EQ(s.lat_e7, 10);
}

TEST(test_ubx_m10_config_frame)
{
    uint8_t f[96];
    size_t n = gps_ubx_m10_config(115200, 200, f, sizeof(f));
    CHECK_EQ(n, 41);
    CHECK_EQ(f[2], 0x06); CHECK_EQ(f[3], 0x8A);
    CHECK_EQ(f[4], 33); CHECK_EQ(f[5], 0);
    /* baud key + value right after the 4-byte header */
    CHECK_EQ(f[10], 0x01); CHECK_EQ(f[11], 0x00); CHECK_EQ(f[12], 0x52); CHECK_EQ(f[13], 0x40);
    CHECK_EQ(f[14] | (f[15] << 8) | (f[16] << 16), 115200);
    /* our own parser accepts the checksum */
    gps_parser_t p; gps_parser_init(&p);
    feed_buf(&p, f, n, NULL);
    CHECK_EQ(p.stats.ubx_ok, 1);
    CHECK_EQ(gps_ubx_m10_config(115200, 200, f, 40), 0); /* too small */
}

TEST(test_gps_mixed_stream_with_noise)
{
    gps_parser_t p; gps_solution_t s; uint8_t f[128]; char line[128];
    gps_parser_init(&p);
    const uint8_t noise[] = {0x00, 0xFF, 0xB5, 0x00, '$', 'G', 0x01, 0x62, 0xB5};
    int got = 0;
    got += feed_buf(&p, noise, sizeof(noise), &s);
    size_t n = make_pvt(f, 111, 222, 333, 3, 1, 7);
    got += feed_buf(&p, f, n, &s);
    nmea(line, "GPGGA,000001.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,");
    got += feed_str(&p, line, &s);
    got += feed_buf(&p, noise, sizeof(noise), &s);
    got += feed_buf(&p, f, n, &s);
    CHECK_EQ(got, 3);
    CHECK_EQ(s.lat_e7, 111);
    CHECK_EQ(p.stats.ubx_ok, 2);
    CHECK_EQ(p.stats.nmea_ok, 1);
}

TEST(test_gps_fuzz_no_crash)
{
    gps_parser_t p; gps_solution_t s;
    gps_parser_init(&p);
    uint32_t x = 12345;
    for (int i = 0; i < 200000; i++) {
        x = x * 1103515245u + 12345u;
        uint8_t b = (uint8_t)(x >> 16);
        if ((x & 0x700) == 0) b = '$';
        if ((x & 0x7000) == 0) b = 0xB5;
        gps_parser_feed(&p, b, &s);
    }
    CHECK(p.state < 16);
}

struct sink { uint8_t out[64]; size_t n; int calls; };
static void sink_fn(void *ctx, const uint8_t *d, size_t len)
{
    struct sink *k = ctx;
    memcpy(k->out + k->n, d, len); k->n += len; k->calls++;
}

TEST(test_dmarx_linear_and_wrap)
{
    uint8_t buf[8] = {'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h'};
    struct sink k = {{0}, 0, 0};
    size_t pos = dmarx_consume(buf, 8, 0, 3, sink_fn, &k);
    CHECK_EQ(pos, 3); CHECK_EQ(k.n, 3); CHECK(memcmp(k.out, "abc", 3) == 0);
    pos = dmarx_consume(buf, 8, pos, 3, sink_fn, &k);
    CHECK_EQ(k.calls, 1);                   /* nothing new */
    pos = dmarx_consume(buf, 8, pos, 2, sink_fn, &k); /* wrapped: d..h, a..b */
    CHECK_EQ(pos, 2); CHECK_EQ(k.n, 10); CHECK_EQ(k.calls, 3);
    CHECK(memcmp(k.out + 3, "defghab", 7) == 0);
    pos = dmarx_consume(buf, 8, pos, 8, sink_fn, &k); /* NDTR==0 -> position 0 */
    CHECK_EQ(pos, 0); CHECK_EQ(k.n, 16);
}
