/* Byte-at-a-time GNSS parser for NMEA-0183 (GGA, RMC, GSA) and u-blox UBX
 * (NAV-PVT), plus a UBX frame builder for configuring u-blox M8/M10
 * receivers. No dynamic memory, no OS calls: runs on the target and on the
 * host test build. */
#ifndef GPS_PARSER_H
#define GPS_PARSER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define GPS_FRAME_MAX 160 /* NMEA lines are <= 82 chars; NAV-PVT payload is 92 */

enum { GPS_SRC_NMEA = 1, GPS_SRC_UBX = 2 };

typedef struct {
    uint8_t  fix_type;          /* 0 none, 1 DR, 2 2D, 3 3D, 4 GNSS+DR, 5 time only */
    uint8_t  num_sv;
    uint16_t hdop_e2;           /* HDOP x100 (NMEA) or PDOP x100 (UBX) */
    int32_t  lat_e7;            /* degrees x1e7 */
    int32_t  lon_e7;
    int32_t  alt_msl_mm;
    int32_t  ground_speed_mm_s;
    int32_t  course_e5;         /* degrees x1e5 */
    uint16_t year;
    uint8_t  month, day, hour, min, sec;
    uint8_t  time_valid, date_valid;
    uint8_t  source;
} gps_solution_t;

typedef struct {
    uint32_t nmea_ok;
    uint32_t nmea_bad_checksum;
    uint32_t ubx_ok;
    uint32_t ubx_bad_checksum;
    uint32_t overruns;          /* frame longer than GPS_FRAME_MAX */
} gps_stats_t;

typedef struct {
    uint8_t  state;
    uint8_t  buf[GPS_FRAME_MAX];
    uint16_t len;
    uint16_t ubx_len;
    uint8_t  ubx_class, ubx_id, ck_a, ck_b;
    uint8_t  gsa_fix;           /* last GSA fix mode (1..3), 0 if never seen */
    gps_solution_t work;
    gps_stats_t stats;
} gps_parser_t;

void gps_parser_init(gps_parser_t *p);

/* Feed one byte. Returns true when a complete position solution was decoded
 * (on NMEA GGA or UBX NAV-PVT); *out then holds the merged solution. */
bool gps_parser_feed(gps_parser_t *p, uint8_t byte, gps_solution_t *out);

/* Build a UBX frame. Returns the frame length, or 0 if it does not fit. */
size_t gps_ubx_build(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len,
                     uint8_t *out, size_t out_max);

/* CFG-VALSET (u-blox M10 and later): UART1 at `baud`, UBX-only output,
 * NAV-PVT every measurement, measurement period `meas_ms`. RAM layer only. */
size_t gps_ubx_m10_config(uint32_t baud, uint16_t meas_ms, uint8_t *out, size_t out_max);

/* NMEA helpers, exposed for unit tests. */
bool nmea_parse_fixed(const char *s, int decimals, int32_t *out);
bool nmea_parse_coord(const char *s, char hemi, int32_t *out_e7);

#endif
