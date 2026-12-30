#include "gps_parser.h"

#include <string.h>

enum {
    ST_IDLE,
    ST_NMEA,
    ST_UBX_SYNC2,
    ST_UBX_CLASS,
    ST_UBX_ID,
    ST_UBX_LEN1,
    ST_UBX_LEN2,
    ST_UBX_PAYLOAD,
    ST_UBX_CKA,
    ST_UBX_CKB,
};

#define UBX_SYNC1 0xB5
#define UBX_SYNC2 0x62
#define UBX_NAV 0x01
#define UBX_NAV_PVT 0x07
#define UBX_NAV_PVT_LEN 92

void gps_parser_init(gps_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

/* ---- number helpers -------------------------------------------------- */

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static int32_t pow10i(int n)
{
    int32_t v = 1;
    while (n-- > 0) v *= 10;
    return v;
}

/* "12.345" with decimals=2 -> 1234 (truncates extra digits). */
bool nmea_parse_fixed(const char *s, int decimals, int32_t *out)
{
    if (!s || !*s) return false;
    bool neg = false;
    if (*s == '-' || *s == '+') { neg = (*s == '-'); s++; }
    int64_t ip = 0, fp = 0;
    int fdigits = 0;
    bool any = false;
    while (*s >= '0' && *s <= '9') { ip = ip * 10 + (*s - '0'); s++; any = true; if (ip > 1000000000) return false; }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            if (fdigits < decimals) { fp = fp * 10 + (*s - '0'); fdigits++; }
            s++;
            any = true;
        }
    }
    if (*s != '\0' || !any) return false;
    int64_t v = ip * pow10i(decimals) + fp * pow10i(decimals - fdigits);
    if (v > INT32_MAX) return false;
    *out = (int32_t)(neg ? -v : v);
    return true;
}

/* "ddmm.mmmm" / "dddmm.mmmm" + hemisphere -> degrees x1e7. */
bool nmea_parse_coord(const char *s, char hemi, int32_t *out_e7)
{
    int32_t v; /* value x1e5 so 5 decimal places of minutes survive */
    if (!nmea_parse_fixed(s, 5, &v) || v < 0) return false;
    int64_t deg = v / 10000000;              /* /1e5 for decimals, /100 for mm */
    int64_t min_e5 = v % 10000000;           /* minutes x1e5 */
    if (min_e5 >= 6000000) return false;     /* minutes must be < 60 */
    int64_t e7 = deg * 10000000 + (min_e5 * 100) / 60;
    if (hemi == 'S' || hemi == 'W') e7 = -e7;
    else if (hemi != 'N' && hemi != 'E') return false;
    *out_e7 = (int32_t)e7;
    return true;
}

static int two_digits(const char *s)
{
    if (s[0] < '0' || s[0] > '9' || s[1] < '0' || s[1] > '9') return -1;
    return (s[0] - '0') * 10 + (s[1] - '0');
}

static bool parse_time(const char *s, gps_solution_t *g)
{
    if (strlen(s) < 6) return false;
    int h = two_digits(s), m = two_digits(s + 2), sec = two_digits(s + 4);
    if (h < 0 || h > 23 || m < 0 || m > 59 || sec < 0 || sec > 60) return false;
    g->hour = (uint8_t)h; g->min = (uint8_t)m; g->sec = (uint8_t)sec;
    g->time_valid = 1;
    return true;
}

/* ---- NMEA ------------------------------------------------------------- */

#define NMEA_MAX_FIELDS 24

static bool nmea_process(gps_parser_t *p)
{
    /* p->buf holds everything after '$' up to (not including) CR/LF. */
    p->buf[p->len] = '\0';
    char *line = (char *)p->buf;
    char *star = strchr(line, '*');
    if (!star || star[1] == '\0' || star[2] == '\0') { p->stats.nmea_bad_checksum++; return false; }
    uint8_t sum = 0;
    for (char *c = line; c < star; c++) sum ^= (uint8_t)*c;
    int hi = hexval(star[1]), lo = hexval(star[2]);
    if (hi < 0 || lo < 0 || (uint8_t)((hi << 4) | lo) != sum) { p->stats.nmea_bad_checksum++; return false; }
    *star = '\0';
    p->stats.nmea_ok++;

    char *f[NMEA_MAX_FIELDS];
    int n = 0;
    f[n++] = line;
    for (char *c = line; *c && n < NMEA_MAX_FIELDS; c++) {
        if (*c == ',') { *c = '\0'; f[n++] = c + 1; }
    }
    size_t tl = strlen(f[0]);
    if (tl < 5) return false;
    const char *type = f[0] + tl - 3; /* ignore talker ID: GP, GN, GL, GA, GB */
    gps_solution_t *g = &p->work;

    if (strcmp(type, "GGA") == 0 && n >= 10) {
        int32_t q = 0, sats = 0, v;
        parse_time(f[1], g);
        nmea_parse_fixed(f[6], 0, &q);
        nmea_parse_fixed(f[7], 0, &sats);
        g->num_sv = (uint8_t)(sats > 255 ? 255 : (sats < 0 ? 0 : sats));
        if (nmea_parse_fixed(f[8], 2, &v)) g->hdop_e2 = (uint16_t)(v > 65535 ? 65535 : v);
        if (q > 0) {
            int32_t lat, lon;
            if (!nmea_parse_coord(f[2], f[3][0], &lat) || !nmea_parse_coord(f[4], f[5][0], &lon))
                q = 0;
            else { g->lat_e7 = lat; g->lon_e7 = lon; }
            if (nmea_parse_fixed(f[9], 3, &v)) g->alt_msl_mm = v;
        }
        if (q == 0) g->fix_type = 0;
        else if (q == 6) g->fix_type = 1;
        else if (p->gsa_fix == 2 || p->gsa_fix == 3) g->fix_type = p->gsa_fix;
        else g->fix_type = (g->num_sv >= 4) ? 3 : 2;
        g->source = GPS_SRC_NMEA;
        return true;
    }
    if (strcmp(type, "RMC") == 0 && n >= 10) {
        int32_t v;
        parse_time(f[1], g);
        if (strlen(f[9]) == 6) {
            int d = two_digits(f[9]), m = two_digits(f[9] + 2), y = two_digits(f[9] + 4);
            if (d >= 1 && d <= 31 && m >= 1 && m <= 12 && y >= 0) {
                g->day = (uint8_t)d; g->month = (uint8_t)m; g->year = (uint16_t)(2000 + y);
                g->date_valid = 1;
            }
        }
        if (f[2][0] == 'A') {
            if (nmea_parse_fixed(f[7], 3, &v)) g->ground_speed_mm_s = (int32_t)(((int64_t)v * 514444) / 1000000);
            if (nmea_parse_fixed(f[8], 5, &v)) g->course_e5 = v;
        }
        return false;
    }
    if (strcmp(type, "GSA") == 0 && n >= 3) {
        int32_t mode;
        if (nmea_parse_fixed(f[2], 0, &mode) && mode >= 1 && mode <= 3) p->gsa_fix = (uint8_t)mode;
        return false;
    }
    return false;
}

/* ---- UBX -------------------------------------------------------------- */

static uint32_t rd_u32(const uint8_t *b) { return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24); }
static uint16_t rd_u16(const uint8_t *b) { return (uint16_t)(b[0] | (b[1] << 8)); }

static bool ubx_process(gps_parser_t *p)
{
    if (p->ubx_class != UBX_NAV || p->ubx_id != UBX_NAV_PVT || p->ubx_len != UBX_NAV_PVT_LEN)
        return false;
    const uint8_t *b = p->buf;
    gps_solution_t *g = &p->work;
    uint8_t valid = b[11];
    g->year = rd_u16(b + 4); g->month = b[6]; g->day = b[7];
    g->hour = b[8]; g->min = b[9]; g->sec = b[10];
    g->date_valid = (valid & 0x01) ? 1 : 0;
    g->time_valid = (valid & 0x02) ? 1 : 0;
    uint8_t fix = b[20], flags = b[21];
    g->fix_type = (flags & 0x01) ? fix : 0; /* gnssFixOK */
    g->num_sv = b[23];
    g->lon_e7 = (int32_t)rd_u32(b + 24);
    g->lat_e7 = (int32_t)rd_u32(b + 28);
    g->alt_msl_mm = (int32_t)rd_u32(b + 36);
    g->ground_speed_mm_s = (int32_t)rd_u32(b + 60);
    g->course_e5 = (int32_t)rd_u32(b + 64);
    g->hdop_e2 = rd_u16(b + 76); /* pDOP, the closest NAV-PVT has to HDOP */
    g->source = GPS_SRC_UBX;
    return true;
}

static void ubx_ck(gps_parser_t *p, uint8_t byte)
{
    p->ck_a = (uint8_t)(p->ck_a + byte);
    p->ck_b = (uint8_t)(p->ck_b + p->ck_a);
}

/* ---- state machine ----------------------------------------------------- */

bool gps_parser_feed(gps_parser_t *p, uint8_t c, gps_solution_t *out)
{
    bool done = false;
    switch (p->state) {
    case ST_IDLE:
    case ST_NMEA:
        if (c == '$') { p->state = ST_NMEA; p->len = 0; break; }
        if (c == UBX_SYNC1) { p->state = ST_UBX_SYNC2; break; }
        if (p->state == ST_IDLE) break;
        if (c == '\r' || c == '\n') {
            done = nmea_process(p);
            p->state = ST_IDLE;
        } else if (c < 0x20 || c > 0x7E) {
            p->state = ST_IDLE;                     /* binary noise */
        } else if (p->len >= GPS_FRAME_MAX - 1) {
            p->stats.overruns++;
            p->state = ST_IDLE;
        } else {
            p->buf[p->len++] = c;
        }
        break;
    case ST_UBX_SYNC2:
        if (c == UBX_SYNC2) p->state = ST_UBX_CLASS;
        else if (c == UBX_SYNC1) p->state = ST_UBX_SYNC2; /* a stray 0xB5 just before a real frame */
        else if (c == '$') { p->state = ST_NMEA; p->len = 0; }
        else p->state = ST_IDLE;
        break;
    case ST_UBX_CLASS:
        p->ck_a = p->ck_b = 0; ubx_ck(p, c); p->ubx_class = c; p->state = ST_UBX_ID; break;
    case ST_UBX_ID:
        ubx_ck(p, c); p->ubx_id = c; p->state = ST_UBX_LEN1; break;
    case ST_UBX_LEN1:
        ubx_ck(p, c); p->ubx_len = c; p->state = ST_UBX_LEN2; break;
    case ST_UBX_LEN2:
        ubx_ck(p, c); p->ubx_len |= (uint16_t)(c << 8); p->len = 0;
        if (p->ubx_len > GPS_FRAME_MAX) { p->stats.overruns++; p->state = ST_IDLE; }
        else p->state = p->ubx_len ? ST_UBX_PAYLOAD : ST_UBX_CKA;
        break;
    case ST_UBX_PAYLOAD:
        ubx_ck(p, c); p->buf[p->len++] = c;
        if (p->len >= p->ubx_len) p->state = ST_UBX_CKA;
        break;
    case ST_UBX_CKA:
        if (c != p->ck_a) { p->stats.ubx_bad_checksum++; p->state = (c == UBX_SYNC1) ? ST_UBX_SYNC2 : ST_IDLE; }
        else p->state = ST_UBX_CKB;
        break;
    case ST_UBX_CKB:
        if (c != p->ck_b) p->stats.ubx_bad_checksum++;
        else { p->stats.ubx_ok++; done = ubx_process(p); }
        p->state = ST_IDLE;
        break;
    default:
        p->state = ST_IDLE;
    }
    if (done && out) *out = p->work;
    return done;
}

/* ---- builders ---------------------------------------------------------- */

size_t gps_ubx_build(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len,
                     uint8_t *out, size_t out_max)
{
    size_t total = (size_t)len + 8;
    if (total > out_max) return 0;
    out[0] = UBX_SYNC1; out[1] = UBX_SYNC2; out[2] = cls; out[3] = id;
    out[4] = (uint8_t)len; out[5] = (uint8_t)(len >> 8);
    if (len) memcpy(out + 6, payload, len);
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < 6 + (size_t)len; i++) { a = (uint8_t)(a + out[i]); b = (uint8_t)(b + a); }
    out[6 + len] = a; out[7 + len] = b;
    return total;
}

static uint8_t *put_key(uint8_t *w, uint32_t key, uint32_t val, int vbytes)
{
    for (int i = 0; i < 4; i++) *w++ = (uint8_t)(key >> (8 * i));
    for (int i = 0; i < vbytes; i++) *w++ = (uint8_t)(val >> (8 * i));
    return w;
}

size_t gps_ubx_m10_config(uint32_t baud, uint16_t meas_ms, uint8_t *out, size_t out_max)
{
    uint8_t pl[64];
    uint8_t *w = pl;
    *w++ = 0x00;              /* version */
    *w++ = 0x01;              /* layers: RAM */
    *w++ = 0x00; *w++ = 0x00; /* reserved */
    w = put_key(w, 0x40520001u, baud, 4);    /* CFG-UART1-BAUDRATE */
    w = put_key(w, 0x10740001u, 1, 1);       /* CFG-UART1OUTPROT-UBX */
    w = put_key(w, 0x10740002u, 0, 1);       /* CFG-UART1OUTPROT-NMEA */
    w = put_key(w, 0x30210001u, meas_ms, 2); /* CFG-RATE-MEAS */
    w = put_key(w, 0x20910007u, 1, 1);       /* CFG-MSGOUT-UBX_NAV_PVT_UART1 */
    return gps_ubx_build(0x06, 0x8A, pl, (uint16_t)(w - pl), out, out_max);
}
