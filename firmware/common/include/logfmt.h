/* SD-card log record format. Every record is a self-delimiting frame:
 *
 *   0xA5 0x5A | type u8 | len u8 | t_ms u32 LE | payload[len] | crc16 LE
 *
 * crc16 is CRC-16/CCITT-FALSE over type..payload. A reader that hits a bad
 * CRC drops one byte and searches for the next 0xA5 0x5A, so one corrupt
 * sector costs only the records inside it. tools/decode_log.py reads it. */
#ifndef LOGFMT_H
#define LOGFMT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LOG_SYNC0 0xA5
#define LOG_SYNC1 0x5A
#define LOG_HDR_LEN 8
#define LOG_MAX_PAYLOAD 64
#define LOG_MAX_FRAME (LOG_HDR_LEN + LOG_MAX_PAYLOAD + 2)

typedef enum {
    LOG_IMU = 1,      /* log_imu_t */
    LOG_BARO = 2,     /* log_baro_t */
    LOG_GPS = 3,      /* log_gps_t */
    LOG_CAN_RX = 4,   /* id u16, dlc u8, data[8] */
    LOG_EVENT = 5,    /* code u16 + ASCII text */
    LOG_BOOT = 6,     /* log_boot_t */
    LOG_HEALTH = 7,   /* mode u8, ok_mask u8, cpu_load_x2 u8 */
} log_type_t;

#pragma pack(push, 1)
typedef struct { int16_t ax, ay, az, gx, gy, gz, temp; } log_imu_t;               /* raw counts */
typedef struct { uint32_t pressure_cpa; int16_t temp_cdeg; int32_t alt_cm; } log_baro_t;
typedef struct { int32_t lat_e7, lon_e7, alt_mm; uint8_t fix, sats; uint16_t hdop_e2; } log_gps_t;
typedef struct {
    uint8_t reset_cause, mode, fault_type, task_index;
    uint32_t boot_count, pc, lr, cfsr;
    uint16_t aux;
} log_boot_t;
#pragma pack(pop)

/* Encode one frame into out (at least LOG_MAX_FRAME bytes). Returns the frame
 * length, or 0 if len > LOG_MAX_PAYLOAD. */
size_t logfmt_encode(uint8_t type, uint32_t t_ms, const void *payload, uint8_t len, uint8_t *out);

typedef struct {
    uint8_t type;
    uint8_t len;
    uint32_t t_ms;
    uint8_t payload[LOG_MAX_PAYLOAD];
} log_frame_t;

typedef struct {
    uint8_t buf[LOG_MAX_FRAME];
    size_t have;
    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t bytes_skipped;
} logfmt_decoder_t;

void logfmt_decoder_init(logfmt_decoder_t *d);
/* Feed bytes; calls on_frame for each good frame. Returns frames decoded. */
size_t logfmt_decode(logfmt_decoder_t *d, const uint8_t *data, size_t len,
                     void (*on_frame)(void *ctx, const log_frame_t *f), void *ctx);

#endif
