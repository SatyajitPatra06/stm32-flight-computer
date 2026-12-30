/* ICM-42688-P / IIM-42652 register map (bank 0) and raw-to-unit conversion, for the
 * full-scale settings the driver programs: +-16 g and +-2000 deg/s. */
#ifndef IMU_CONV_H
#define IMU_CONV_H

#include <stdint.h>

#define ICM_REG_DEVICE_CONFIG   0x11
#define ICM_REG_INT_CONFIG      0x14
#define ICM_REG_TEMP_DATA1      0x1D /* burst start: temp, accel xyz, gyro xyz */
#define ICM_REG_INT_STATUS      0x2D
#define ICM_REG_PWR_MGMT0       0x4E
#define ICM_REG_GYRO_CONFIG0    0x4F
#define ICM_REG_ACCEL_CONFIG0   0x50
#define ICM_REG_INT_CONFIG1     0x64
#define ICM_REG_INT_SOURCE0     0x65
#define ICM_REG_WHO_AM_I        0x75
#define ICM_REG_BANK_SEL        0x76
#define ICM_WHO_AM_I_ICM42688P  0x47
#define ICM_WHO_AM_I_IIM42652   0x6F /* same package, pinout and registers */
#define ICM_SPI_READ            0x80
#define ICM_BURST_LEN           14

#define ICM_ACCEL_LSB_PER_G     2048.0f  /* +-16 g */
#define ICM_GYRO_LSB_PER_DPS    16.4f    /* +-2000 dps */

typedef struct { int16_t temp, ax, ay, az, gx, gy, gz; } icm_raw_t;

/* Unpack the 14-byte big-endian burst read from ICM_REG_TEMP_DATA1. */
void icm_unpack(const uint8_t burst[ICM_BURST_LEN], icm_raw_t *out);

static inline float icm_accel_g(int16_t raw) { return (float)raw / ICM_ACCEL_LSB_PER_G; }
static inline float icm_gyro_dps(int16_t raw) { return (float)raw / ICM_GYRO_LSB_PER_DPS; }
static inline float icm_temp_c(int16_t raw) { return (float)raw / 132.48f + 25.0f; }

/* Boxcar decimator: accumulate N raw samples, then read the mean. */
typedef struct {
    int32_t sum[7];
    uint16_t n;
} icm_accum_t;

void icm_accum_add(icm_accum_t *a, const icm_raw_t *r);
/* Writes the mean of the accumulated samples and resets. Returns the count. */
uint16_t icm_accum_take(icm_accum_t *a, icm_raw_t *mean);

#endif
