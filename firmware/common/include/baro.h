/* MS5611-01BA barometer: PROM CRC check, first- and second-order
 * temperature compensation (datasheet, "Pressure and temperature
 * calculation"), ISA altitude, and an alpha-beta altitude filter. */
#ifndef BARO_H
#define BARO_H

#include <stdbool.h>
#include <stdint.h>

#define MS5611_ADDR_CSB_LOW  0x77
#define MS5611_ADDR_CSB_HIGH 0x76
#define MS5611_CMD_RESET     0x1E
#define MS5611_CMD_CONV_D1   0x48 /* pressure, OSR 4096 */
#define MS5611_CMD_CONV_D2   0x58 /* temperature, OSR 4096 */
#define MS5611_CMD_ADC_READ  0x00
#define MS5611_CMD_PROM(i)   (uint8_t)(0xA0 + 2 * (i)) /* i = 0..7 */
#define MS5611_CONV_MS       10   /* OSR 4096 takes up to 9.04 ms */

/* prom[0] = factory data, prom[1..6] = C1..C6, prom[7] low nibble = CRC. */
uint8_t ms5611_crc4(const uint16_t prom[8]);
bool ms5611_prom_valid(const uint16_t prom[8]);

typedef struct {
    int32_t temp_cdeg;  /* 0.01 degC */
    int32_t press_pa;   /* Pa (the datasheet's 0.01 mbar) */
} ms5611_result_t;

/* d1, d2: raw 24-bit pressure and temperature conversions. */
ms5611_result_t ms5611_compensate(const uint16_t prom[8], uint32_t d1, uint32_t d2);

/* Altitude in metres of pressure p relative to reference pressure p0. */
float baro_altitude_m(float p_pa, float p0_pa);

typedef struct {
    float alpha, beta;
    float alt, vs;
    bool primed;
} altfilt_t;

void altfilt_init(altfilt_t *f, float alpha, float beta);
void altfilt_update(altfilt_t *f, float measured_alt, float dt);

#endif
