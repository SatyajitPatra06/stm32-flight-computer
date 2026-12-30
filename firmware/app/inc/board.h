/* Pin map and drivers. Must match the schematic. */
#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_conv.h"
#include "servo.h"
#include "stm32f4xx_hal.h"

/*  Function     Pins                                Peripheral
 *  IMU          PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI SPI1
 *  IMU ready    PC4                                 EXTI4
 *  GPS          PA2 TX, PA3 RX                      USART2 + DMA1 stream 5
 *  Barometer    PB6 SCL, PB7 SDA                    I2C1
 *  CAN          PB8 RX, PB9 TX                      CAN1
 *  SD card      PC8-PC11 D0-D3, PC12 CK, PD2 CMD    SDIO + DMA2 streams 3, 6
 *  Servos 1-4   PB4, PB5, PB0, PB1                  TIM3 channels 1-4
 *  LEDs         PC0 status, PC1 fault, PC2 GPS fix  GPIO, high = on
 */
#define IRQ_PRIO_HAL_TICK 4 /* never calls FreeRTOS */
#define IRQ_PRIO_IMU 5
#define IRQ_PRIO_CAN 6
#define IRQ_PRIO_GPS 7
#define IRQ_PRIO_SD 8

typedef enum { LED_STATUS = GPIO_PIN_0, LED_FAULT = GPIO_PIN_1, LED_GPS = GPIO_PIN_2 } led_t;

void board_init(void); /* clocks, GPIO, HAL tick */
void led_set(led_t led, bool on);

void watchdog_start(void);
void watchdog_kick(void);

void servo_pwm_init(void);
void servo_pwm_write(const uint16_t us[SERVO_COUNT]);

/* Call from a task: these block using FreeRTOS. */
bool imu_init(void);
bool imu_read(icm_raw_t *out);
bool imu_wait_ready(uint32_t timeout_ms); /* waits for the data-ready pin */

bool baro_init(uint16_t prom[8]);
bool baro_convert(uint8_t cmd, uint32_t *raw);

void gps_uart_set_baud(uint32_t baud); /* (re)starts circular DMA reception */
void gps_uart_send(const uint8_t *data, uint16_t len);
/* Waits up to timeout_ms, then passes any new bytes to the sink. */
void gps_uart_poll(uint32_t timeout_ms, void (*sink)(void *, const uint8_t *, size_t), void *ctx);

typedef struct { uint16_t id; uint8_t dlc; uint8_t data[8]; } can_frame_t;
void can_init(void);
bool can_start(void); /* false while the bus is unusable: retry later */
bool can_send(uint16_t id, const uint8_t *data, uint8_t len); /* CAN task only */
bool can_receive(can_frame_t *f, uint32_t timeout_ms);

#endif
