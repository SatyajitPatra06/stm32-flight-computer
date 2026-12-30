/* IMU on SPI1, barometer on I2C1, GPS on USART2 with circular DMA. */
#include "FreeRTOS.h"
#include "baro.h"
#include "board.h"
#include "dmarx.h"
#include "task.h"

/* ---- IMU ---------------------------------------------------------------- */

static SPI_HandleTypeDef hspi1;
static TaskHandle_t imu_waiter;

static bool imu_xfer(uint8_t *tx, uint8_t *rx, uint16_t len)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, len, 5);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    return st == HAL_OK;
}

static bool imu_write(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = {reg, val}, rx[2];
    return imu_xfer(tx, rx, 2);
}

bool imu_init(void)
{
    if (!hspi1.Instance) {
        __HAL_RCC_SPI1_CLK_ENABLE();
        GPIO_InitTypeDef g = {0};
        g.Pin = GPIO_PIN_4;
        g.Mode = GPIO_MODE_OUTPUT_PP;
        g.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
        HAL_GPIO_Init(GPIOA, &g);
        g.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
        g.Mode = GPIO_MODE_AF_PP;
        g.Alternate = GPIO_AF5_SPI1;
        HAL_GPIO_Init(GPIOA, &g);
        hspi1.Instance = SPI1;
        hspi1.Init.Mode = SPI_MODE_MASTER;
        hspi1.Init.Direction = SPI_DIRECTION_2LINES;
        hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
        hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
        hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
        hspi1.Init.NSS = SPI_NSS_SOFT;
        hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4; /* 21 MHz, IMU limit is 24 */
        hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
        configASSERT(HAL_SPI_Init(&hspi1) == HAL_OK);
        g = (GPIO_InitTypeDef){0};
        g.Pin = GPIO_PIN_4;
        g.Mode = GPIO_MODE_IT_RISING;
        g.Pull = GPIO_PULLDOWN;
        HAL_GPIO_Init(GPIOC, &g);
        HAL_NVIC_SetPriority(EXTI4_IRQn, IRQ_PRIO_IMU, 0);
    }
    imu_waiter = xTaskGetCurrentTaskHandle();

    if (!imu_write(ICM_REG_DEVICE_CONFIG, 0x01)) return false; /* soft reset */
    vTaskDelay(pdMS_TO_TICKS(3));
    uint8_t tx[2] = {ICM_REG_WHO_AM_I | ICM_SPI_READ, 0}, rx[2] = {0, 0};
    if (!imu_xfer(tx, rx, 2)) return false;
    if (rx[1] != ICM_WHO_AM_I_ICM42688P && rx[1] != ICM_WHO_AM_I_IIM42652) return false;

    bool ok = imu_write(ICM_REG_INT_CONFIG, 0x03);  /* INT1 push-pull, active high, pulsed */
    ok &= imu_write(ICM_REG_INT_CONFIG1, 0x00);     /* clear INT_ASYNC_RESET, as the datasheet requires */
    ok &= imu_write(ICM_REG_INT_SOURCE0, 0x08);     /* data ready on INT1 */
    ok &= imu_write(ICM_REG_GYRO_CONFIG0, 0x06);    /* +-2000 deg/s, 1 kHz */
    ok &= imu_write(ICM_REG_ACCEL_CONFIG0, 0x06);   /* +-16 g, 1 kHz */
    ok &= imu_write(ICM_REG_PWR_MGMT0, 0x0F);       /* both in low-noise mode */
    vTaskDelay(pdMS_TO_TICKS(50));                  /* gyro start-up */
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);
    return ok;
}

bool imu_read(icm_raw_t *out)
{
    uint8_t tx[1 + ICM_BURST_LEN] = {ICM_REG_TEMP_DATA1 | ICM_SPI_READ}, rx[1 + ICM_BURST_LEN];
    if (!imu_xfer(tx, rx, sizeof(tx))) return false;
    icm_unpack(rx + 1, out);
    return true;
}

bool imu_wait_ready(uint32_t timeout_ms) { return ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms)) != 0; }

void EXTI4_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_4);
    if (imu_waiter) vTaskNotifyGiveFromISR(imu_waiter, &woken);
    portYIELD_FROM_ISR(woken);
}

/* ---- barometer ------------------------------------------------------------ */

static I2C_HandleTypeDef hi2c1;
#define BARO_ADDR (MS5611_ADDR_CSB_LOW << 1)

static bool baro_cmd(uint8_t c) { return HAL_I2C_Master_Transmit(&hi2c1, BARO_ADDR, &c, 1, 5) == HAL_OK; }

bool baro_init(uint16_t prom[8])
{
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C1_FORCE_RESET(); /* clears a stuck BUSY flag when retrying */
    __HAL_RCC_I2C1_RELEASE_RESET();
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode = GPIO_MODE_AF_OD;
    g.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &g);
    hi2c1 = (I2C_HandleTypeDef){0};
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 400000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) return false;

    if (!baro_cmd(MS5611_CMD_RESET)) return false;
    vTaskDelay(pdMS_TO_TICKS(5));
    for (int i = 0; i < 8; i++) {
        uint8_t b[2];
        if (!baro_cmd(MS5611_CMD_PROM(i))) return false;
        if (HAL_I2C_Master_Receive(&hi2c1, BARO_ADDR, b, 2, 5) != HAL_OK) return false;
        prom[i] = (uint16_t)((b[0] << 8) | b[1]);
    }
    return ms5611_prom_valid(prom);
}

bool baro_convert(uint8_t cmd, uint32_t *raw)
{
    uint8_t b[3];
    if (!baro_cmd(cmd)) return false;
    vTaskDelay(pdMS_TO_TICKS(MS5611_CONV_MS) + 1); /* +1: the current tick is partly used */
    if (!baro_cmd(MS5611_CMD_ADC_READ)) return false;
    if (HAL_I2C_Master_Receive(&hi2c1, BARO_ADDR, b, 3, 5) != HAL_OK) return false;
    *raw = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
    return *raw != 0; /* 0 means the conversion had not finished */
}

/* ---- GPS --------------------------------------------------------------------- */

static UART_HandleTypeDef huart2;
static DMA_HandleTypeDef hdma_gps;
static uint8_t gps_dma[512]; /* static: DMA cannot reach task stacks */
static size_t gps_pos;
static TaskHandle_t gps_waiter;
static volatile bool gps_restart;

void gps_uart_set_baud(uint32_t baud)
{
    if (!huart2.Instance) {
        __HAL_RCC_USART2_CLK_ENABLE();
        __HAL_RCC_DMA1_CLK_ENABLE();
        GPIO_InitTypeDef g = {0};
        g.Pin = GPIO_PIN_2 | GPIO_PIN_3;
        g.Mode = GPIO_MODE_AF_PP;
        g.Pull = GPIO_PULLUP;
        g.Alternate = GPIO_AF7_USART2;
        HAL_GPIO_Init(GPIOA, &g);
        hdma_gps.Instance = DMA1_Stream5;
        hdma_gps.Init.Channel = DMA_CHANNEL_4;
        hdma_gps.Init.Direction = DMA_PERIPH_TO_MEMORY;
        hdma_gps.Init.MemInc = DMA_MINC_ENABLE;
        hdma_gps.Init.Mode = DMA_CIRCULAR;
        hdma_gps.Init.Priority = DMA_PRIORITY_LOW;
        configASSERT(HAL_DMA_Init(&hdma_gps) == HAL_OK);
        HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, IRQ_PRIO_GPS, 0);
        HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
        HAL_NVIC_SetPriority(USART2_IRQn, IRQ_PRIO_GPS, 0);
        HAL_NVIC_EnableIRQ(USART2_IRQn);
    } else {
        HAL_UART_Abort(&huart2);
    }
    gps_waiter = xTaskGetCurrentTaskHandle();
    huart2.Instance = USART2;
    huart2.Init.BaudRate = baud;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    configASSERT(HAL_UART_Init(&huart2) == HAL_OK);
    __HAL_LINKDMA(&huart2, hdmarx, hdma_gps);
    gps_pos = 0;
    gps_restart = false;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, gps_dma, sizeof(gps_dma));
}

void gps_uart_send(const uint8_t *data, uint16_t len) { HAL_UART_Transmit(&huart2, data, len, 200); }

void gps_uart_poll(uint32_t timeout_ms, dmarx_sink_t sink, void *ctx)
{
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms));
    if (gps_restart) { /* the HAL stops reception on a line error */
        gps_restart = false;
        HAL_UART_AbortReceive(&huart2);
        gps_pos = 0;
        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, gps_dma, sizeof(gps_dma));
        return;
    }
    size_t now = sizeof(gps_dma) - __HAL_DMA_GET_COUNTER(&hdma_gps);
    gps_pos = dmarx_consume(gps_dma, sizeof(gps_dma), gps_pos, now, sink, ctx);
}

static void gps_notify(void)
{
    BaseType_t woken = pdFALSE;
    if (gps_waiter) vTaskNotifyGiveFromISR(gps_waiter, &woken);
    portYIELD_FROM_ISR(woken);
}

/* Called on line idle, half buffer and full buffer. */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h, uint16_t size) { (void)h; (void)size; gps_notify(); }
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) { (void)h; gps_restart = true; gps_notify(); }
void USART2_IRQHandler(void) { HAL_UART_IRQHandler(&huart2); }
void DMA1_Stream5_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_gps); }
