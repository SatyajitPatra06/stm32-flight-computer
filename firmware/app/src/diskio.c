/* FatFs disk layer: 4-bit SDIO with DMA. The calling task sleeps on a
 * semaphore during a transfer. */
#include <string.h>

#include "FreeRTOS.h"
#include "board.h"
#include "ff.h"
#include "diskio.h"
#include "semphr.h"

#define SD_TIMEOUT_MS 1000

static SD_HandleTypeDef hsd;
static DMA_HandleTypeDef dma_rx, dma_tx;
static SemaphoreHandle_t done;
static volatile bool xfer_error;
static bool ready;
static uint32_t bounce[512 / 4]; /* for buffers DMA cannot use */

static void dma_setup(DMA_HandleTypeDef *d, DMA_Stream_TypeDef *s, uint32_t dir)
{
    d->Instance = s;
    d->Init.Channel = DMA_CHANNEL_4;
    d->Init.Direction = dir;
    d->Init.MemInc = DMA_MINC_ENABLE;
    d->Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    d->Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    d->Init.Mode = DMA_PFCTRL; /* the SDIO block controls the length */
    d->Init.Priority = DMA_PRIORITY_VERY_HIGH;
    d->Init.FIFOMode = DMA_FIFOMODE_ENABLE;
    d->Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
    d->Init.MemBurst = DMA_MBURST_INC4;
    d->Init.PeriphBurst = DMA_PBURST_INC4;
    configASSERT(HAL_DMA_Init(d) == HAL_OK);
}

DSTATUS disk_status(BYTE pdrv) { return (pdrv == 0 && ready) ? 0 : STA_NOINIT; }

DSTATUS disk_initialize(BYTE pdrv)
{
    if (pdrv != 0) return STA_NOINIT;
    if (!done) {
        done = xSemaphoreCreateBinary();
        __HAL_RCC_SDIO_CLK_ENABLE();
        __HAL_RCC_DMA2_CLK_ENABLE();
        GPIO_InitTypeDef g = {0};
        g.Mode = GPIO_MODE_AF_PP;
        g.Pull = GPIO_PULLUP;
        g.Speed = GPIO_SPEED_FREQ_HIGH;
        g.Alternate = GPIO_AF12_SDIO;
        g.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12;
        HAL_GPIO_Init(GPIOC, &g);
        g.Pin = GPIO_PIN_2;
        HAL_GPIO_Init(GPIOD, &g);
        dma_setup(&dma_rx, DMA2_Stream3, DMA_PERIPH_TO_MEMORY);
        dma_setup(&dma_tx, DMA2_Stream6, DMA_MEMORY_TO_PERIPH);
        const IRQn_Type irqs[] = {SDIO_IRQn, DMA2_Stream3_IRQn, DMA2_Stream6_IRQn};
        for (int i = 0; i < 3; i++) {
            HAL_NVIC_SetPriority(irqs[i], IRQ_PRIO_SD, 0);
            HAL_NVIC_EnableIRQ(irqs[i]);
        }
    }
    __HAL_RCC_SDIO_FORCE_RESET();
    __HAL_RCC_SDIO_RELEASE_RESET();
    hsd = (SD_HandleTypeDef){0};
    hsd.Instance = SDIO;
    hsd.Init.ClockEdge = SDIO_CLOCK_EDGE_RISING;
    hsd.Init.ClockBypass = SDIO_CLOCK_BYPASS_DISABLE;
    hsd.Init.ClockPowerSave = SDIO_CLOCK_POWER_SAVE_DISABLE;
    hsd.Init.BusWide = SDIO_BUS_WIDE_1B; /* cards start in 1-bit mode */
    hsd.Init.HardwareFlowControl = SDIO_HARDWARE_FLOW_CONTROL_DISABLE; /* unusable: STM32F405 errata */
    hsd.Init.ClockDiv = 1; /* 48 / (1 + 2) = 16 MHz */
    __HAL_LINKDMA(&hsd, hdmarx, dma_rx);
    __HAL_LINKDMA(&hsd, hdmatx, dma_tx);
    ready = HAL_SD_Init(&hsd) == HAL_OK &&
            HAL_SD_ConfigWideBusOperation(&hsd, SDIO_BUS_WIDE_4B) == HAL_OK;
    return disk_status(0);
}

static bool wait_card_ready(void)
{
    TickType_t t0 = xTaskGetTickCount();
    while (HAL_SD_GetCardState(&hsd) != HAL_SD_CARD_TRANSFER) {
        if (xTaskGetTickCount() - t0 > pdMS_TO_TICKS(SD_TIMEOUT_MS)) return false;
        vTaskDelay(1);
    }
    return true;
}

static bool transfer(uint8_t *buf, uint32_t sector, uint32_t count, bool write)
{
    if (!wait_card_ready()) return false;
    xSemaphoreTake(done, 0);
    xfer_error = false;
    HAL_StatusTypeDef st = write ? HAL_SD_WriteBlocks_DMA(&hsd, buf, sector, count)
                                 : HAL_SD_ReadBlocks_DMA(&hsd, buf, sector, count);
    if (st != HAL_OK) return false;
    if (xSemaphoreTake(done, pdMS_TO_TICKS(SD_TIMEOUT_MS)) != pdTRUE) {
        HAL_SD_Abort(&hsd);
        return false;
    }
    return !xfer_error && wait_card_ready();
}

static bool dma_ok(const void *p)
{
    uint32_t a = (uint32_t)p;
    return (a & 3) == 0 && a >= SRAM1_BASE; /* aligned, and not in CCM RAM */
}

DRESULT disk_read(BYTE pdrv, BYTE *buf, LBA_t sector, UINT count)
{
    if (disk_status(pdrv)) return RES_NOTRDY;
    if (dma_ok(buf)) return transfer(buf, sector, count, false) ? RES_OK : RES_ERROR;
    for (UINT i = 0; i < count; i++) {
        if (!transfer((uint8_t *)bounce, sector + i, 1, false)) return RES_ERROR;
        memcpy(buf + i * 512, bounce, 512);
    }
    return RES_OK;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buf, LBA_t sector, UINT count)
{
    if (disk_status(pdrv)) return RES_NOTRDY;
    if (dma_ok(buf)) return transfer((uint8_t *)buf, sector, count, true) ? RES_OK : RES_ERROR;
    for (UINT i = 0; i < count; i++) {
        memcpy(bounce, buf + i * 512, 512);
        if (!transfer((uint8_t *)bounce, sector + i, 1, true)) return RES_ERROR;
    }
    return RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buf)
{
    (void)buf;
    if (disk_status(pdrv)) return RES_NOTRDY;
    return cmd == CTRL_SYNC ? (wait_card_ready() ? RES_OK : RES_ERROR) : RES_PARERR;
}

static void finish(bool error)
{
    BaseType_t woken = pdFALSE;
    if (error) xfer_error = true;
    xSemaphoreGiveFromISR(done, &woken);
    portYIELD_FROM_ISR(woken);
}

void HAL_SD_TxCpltCallback(SD_HandleTypeDef *h) { (void)h; finish(false); }
void HAL_SD_RxCpltCallback(SD_HandleTypeDef *h) { (void)h; finish(false); }
void HAL_SD_ErrorCallback(SD_HandleTypeDef *h) { (void)h; finish(true); }
void SDIO_IRQHandler(void) { HAL_SD_IRQHandler(&hsd); }
void DMA2_Stream3_IRQHandler(void) { HAL_DMA_IRQHandler(&dma_rx); }
void DMA2_Stream6_IRQHandler(void) { HAL_DMA_IRQHandler(&dma_tx); }
