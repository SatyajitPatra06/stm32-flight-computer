/* CAN1 at 500 kbit/s: 42 MHz / 6 = 7 MHz, 14 quanta per bit, sample at 86 %. */
#include "FreeRTOS.h"
#include "board.h"
#include "fc_bus.h"
#include "queue.h"
#include "task.h"

static CAN_HandleTypeDef hcan;
static QueueHandle_t rxq, txq;
static bool started;

static void accept_id(uint32_t bank, uint32_t id)
{
    CAN_FilterTypeDef f = {0};
    f.FilterBank = bank;
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh = id << 5;
    f.FilterMaskIdHigh = 0x7FF << 5;
    f.FilterMaskIdLow = CAN_ID_EXT | CAN_RTR_REMOTE; /* standard data frames only */
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterActivation = CAN_FILTER_ENABLE;
    f.SlaveStartFilterBank = 14;
    configASSERT(HAL_CAN_ConfigFilter(&hcan, &f) == HAL_OK);
}

void can_init(void)
{
    rxq = xQueueCreate(16, sizeof(can_frame_t));
    txq = xQueueCreate(32, sizeof(can_frame_t));
    __HAL_RCC_CAN1_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, IRQ_PRIO_CAN, 0);
    HAL_NVIC_SetPriority(CAN1_TX_IRQn, IRQ_PRIO_CAN, 0);
}

/* Joins the bus. Fails while the bus is held low (for example an unpowered
 * transceiver), so the CAN task retries until it succeeds. */
bool can_start(void)
{
    hcan = (CAN_HandleTypeDef){0};
    hcan.Instance = CAN1;
    hcan.Init.Prescaler = 6;
    hcan.Init.Mode = CAN_MODE_NORMAL;
    hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
    hcan.Init.TimeSeg1 = CAN_BS1_11TQ;
    hcan.Init.TimeSeg2 = CAN_BS2_2TQ;
    hcan.Init.AutoBusOff = ENABLE;
    hcan.Init.AutoRetransmission = ENABLE;
    hcan.Init.TransmitFifoPriority = ENABLE;
    configASSERT(HAL_CAN_Init(&hcan) == HAL_OK);
    accept_id(0, FC_BUS_FC_CMD_FRAME_ID);
    accept_id(1, FC_BUS_FC_SERVO_CMD_FRAME_ID);
    if (HAL_CAN_Start(&hcan) != HAL_OK) return false;
    if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)
        return false;
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_EnableIRQ(CAN1_TX_IRQn);
    started = true;
    return true;
}

/* Move queued frames into free mailboxes. Runs in the CAN interrupt, or in
 * the CAN task inside a critical section, so the two never overlap. */
static void tx_pump(BaseType_t *woken)
{
    can_frame_t f;
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0 && xQueueReceiveFromISR(txq, &f, woken) == pdTRUE) {
        CAN_TxHeaderTypeDef h = {0};
        uint32_t box;
        h.StdId = f.id;
        h.IDE = CAN_ID_STD;
        h.RTR = CAN_RTR_DATA;
        h.DLC = f.dlc;
        HAL_CAN_AddTxMessage(&hcan, &h, f.data, &box);
    }
}

bool can_send(uint16_t id, const uint8_t *data, uint8_t len)
{
    if (!started) return false;
    can_frame_t f = {.id = id, .dlc = len};
    for (int i = 0; i < len && i < 8; i++) f.data[i] = data[i];
    bool ok = xQueueSend(txq, &f, 0) == pdTRUE; /* dropped if nobody is listening */
    BaseType_t woken = pdFALSE;
    taskENTER_CRITICAL();
    tx_pump(&woken);
    taskEXIT_CRITICAL();
    return ok;
}

bool can_receive(can_frame_t *f, uint32_t timeout_ms)
{
    return xQueueReceive(rxq, f, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

void CAN1_RX0_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    while (HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0) > 0) {
        CAN_RxHeaderTypeDef h;
        can_frame_t f;
        if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &h, f.data) != HAL_OK) break;
        f.id = (uint16_t)h.StdId;
        f.dlc = (uint8_t)(h.DLC > 8 ? 8 : h.DLC);
        xQueueSendFromISR(rxq, &f, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

void CAN1_TX_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    __HAL_CAN_CLEAR_FLAG(&hcan, CAN_FLAG_RQCP0);
    __HAL_CAN_CLEAR_FLAG(&hcan, CAN_FLAG_RQCP1);
    __HAL_CAN_CLEAR_FLAG(&hcan, CAN_FLAG_RQCP2);
    tx_pump(&woken);
    portYIELD_FROM_ISR(woken);
}
