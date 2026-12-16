#include "HY_MOD/fdcan/main.h"
#ifdef HY_MOD_STM32_FDCAN

#include "fdcan.h"
#include "main/_main.h"
#include "HY_MOD/cmds.h"
#include "HY_MOD/main/typedef.h"
#include "HY_MOD/main/free_rtos.h"
#include "HY_MOD/fdcan/callback.h"
#include "HY_MOD/fdcan/pkt_read.h"
#include "HY_MOD/fdcan/pkt_write.h"

#ifdef MCU_VEHICLE_MAIN
#include "HY_MOD/vehicle/main.h"
#endif

/* -------------------- 初始化 -------------------- */

void fdcan_setup(FdcanParametar *fdcan)
{
    RESULT_HAL_CHECK_HANDLE(
        HAL_FDCAN_ConfigGlobalFilter(
            fdcan->const_h.hfdcanx,
            FDCAN_REJECT,
            FDCAN_REJECT,
            FDCAN_FILTER_REMOTE,
            FDCAN_FILTER_REMOTE
        )
    );
    uint8_t i = 0;
    FDCAN_FilterTypeDef fifo0_filter0 = {
        .IdType = FDCAN_EXTENDED_ID,
        .FilterIndex = i++,
        .FilterType = FDCAN_FILTER_RANGE,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = FDCAN_FIFO0_FILTER0_ID_MIN,
        .FilterID2 = FDCAN_FIFO0_FILTER0_ID_MAX,
    };
    RESULT_HAL_CHECK_HANDLE(
        HAL_FDCAN_ConfigFilter(
            fdcan->const_h.hfdcanx, &fifo0_filter0)
    );
    // Inmidiet filter
    FDCAN_FilterTypeDef fifo1_filter0 = {
        .IdType = FDCAN_EXTENDED_ID,
        .FilterIndex = i++,
        .FilterType = FDCAN_FILTER_RANGE,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO1,
        .FilterID1 = 0x0,
        .FilterID2 = 0x1FFFFFFF,
        // .FilterID1 = FDCAN_FIFO1_FILTER0_ID_MIN,
        // .FilterID2 = FDCAN_FIFO1_FILTER0_ID_MAX,
    };
    RESULT_HAL_CHECK_HANDLE(
        HAL_FDCAN_ConfigFilter(
            fdcan->const_h.hfdcanx, &fifo1_filter0)
    );
#ifdef MY_FDCAN_TDCR
    HAL_FDCAN_ConfigTxDelayCompensation(fdcan->const_h.hfdcanx, MY_FDCAN_TDCR, 0);
    HAL_FDCAN_EnableTxDelayCompensation(fdcan->const_h.hfdcanx);
#endif
    // 硬體 Rx FIFO 滿時丟棄新封包, 保留舊封包 (須於 HAL_FDCAN_Start 前設定)
    RESULT_HAL_CHECK_HANDLE(
        HAL_FDCAN_ConfigRxFifoOverwrite(
            fdcan->const_h.hfdcanx, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_BLOCKING)
    );
    RESULT_HAL_CHECK_HANDLE(
        HAL_FDCAN_ConfigRxFifoOverwrite(
            fdcan->const_h.hfdcanx, FDCAN_RX_FIFO1, FDCAN_RX_FIFO_BLOCKING)
    );
    RESULT_HAL_CHECK_HANDLE(HAL_FDCAN_Start(fdcan->const_h.hfdcanx));
    RESULT_HAL_CHECK_HANDLE(
        HAL_FDCAN_ActivateNotification(
            fdcan->const_h.hfdcanx,
              FDCAN_IT_BUS_OFF
            | FDCAN_IT_TX_EVT_FIFO_NEW_DATA
            | FDCAN_IT_TX_EVT_FIFO_FULL
            | FDCAN_IT_TX_EVT_FIFO_ELT_LOST
        , 0)
    );
    // 送出失敗 (不自動重送時硬體取消該 buffer) → fdcan_tx_abort_cb
    RESULT_HAL_CHECK_HANDLE(
        HAL_FDCAN_ActivateNotification(
            fdcan->const_h.hfdcanx,
            FDCAN_IT_TX_ABORT_COMPLETE,
            (uint32_t)((1ULL << FDCAN_TX_HW_BUF_NUM) - 1ULL)
        )
    );
    RESULT_HAL_CHECK_HANDLE(
        HAL_FDCAN_ActivateNotification(
            fdcan->const_h.hfdcanx,
              FDCAN_IT_RX_FIFO0_NEW_MESSAGE
            | FDCAN_IT_RX_FIFO0_MESSAGE_LOST
        , 0)
    );
    RESULT_HAL_CHECK_HANDLE(
        HAL_FDCAN_ActivateNotification(
            fdcan->const_h.hfdcanx,
              FDCAN_IT_RX_FIFO1_NEW_MESSAGE
            | FDCAN_IT_RX_FIFO1_MESSAGE_LOST
        , 0)
    );
    fdcan->state = FDCAN_STATE_RUNNING;
}

void fdcan_tim_start(FdcanParametar *fdcan)
{
    const float32_t tim_f =
        (float32_t)*fdcan->const_h.tim_clk /
        (float32_t)(fdcan->const_h.htimx->Init.Prescaler + 1U);
    fdcan->dbg_h.tim_freq = tim_f / (fdcan->const_h.htimx->Init.Period + 1U);
    RESULT_HAL_CHECK_HANDLE(HAL_TIM_Base_Start_IT(fdcan->const_h.htimx));
}

/* -------------------- 發送 -------------------- */

static uint32_t len_to_dlc(uint8_t len)
{
    if (len == 0)  return FDCAN_DLC_BYTES_0;
    if (len == 1)  return FDCAN_DLC_BYTES_1;
    if (len == 2)  return FDCAN_DLC_BYTES_2;
    if (len == 3)  return FDCAN_DLC_BYTES_3;
    if (len == 4)  return FDCAN_DLC_BYTES_4;
    if (len == 5)  return FDCAN_DLC_BYTES_5;
    if (len == 6)  return FDCAN_DLC_BYTES_6;
    if (len == 7)  return FDCAN_DLC_BYTES_7;
    if (len == 8)  return FDCAN_DLC_BYTES_8;
    if (len <= 12) return FDCAN_DLC_BYTES_12;
    if (len <= 16) return FDCAN_DLC_BYTES_16;
    if (len <= 20) return FDCAN_DLC_BYTES_20;
    if (len <= 24) return FDCAN_DLC_BYTES_24;
    if (len <= 32) return FDCAN_DLC_BYTES_32;
    if (len <= 48) return FDCAN_DLC_BYTES_48;
    return FDCAN_DLC_BYTES_64; // 大於 48 都當作 64
}

static Result fdcan_pkt_transmit(FdcanParametar *fdcan, FdcanPkt *pkt)
{
    if (pkt == NULL) return RESULT_ERROR(RESULT_ERROR_NOT_FOUND);
    FDCAN_TxHeaderTypeDef header = {
        .IdType                 = FDCAN_EXTENDED_ID,
        .FDFormat               = FDCAN_FD_CAN,
        .ErrorStateIndicator    = FDCAN_ESI_ACTIVE,
        .BitRateSwitch          = FDCAN_BRS_ON,
        .TxEventFifoControl     = FDCAN_STORE_TX_EVENTS,
        .MessageMarker          = pkt->idx,
        .Identifier             = pkt->id,
        .DataLength             = len_to_dlc(pkt->len),
    };
    /**
     * 放入硬體 FIFO 與記錄在途副本須不可被 FDCAN 中斷打斷:
     * 新的傳送請求才會清除該 buffer 舊的 TXBCF (取消完成) 位元,
     * 若中斷插在中間, fdcan_tx_abort_cb 會把舊位元誤判為新封包失敗。
     * 僅寫入一個封包到 message RAM (約 1 us)。
     */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef st =
        HAL_FDCAN_AddMessageToTxFifoQ(fdcan->const_h.hfdcanx, &header, pkt->data);
    if (st == HAL_OK)
    {
        uint32_t idx = (uint32_t)__builtin_ctz(
            HAL_FDCAN_GetLatestTxFifoQRequestBuffer(fdcan->const_h.hfdcanx));
        if (idx < FDCAN_TX_HW_BUF_NUM)
        {
            fdcan->tx_inflight[idx] = *pkt;
            fdcan->tx_inflight_mask |= (1UL << idx);
        }
    }
    __set_PRIMASK(primask);
    RESULT_HAL_CHECK_HANDLE(st);
    return RESULT_OK(pkt);
}

/**
 * @brief tx_buf → 硬體 Tx FIFO, 直到 FIFO 滿或 tx_buf 空
 * @note  tx_buf 唯一的讀取端 (只在 fdcan_main 呼叫, 中斷不呼叫)。
 *        封包放進硬體 FIFO 即自 tx_buf 移除: 之後由 CAN 硬體自動重送直到成功,
 *        成功送出會產生 Tx Event (fdcan_tx_fifo_cb 確認並計數), 失敗只會以 Bus-Off 結束。
 */
static Result fdcan_tx_push(FdcanParametar *fdcan)
{
    while (HAL_FDCAN_GetTxFifoFreeLevel(fdcan->const_h.hfdcanx) > 0)
    {
        FdcanPkt pkt;
        RESULT_CHECK_RET_RES_OK(fdcan_ring_pop(&fdcan->tx_buf, &pkt), fdcan);
        RESULT_CHECK_RET_RES(fdcan_pkt_transmit(fdcan, &pkt));
    }
    return RESULT_OK(fdcan);
}

/* -------------------- 接收 (FIFO0 暫存區解包) -------------------- */

ATTR_WEAK Result fdcan_pkt_rcv_read(FdcanPkt *pkt) { return RESULT_ERROR(RESULT_ERROR_NOT_FOUND); }
static void recv_pkts_proc(FdcanParametar *fdcan, uint8_t count)
{
    for (uint8_t i = 0; i < count; i++)
    {
        FdcanPkt pkt;
        // rx_buf 滿時中斷丟棄新封包 (不動讀取端指標), 單生產者單消費者無需關中斷
        if (!RESULT_CHECK_OK(fdcan_ring_pop(&fdcan->rx_buf, &pkt))) return;
        fdcan_pkt_rcv_read(&pkt);
    }
}

/* -------------------- 週期封包 -------------------- */

static void auto_pkts_proc(FdcanParametar *fdcan)
{
#ifdef MCU_MOTOR_CTRL
    // 轉送 PWM 中斷已建好的馬達回報封包
    FdcanPkt mpkt;
    while (RESULT_CHECK_OK(fdcan_ring_pop(&fdcan->motor_tx_buf, &mpkt)))
    {
        fdcan_ring_push(&fdcan->tx_buf, &mpkt, 0);
    }
#endif
#ifdef MCU_VEHICLE_MAIN
    if (vehicle_h.fdcan_send)
    {
        vehicle_h.fdcan_send = 0;
        fdcan_vehicle_motor_send(&vehicle_h, &fdcan_pkt_pool, &fdcan_trsm_pkt_buf);
    }
#endif
#define ENABLE_CON_PKT_TEST
#ifdef ENABLE_CON_PKT_TEST
    if (fdcan->test_en)
    {
        fdcan->test_en = 0;
        fdcan_pkt_write_test(fdcan);
    }
#endif
}

/* -------------------- 主迴圈 -------------------- */

void fdcan_main(FdcanParametar *fdcan)
{
    switch (fdcan->state)
    {
        case FDCAN_STATE_UNINIT: return;
        case FDCAN_STATE_BUS_OFF:
        {
            fdcan->state = FDCAN_STATE_RESTART;
            fdcan->tim_tick = 0;
            return;
        }
        case FDCAN_STATE_RESTART:
        {
            // 等待 1 秒 (fdcan_tim_cb 計數) 後重啟
            uint32_t freq = (uint32_t)fdcan->dbg_h.tim_freq;
            if (fdcan->tim_tick >= freq)
            {
                fdcan->state = FDCAN_STATE_RUNNING;
                fdcan_ring_clear(&fdcan->tx_buf);
                HAL_FDCAN_Stop(fdcan->const_h.hfdcanx);
                HAL_FDCAN_Start(fdcan->const_h.hfdcanx);
            }
            return;
        }
        case FDCAN_STATE_RUNNING: break;
    }
    auto_pkts_proc(fdcan);
    fdcan_tx_push(fdcan);
    recv_pkts_proc(fdcan, 5);
}

/* -------------------- FreeRTOS Task -------------------- */

#define TASK_DELAY_MS 1
void StartFdCanTask(void *argument)
{
    FdcanParametar *fdcan = &fdcan_h;
    // StopTask();
    fdcan_setup(fdcan);
    // 不使用硬體計時器: 以 task 週期驅動 fdcan_tim_cb
    fdcan->dbg_h.tim_freq = 1000.0f / TASK_DELAY_MS;
    const uint32_t osPeriod = pdMS_TO_TICKS(TASK_DELAY_MS);
    uint32_t next_wake = osKernelGetTickCount() + osPeriod;
    for(;;)
    {
        fdcan_tim_cb(fdcan);
        fdcan_main(fdcan);
        osDelayUntil(next_wake);
        next_wake += osPeriod;
    }
}

#endif
