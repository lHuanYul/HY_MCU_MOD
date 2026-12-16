#include "HY_MOD/fdcan/callback.h"
#ifdef HY_MOD_STM32_FDCAN
#include "HY_MOD/fdcan/main.h"
#include "HY_MOD/fdcan/pkt_read.h"
#include "HY_MOD/fdcan/pkt_write.h"
#include "fdcan.h"

void fdcan_error_status_cb(FdcanParametar *fdcan, uint32_t ErrorStatusITs)
{
    if (ITS_CHECK(ErrorStatusITs, FDCAN_IT_BUS_OFF))
    {
        fdcan->state = FDCAN_STATE_BUS_OFF;
    }
}
	
/**
 * @brief 送出確認: 讀出所有 Tx Event (每筆 = 一個成功上線的封包) 並計數
 * @note  封包在放入硬體 FIFO 時已自 tx_buf 移除 (見 fdcan_tx_push), 此處不碰 tx_buf,
 *        以維持 tx_buf 只有 fdcan_main 一個讀取端
 */
void fdcan_tx_fifo_cb(FdcanParametar *fdcan, uint32_t TxEventFifoITs)
{
    fdcan->alive_tick = HAL_GetTick();
    if (ITS_CHECK(TxEventFifoITs, FDCAN_IT_TX_EVT_FIFO_NEW_DATA | FDCAN_IT_TX_EVT_FIFO_FULL))
    {
        FDCAN_TxEventFifoTypeDef evt;
        while ((fdcan->const_h.hfdcanx->Instance->TXEFS & FDCAN_TXEFS_EFFL) != 0U)
        {
            if (HAL_FDCAN_GetTxEvent(fdcan->const_h.hfdcanx, &evt) != HAL_OK) break;
            fdcan->tx_cb++;
        }
    }
    if (ITS_CHECK(TxEventFifoITs, FDCAN_IT_TX_EVT_FIFO_ELT_LOST))
    {
        fdcan->tx_lost++;
    }
}

/**
 * @brief 送出失敗: 不自動重送時, 失敗的 buffer 被硬體取消 (TXBCF)
 *        記錄失敗次數與最新一筆失敗封包, 封包不重送
 * @param buffers HAL 傳入的被取消 buffer bit mask
 * @note  TXBCF 位元要等該 buffer 下次送出請求才清除, 故以 tx_inflight_mask 過濾已處理過的舊位元
 */
void fdcan_tx_abort_cb(FdcanParametar *fdcan, uint32_t buffers)
{
    uint32_t pending = buffers & fdcan->tx_inflight_mask;
    while (pending)
    {
        uint32_t idx = (uint32_t)__builtin_ctz(pending);
        pending &= pending - 1U;
        fdcan->tx_inflight_mask &= ~(1UL << idx);
        fdcan->tx_fail_last = fdcan->tx_inflight[idx];
        fdcan->tx_fail_cnt++;
    }
}

/**
 * @brief HAL Rx header 的 DataLength 為 DLC 代碼 (非 byte 數), 需轉換
 */
static uint8_t dlc_to_len(uint32_t dlc)
{
    if (dlc == FDCAN_DLC_BYTES_12) return 12;
    if (dlc == FDCAN_DLC_BYTES_16) return 16;
    if (dlc == FDCAN_DLC_BYTES_20) return 20;
    if (dlc == FDCAN_DLC_BYTES_24) return 24;
    if (dlc == FDCAN_DLC_BYTES_32) return 32;
    if (dlc == FDCAN_DLC_BYTES_48) return 48;
    if (dlc == FDCAN_DLC_BYTES_64) return 64;
    if (dlc == FDCAN_DLC_BYTES_8)  return 8;
    if (dlc == FDCAN_DLC_BYTES_7)  return 7;
    if (dlc == FDCAN_DLC_BYTES_6)  return 6;
    if (dlc == FDCAN_DLC_BYTES_5)  return 5;
    if (dlc == FDCAN_DLC_BYTES_4)  return 4;
    if (dlc == FDCAN_DLC_BYTES_3)  return 3;
    if (dlc == FDCAN_DLC_BYTES_2)  return 2;
    if (dlc == FDCAN_DLC_BYTES_1)  return 1;
    return 0;
}

// 讀出一筆 Rx 封包
static bool rx_read(FdcanParametar *fdcan, uint32_t fifo, FdcanPkt *pkt)
{
    FDCAN_RxHeaderTypeDef header;
    if (HAL_FDCAN_GetRxMessage(fdcan->const_h.hfdcanx, fifo, &header, pkt->data) != HAL_OK)
        return 0;
    fdcan_pkt_set_id(pkt, header.Identifier);
    if (!RESULT_CHECK_OK(fdcan_pkt_set_len(pkt, dlc_to_len(header.DataLength))))
        return 0;
    return 1;
}

/**
 * @brief FIFO0: 接收後放入 rx_buf, 由 fdcan_main 解包 (fdcan_pkt_rcv_read)
 */
void fdcan_rx_fifo0_cb(FdcanParametar *fdcan, uint32_t RxFifo0ITs)
{
    fdcan->alive_tick = HAL_GetTick();
    if (ITS_CHECK(RxFifo0ITs, FDCAN_IT_RX_FIFO0_NEW_MESSAGE))
    {
        while (HAL_FDCAN_GetRxFifoFillLevel(fdcan->const_h.hfdcanx, FDCAN_RX_FIFO0) > 0)
        {
            FdcanPkt pkt = {0};
            if (!rx_read(fdcan, FDCAN_RX_FIFO0, &pkt)) break;
            fdcan->rx_cb++;
            // 滿時丟棄新封包 (drop = 1), 次數計入 rx_buf.drop_cnt
            fdcan_ring_push(&fdcan->rx_buf, &pkt, 1);
        }
    }
    // 硬體 Rx FIFO 為阻塞模式, 溢出時新封包被丟棄
    if (ITS_CHECK(RxFifo0ITs, FDCAN_IT_RX_FIFO0_MESSAGE_LOST))
    {
        fdcan->rx_lost++;
    }
}

/**
 * @brief FIFO1: 接收後於中斷內直接解包 (fdcan_pkt_ist_read)
 */
ATTR_WEAK Result fdcan_pkt_ist_read(FdcanParametar *fdcan, FdcanPkt *pkt) { return RESULT_ERROR(RESULT_ERROR_NOT_FOUND); }
void fdcan_rx_fifo1_cb(FdcanParametar *fdcan, uint32_t RxFifo1ITs)
{
    fdcan->alive_tick = HAL_GetTick();
    if (ITS_CHECK(RxFifo1ITs, FDCAN_IT_RX_FIFO1_NEW_MESSAGE))
    {
        while (HAL_FDCAN_GetRxFifoFillLevel(fdcan->const_h.hfdcanx, FDCAN_RX_FIFO1) > 0)
        {
            FdcanPkt pkt = {0};
            if (!rx_read(fdcan, FDCAN_RX_FIFO1, &pkt)) break;
            fdcan->rx_cb++;
            fdcan_pkt_ist_read(fdcan, &pkt);
        }
    }
    // 硬體 Rx FIFO 為阻塞模式, 溢出時新封包被丟棄
    if (ITS_CHECK(RxFifo1ITs, FDCAN_IT_RX_FIFO1_MESSAGE_LOST))
    {
        fdcan->rx_lost++;
    }
}

/**
 * @brief FDCAN 時基 (硬體計時器中斷, 或 StartFdCanTask 每 1 ms)
 *        - tim_tick: 封包時間戳 (每 FDCAN_TICK_WRAP_SEC 秒歸零) 與 Bus-Off 重啟延遲 (1 秒) 計時
 *        - 每 1 秒觸發測試 / 心跳封包 (test_en)
 */
#ifndef FDCAN_TICK_WRAP_SEC
#define FDCAN_TICK_WRAP_SEC 600
#endif
void fdcan_tim_cb(FdcanParametar *fdcan)
{
    uint32_t freq = (uint32_t)fdcan->dbg_h.tim_freq;
    if (freq == 0) return;
    if (++fdcan->tim_tick >= freq * FDCAN_TICK_WRAP_SEC)
        fdcan->tim_tick = 0;
    if (fdcan->tim_tick % freq == 0) fdcan->test_en = 1;
}

#endif
