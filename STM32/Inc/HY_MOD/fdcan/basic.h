#pragma once
#include "main/config.h"
#ifdef HY_MOD_STM32_FDCAN

#include "HY_MOD/main/typedef.h"
#include "HY_MOD/fdcan/packet.h"
#include "fdcan.h"

typedef enum FdcanModeHY
{
    FDCAN_MODEHY_UNINIT,
    FDCAN_MODEHY_TEST,
    FDCAN_MODEHY_NORMAL,
} FdcanModeHY;

typedef enum FdcanState
{
    FDCAN_STATE_UNINIT,
    FDCAN_STATE_RUNNING,
    FDCAN_STATE_BUS_OFF,
    FDCAN_STATE_RESTART,
} FdcanState;

typedef struct FdcanConst
{
    FDCAN_HandleTypeDef *hfdcanx;
    TIM_HandleTypeDef   *htimx;
    uint32_t            *tim_clk;
} FdcanConst;

// DBG: debug
typedef struct FdcanDbg
{
    // 計時器頻率
    float32_t   tim_freq;
} FdcanDbg;

// 硬體 Tx FIFO 元素數 (G4 固定 3; H7 依 TxFifoQueueElmtsNbr, 可於 config.h 覆寫, 上限 32)
#ifndef FDCAN_TX_HW_BUF_NUM
#define FDCAN_TX_HW_BUF_NUM     3
#endif

typedef struct FdcanParametar
{
    const FdcanConst const_h;
    FdcanDbg        dbg_h;
    FdcanModeHY     mode;
    FdcanState      state;
    FdcanRing       tx_buf;
    uint32_t        tx_cb;     // 成功送出封包數 (Tx Event)
    uint32_t        tx_lost;   // Tx Event FIFO 溢出次數
    // 不自動重送 (AutoRetransmission = DISABLE): 送出失敗即放棄, 記錄次數與最新一筆
    FdcanPkt        tx_inflight[FDCAN_TX_HW_BUF_NUM];   // 各硬體 Tx buffer 在途封包副本
    volatile uint32_t tx_inflight_mask;                 // 在途 buffer bit mask
    uint32_t        tx_fail_cnt;    // 送出失敗 (被取消) 封包數
    FdcanPkt        tx_fail_last;   // 最新一筆送出失敗的封包
    FdcanRing       rx_buf;
    uint32_t        rx_cb;     // 接收封包數
    uint32_t        rx_lost;   // 硬體 Rx FIFO 滿而丟棄的新封包數 (rx_buf 滿的丟棄數見 rx_buf.drop_cnt)
    uint32_t        tim_tick;  // fdcan_tim_cb 計數 (封包時間戳), 每 FDCAN_TICK_WRAP_SEC 秒歸零
    uint32_t        alive_tick;
    volatile bool   test_en;
#ifdef MCU_MOTOR_CTRL
    uint32_t        motor_alive;
    bool            motor_ret_en;
    // 馬達回報封包 (PWM 中斷建包 → fdcan_main 轉送至 tx_buf), 單生產者單消費者
    FdcanRing       motor_tx_buf;
#endif
} FdcanParametar;

#endif