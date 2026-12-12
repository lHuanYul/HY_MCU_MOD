#pragma once
/**
 * @file  cordic_ll.h
 * @brief STM32G4 CORDIC 直接暫存器操作 (取代 HAL_CORDIC_Configure / HAL_CORDIC_Calculate)
 *
 * - 只依賴 CORDIC 暫存器 (CSR / WDATA / RDATA) 與 CSR 位元定義, 可在主機端以 mock 模擬
 *   (見 dbg/cordic_sim/)。定義 CORDIC_LL_HOST_TEST 時不 include 專案 / 裝置標頭。
 * - 實作於 Src/HY_MOD/motor/math/cordic_ll.c
 * - 讀 RDATA 時若結果尚未就緒, 匯流排會自動插入等待 (zero-overhead), 不需輪詢 RRDY。
 * - 每次切換函式只寫一次 CSR (以遮罩比對目前設定, 不需額外狀態變數)。
 * - 非可重入: 僅可在同一優先權 (目前為 ADC 注入中斷) 使用, 否則需自行保護。
 *
 * 資料格式皆為 q1.31, 角度為 θ/π (q1.31 的 [-1, 1) 對應 [-π, π))。
 */
#ifndef CORDIC_LL_HOST_TEST
#include "main/config.h"
#include "stm32g4xx.h"
#endif
#include <stdint.h>
#include <stdbool.h>

// 本檔使用的 CSR 欄位 (其餘位元: RRDY 唯讀, IEN / DMA 不使用)
#define CORDIC_LL_CSR_MASK ( \
    CORDIC_CSR_FUNC | CORDIC_CSR_PRECISION | CORDIC_CSR_SCALE | \
    CORDIC_CSR_NRES | CORDIC_CSR_NARGS | CORDIC_CSR_RESSIZE | CORDIC_CSR_ARGSIZE)

// 精度: 7 個週期 (28 次疊代), 與原 HAL 設定 CORDIC_PRECISION_7CYCLES 相同
#define CORDIC_LL_PRECISION (7UL << CORDIC_CSR_PRECISION_Pos)

// SINE: ARG1 = θ/π, ARG2 = 模長 m; RES1 = m·sinθ, RES2 = m·cosθ (2 參數 / 2 結果, 32 bit)
#define CORDIC_LL_CSR_SIN_COS ( \
    (1UL << CORDIC_CSR_FUNC_Pos) | CORDIC_LL_PRECISION | \
    CORDIC_CSR_NRES | CORDIC_CSR_NARGS)

// PHASE: ARG1 = x, ARG2 = y; RES1 = atan2(y, x)/π (2 參數 / 1 結果, 32 bit)
#define CORDIC_LL_CSR_PHASE ( \
    (2UL << CORDIC_CSR_FUNC_Pos) | CORDIC_LL_PRECISION | \
    CORDIC_CSR_NARGS)

#define CORDIC_LL_Q31_SCALE     2147483648.0f           // 2^31
#define CORDIC_LL_Q31_INV       (1.0f / 2147483648.0f)  // 2^-31
#define CORDIC_LL_PI            3.14159265358979f
#define CORDIC_LL_2PI           6.28318530717959f
#define CORDIC_LL_INV_2PI       (1.0f / 6.28318530717959f)
#define CORDIC_LL_TURN_TO_Q31   4294967296.0f           // 2^32: 1 圈 -> q1.31 (θ/π)

/**
 * @brief 角度 (rad, 任意值) -> q1.31 的 θ/π, 範圍 [-π, π)
 */
int32_t cordic_ll_rad_to_q31(float rad);

/**
 * @brief sin / cos (s / c 可為 NULL)
 * @param rad 任意角度 (rad)
 */
void cordic_ll_sin_cos(float rad, float *s, float *c);

/**
 * @brief atan2(y, x), 結果 [0, 2π)
 * @retval false: x = y = 0 或輸入含 NaN (無角度, *rad 不變)
 */
bool cordic_ll_atan2(float x, float y, float *rad);
