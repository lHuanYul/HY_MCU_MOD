#pragma once
/**
 * motor 模組預設設定
 * 皆以 #ifndef 包住: 專案可於 main/config.h 先定義以覆寫
 * (本檔由 basic.h 於 include main/config.h 之後引入)
 */

/* ---------- 時基 ---------- */

// PWM tick (motor->ticks_tim) 歸零週期: 12000000 = 600 s @ 20 kHz
// 須為所有 ticks_tim % N 週期 (200 / MOTOR_DATA_RET_DIV / I_F_trigger_T ...) 的公倍數, 否則歸零時會提早觸發
#ifndef PWM_TIM_IT_CNT_MAX
#define PWM_TIM_IT_CNT_MAX      12000000UL
#endif

// 馬達資料回報週期 (PWM tick), 1000 = 20 Hz @ 20 kHz
#ifndef MOTOR_DATA_RET_DIV
#define MOTOR_DATA_RET_DIV      1000
#endif

/* ---------- 速度環 / 保護 ---------- */

// 轉速回授一階 IIR 截止頻率 (Hz), <= 0 不濾波
// 霍爾換相 / PWM tick 取樣間隔不固定, 每次以 alpha = dt / (tau + dt) 計算
#ifndef MOTOR_SPD_IIR_FC
#define MOTOR_SPD_IIR_FC        30.0f
#endif

// 速度環降頻: 每 N 次控制週期 (deg / foc 各自 ticks_tim) 執行一次, 20 kHz / 10 = 2 kHz
// 注意 PI 積分為逐次累加, 執行頻率改變時 spd_Ki 需等比調整
// (basic.c 內各型號 spd_Ki 以 DIV = 10 設定)
#ifndef MOTOR_SPD_LOOP_DIV
#define MOTOR_SPD_LOOP_DIV      10
#endif

// 120 度反轉保護檢查週期 (deg ticks_tim), 200 = 10 ms @ 20 kHz
#ifndef MOTOR_DEG_REV_CHK_DIV
#define MOTOR_DEG_REV_CHK_DIV   200
#endif

/* ---------- FOC ---------- */

// FOC 啟動 (FOC_I_F_ACCE) 持續週期數 (20000 = 1 s @ 20 kHz)
#ifndef MOTOR_FOC_INIT_TICKS
#define MOTOR_FOC_INIT_TICKS    20000
#endif

// FOC 開環電壓模式 (POS / ROT_CMD / ROT_AUTO / HALL_TEST 的 Vd, OL_VDQ / SIM 的 Vq) 電壓 (pu)
#ifndef MOTOR_FOC_VDQ_VOLTAGE
#define MOTOR_FOC_VDQ_VOLTAGE   0.15f
#endif

// SVPWM 實作方式 (兩者輸出 duty 相同, 皆為 T0 = T7 七段式)
// 1: min–max 零序注入 (無扇區判斷 / 三角函數, Vα=Vβ=0 時輸出 50%)
// 0: 扇區 + T1/T2 (原寫法)
#ifndef MOTOR_SVPWM_MINMAX
#define MOTOR_SVPWM_MINMAX      1
#endif
