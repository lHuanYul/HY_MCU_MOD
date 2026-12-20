#pragma once
#include "main/config.h"
#ifdef HY_MOD_STM32_MOTOR

#include "HY_MOD/main/fn_state.h"
#include "HY_MOD/main/typedef.h"

// 旋轉 dq 座標量
// arr[0] = D, arr[1] = Q (同一塊記憶體)
typedef union DQ {
    struct {
        float32_t D;
        float32_t Q;
    };
    float32_t arr[2];
} DQ;

// αβ -> dq
void PARK_run(const ALPHA_BETA *ab, const SIN_COS *sc, DQ *dq);
// dq -> αβ
void IPARK_run(const DQ *dq, const SIN_COS *sc, ALPHA_BETA *ab);

#endif