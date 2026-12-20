#pragma once
#include "main/config.h"
#ifdef HY_MOD_STM32_MOTOR

#include "HY_MOD/main/fn_state.h"
#include "HY_MOD/main/typedef.h"

typedef struct CLARKE {
    union {
        struct {
            float32_t As;       // Input: phase-a stator variable
            float32_t Bs;       // Input: phase-b stator variable
            float32_t Cs;       // Input: phase-c stator variable  
        };
        float32_t ABC[3];
    };
    // Output: 靜止座標 αβ (可用 .Alpha/.Beta 或整包 .ab 傳遞)
    union {
        struct {
            float32_t Alpha;
            float32_t Beta;
        };
        ALPHA_BETA ab;
    };
} CLARKE;

void CLARKE_run_ideal(CLARKE *clarke);
void CLARKE_run_nideal(CLARKE *clarke);

#endif