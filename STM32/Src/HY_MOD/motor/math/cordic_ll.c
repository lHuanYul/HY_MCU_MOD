#include "HY_MOD/motor/math/cordic_ll.h"
#if defined(HY_MOD_STM32_MOTOR) || defined(CORDIC_LL_HOST_TEST)

/**
 * @file  cordic_ll.c
 * @brief STM32G4 CORDIC 直接暫存器操作, 說明見 cordic_ll.h
 */

static inline void cordic_ll_config(uint32_t csr)
{
    if ((CORDIC->CSR & CORDIC_LL_CSR_MASK) != csr)
        CORDIC->CSR = csr;
}

/**
 * @brief 角度 (rad, 任意值) -> q1.31 的 θ/π, 範圍 [-π, π)
 * @note  以「圈數」去整數部分, 只用乘法 (不需除法 / var_wrap)
 */
int32_t cordic_ll_rad_to_q31(float rad)
{
    float t = rad * CORDIC_LL_INV_2PI;  // 圈數
    t -= (float)(int32_t)t;             // (-1, 1)
    if (t >= 0.5f)       t -= 1.0f;
    else if (t < -0.5f)  t += 1.0f;     // [-0.5, 0.5)
    // |t| < 0.5 的最大 float 為 0.5 - 2^-25, 乘 2^32 後 < 2^31, 不會溢位
    return (int32_t)(t * CORDIC_LL_TURN_TO_Q31);
}

/**
 * @brief sin / cos
 * @param rad 任意角度 (rad)
 */
void cordic_ll_sin_cos(float rad, float *s, float *c)
{
    cordic_ll_config(CORDIC_LL_CSR_SIN_COS);
    CORDIC->WDATA = (uint32_t)cordic_ll_rad_to_q31(rad);
    CORDIC->WDATA = 0x7FFFFFFFUL;                       // 模長 ≈ 1
    const int32_t rs = (int32_t)CORDIC->RDATA;          // 結果未就緒時自動等待
    const int32_t rc = (int32_t)CORDIC->RDATA;          // NRES = 2, 兩個結果都必須讀
    if (s) *s = (float)rs * CORDIC_LL_Q31_INV;
    if (c) *c = (float)rc * CORDIC_LL_Q31_INV;
}

/**
 * @brief atan2(y, x), 結果 [0, 2π)
 * @retval false: x = y = 0 或輸入含 NaN (無角度, *rad 不變)
 * @note  先以 max(|x|,|y|) 正規化再乘 0.5, 使輸入模長 <= √2/2 < 1 (PHASE 函式的輸入限制)
 */
bool cordic_ll_atan2(float x, float y, float *rad)
{
    const float ax = (x < 0.0f) ? -x : x;
    const float ay = (y < 0.0f) ? -y : y;
    const float norm = (ax > ay) ? ax : ay;
    if (!(norm > 0.0f) || (x != x) || (y != y)) return false;  // 0 或 NaN
    const float k = 0.5f * CORDIC_LL_Q31_SCALE / norm;  // |x·k|, |y·k| <= 2^30

    cordic_ll_config(CORDIC_LL_CSR_PHASE);
    CORDIC->WDATA = (uint32_t)(int32_t)(x * k);
    CORDIC->WDATA = (uint32_t)(int32_t)(y * k);
    float a = (float)(int32_t)CORDIC->RDATA * (CORDIC_LL_Q31_INV * CORDIC_LL_PI);  // [-π, π)
    if (a < 0.0f) a += CORDIC_LL_2PI;
    if (a >= CORDIC_LL_2PI) a = 0.0f;                   // -0 附近捨入保護
    *rad = a;
    return true;
}

#endif
