#pragma once
#include "main/config.h"

#ifndef float32_t
#include <float.h>
#define float32_t float
#endif

#ifndef UNUSED
#define UNUSED(x) ((void)(x))
#endif

#define ATTR_X(...) __attribute__((__VA_ARGS__))
#define ATTR_UNUSED __attribute__((unused))
#define ATTR_WEAK   __attribute__((weak))

#define ITS_CHECK(its, tag) (((its) & (tag)) != RESET)

typedef uint8_t Percentage;

typedef int8_t FncState;
#define FNC_CANCEL  -1
#define FNC_DISABLE 0
#define FNC_ENABLE  1

// 靜止 αβ 座標量 (Clarke 輸出 / 反 Park 輸出 / SVPWM 輸入)
// arr[0] = Alpha, arr[1] = Beta (同一塊記憶體)
typedef union ALPHA_BETA
{
    struct
    {
        float32_t Alpha;
        float32_t Beta;
    };
    float32_t arr[2];
} ALPHA_BETA;

// 角度的 sin / cos (Park 與反 Park 共用)
// arr[0] = Sin, arr[1] = Cos (同一塊記憶體)
typedef union SIN_COS
{
    struct
    {
        float32_t Sin;
        float32_t Cos;
    };
    float32_t arr[2];
} SIN_COS;

#ifdef STM32_DEVICE
typedef struct GPIOData
{
    GPIO_TypeDef    *GPIOx;
    uint16_t        Pin;
} GPIOData;

typedef struct TIMData
{
    TIM_HandleTypeDef   *GPIOx;
    uint32_t            Pin;
} TIMData;

#define GPIO_TOGGLE(pin)        HAL_GPIO_TogglePin((pin).GPIOx, (pin).Pin)
#define GPIO_WRITE(pin,set)     HAL_GPIO_WritePin((pin).GPIOx, (pin).Pin, set)
#define GPIO_WRITE_R(pin,set)   ((pin).GPIOx->BSRR = (uint32_t)(pin).Pin << (16 * (1 - (uint32_t)(set))))
#define GPIO_READ(pin)          HAL_GPIO_ReadPin((pin).GPIOx, (pin).Pin)
#define GPIO_READ_R(pin)        ((pin).GPIOx->IDR & (pin).Pin)
#define GPIO_IF_RESET(pin)      (!HAL_GPIO_ReadPin((pin).GPIOx, (pin).Pin))
#define GPIO_IF_SET(pin)        HAL_GPIO_ReadPin((pin).GPIOx, (pin).Pin)

#ifdef STM32G431RB
#define BOARD_LED_TOGGLE        HAL_GPIO_TogglePin(GPIOA,GPIO_PIN_5)
#define BOARD_LED_ON            HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_SET)
#define BOARD_LED_OFF           HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_RESET)
#endif

#endif