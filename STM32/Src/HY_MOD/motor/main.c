#include "HY_MOD/motor/main.h"
#ifdef HY_MOD_STM32_MOTOR

#include "tim.h"
#include "HY_MOD/main/variable_cal.h"
#include "HY_MOD/motor/rotor.h"
#include "HY_MOD/motor/ctrl.h"
#include "HY_MOD/adc/main.h"
#include "HY_MOD/timer/dataS.h"

static void motor_init_system(MotorParam *motor)
{
    uint8_t i;
    const MotorConst *const_h = &motor->system.const_h;
    motor->system.V_bus = MOTOR_VBUS;
    motor->system.I_base_inv = VAR_ONE_DIV(motor->system.const_h.model->rated_current);

    TIM_TypeDef *PWM_Inst = const_h->PWM_htimx->Instance;
    for (i = 0; i < 3; i++)
    {
        motor->system.PWM_Addr_CCR_uvw[i] = TIMER_GET_CCR_ADDR(PWM_Inst, const_h->PWM_uvw[i].pwm_ch);
    }
    motor->system.pwm_cnt_f =
        (float32_t)*const_h->PWM_tim_clk /
        (float32_t)(const_h->PWM_htimx->Init.Prescaler + 1U);
    motor->system.pwm_cnt_t =
        (float32_t)(const_h->PWM_htimx->Init.Prescaler + 1U) /
        (float32_t)*const_h->PWM_tim_clk;

    TIM_TypeDef *Hall_Inst = const_h->Hall_htimx->Instance;
    motor->system.Hall_Addr_CCR = TIMER_GET_CCR_ADDR(Hall_Inst, const_h->Hall_tim_val_ch);
    motor->system.hall_freq =
        (float32_t)*const_h->Hall_tim_clk /
        (float32_t)(const_h->Hall_htimx->Init.Prescaler + 1U);
    motor->system.hall_period =
        (float32_t)(const_h->Hall_htimx->Init.Prescaler + 1U) /
        (float32_t)*const_h->Hall_tim_clk;
    motor->system.pwm_it_f =
        motor->system.pwm_cnt_f / (const_h->PWM_htimx->Init.Period * 2);
    motor->system.pwm_it_t = VAR_ONE_DIV(motor->system.pwm_it_f);

    motor->system.omega_fbk = // 單次霍爾
        (motor->system.hall_freq * PI_MUL(2)) /
        (6.0f * ((float32_t)const_h->model->pole / 2.0f) * const_h->model->gear); // 運算時再/total時間
    motor->system.spd_iir_tau = (MOTOR_SPD_IIR_FC > 0.0f)
        ? VAR_ONE_DIV(PI_MUL(2) * MOTOR_SPD_IIR_FC)
        : 0.0f;

    motor->deg.pi_omega.Kp = const_h->model->deg_spd_Kp;
    motor->deg.pi_omega.Ki = const_h->model->deg_spd_Ki;
    motor->deg.pi_omega.max = 1.0f;
    motor->deg.pi_omega.min = 0.0f;
    motor_foc_init(motor);
}

/**
 * @brief 依各通道截止頻率計算一階 IIR 係數 (取樣率 fs = pwm_it_f)
 *        alpha = 1 - exp(-2π·fc/fs), fc <= 0 時 alpha = 1 (不濾波)
 * @note  需在 motor_init_system() 之後、ADC 中斷啟動之前呼叫
 */
static void motor_init_adc_iir(MotorParam *motor)
{
    const float32_t fs = motor->system.pwm_it_f;
    uint8_t i;
    for (i = 0; i < MOTOR_ADCS_CNT; i++)
    {
        MotorADCData *d = &motor->adc.uvw[i];
        d->iir_alpha = (d->iir_fc > 0.0f && fs > 0.0f)
            ? 1.0f - expf(-(PI_MUL(2) * d->iir_fc / fs))
            : 1.0f;
        d->pu_raw = 0.0f;
        d->pu     = 0.0f;
    }
}

static void motor_init_adc(MotorParam *motor)
{
    uint8_t i;
    for (i = 0; i < 3; i++)
        adcm_init_load(&motor->adc.uvw[i].adc);
    RESULT_HAL_CHECK_HANDLE(HAL_ADCEx_Calibration_Start(
        motor->adc.v_cur.adc.basic.const_h.hadcx, ADC_SINGLE_ENDED));
    RESULT_HAL_CHECK_HANDLE(HAL_ADCEx_Calibration_Start(
        motor->adc.u_cur.adc.basic.const_h.hadcx, ADC_SINGLE_ENDED));
    RESULT_HAL_CHECK_HANDLE(
        HAL_ADCEx_InjectedStart(motor->adc.v_cur.adc.basic.const_h.hadcx));
    RESULT_HAL_CHECK_HANDLE(
        HAL_ADCEx_InjectedStart_IT(motor->adc.u_cur.adc.basic.const_h.hadcx));
}

static void motor_init_timer(MotorParam *motor)
{
    uint8_t i;
    const MotorConst *const_h = &motor->system.const_h;
    __HAL_TIM_SET_COMPARE(const_h->PWM_htimx, const_h->PWM_mid_ch,
        const_h->PWM_htimx->Init.Period - TIM1_ADC_TRI_DL);
    RESULT_HAL_CHECK_HANDLE(HAL_TIM_Base_Start(const_h->PWM_htimx));
    RESULT_HAL_CHECK_HANDLE(
        HAL_TIM_PWM_Start(const_h->PWM_htimx, const_h->PWM_mid_ch));
    for (i = 0; i < 3; i++)
    {
        HAL_TIM_PWM_Start(const_h->PWM_htimx, const_h->PWM_uvw[i].pwm_ch);
        HAL_TIMEx_PWMN_Start(const_h->PWM_htimx, const_h->PWM_uvw[i].pwm_ch);
    }
    __HAL_TIM_SET_AUTORELOAD(const_h->Hall_htimx, motor->rotor.tim_ar);
    __HAL_TIM_ENABLE_IT(const_h->Hall_htimx, TIM_IT_UPDATE);
    __HAL_TIM_URS_ENABLE(const_h->Hall_htimx);
    HAL_TIMEx_HallSensor_Start_IT(const_h->Hall_htimx);
}

void motor_init(MotorParam *motor)
{
    motor->ticks_init = 0;
    motor_init_system(motor);
    motor_init_adc_iir(motor);
    motor_init_adc(motor);
    motor_init_timer(motor);

    uint8_t phase = motor_rotor_hall_get(motor);
    motor->rotor.curr = phase;
    motor->rotor.prev = phase;

    // HAL_DAC_Start(&hdac1, DAC_CHANNEL_1); 
    // HAL_DAC_Start(&hdac1, DAC_CHANNEL_2);

    motor->ctrl.ref_sys = MOTOR_CTRL_INIT;
}

/* ---------- Motor timer ---------- */

inline void motor_timer_load_inner(MotorParam *motor, uint32_t u, uint32_t v, uint32_t w)
{
    MotorSystemParam *c = &motor->system;
    *(c->PWM_Addr_CCR_u) = u;
    *(c->PWM_Addr_CCR_v) = v;
    *(c->PWM_Addr_CCR_w) = w;
}

void motor_timer_load(MotorParam *motor)
{
    MotorPhaseDuty *d = &motor->final_duty;
    VAR_CLAMPF(d->u_h, 0.0f, 1.0f);
    VAR_CLAMPF(d->v_h, 0.0f, 1.0f);
    VAR_CLAMPF(d->w_h, 0.0f, 1.0f);
    uint32_t Period = motor->system.const_h.PWM_htimx->Init.Period;
    motor_timer_load_inner(
        motor,
        (uint32_t)(Period * (1.0f - d->u_h)),
        (uint32_t)(Period * (1.0f - d->v_h)),
        (uint32_t)(Period * (1.0f - d->w_h))
    );
}

/**
 * @brief 設定 PWMN 腳位為 Output 模式 (關閉定時器 AF，輸出固定電平)
 *        MODE = 01b (MODEx_0)
 */
static inline void phase_pwmn_off(const MotorPhaseConst *phase)
{
    FLAGS_FULLSET(phase->pwmn_gpio.GPIOx->MODER, phase->pwmn_mode.MODEx, phase->pwmn_mode.MODEx_0);
}

/**
 * @brief 設定 PWMN 腳位為 Alternate Function 模式 (開啟定時器互補輸出)
 *        MODE = 10b (MODEx_1)
 */
static inline void phase_pwmn_on(const MotorPhaseConst *phase)
{
    FLAGS_FULLSET(phase->pwmn_gpio.GPIOx->MODER, phase->pwmn_mode.MODEx, phase->pwmn_mode.MODEx_1);
}

/* ---------- Motor adc ---------- */

inline void motor_adcs_init(MotorParam *motor)
{
    MotorADCParam *a = &motor->adc;
    uint8_t i;
    for (i = 0; i < MOTOR_ADCS_CNT; i++)
    {
        adcm_offset_set(&a->uvw[i].adc);
        // 偏移量更新後清除濾波狀態, 避免舊值暫態
        a->uvw[i].pu_raw = 0.0f;
        a->uvw[i].pu     = 0.0f;
    }
}

/**
 * @brief 更新標么值並套用一階 IIR 低通
 */
static inline void motor_adc_pu_upd(MotorADCData *d, float32_t raw)
{
    d->pu_raw = raw;
    d->pu += d->iir_alpha * (raw - d->pu);
}

inline void motor_adcs_inject(MotorParam *motor)
{
    MotorADCParam *a = &motor->adc;
    adc_upd_inject(&a->u_cur.adc.basic);
    adc_upd_inject(&a->v_cur.adc.basic);
    adc_upd_inject(&a->w_cur.adc.basic);
    adc_upd_inject(&a->u_vol.adc.basic);
    adc_upd_inject(&a->v_vol.adc.basic);
    adc_upd_inject(&a->w_vol.adc.basic);
}

void motor_adcs_calculate(MotorParam *motor)
{
    MotorADCParam *a = &motor->adc;
    adcm_update(&a->u_cur.adc);
    adcm_update(&a->v_cur.adc);
    adcm_update(&a->w_cur.adc);
    adcm_max_min_upd(&a->u_cur.adc);
    adcm_max_min_upd(&a->v_cur.adc);
    adcm_max_min_upd(&a->w_cur.adc);

    float32_t total =
        a->u_cur.adc.value +
        a->v_cur.adc.value +
        a->w_cur.adc.value;
    float32_t avg = total * VAR_ONE_DIV(3);
    a->total_i = total;

    const float32_t inv_i_rated = motor->system.I_base_inv;
    motor_adc_pu_upd(&a->u_cur, (a->u_cur.adc.value - avg) * inv_i_rated);
    motor_adc_pu_upd(&a->v_cur, (a->v_cur.adc.value - avg) * inv_i_rated);
    motor_adc_pu_upd(&a->w_cur, (a->w_cur.adc.value - avg) * inv_i_rated);

    // 消磁遮蔽 (計數於 motor_pwm_cb 遞增)
    if (motor->rotor.ticks_since_comm < DEMAG_BLANKING_TICKS) return;

    adcm_update(&a->u_vol.adc);
    adcm_update(&a->v_vol.adc);
    adcm_update(&a->w_vol.adc);
    adcm_max_min_upd(&a->u_vol.adc);
    adcm_max_min_upd(&a->v_vol.adc);
    adcm_max_min_upd(&a->w_vol.adc);

    total =
        a->u_vol.adc.value +
        a->v_vol.adc.value +
        a->w_vol.adc.value;
    avg = total * VAR_ONE_DIV(3);
    a->avg_v = avg;

    float32_t inv_v_rated = VAR_ONE_DIV(motor->system.const_h.model->rated_voltage);
    motor_adc_pu_upd(&a->u_vol, (a->u_vol.adc.value - avg) * inv_v_rated);
    motor_adc_pu_upd(&a->v_vol, (a->v_vol.adc.value - avg) * inv_v_rated);
    motor_adc_pu_upd(&a->w_vol, (a->w_vol.adc.value - avg) * inv_v_rated);
}

/* ---------- Motor set ---------- */

void motor_set_speed(MotorParam *motor, float32_t rpm)
{
    motor->speed.ref_rpm = rpm;
    motor->speed.ref_omega = rpm * RPM_TO_OMEGA;
}

void motor_set_rotate_mode(MotorParam *motor, MotorRotateMode mode)
{
    if (motor->rotate.ref_user == mode) return;
    switch (mode)
    {
    	case MOTOR_ROTATE_UNINIT: return;
        case MOTOR_ROTATE_LOCK_FIN:
        {
            mode = MOTOR_ROTATE_LOCK;
        }
        case MOTOR_ROTATE_COAST:
        case MOTOR_ROTATE_BREAK:
        case MOTOR_ROTATE_LOCK:
        case MOTOR_ROTATE_NORMAL:
        {
            break;
        }
    }
    motor->rotate.ref_user = mode;
}

void motor_switch_ctrl_system(MotorParam *motor, MotorCtrlMode ctrl)
{
    const MotorConst *const_h = &motor->system.const_h;
    // FOC_INIT 不是實際運行模式: 系統先以 FOC_I_F_ACCE 加速
    if (ctrl == MOTOR_CTRL_FOC_INIT) ctrl = MOTOR_CTRL_FOC_I_F_ACCE;
    // 模式未變: 不重新設定 PWMN 腳位 / Hall 溢位
    if (ctrl == motor->ctrl.ref_sys) return;
    // 新進入 FOC_I_F_ACCE (含停機 / 煞車後恢復) 時重新計時
    if ((ctrl == MOTOR_CTRL_FOC_I_F_ACCE) && (motor->ctrl.ref_sys != MOTOR_CTRL_FOC_I_F_ACCE))
        motor->foc.ticks_init = 0;
    // 新進入 FOC_HALL_TEST: 第一次 Hall 讀值只作為起點
    if (ctrl == MOTOR_CTRL_FOC_HALL_TEST)
        motor_rotor_hall_test_reset(motor);
    switch (ctrl)
    {
        case MOTOR_CTRL_UNINIT:
        case MOTOR_CTRL_INIT:
            return;
        case MOTOR_CTRL_TEST_HIGH:
        case MOTOR_CTRL_TEST_LOW:
        case MOTOR_CTRL_120_NORMAL:
        case MOTOR_CTRL_120_DUTY:
        case MOTOR_CTRL_120_DIREC_SW:
        case MOTOR_CTRL_FOC_INIT:
        case MOTOR_CTRL_FOC_I_F_ACCE:
        {
            motor_rotor_set_overflow(motor, 17000000);
            phase_pwmn_off(&const_h->PWM_u);
            phase_pwmn_off(&const_h->PWM_v);
            phase_pwmn_off(&const_h->PWM_w);
            break;
        }
        case MOTOR_CTRL_120_I_F_SAME:
        case MOTOR_CTRL_120_I_F_ACCE:
        {
            motor_rotor_set_overflow(motor, 1700000000);
            phase_pwmn_off(&const_h->PWM_u);
            phase_pwmn_off(&const_h->PWM_v);
            phase_pwmn_off(&const_h->PWM_w);
            break;
        }
        case MOTOR_CTRL_TEST_WAVE:
        case MOTOR_CTRL_FOC_NORMAL:
        case MOTOR_CTRL_FOC_SIM:
        case MOTOR_CTRL_FOC_POS:
        case MOTOR_CTRL_FOC_ROT_CMD:
        case MOTOR_CTRL_FOC_ROT_AUTO:
        case MOTOR_CTRL_FOC_HALL_TEST:
        case MOTOR_CTRL_FOC_OL_VDQ:
        case MOTOR_CTRL_FOC_OL_IQ:
        {
            phase_pwmn_on(&const_h->PWM_u);
            phase_pwmn_on(&const_h->PWM_v);
            phase_pwmn_on(&const_h->PWM_w);
            break;
        }
    }
    motor->ctrl.ref_sys = ctrl;
}

void motor_set_ctrl_mode(MotorParam *motor, MotorCtrlMode ctrl)
{
    switch (ctrl)
    {
        case MOTOR_CTRL_UNINIT:
        case MOTOR_CTRL_INIT:
            return;
        case MOTOR_CTRL_TEST_HIGH:
        case MOTOR_CTRL_TEST_LOW:
        case MOTOR_CTRL_TEST_WAVE:
        case MOTOR_CTRL_120_NORMAL:
        case MOTOR_CTRL_120_DUTY:
        case MOTOR_CTRL_120_I_F_SAME:
        case MOTOR_CTRL_120_I_F_ACCE:
        case MOTOR_CTRL_120_DIREC_SW:
        {
            motor_switch_ctrl_system(motor, ctrl);
            motor->deg.ticks_tim = 0;
            break;
        }
        case MOTOR_CTRL_FOC_INIT:
        case MOTOR_CTRL_FOC_I_F_ACCE:
        {
            // 加速期間輸出為 120 度, deg 速度環同時運行
            motor_switch_ctrl_system(motor, ctrl);
            motor->deg.ticks_tim = 0;
            motor->foc.ticks_tim = 0;
            break;
        }
        case MOTOR_CTRL_FOC_NORMAL:
        case MOTOR_CTRL_FOC_SIM:
        case MOTOR_CTRL_FOC_POS:
        case MOTOR_CTRL_FOC_ROT_CMD:
        case MOTOR_CTRL_FOC_ROT_AUTO:
        case MOTOR_CTRL_FOC_HALL_TEST:
        case MOTOR_CTRL_FOC_OL_VDQ:
        case MOTOR_CTRL_FOC_OL_IQ:
        {
            motor_switch_ctrl_system(motor, ctrl);
            motor->foc.ticks_tim = 0;
            break;
        }
    }
    motor->ctrl.ref_user = ctrl;
}

/* ---------- Motor main ---------- */

// 主要程式皆由 callback 處理
__weak void motor_main(MotorParam *motor)
{
}

#endif
