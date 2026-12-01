#include "HY_MOD/motor/ctrl.h"
#ifdef HY_MOD_STM32_MOTOR

#include "HY_MOD/main/variable_cal.h"
#include "HY_MOD/motor/main.h"
#include "HY_MOD/motor/math/trigonometric.h"
#include "tim.h"

inline void motor_foc_pi_init(MotorParameter *motor)
{
	const MotorConst *const_h   = &motor->system.const_h;

    motor->foc_h.pi_omega.Kp = const_h->model->foc_spd_Kp;
    motor->foc_h.pi_omega.Ki = const_h->model->foc_spd_Ki;
    motor->foc_h.pi_omega.max =  1.0f;
    motor->foc_h.pi_omega.min = -1.0f;

    const float32_t bw =
        motor->system.pwm_it_f / MOTOR_I_BW_INDEX * PI_MUL(2);
    const float32_t Vbase = motor->system.V_bus / SQRT3;
    motor->system.V_base = Vbase;
    motor->foc_h.pi_Id_h.Kp = const_h->model->ll * bw / Vbase;
    motor->foc_h.pi_Id_h.Ki = 1.0f / const_h->model->tau * motor->system.pwm_period;
    motor->foc_h.pi_Id_h.max =  MOTOR_MAX_MODULATION_INDEX;
    motor->foc_h.pi_Id_h.min = -MOTOR_MAX_MODULATION_INDEX;
    motor->foc_h.pi_Iq_h.Kp = const_h->model->ll * bw / Vbase;
    motor->foc_h.pi_Iq_h.Ki = 1.0f / const_h->model->tau * motor->system.pwm_period;
}

inline void motor_foc_reset(MotorParameter *motor)
{
    motor->foc_h.rad_itpl = 0.0f;
    motor->foc_h.rad_acc = 0.0f;
    motor->foc_h.pi_Iq_h.out_fix = 0.0f;
    motor->foc_h.pi_Id_h.out_fix = 0.0f;
}

inline void motor_foc_hall_timer_cbi(MotorParameter *motor)
{
    motor->foc_h.rad_acc = 0.0f;
}

static inline Result motor_vec_ctrl_angle_upd(MotorParameter *motor)
{
    uint8_t pos = motor->rotor.curr;
    if (pos > 5)
    {
        if (motor->ctrl.ref_sys == MOTOR_CTRL_FOC_SIM) pos = 0;
        else return RESULT_ERROR(RESULT_ERROR_NOT_FOUND);
    }
    motor->foc_h.rotor_rad = pos * PI_DIV(3);
    return RESULT_OK(motor);
}

static inline void motor_vec_ctrl_clarke(MotorParameter *motor)
{
    motor->foc_h.clarke_h.As = motor->adc_h.u_cur.pu;
    motor->foc_h.clarke_h.Bs = motor->adc_h.v_cur.pu;
    motor->foc_h.clarke_h.Cs = motor->adc_h.w_cur.pu;
    CLARKE_run_ideal(&motor->foc_h.clarke_h);
}

static inline void motor_vec_ctrl_park(MotorParameter *motor)
{
    motor->foc_h.park_h.Alpha = motor->foc_h.clarke_h.Alpha;
    motor->foc_h.park_h.Beta = motor->foc_h.clarke_h.Beta;
    motor->foc_h.rad_acc += motor->foc_h.rad_itpl;
    VAR_CLAMPF(motor->foc_h.rad_acc, -PI_DIV(3), PI_DIV(3));
    float32_t exp_rad = motor->foc_h.rotor_exp_rad;
    switch (motor->ctrl.ref_sys)
    {
        case MOTOR_CTRL_FOC_POS:
        {
            exp_rad = 0.0f;
            break;
        }
        case MOTOR_CTRL_FOC_ROT_CMD: break;
        case MOTOR_CTRL_FOC_ROT_AUTO:
        case MOTOR_CTRL_FOC_OL_VDQ:
        {
            exp_rad =
                var_wrap_P(
                    exp_rad + (0.001f * PI),
                    PI_MUL(2)
                );
            break;
        }
        default:
        {
            exp_rad = var_wrap_P(
                motor->foc_h.rad_acc +
                motor->foc_h.rotor_rad +
                motor->system.const_h.model->hall_angle_comp,
                PI_MUL(2)
            );
            break;
        }
    }
    motor->foc_h.rotor_exp_rad = exp_rad;
    RESULT_CHECK_HANDLE(trigo_sin_cosf(
        exp_rad,
        &motor->foc_h.park_h.Sin, &motor->foc_h.park_h.Cos));
    PARK_run(&motor->foc_h.park_h);
}

static inline void motor_vec_ctrl_pi_id_iq(MotorParameter *motor)
{
    motor->foc_h.pi_Id_h.reference = 0.0f;
    switch (motor->ctrl.ref_sys)
    {
        case MOTOR_CTRL_FOC_OL_IQ:
        {
            // 0.4f
            VAR_CLAMPF_STATIC(
                motor->foc_h.pi_Iq_h.reference,
                motor->speed.ref_rpm, 0.0f, 1.0f
            );
            break;
        }
        default:
        {
            motor->foc_h.pi_Iq_h.reference = motor->foc_h.pi_omega.out_fix;
            break;
        }
    }
    motor->foc_h.pi_Id_h.feedback  = motor->foc_h.park_h.Ds;
    motor->foc_h.pi_Iq_h.feedback  = motor->foc_h.park_h.Qs;
    PI_run(&motor->foc_h.pi_Id_h);
    float32_t Iq_lim = 0.0f;
    const float32_t diff =
        VAR_SQUARE(motor->foc_h.pi_Id_h.max) -
        VAR_SQUARE(motor->foc_h.pi_Id_h.out_fix);
    if (diff > 0.0f) arm_sqrt_f32(diff, &Iq_lim);
    motor->foc_h.pi_Iq_h.max =  Iq_lim;
    motor->foc_h.pi_Iq_h.min = -Iq_lim;
    PI_run(&motor->foc_h.pi_Iq_h);
}

static inline void motor_vec_ctrl_ipark(MotorParameter *motor)
{
    switch (motor->ctrl.ref_sys)
    {
        case MOTOR_CTRL_FOC_POS:
        case MOTOR_CTRL_FOC_ROT_CMD:
        case MOTOR_CTRL_FOC_ROT_AUTO:
        {
            // 0.2f
            VAR_CLAMPF_STATIC(motor->foc_h.ipark_h.Vdref, motor->speed.ref_rpm, -1.0f, 1.0f);
            motor->foc_h.ipark_h.Vqref = 0.0f;
            break;
        }
        case MOTOR_CTRL_FOC_OL_VDQ:
        {
            motor->foc_h.ipark_h.Vdref = 0.0f;
            // 0.15f
            VAR_CLAMPF_STATIC(motor->foc_h.ipark_h.Vqref, motor->speed.ref_rpm, -1.0f, 1.0f);
            break;
        }
        default:
        {
            motor->foc_h.ipark_h.Vdref = motor->foc_h.pi_Id_h.out_fix;
            motor->foc_h.ipark_h.Vqref = motor->foc_h.pi_Iq_h.out_fix;
            break;
        }
    }
    motor->foc_h.ipark_h.Sin = motor->foc_h.park_h.Sin;
    motor->foc_h.ipark_h.Cos = motor->foc_h.park_h.Cos;
    IPARK_run(&motor->foc_h.ipark_h);
    Result res = trigo_atan(
        motor->foc_h.ipark_h.Alpha, motor->foc_h.ipark_h.Beta, &motor->foc_h.magn_rad);
    if (RESULT_CHECK_ERR(res))
    {
        if (motor->ctrl.ref_sys == MOTOR_CTRL_FOC_SIM) motor->foc_h.magn_rad = 0.0f;
        else Error_Handler();
    }
}

/**
 * @brief  透過定子電壓方程式與電流回授估算反電動勢 (BEMF) 及轉子電角度
 * @note   需在 motor_vec_ctrl_clarke() 與 motor_vec_ctrl_ipark() 執行後呼叫
 */
static inline void motor_foc_bemf(MotorParameter *motor)
{
    const MotorConst *const_h = &motor->system.const_h;
    const float32_t dt = motor->system.pwm_period; // PWM 採樣週期 (s)

    // 1. 取得標么化 (pu) 轉換基準
    const float32_t Zbase = motor->system.V_base * motor->system.I_base_inv;

    // 2. 取得實體電阻 Rs 與電感 Ls，並轉換為標么值 (pu)
    // 註：依據 motor_foc_pi_init，const_h->model->ll 為電感，tau = L/R
    const float32_t Ls_pu = (const_h->model->ll / Zbase) / dt; // 包含 1/dt 的離散微分增益
    const float32_t Rs_pu = (const_h->model->ll / const_h->model->tau) / Zbase;

    // 3. 讀取當下實際電流 (pu) 與控制器輸出的參考電壓 (pu)
    // 註：死區時間與開關壓降會使實際電壓略小於 ipark 輸出，低速時需注意誤差
    const float32_t i_alpha = motor->foc_h.clarke_h.Alpha;
    const float32_t i_beta  = motor->foc_h.clarke_h.Beta;
    const float32_t v_alpha = motor->foc_h.ipark_h.Alpha;
    const float32_t v_beta  = motor->foc_h.ipark_h.Beta;

    // 4. 計算原始反電動勢 (V_bemf = V_s - R_s * I_s - L_s * dI_s/dt)
    const float32_t di_alpha = i_alpha - motor->foc_h.i_alpha_prev;
    const float32_t di_beta  = i_beta  - motor->foc_h.i_beta_prev;

    const float32_t e_alpha_raw = v_alpha - (Rs_pu * i_alpha) - (Ls_pu * di_alpha);
    const float32_t e_beta_raw  = v_beta  - (Rs_pu * i_beta)  - (Ls_pu * di_beta);

    // 更新歷史電流
    motor->foc_h.i_alpha_prev = i_alpha;
    motor->foc_h.i_beta_prev  = i_beta;

    // 5. 一階低通濾波 (LPF) 抑制 dI/dt 帶來的高頻雜訊
    // alpha_lpf = (wc * dt) / (1 + wc * dt)
    const float32_t wc = motor->foc_h.bemf_lpf_wc; // 建議設為額定電頻率的 1~2 倍，例如 2*PI*150.0f
    const float32_t lpf_k = (wc * dt) / (1.0f + wc * dt);

    motor->foc_h.bemf_alpha += lpf_k * (e_alpha_raw - motor->foc_h.bemf_alpha);
    motor->foc_h.bemf_beta  += lpf_k * (e_beta_raw  - motor->foc_h.bemf_beta);

    // 6. 使用硬體 CORDIC 計算反電動勢向量角度 [0, 2*PI)
    // 依據 park.c：Id = Ia*cos + Ib*sin, Iq = Ib*cos - Ia*sin
    // 當轉子在 theta 時，反電動勢方向與 q 軸同向 (-sin(theta), cos(theta))
    // 因此 atan2(E_beta, E_alpha) = theta + PI/2，需減去 PI/2 還原轉子 d 軸角度
    float32_t raw_angle = 0.0f;
    Result res = trigo_atan(motor->foc_h.bemf_alpha, motor->foc_h.bemf_beta, &raw_angle);
    if (RESULT_CHECK_ERR(res))
    {
        // 靜止或反電動勢為 0 時維持原角度，避免觸發 Error_Handler
        return;
    }

    // 7. 相位延遲補償 (LPF 會造成 atan(omega_e / wc) 的相位落後)
    float32_t phase_comp = 0.0f;
    // 若已知當前電角速度 omega_e (rad/s)，可開啟以下補償：
    // trigo_atan(wc, motor->speed.elec_omega, &phase_comp);

    // 扣除 90 度 (PI/2) 幾何相位差，並加上濾波器延遲補償
    motor->foc_h.bemf_rad = var_wrap_P(raw_angle - PI_DIV(2) + phase_comp, PI_MUL(2));
}

static inline void motor_vec_ctrl_svgen(MotorParameter *motor)
{
    motor->foc_h.svgendq_h.Ualpha = motor->foc_h.ipark_h.Alpha;
    motor->foc_h.svgendq_h.Ubeta  = motor->foc_h.ipark_h.Beta ;
    SVGEN_run(&motor->foc_h.svgendq_h);
}

static inline void motor_vec_ctrl_svpwm(MotorParameter *motor)
{
    if (
        arm_sqrt_f32(
            VAR_SQUARE(motor->foc_h.svgendq_h.Ualpha) +
            VAR_SQUARE(motor->foc_h.svgendq_h.Ubeta),
            &motor->foc_h.Vref_s) != ARM_MATH_SUCCESS
    ) {
        if (motor->ctrl.ref_sys == MOTOR_CTRL_FOC_SIM) motor->foc_h.Vref_s = 0.0f;
        else Error_Handler();
    }
    float32_t theta = var_wrap_P(motor->foc_h.magn_rad, PI_DIV(3));
    // T1: 第一個有源向量導通時間 在該sector內靠近前一個主向量的時間比例(由sin(π/3−θ)決定)
    // T2: 第二個有源向量導通時間 在該sector內靠近下一個主向量的時間比例(由sin(θ)決定)
    float32_t T1, T2;
    RESULT_CHECK_HANDLE(trigo_sin_cosf(PI_DIV(3) - theta, &T1, NULL));
    RESULT_CHECK_HANDLE(trigo_sin_cosf(theta, &T2, NULL));
    T1 *= motor->foc_h.Vref_s;
    T2 *= motor->foc_h.Vref_s;
    // 過調變保護 (Overmodulation Protection)
    float32_t sum_T1_T2 = T1 + T2;
    if (sum_T1_T2 > MOTOR_MAX_MODULATION_INDEX)
    {
        float32_t div_sum_T1_T2 = VAR_ONE_DIV(sum_T1_T2);
        // 等比例縮放 T1 與 T2，維持電壓向量的方向，但限制大小
        sum_T1_T2 = MOTOR_MAX_MODULATION_INDEX;
        T1 *= MOTOR_MAX_MODULATION_INDEX * div_sum_T1_T2;
        T2 *= MOTOR_MAX_MODULATION_INDEX * div_sum_T1_T2;
    }
    // T0div2: 零向量時間的一半 將整個零向量時間平均分配到PWM週期的前後兩端 讓波形中心對稱
    float32_t T0div2 = (1.0f - sum_T1_T2) * 0.5f;
    switch (motor->foc_h.svgendq_h.Sector)
    {
        case 6:
        {
            motor->foc_h.final_duty.u_h = T0div2 + T1 + T2;
            motor->foc_h.final_duty.v_h = T0div2 + T2;
            motor->foc_h.final_duty.w_h = T0div2;
            break;
        }
        case 2:
        {
            motor->foc_h.final_duty.u_h = T0div2 + T1;
            motor->foc_h.final_duty.v_h = T0div2 + T1 + T2;
            motor->foc_h.final_duty.w_h = T0div2;
            break;
        }
        case 3:
        {
            motor->foc_h.final_duty.u_h = T0div2;
            motor->foc_h.final_duty.v_h = T0div2 + T1 + T2;
            motor->foc_h.final_duty.w_h = T0div2 + T2;
            break;
        }
        case 1:
        {
            motor->foc_h.final_duty.u_h = T0div2;
            motor->foc_h.final_duty.v_h = T0div2 + T1;
            motor->foc_h.final_duty.w_h = T0div2 + T1 + T2;
            break;
        }
        case 5:
        {
            motor->foc_h.final_duty.u_h = T0div2 + T2;
            motor->foc_h.final_duty.v_h = T0div2;
            motor->foc_h.final_duty.w_h = T0div2 + T1 + T2;
            break;
        }
        case 4:
        {
            motor->foc_h.final_duty.u_h = T0div2 + T1 + T2;
            motor->foc_h.final_duty.v_h = T0div2;
            motor->foc_h.final_duty.w_h = T0div2 + T1;
            break;
        }
    }
    motor->foc_h.final_duty.u_l = 1.0f - motor->foc_h.final_duty.u_h;
    motor->foc_h.final_duty.v_l = 1.0f - motor->foc_h.final_duty.v_h;
    motor->foc_h.final_duty.w_l = 1.0f - motor->foc_h.final_duty.w_h;
}

#include "main/_main.h"
#define RECORD_INTERVAL 20
void motor_foc_run(MotorParameter *motor)
{
    RESULT_CHECK_RET_VOID(motor_vec_ctrl_angle_upd(motor));
    if (motor->foc_h.tim_tick_init > 0)
    {
        motor->foc_h.tim_tick_init--;
        if (motor->foc_h.tim_tick_init == 0)
        // Todo FOC初始角度測試 先用簡單的120度控制等效於60度換相 讓馬達轉起來再說
            motor_switch_ctrl_system(motor, motor->ctrl.ref_user);
        return;
    }
    motor_vec_ctrl_clarke(motor);
    motor_vec_ctrl_park(motor);
    motor_vec_ctrl_pi_id_iq(motor);
    motor_vec_ctrl_ipark(motor);
    motor_vec_ctrl_svgen(motor);
    motor_vec_ctrl_svpwm(motor);
    /*
    if (motor->tim_tick % RECORD_INTERVAL == 0)
    {
        // 計算降採樣後對應的 0~9 Buffer Index
        // 利用除法消除掉沒記錄的 tick，再取餘數限制在 0~9
        uint8_t buf_idx = (motor->tim_tick / RECORD_INTERVAL) % 10;

        motor->history.id[buf_idx] = motor->foc_h.pi_Id_h.feedback;
        motor->history.iq[buf_idx] = motor->foc_h.pi_Iq_h.feedback;

        // 前半段 (0~4) 填滿時觸發 en1
        if (buf_idx == 4)
        {
            fdcan_h.motor_idq_en1 = 1;
            fdcan_h.motor_idq_en2 = 0;
        }
        // 後半段 (5~9) 填滿時觸發 en2
        else if (buf_idx == 9)
        {
            fdcan_h.motor_idq_en1 = 0;
            fdcan_h.motor_idq_en2 = 1;
        }
    }*/
    // float32_t scale = 4095.0f / (2.0f * VAR_ONE_DIV(SQRT3));
    // float32_t dac_id = motor->foc_h.pi_Id_h.feedback * scale + 2048.0f;
    // float32_t dac_iq = motor->foc_h.pi_Iq_h.feedback * scale + 2048.0f;
    // VAR_CLAMPF(dac_id, 0.0f, 4095.0f);
    // VAR_CLAMPF(dac_iq, 0.0f, 4095.0f);
    // HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, (uint32_t)dac_id); // PA4 輸出 Id
    // HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R, (uint32_t)dac_iq); // PA5
}

void motor_foc_load(MotorParameter *motor)
{
    motor->final_duty = motor->foc_h.final_duty;
    motor_timer_load(motor);
}

void motor_foc_stop_cbi(MotorParameter *motor)
{
    motor->foc_h.rad_itpl = 0.0f;
    motor->foc_h.rad_acc  = 0.0f;
    PID_reset(&motor->foc_h.pi_omega);
    PID_reset(&motor->foc_h.pi_Id_h);
    PID_reset(&motor->foc_h.pi_Iq_h);
}

#endif
