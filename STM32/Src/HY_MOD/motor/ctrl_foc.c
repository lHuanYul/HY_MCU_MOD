#include "HY_MOD/motor/ctrl.h"
#ifdef HY_MOD_STM32_MOTOR

#include "HY_MOD/main/variable_cal.h"
#include "HY_MOD/motor/main.h"
#include "HY_MOD/motor/math/trigonometric.h"
#include "main/_main.h"

inline void motor_foc_pi_init(MotorParam *motor)
{
    const MotorModelData *model = motor->system.const_h.model;
    MotorFOCParam *foc = &motor->foc;

    foc->pi_omega.Kp  = model->foc_spd_Kp;
    foc->pi_omega.Ki  = model->foc_spd_Ki;
    foc->pi_omega.max =  1.0f;
    foc->pi_omega.min = -1.0f;

    const float32_t bw =
        motor->system.pwm_it_f / MOTOR_I_BW_INDEX * PI_MUL(2);
    const float32_t Vbase = motor->system.V_bus / SQRT3;
    motor->system.V_base = Vbase;

    // Id / Iq 電流環共用同一組增益
    const float32_t cur_Kp = model->ll * bw / Vbase;
    // Todo: pwm_cnt_t 為計時器計數週期, 若 Ki 應以控制週期計算需改為 1/pwm_it_f, 待確認
    const float32_t cur_Ki = 1.0f / model->tau * motor->system.pwm_cnt_t;
    foc->pi_Id_h.Kp  = cur_Kp;
    foc->pi_Id_h.Ki  = cur_Ki;
    foc->pi_Id_h.max =  MOTOR_MAX_MODULATION_INDEX;
    foc->pi_Id_h.min = -MOTOR_MAX_MODULATION_INDEX;
    foc->pi_Iq_h.Kp  = cur_Kp;
    foc->pi_Iq_h.Ki  = cur_Ki;
}

inline void motor_foc_reset(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    foc->rad_itpl       = 0.0f;
    foc->rad_acc        = 0.0f;
    foc->pi_Iq_h.out_fix = 0.0f;
    foc->pi_Id_h.out_fix = 0.0f;
}

inline void motor_foc_hall_timer_cbi(MotorParam *motor)
{
    motor->foc.rad_acc = 0.0f;
}

static inline Result vec_ctrl_angle_upd(MotorParam *motor)
{
    uint8_t pos = motor->rotor.curr;
    if (pos > 5)
    {
        if (motor->ctrl.ref_sys != MOTOR_CTRL_FOC_SIM)
            return RESULT_ERROR(RESULT_ERROR_NOT_FOUND);
        pos = 0;
    }
    motor->foc.rotor_rad = pos * PI_DIV(3);
    return RESULT_OK(motor);
}

static inline void vec_ctrl_clarke(MotorParam *motor)
{
    CLARKE *clarke = &motor->foc.clarke_h;
    clarke->As = motor->adc.u_cur.pu;
    clarke->Bs = motor->adc.v_cur.pu;
    clarke->Cs = motor->adc.w_cur.pu;
    CLARKE_run_ideal(clarke);
}

static inline void vec_ctrl_park(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    foc->park_h.Alpha = foc->clarke_h.Alpha;
    foc->park_h.Beta  = foc->clarke_h.Beta;
    foc->rad_acc += foc->rad_itpl;
    VAR_CLAMPF(foc->rad_acc, -PI_DIV(3), PI_DIV(3));

    float32_t exp_rad = foc->rotor_exp_rad;
    switch (motor->ctrl.ref_sys)
    {
        case MOTOR_CTRL_FOC_POS:
        {
            exp_rad = 0.0f;
            break;
        }
        case MOTOR_CTRL_FOC_ROT_CMD: break;
        case MOTOR_CTRL_FOC_ROT_AUTO:
        {
            // ref_rpm 正負決定旋轉方向, 大小決定 Vd (見 ipark)
            const float32_t step = 0.01f * PI;
            exp_rad = var_wrap_P(
                exp_rad + ((motor->speed.ref_rpm >= 0.0f) ? step : -step),
                PI_MUL(2)
            );
            break;
        }
        case MOTOR_CTRL_FOC_OL_VDQ:
        {
            exp_rad = var_wrap_P(exp_rad + (0.001f * PI), PI_MUL(2));
            break;
        }
        default:
        {
            // hall_angle_comp 為正轉補償角 (正轉進入點為磁區下邊界)
            // 反轉時進入點是磁區上邊界, 需再 +60°
            exp_rad = var_wrap_P(
                foc->rotor_rad + foc->rad_acc +
                motor->system.const_h.model->hall_angle_comp +
                ((foc->rad_itpl < 0.0f) ? PI_DIV(3) : 0.0f),
                PI_MUL(2)
            );
            break;
        }
    }
    foc->rotor_exp_rad = exp_rad;
    RESULT_CHECK_HANDLE(trigo_sin_cosf(exp_rad, &foc->park_h.Sin, &foc->park_h.Cos));
    PARK_run(&foc->park_h);
}

static inline void vec_ctrl_pi_id_iq(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    foc->pi_Id_h.reference = 0.0f;
    if (motor->ctrl.ref_sys == MOTOR_CTRL_FOC_OL_IQ)
    {
        // 0.4f
        VAR_CLAMPF_STATIC(foc->pi_Iq_h.reference, motor->speed.ref_rpm, 0.0f, 1.0f);
    }
    else
    {
        foc->pi_Iq_h.reference = foc->pi_omega.out_fix;
    }
    foc->pi_Id_h.feedback = foc->park_h.Ds;
    foc->pi_Iq_h.feedback = foc->park_h.Qs;
    PI_run(&foc->pi_Id_h);

    // Iq 限幅: 電壓圓 sqrt(max^2 - Vd^2)
    float32_t Iq_lim = 0.0f;
    const float32_t diff =
        VAR_SQUARE(foc->pi_Id_h.max) - VAR_SQUARE(foc->pi_Id_h.out_fix);
    if (diff > 0.0f) arm_sqrt_f32(diff, &Iq_lim);
    foc->pi_Iq_h.max =  Iq_lim;
    foc->pi_Iq_h.min = -Iq_lim;
    PI_run(&foc->pi_Iq_h);
}

static inline void vec_ctrl_ipark(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    switch (motor->ctrl.ref_sys)
    {
        case MOTOR_CTRL_FOC_POS:
        case MOTOR_CTRL_FOC_ROT_CMD:
        {
            // 0.2f
            VAR_CLAMPF_STATIC(foc->ipark_h.Vdref, motor->speed.ref_rpm, -1.0f, 1.0f);
            foc->ipark_h.Vqref = 0.0f;
            break;
        }
        case MOTOR_CTRL_FOC_ROT_AUTO:
        {
            // 方向由 ref_rpm 正負決定 (見 park), Vd 取絕對值
            float32_t vd = motor->speed.ref_rpm;
            if (vd < 0.0f) vd = -vd;
            VAR_CLAMPF_STATIC(foc->ipark_h.Vdref, vd, 0.0f, 1.0f);
            foc->ipark_h.Vqref = 0.0f;
            break;
        }
        case MOTOR_CTRL_FOC_OL_VDQ:
        {
            foc->ipark_h.Vdref = 0.0f;
            // 0.15f
            VAR_CLAMPF_STATIC(foc->ipark_h.Vqref, motor->speed.ref_rpm, -1.0f, 1.0f);
            break;
        }
        default:
        {
            foc->ipark_h.Vdref = foc->pi_Id_h.out_fix;
            foc->ipark_h.Vqref = foc->pi_Iq_h.out_fix;
            break;
        }
    }
    foc->ipark_h.Sin = foc->park_h.Sin;
    foc->ipark_h.Cos = foc->park_h.Cos;
    IPARK_run(&foc->ipark_h);

    if (RESULT_CHECK_ERR(trigo_atan(foc->ipark_h.Alpha, foc->ipark_h.Beta, &foc->magn_rad)))
    {
        if (motor->ctrl.ref_sys == MOTOR_CTRL_FOC_SIM) foc->magn_rad = 0.0f;
        else Error_Handler();
    }
}

/**
 * @brief  透過定子電壓方程式與電流回授估算反電動勢 (BEMF) 及轉子電角度
 * @note   需在 vec_ctrl_clarke() 與 vec_ctrl_ipark() 執行後呼叫
 */
static inline void foc_bemf(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    const MotorModelData *model = motor->system.const_h.model;
    // Todo: pwm_cnt_t 為計時器計數週期 (1/170MHz), 非 FOC 控制週期 (1/pwm_it_f), 待確認
    const float32_t dt = motor->system.pwm_cnt_t;

    // 1. 取得標么化 (pu) 轉換基準
    const float32_t Zbase = motor->system.V_base * motor->system.I_base_inv;

    // 2. 取得實體電阻 Rs 與電感 Ls，並轉換為標么值 (pu)
    // 註：依據 motor_foc_pi_init，model->ll 為電感，tau = L/R
    const float32_t Ls_pu = (model->ll / Zbase) / dt; // 包含 1/dt 的離散微分增益
    const float32_t Rs_pu = (model->ll / model->tau) / Zbase;

    // 3. 讀取當下實際電流 (pu) 與控制器輸出的參考電壓 (pu)
    // 註：死區時間與開關壓降會使實際電壓略小於 ipark 輸出，低速時需注意誤差
    const float32_t i_alpha = foc->clarke_h.Alpha;
    const float32_t i_beta  = foc->clarke_h.Beta;
    const float32_t v_alpha = foc->ipark_h.Alpha;
    const float32_t v_beta  = foc->ipark_h.Beta;

    // 4. 計算原始反電動勢 (V_bemf = V_s - R_s * I_s - L_s * dI_s/dt)
    const float32_t di_alpha = i_alpha - foc->bemf.i_alpha_prev;
    const float32_t di_beta  = i_beta  - foc->bemf.i_beta_prev;

    const float32_t e_alpha_raw = v_alpha - (Rs_pu * i_alpha) - (Ls_pu * di_alpha);
    const float32_t e_beta_raw  = v_beta  - (Rs_pu * i_beta)  - (Ls_pu * di_beta);

    // 更新歷史電流
    foc->bemf.i_alpha_prev = i_alpha;
    foc->bemf.i_beta_prev  = i_beta;

    // 5. 一階低通濾波 (LPF) 抑制 dI/dt 帶來的高頻雜訊
    // alpha_lpf = (wc * dt) / (1 + wc * dt)
    // wc 建議設為額定電頻率的 1~2 倍，例如 2*PI*150.0f
    const float32_t wc_dt = foc->bemf.lpf_wc * dt;
    const float32_t lpf_k = wc_dt / (1.0f + wc_dt);

    foc->bemf.alpha += lpf_k * (e_alpha_raw - foc->bemf.alpha);
    foc->bemf.beta  += lpf_k * (e_beta_raw  - foc->bemf.beta);

    // 6. 使用硬體 CORDIC 計算反電動勢向量角度 [0, 2*PI)
    // 依據 park.c：Id = Ia*cos + Ib*sin, Iq = Ib*cos - Ia*sin
    // 當轉子在 theta 時，反電動勢方向與 q 軸同向 (-sin(theta), cos(theta))
    // 因此 atan2(E_beta, E_alpha) = theta + PI/2，需減去 PI/2 還原轉子 d 軸角度
    float32_t raw_angle = 0.0f;
    if (RESULT_CHECK_ERR(trigo_atan(foc->bemf.alpha, foc->bemf.beta, &raw_angle)))
    {
        // 靜止或反電動勢為 0 時維持原角度，避免觸發 Error_Handler
        return;
    }

    // 7. 相位延遲補償 (LPF 會造成 atan(omega_e / wc) 的相位落後)
    float32_t phase_comp = 0.0f;
    // 若已知當前電角速度 omega_e (rad/s)，可開啟以下補償：
    // trigo_atan(foc->bemf.lpf_wc, motor->speed.elec_omega, &phase_comp);

    // 扣除 90 度 (PI/2) 幾何相位差，並加上濾波器延遲補償
    foc->bemf.rad = var_wrap_P(raw_angle - PI_DIV(2) + phase_comp, PI_MUL(2));
}

static inline void vec_ctrl_svgen(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    foc->svgendq_h.Ualpha = foc->ipark_h.Alpha;
    foc->svgendq_h.Ubeta  = foc->ipark_h.Beta;
    SVGEN_run(&foc->svgendq_h);
}

static inline void vec_ctrl_svpwm(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    if (arm_sqrt_f32(
            VAR_SQUARE(foc->svgendq_h.Ualpha) + VAR_SQUARE(foc->svgendq_h.Ubeta),
            &foc->Vref_s) != ARM_MATH_SUCCESS)
    {
        if (motor->ctrl.ref_sys == MOTOR_CTRL_FOC_SIM) foc->Vref_s = 0.0f;
        else Error_Handler();
    }

    const float32_t theta = var_wrap_P(foc->magn_rad, PI_DIV(3));
    // T1: 第一個有源向量導通時間 在該sector內靠近前一個主向量的時間比例(由sin(π/3−θ)決定)
    // T2: 第二個有源向量導通時間 在該sector內靠近下一個主向量的時間比例(由sin(θ)決定)
    float32_t T1, T2;
    RESULT_CHECK_HANDLE(trigo_sin_cosf(PI_DIV(3) - theta, &T1, NULL));
    RESULT_CHECK_HANDLE(trigo_sin_cosf(theta, &T2, NULL));
    T1 *= foc->Vref_s;
    T2 *= foc->Vref_s;

    // 過調變保護 (Overmodulation Protection)
    float32_t sum_T1_T2 = T1 + T2;
    if (sum_T1_T2 > MOTOR_MAX_MODULATION_INDEX)
    {
        // 等比例縮放 T1 與 T2，維持電壓向量的方向，但限制大小
        const float32_t scale = MOTOR_MAX_MODULATION_INDEX * VAR_ONE_DIV(sum_T1_T2);
        sum_T1_T2 = MOTOR_MAX_MODULATION_INDEX;
        T1 *= scale;
        T2 *= scale;
    }

    // T0div2: 零向量時間的一半 將整個零向量時間平均分配到PWM週期的前後兩端 讓波形中心對稱
    const float32_t T0div2  = (1.0f - sum_T1_T2) * 0.5f;
    const float32_t t_T1    = T0div2 + T1;
    const float32_t t_T2    = T0div2 + T2;
    const float32_t t_T1_T2 = T0div2 + T1 + T2;

    // Sector 非 1~6 時維持前值
    float32_t u = foc->final_duty.u_h;
    float32_t v = foc->final_duty.v_h;
    float32_t w = foc->final_duty.w_h;
    switch (foc->svgendq_h.Sector)
    {
        case 1: u = t_T1_T2; v = t_T2;    w = T0div2;  break; // 0°~60°    V1(100) V2(110)
        case 2: u = t_T1;    v = t_T1_T2; w = T0div2;  break; // 60°~120°  V2(110) V3(010)
        case 3: u = T0div2;  v = t_T1_T2; w = t_T2;    break; // 120°~180° V3(010) V4(011)
        case 4: u = T0div2;  v = t_T1;    w = t_T1_T2; break; // 180°~240° V4(011) V5(001)
        case 5: u = t_T2;    v = T0div2;  w = t_T1_T2; break; // 240°~300° V5(001) V6(101)
        case 6: u = t_T1_T2; v = T0div2;  w = t_T1;    break; // 300°~360° V6(101) V1(100)
        default: break;
    }
    foc->final_duty.u_h = u;
    foc->final_duty.v_h = v;
    foc->final_duty.w_h = w;
    foc->final_duty.u_l = 1.0f - u;
    foc->final_duty.v_l = 1.0f - v;
    foc->final_duty.w_l = 1.0f - w;
}

/**
 * @brief Id / Iq 監測記錄 (降採樣 MOTOR_IDQ_REC_DIV, 環形緩衝 MOTOR_IDQ_REC_LEN)
 */
static inline void foc_idq_record(MotorParam *motor)
{
    MotorHistoryArray *h = &motor->history;
    if (h->idq_hold) return;
    if (++h->idq_div_cnt < MOTOR_IDQ_REC_DIV) return;
    h->idq_div_cnt = 0;

    const MotorFOCParam *foc = &motor->foc;
    uint16_t i = h->idq_head;
    h->id_fbk[i] = foc->pi_Id_h.feedback;
    h->iq_fbk[i] = foc->pi_Iq_h.feedback;
    h->iq_ref[i] = foc->pi_Iq_h.reference;
    if (++i >= MOTOR_IDQ_REC_LEN) i = 0;
    h->idq_head = i;
}

void motor_foc_run(MotorParam *motor)
{
    RESULT_CHECK_RET_VOID(vec_ctrl_angle_upd(motor));
    if (motor->foc.start_tick > 0)
    {
        // Todo FOC初始角度測試 先用簡單的120度控制等效於60度換相 讓馬達轉起來再說
        if (--motor->foc.start_tick == 0)
            motor_switch_ctrl_system(motor, motor->ctrl.ref_user);
        return;
    }
    vec_ctrl_clarke(motor);
    vec_ctrl_park(motor);
    vec_ctrl_pi_id_iq(motor);
    vec_ctrl_ipark(motor);
    vec_ctrl_svgen(motor);
    vec_ctrl_svpwm(motor);
    foc_idq_record(motor);
    // float32_t scale = 4095.0f / (2.0f * VAR_ONE_DIV(SQRT3));
    // float32_t dac_id = motor->foc.pi_Id_h.feedback * scale + 2048.0f;
    // float32_t dac_iq = motor->foc.pi_Iq_h.feedback * scale + 2048.0f;
    // VAR_CLAMPF(dac_id, 0.0f, 4095.0f);
    // VAR_CLAMPF(dac_iq, 0.0f, 4095.0f);
    // HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, (uint32_t)dac_id); // PA4 輸出 Id
    // HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R, (uint32_t)dac_iq); // PA5
}

void motor_foc_load(MotorParam *motor)
{
    motor->final_duty = motor->foc.final_duty;
    motor_timer_load(motor);
}

void motor_foc_stop_cbi(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    foc->rad_itpl = 0.0f;
    foc->rad_acc  = 0.0f;
    PID_reset(&foc->pi_omega);
    PID_reset(&foc->pi_Id_h);
    PID_reset(&foc->pi_Iq_h);
}

#endif
