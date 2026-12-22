#include "HY_MOD/motor/ctrl.h"
#ifdef HY_MOD_STM32_MOTOR

#include "HY_MOD/main/variable_cal.h"
#include "HY_MOD/motor/main.h"
#include "HY_MOD/motor/rotor.h"
#include "HY_MOD/motor/math/trigonometric.h"
#include "main/_main.h"

/**
 * @brief 重置 FOC 動態狀態 (不動常數與增益)
 *        - 角度內插 rad_itpl / rad_acc
 *        - 速度環 / Id / Iq 電流環 PI (含積分項)
 *        - BEMF 估測 (下次執行只記錄電流, 不做微分)
 * @note  停機保護 (motor_hall_overflow_cb) 與 FOC_I_F_ACCE 切換時呼叫
 */
void motor_foc_reset(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    foc->rad_itpl = 0.0f;
    foc->rad_acc  = 0.0f;
    PID_reset(&foc->pi_omega);
    PID_reset(&foc->pi_Id_h);
    PID_reset(&foc->pi_Iq_h);

    MotorBemfParam *bemf = &foc->bemf;
    bemf->alpha     = 0.0f;
    bemf->beta      = 0.0f;
    bemf->omega_est = 0.0f;
    bemf->inited    = 0;
}

/**
 * @brief FOC 初始化: PI 增益 → V_base → BEMF 常數 (依此順序), 最後重置動態狀態
 */
void motor_foc_init(MotorParam *motor)
{
    MotorSystemParam *sys = &motor->system;
    const MotorModelData *model = sys->const_h.model;
    MotorFOCParam *foc = &motor->foc;

    /* ---- 速度環 PI ---- */
    foc->pi_omega.Kp  = model->foc_spd_Kp;
    foc->pi_omega.Ki  = model->foc_spd_Ki;
    foc->pi_omega.max =  1.0f;
    foc->pi_omega.min = -1.0f;

    /* ---- 電流環 PI (Id / Iq 共用同一組增益) ---- */
    const float32_t bw = sys->pwm_it_f / MOTOR_I_BW_INDEX * PI_MUL(2);
    sys->V_base = sys->V_bus / SQRT3;

    const float32_t cur_Kp = model->ll * bw / sys->V_base;
    // 舊版: pwm_cnt_t 為計時器計數週期 (1/170MHz), 非控制週期 → Ki ≈ 2.4e-6, 積分幾乎無作用
    // const float32_t cur_Ki = 1.0f / model->tau * sys->pwm_cnt_t;
    // PI_run 為串聯式 (I += Ki * Kp * err), Ki = Ts / Ti = pwm_it_t / tau (零點抵消 R/L 極點)
    // 例: 50us / 2.5ms = 0.02
    const float32_t cur_Ki = 1.0f / model->tau * sys->pwm_it_t;
    foc->pi_Id_h.Kp  = cur_Kp;
    foc->pi_Id_h.Ki  = cur_Ki;
    foc->pi_Id_h.max =  MOTOR_MAX_MODULATION_INDEX;
    foc->pi_Id_h.min = -MOTOR_MAX_MODULATION_INDEX;
    foc->pi_Iq_h.Kp  = cur_Kp;
    foc->pi_Iq_h.Ki  = cur_Ki;

    /* ---- BEMF 常數 (需 V_base) ---- */
    sys->Z_base        = sys->V_base * sys->I_base_inv;
    sys->omega_to_elec = model->gear * ((float32_t)model->pole / 2.0f);
    sys->bemf_Rs_pu    = model->rl / sys->Z_base;
    sys->bemf_Ls_dt_pu = model->ll / sys->Z_base / sys->pwm_it_t;
    // 與 ADC IIR 相同形式: k = 1 - exp(-wc * dt)
    const float32_t wc = foc->bemf.lpf_wc;
    sys->bemf_lpf_k = (wc > 0.0f) ? 1.0f - expf(-wc * sys->pwm_it_t) : 1.0f;

    motor_foc_reset(motor);
}

void motor_foc_stop_cbi(MotorParam *motor)
{
    motor_foc_reset(motor);
}

inline void motor_foc_hall_event_cbi(MotorParam *motor)
{
    motor->foc.rad_acc = 0.0f;
}

void motor_foc_load(MotorParam *motor)
{
    motor->final_duty = motor->foc.final_duty;
    motor_timer_load(motor);
}

/**
 * @brief 轉子電角度 (由 MotorSensorMode 提供)
 *        SIM_AUTO / SIM_MANUAL: curr * 60度 + sim_rad (精確模擬角度)
 *        其餘: curr * 60度 (霍爾 / 模擬霍爾 / 無感測扇區), 霍爾類於 vec_ctrl_park 再加插值
 */
static inline Result vec_ctrl_angle_upd(MotorParam *motor)
{
    const MotorSensorMode mode = motor->rotor.mode;
    if ((mode == MOTOR_SENSOR_SIM_AUTO) || (mode == MOTOR_SENSOR_SIM_MANUAL))
    {
        uint32_t v = motor->rotor.curr;
        if (v > 5) v = 0;
        motor->foc.rotor_rad = (float32_t)v * PI_DIV(3) + motor->rotor.sim_rad;
        return RESULT_OK(motor);
    }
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
    // 舊版: 只用 U/V 兩相 (假設 iu+iv+iw=0), 三相共同偏移會進入 αβ
    // CLARKE_run_ideal(clarke);
    // 使用三相電流: 共模 (零序) 量測誤差自動消去
    CLARKE_run_nideal(clarke);
}

/**
 * @brief 補霍爾解析度: 扇區角度 + 角度內插 (僅 HALL_EXTI / HALL_PWM_T / SIM_AUTO_HALL / LESS_TEST)
 *        rad_itpl = 每 PWM tick 電角度增量 = fbk_omega * 極對數 * 齒輪比 * pwm_it_t
 *        rad_acc  += rad_itpl, 限制 ±60 度, 霍爾事件 (motor_foc_hall_event_cbi) 歸零
 *        正轉進入點為磁區下邊界; 反轉進入點為磁區上邊界, 需再 +60°
 *        hall_angle_comp 為實際霍爾的正轉補償角; SIM_AUTO_HALL 的模擬霍爾邊界即扇區邊界, 不補償,
 *        並記錄內插角度與模擬轉子真實角度的誤差 rad_itpl_err
 * @return 轉子 d 軸電角 [0, 2π)
 */
static inline float32_t vec_ctrl_hall_itpl(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    const MotorSystemParam *sys = &motor->system;
    const bool sim = (motor->rotor.mode == MOTOR_SENSOR_SIM_AUTO_HALL);

    foc->rad_itpl = motor->speed.fbk_omega * sys->omega_to_elec * sys->pwm_it_t;
    foc->rad_acc += foc->rad_itpl;
    VAR_CLAMPF(foc->rad_acc, -PI_DIV(3), PI_DIV(3));

    const float32_t rad = var_wrap_P(
        foc->rotor_rad + foc->rad_acc +
        (sim ? 0.0f : sys->const_h.model->hall_angle_comp) +
        ((foc->rad_itpl < 0.0f) ? PI_DIV(3) : 0.0f),
        PI_MUL(2)
    );
    if (sim)
    {
        uint32_t v = motor->rotor.curr;
        if (v > 5) v = 0;
        const float32_t real = (float32_t)v * PI_DIV(3) + motor->rotor.sim_rad;
        foc->rad_itpl_err = var_wrap_PN(rad - real, PI_MUL(2));
    }
    return rad;
}

static inline void vec_ctrl_park(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;

    // 轉子位置一律由 MotorSensorMode 提供 (ROT_CMD / ROT_AUTO / HALL_TEST / OL_VDQ 不再自行推進角度)
    float32_t exp_rad;
    if (motor->ctrl.ref_sys == MOTOR_CTRL_FOC_POS)
    {
        // 轉子定位: 固定 0 度, 忽略位置
        exp_rad = 0.0f;
    }
    else
    {
        switch (motor->rotor.mode)
        {
            case MOTOR_SENSOR_HALL_EXTI:
            case MOTOR_SENSOR_HALL_PWM_T:
            case MOTOR_SENSOR_SIM_AUTO_HALL:
            case MOTOR_SENSOR_HALL_LESS_TEST:
            {
                // 霍爾扇區 + 插值補解析度 (LESS_TEST 以霍爾運轉, 無感測角度僅計算比較)
                exp_rad = vec_ctrl_hall_itpl(motor);
                break;
            }
            default:
            {
                // SIM_AUTO / SIM_MANUAL: 模擬轉子精確角度
                // LESS: 無感測扇區角度 (不插值)
                exp_rad = var_wrap_P(foc->rotor_rad, PI_MUL(2));
                break;
            }
        }
    }
    foc->d_rad = exp_rad;
    // q 軸 = d 軸 + 90° (d_rad 已在 [0, 2π))
    float32_t q_rad = exp_rad + PI_DIV(2);
    if (q_rad >= PI_MUL(2)) q_rad -= PI_MUL(2);
    foc->q_rad = q_rad;
    RESULT_CHECK_HANDLE(trigo_sin_cosf(exp_rad, &foc->dq_sc.Sin, &foc->dq_sc.Cos));
    if (motor->ctrl.ref_sys == MOTOR_CTRL_FOC_SIM)
    {
        // 忽略 ADC: 不做 Park, 電流回授為 0
        foc->i_dq.D = 0.0f;
        foc->i_dq.Q = 0.0f;
        return;
    }
    PARK_run(&foc->clarke_h.ab, &foc->dq_sc, &foc->i_dq);
}

/**
 * @brief  透過定子電壓方程式與電流回授估算反電動勢 (BEMF) 及轉子電角度
 * @note   需在 vec_ctrl_clarke() / vec_ctrl_park() 之後、vec_ctrl_ipark() 之前呼叫:
 *         本次 ADC 電流是上一週期輸出電壓作用的結果, v_ab 此時仍為上一週期命令
 */
static inline void vec_ctrl_bemf(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    MotorBemfParam *bemf = &foc->bemf;
    const MotorSystemParam *sys = &motor->system;

    // 1. 讀取當下實際電流 (pu) 與上一週期輸出電壓命令 (pu)
    // 註：死區時間與開關壓降會使實際電壓略小於 ipark 輸出，低速時需注意誤差
    const float32_t i_alpha = foc->clarke_h.Alpha;
    const float32_t i_beta  = foc->clarke_h.Beta;
    const float32_t v_alpha = foc->v_ab.Alpha;
    const float32_t v_beta  = foc->v_ab.Beta;

    // 重置後第一次: 只記錄電流, 避免 di/dt 突波
    if (!bemf->inited)
    {
        bemf->i_alpha_prev = i_alpha;
        bemf->i_beta_prev  = i_beta;
        bemf->inited = 1;
        return;
    }

    // 2. 計算原始反電動勢 (e = v - Rs * i - Ls * di/dt)
    const float32_t di_alpha = i_alpha - bemf->i_alpha_prev;
    const float32_t di_beta  = i_beta  - bemf->i_beta_prev;
    bemf->i_alpha_prev = i_alpha;
    bemf->i_beta_prev  = i_beta;

    bemf->alpha_raw = v_alpha - (sys->bemf_Rs_pu * i_alpha) - (sys->bemf_Ls_dt_pu * di_alpha);
    bemf->beta_raw  = v_beta  - (sys->bemf_Rs_pu * i_beta)  - (sys->bemf_Ls_dt_pu * di_beta);

    // 3. 一階低通濾波 (LPF) 抑制 di/dt 帶來的高頻雜訊
    bemf->alpha += sys->bemf_lpf_k * (bemf->alpha_raw - bemf->alpha);
    bemf->beta  += sys->bemf_lpf_k * (bemf->beta_raw  - bemf->beta);
    arm_sqrt_f32(VAR_SQUARE(bemf->alpha) + VAR_SQUARE(bemf->beta), &bemf->mag);

    // 4. 使用硬體 CORDIC 計算反電動勢向量角度 [0, 2*PI)
    float32_t raw_angle = 0.0f;
    if (RESULT_CHECK_ERR(trigo_atan(bemf->alpha, bemf->beta, &raw_angle)))
    {
        // 靜止或反電動勢為 0 時維持原角度，避免觸發 Error_Handler
        return;
    }

    // 5. 由 BEMF 向量角度變化估測電角速度 (不依賴霍爾): ωe = Δθ / pwm_it_t, 與 BEMF 同 LPF 濾波
    //    幾何相位差 (±PI/2) 為常數, 不影響 Δθ; 第一次只記錄角度
    if (bemf->inited < 2)
    {
        bemf->inited = 2;
    }
    else
    {
        const float32_t omega_raw =
            var_wrap_PN(raw_angle - bemf->raw_prev, PI_MUL(2)) / sys->pwm_it_t;
        bemf->omega_est += sys->bemf_lpf_k * (omega_raw - bemf->omega_est);
    }
    bemf->raw_prev = raw_angle;

    // 6. 電角速度決定方向與 LPF 相位落後補償
    //    LESS_TEST: 用估測的 omega_est (驗證無感測角度); 其餘: 由霍爾轉速換算
    const bool less_test = (motor->rotor.mode == MOTOR_SENSOR_HALL_LESS_TEST);
    bemf->omega_e = less_test ? bemf->omega_est
                              : motor->speed.fbk_omega * sys->omega_to_elec;
    const float32_t dir = (bemf->omega_e >= 0.0f) ? 1.0f : -1.0f;
    float32_t lag = 0.0f;
    if ((bemf->lpf_wc > 0.0f) && (bemf->omega_e != 0.0f))
    {
        // atan(|ωe| / wc), x = wc > 0 故結果落在 [0, PI/2)
        if (RESULT_CHECK_ERR(trigo_atan(bemf->lpf_wc, var_fabsf(bemf->omega_e), &lag)))
            lag = 0.0f;
    }
    bemf->phase_comp = dir * lag;

    // 7. 依據 park.c：Id = Ia*cos + Ib*sin, Iq = Ib*cos - Ia*sin
    // e = ωe * ψ * (-sinθ, cosθ): 正轉時 atan2(Eβ, Eα) = θ + PI/2, 反轉時 = θ - PI/2
    // 扣除 ±PI/2 幾何相位差，並加上濾波器延遲補償
    bemf->rad = var_wrap_P(raw_angle - dir * PI_DIV(2) + bemf->phase_comp, PI_MUL(2));
    bemf->rad_err = var_wrap_PN(bemf->rad - foc->d_rad, PI_MUL(2));

    // 8. LESS_TEST: 統計估測角度與霍爾角度的誤差 (平均 / 峰值)
    if (less_test)
    {
        bemf->rad_err_avg += MOTOR_BEMF_ERR_AVG_K * (bemf->rad_err - bemf->rad_err_avg);
        const float32_t abs_err = var_fabsf(bemf->rad_err);
        if (abs_err > bemf->rad_err_max) bemf->rad_err_max = abs_err;
    }
}

/**
 * @brief FOC 速度環 (僅 MOTOR_ROTATE_NORMAL, 每 MOTOR_SPD_LOOP_DIV 次 ticks_tim 執行一次)
 *        輸出 pi_omega.out_fix 為 Iq 命令 (vec_ctrl_pi_id_iq 使用)
 */
static inline void vec_ctrl_spd_loop(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    if (motor->rotate.ref_sys != MOTOR_ROTATE_NORMAL) return;
    if (foc->ticks_tim % MOTOR_SPD_LOOP_DIV != 0) return;

    foc->pi_omega.reference = motor->speed.ref_omega;
    foc->pi_omega.feedback  = motor->speed.fbk_omega;
    PI_run(&foc->pi_omega);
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
    foc->pi_Id_h.feedback = foc->i_dq.D;
    foc->pi_Iq_h.feedback = foc->i_dq.Q;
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
        case MOTOR_CTRL_FOC_ROT_AUTO:
        case MOTOR_CTRL_FOC_HALL_TEST:
        {
            // d 軸定位 / 拖動: 固定電壓, 旋轉方向由感測模式決定
            foc->v_dq.D = MOTOR_FOC_VDQ_VOLTAGE;
            foc->v_dq.Q = 0.0f;
            break;
        }
        case MOTOR_CTRL_FOC_SIM:
        case MOTOR_CTRL_FOC_OL_VDQ:
        {
            // q 軸開環: 固定電壓, 正負依 ref_rpm 方向 (超前旋轉方向 90 度)
            foc->v_dq.D = 0.0f;
            foc->v_dq.Q = (motor->speed.ref_rpm >= 0.0f) ?
                MOTOR_FOC_VDQ_VOLTAGE : -MOTOR_FOC_VDQ_VOLTAGE;
            break;
        }
        default:
        {
            foc->v_dq.D = foc->pi_Id_h.out_fix;
            foc->v_dq.Q = foc->pi_Iq_h.out_fix;
            break;
        }
    }
    IPARK_run(&foc->v_dq, &foc->dq_sc, &foc->v_ab);
}

// [imax][imin]: U>..>W:1  V>..>W:2  V>..>U:3  W>..>U:4  W>..>V:5  U>..>V:6
static const uint8_t sector_lut[3][3] = {
    {0, 6, 1},
    {3, 0, 2},
    {4, 5, 0},
};
/**
 * @brief SVPWM: min–max 零序注入
 * @note  輸入 Vα/Vβ 為 pu (基準 V_base = Vbus/√3), 輸出 duty = 1/2 + (Vx + Voff) / Vbus
 *        (max - min)/√3 即七段式的 T1 + T2, 超過 MOTOR_MAX_MODULATION_INDEX 時等比例縮放 (維持方向)
 */
static inline void vec_ctrl_svpwm_minmax(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    const float32_t a = foc->v_ab.Alpha;
    const float32_t b = foc->v_ab.Beta;
    // Vref_s 僅供監測 (過調變縮放前)
    arm_sqrt_f32(VAR_SQUARE(a) + VAR_SQUARE(b), &foc->Vref_s);
    // 反 Clarke
    const float32_t va = a;
    const float32_t vb = -0.5f * a + (SQRT3 * 0.5f) * b;
    const float32_t vc = -0.5f * a - (SQRT3 * 0.5f) * b;

    // 最大 / 最小相 (0:U 1:V 2:W)
    float32_t vmax = va, vmin = va;
    uint8_t imax = 0, imin = 0;
    if (vb > vmax) { vmax = vb; imax = 1; }
    if (vb < vmin) { vmin = vb; imin = 1; }
    if (vc > vmax) { vmax = vc; imax = 2; }
    if (vc < vmin) { vmin = vc; imin = 2; }

    // Sector 僅供監測 (與 svgendq.c 定義相同, 0° 起逆時針 1~6)
    foc->sector = sector_lut[imax][imin];

    // pu -> duty 比例 (Vx * V_base / Vbus = Vx / √3)
    float32_t k = VAR_ONE_DIV(SQRT3);
    // 過調變保護: 等效 T1 + T2 = (max - min) / √3
    const float32_t span = (vmax - vmin) * k;
    if (span > MOTOR_MAX_MODULATION_INDEX)
        k *= MOTOR_MAX_MODULATION_INDEX * VAR_ONE_DIV(span);

    // 零序注入: 使三相中心對齊 (等同 T0 = T7)
    const float32_t voff = -0.5f * (vmax + vmin);
    const float32_t u = 0.5f + (va + voff) * k;
    const float32_t v = 0.5f + (vb + voff) * k;
    const float32_t w = 0.5f + (vc + voff) * k;

    foc->final_duty.u_h = u;
    foc->final_duty.v_h = v;
    foc->final_duty.w_h = w;
    foc->final_duty.u_l = 1.0f - u;
    foc->final_duty.v_l = 1.0f - v;
    foc->final_duty.w_l = 1.0f - w;
}

/**
 * @brief SVPWM: 扇區 + T1/T2 七段式 (原寫法)
 * @note  扇區判斷 (svgen) 與電壓角只有此法需要, 故在此以區域變數計算
 */
static inline void vec_ctrl_svpwm_sector(MotorParam *motor)
{
    MotorFOCParam *foc = &motor->foc;
    SVGENDQ svgq = {
        .Ualpha = foc->v_ab.Alpha,
        .Ubeta  = foc->v_ab.Beta,
    };
    SVGEN_run(&svgq);
    foc->sector = svgq.Sector;

    arm_sqrt_f32(VAR_SQUARE(svgq.Ualpha) + VAR_SQUARE(svgq.Ubeta), &foc->Vref_s);

    // 電壓向量角 (原 magn_rad, 僅此法需要)
    // 零向量 (Vα=Vβ=0): 無角度, 直接輸出 50% (原為 atan 失敗 -> Error_Handler)
    float32_t v_rad;
    if (RESULT_CHECK_ERR(trigo_atan(svgq.Ualpha, svgq.Ubeta, &v_rad)))
    {
        foc->final_duty = (MotorPhaseDuty){
            .u_h = 0.5f, .v_h = 0.5f, .w_h = 0.5f,
            .u_l = 0.5f, .v_l = 0.5f, .w_l = 0.5f,
        };
        return;
    }

    const float32_t theta = var_wrap_P(v_rad, PI_DIV(3));
    // T1: 第一個有源向量導通時間 在該sector內靠近前一個主向量的時間比例(由sin(π/3−θ)決定)
    // T2: 第二個有源向量導通時間 在該sector內靠近下一個主向量的時間比例(由sin(θ)決定)
    // 舊版: 兩次 CORDIC
    // RESULT_CHECK_HANDLE(trigo_sin_cosf(PI_DIV(3) - theta, &T1, NULL));
    // RESULT_CHECK_HANDLE(trigo_sin_cosf(theta, &T2, NULL));
    // 一次 CORDIC: sin(60°-θ) = sin60°·cosθ - cos60°·sinθ
    float32_t sin_t, cos_t;
    RESULT_CHECK_HANDLE(trigo_sin_cosf(theta, &sin_t, &cos_t));
    float32_t T1 = foc->Vref_s * ((SQRT3 * 0.5f) * cos_t - 0.5f * sin_t);
    float32_t T2 = foc->Vref_s * sin_t;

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
    switch (svgq.Sector)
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
    motor->foc.ticks_tim++;
    RESULT_CHECK_RET_VOID(vec_ctrl_angle_upd(motor));
    if (motor->ctrl.ref_sys == MOTOR_CTRL_FOC_SIM)
    {
        // 模擬: 忽略 ADC, 不跑 BEMF / 速度環 / 電流環, Vq 開環 (見 ipark)
        vec_ctrl_park(motor);
        vec_ctrl_ipark(motor);
    }
    else
    {
        vec_ctrl_clarke(motor);
        vec_ctrl_park(motor);
        vec_ctrl_bemf(motor);
        vec_ctrl_spd_loop(motor);
        vec_ctrl_pi_id_iq(motor);
        vec_ctrl_ipark(motor);
    }
#if MOTOR_SVPWM_MINMAX
    vec_ctrl_svpwm_minmax(motor);
#else
    vec_ctrl_svpwm_sector(motor);
#endif
    foc_idq_record(motor);
}

#endif
