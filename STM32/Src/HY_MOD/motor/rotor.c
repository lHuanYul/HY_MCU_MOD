#include "HY_MOD/motor/rotor.h"
#ifdef HY_MOD_STM32_MOTOR

#include "HY_MOD/motor/ctrl.h"

/* ---------- Tools ---------- */

// 霍爾捕獲通道的 CCxIE 位元 (TIM_CHANNEL_1/2/3/4 = 0x0/0x4/0x8/0xC)
#define HALL_CCIE(motor) (TIM_DIER_CC1IE << ((motor)->system.const_h.Hall_tim_val_ch >> 2))

static void motor_rotor_hall_enable(MotorParam *motor)
{
    TIM_TypeDef *hall = motor->system.const_h.Hall_htimx->Instance;
    // 關閉中斷
    FLAGS_CLR(hall->DIER, TIM_DIER_TIE);
    // 恢復捕獲中斷 (SIM 模式會關閉)
    FLAGS_SET(hall->DIER, HALL_CCIE(motor));

    // 開啟 XOR 組合輸入
    FLAGS_SET(hall->CR2, TIM_CR2_TI1S);
    // 設定 Slave 模式：TS = 100b (TI1F_ED), SMS = 100b (Reset Mode)
    FLAGS_FULLSET(hall->SMCR,
        TIM_SMCR_SMS | TIM_SMCR_TS, TIM_SMCR_SMS_2 | TIM_SMCR_TS_2);

    // 清除旗標
    FLAGS_CLR(hall->SR, TIM_SR_TIF);
    // 重新啟用中斷
    FLAGS_SET(hall->DIER, TIM_DIER_TIE);
    // 確保 Timer 運作
    FLAGS_SET(hall->CR1, TIM_CR1_CEN);
}

/**
 * @brief 關閉霍爾計時器的觸發 / 捕獲中斷 (SIM / LESS 模式)
 *        改由程式於每次換相直接執行霍爾事件 (soft_hall_event):
 *        計時器持續計數, 換相時讀 CNT 作為換相間隔後歸零 (取代硬體捕獲 CCR);
 *        溢位中斷 (停轉保護) 保留
 */
static void motor_rotor_hall_disable(MotorParam *motor)
{
    TIM_TypeDef *hall = motor->system.const_h.Hall_htimx->Instance;
    // 關閉觸發 / 捕獲中斷
    FLAGS_CLR(hall->DIER, TIM_DIER_TIE | HALL_CCIE(motor));
    // 解除 Slave Mode 與觸發源選擇, 關閉 XOR 組合輸入 (實際 Hall 邊緣不再重置計數)
    FLAGS_CLR(hall->SMCR, TIM_SMCR_SMS | TIM_SMCR_TS);
    FLAGS_CLR(hall->CR2, TIM_CR2_TI1S);
    // 清除旗標
    FLAGS_CLR(hall->SR, TIM_SR_TIF | (TIM_SR_CC1IF << (motor->system.const_h.Hall_tim_val_ch >> 2)));
    hall->CNT = 0;
    // 確保 Timer 運作
    FLAGS_SET(hall->CR1, TIM_CR1_CEN);
}

void motor_set_rotor_mode(MotorParam *motor, MotorSensorMode mode)
{
    volatile MotorSensorMode *m = &motor->rotor.mode;
    if ((*m) == mode) return;
    if (mode == MOTOR_SENSOR_UNINIT) return;
    // 霍爾邊界校正的上次 Hall 讀值作廢 (切換後第一次讀值只作為起點)
    motor_rotor_hall_test_reset(motor);
    // 切換後計時器重新計數, 第一個換相間隔不完整, 不納入轉速回授
    motor->rotor.spd_skip = 1;
    switch (mode)
    {
        case MOTOR_SENSOR_SIM_AUTO:
        case MOTOR_SENSOR_SIM_MANUAL:
        case MOTOR_SENSOR_SIM_AUTO_HALL:
        {
            motor->rotor.sim_rad   = 0.0f;
            if (motor->rotor.curr > 5) motor->rotor.curr = 0;
            motor_rotor_hall_disable(motor);
            break;
        }
        case MOTOR_SENSOR_LESS_VOLTAGE:
        case MOTOR_SENSOR_LESS_CURRENT:
        {
            motor_rotor_hall_disable(motor);
            break;
        }
        case MOTOR_SENSOR_HALL_EXTI:
        case MOTOR_SENSOR_HALL_PWM_T:
        case MOTOR_SENSOR_HALL_LESS_TEST:
        {
            motor_rotor_hall_enable(motor);
            break;
        }
        default: break;
    }
    (*m) = mode;
}

static const uint8_t angle_hall_to_pu[8] = {MOTOR_HALL_OF, 4, 2, 3, 0, 5, 1, MOTOR_HALL_OF};
uint8_t motor_rotor_hall_get(MotorParam *motor)
{
    const MotorConst *const_h = &motor->system.const_h;
    uint8_t hall =
          (GPIO_READ_R(const_h->Hall_a.gpio) ? 4U : 0U)
        | (GPIO_READ_R(const_h->Hall_b.gpio) ? 2U : 0U)
        | (GPIO_READ_R(const_h->Hall_c.gpio) ? 1U : 0U);
    hall = angle_hall_to_pu[hall];
    return hall;
}

inline void motor_rotor_set_overflow(MotorParam *motor, uint32_t of)
{
    motor->rotor.tim_ar = of;
    __HAL_TIM_SET_AUTORELOAD(motor->system.const_h.Hall_htimx, of);
}

inline bool motor_rotor_is_sim(const MotorParam *motor)
{
    return (motor->rotor.mode == MOTOR_SENSOR_SIM_AUTO) ||
           (motor->rotor.mode == MOTOR_SENSOR_SIM_MANUAL) ||
           (motor->rotor.mode == MOTOR_SENSOR_SIM_AUTO_HALL);
}

/* ---------- Proccess ---------- */

/**
 * @brief 換相
 * @return 1: 已換相, 0: 無效 (MOTOR_HALL_OF) 或同扇區
 */
static bool phase_update(MotorParam *motor, uint8_t phase)
{
    if (phase == MOTOR_HALL_OF) return 0;
    MotorRotorParam *r = &motor->rotor;
    if (phase == r->curr) return 0;
    r->prev = r->curr;
    r->curr = phase;
    r->ticks_since_comm = 0;
    return 1;
}

#define SECTOR_STEP_JUMP 7
/**
 * @brief 扇區跳變方向
 * @return +1: 正轉 (+60 度), -1: 反轉 (-60 度), 0: 同扇區, SECTOR_STEP_JUMP: 跳格 / 無效
 */
static inline int8_t sector_step_dir(uint32_t prev, uint32_t now)
{
    if ((prev > 5) || (now > 5)) return SECTOR_STEP_JUMP;
    if (now == prev) return 0;
    if (now == ((prev + 1) % 6)) return 1;
    if (now == ((prev + 5) % 6)) return -1;
    return SECTOR_STEP_JUMP;
}

/**
 * @brief 轉速回授 (共用): 一階 IIR 低通 fbk += alpha * (raw - fbk)
 *        取樣間隔不固定 (霍爾換相 / PWM tick), alpha 依本次取樣間隔計算:
 *        alpha = dt / (tau + dt), tau = 1 / (2π·MOTOR_SPD_IIR_FC) (motor_init 計算, <= 0 不濾波)
 * @param omega_raw 本次量測的輸出軸角速度 (rad/s)
 * @param dt        本次量測涵蓋的時間 (s)
 */
static void speed_fbk_iir(MotorParam *motor, float32_t omega_raw, float32_t dt)
{
    MotorSpeedParam *s = &motor->speed;
    const float32_t tau = motor->system.spd_iir_tau;
    const float32_t alpha = (tau > 0.0f) ? (dt / (tau + dt)) : 1.0f;
    s->fbk_omega += alpha * (omega_raw - s->fbk_omega);
    s->fbk_rpm    = s->fbk_omega * OMEGA_TO_RPM;
}

/**
 * @brief 由換相間隔計算轉速 (實際霍爾捕獲 / 程式霍爾事件)
 *        只有相鄰扇區的跳變 (±60 度) 納入回授; 同扇區 / 跳格視為雜訊, 不更新
 * @param time 換相間隔 (霍爾計時器計數)
 */
static void speed_hall_interval_upd(MotorParam *motor, uint32_t time)
{
    MotorRotorParam *r = &motor->rotor;
    float32_t sign;
    const int8_t dir = sector_step_dir(r->prev, r->curr);
    if (dir == 0) return;
    if (dir == 1)
    {
        sign = 1.0f;
    }
    else if (dir == -1)
    {
        sign = -1.0f;
    }
    else
    {
        r->right = 0;
        r->wrong++;
        if (r->wrong >= 253) r->wrong = 3;
        return;
    }
    r->wrong = 0;
    r->right++;
    // 停轉 / 切換模式後的第一個間隔不完整 (計時器自溢位或切換時起算), 只用於確認方向
    if (r->spd_skip)
    {
        r->spd_skip = 0;
        return;
    }
    if (time == 0) return;
    const float32_t time_f = (float32_t)time;
    speed_fbk_iir(motor,
        sign * motor->system.omega_fbk / time_f,
        time_f * motor->system.hall_period);
}

/**
 * @brief 霍爾事件 (硬體霍爾 / 程式霍爾共用核心)
 *        換相 → 轉速 (換相間隔) → FOC 插值歸零; 未換相 (無效 / 同扇區雜訊) 不處理
 * @param phase 新的轉子位置 (標么整數 0~5)
 * @param time  換相間隔 (霍爾計時器計數)
 */
static void hall_event(MotorParam *motor, uint8_t phase, uint32_t time)
{
    if (!phase_update(motor, phase)) return;
    // SIM_AUTO 的轉速依模擬轉子角度直接計算 (見 motor_rotor_pwm_cbi), 不經換相間隔估測
    if (motor->rotor.mode != MOTOR_SENSOR_SIM_AUTO)
        speed_hall_interval_upd(motor, time);
    motor_foc_hall_event_cbi(motor);
}

/**
 * @brief 硬體霍爾事件 (HALL_EXTI 捕獲中斷 / HALL_PWM_T 的 PWM 週期取樣)
 *        換相間隔 = CCR (Hall 邊緣時硬體鎖存, slave reset 同時將 CNT 歸零)
 */
static void hardware_hall_event(MotorParam *motor)
{
    hall_event(motor, motor_rotor_hall_get(motor), *(motor->system.Hall_Addr_CCR));
}

/**
 * @brief 程式霍爾事件 (SIM / LESS 模式, 霍爾計時器捕獲中斷已關閉)
 *        換相間隔 = 霍爾計時器 CNT, 讀取後歸零 (取代硬體 CCR 鎖存與 slave reset)
 * @param phase 新的轉子位置 (標么整數 0~5)
 */
static void soft_hall_event(MotorParam *motor, uint8_t phase)
{
    TIM_TypeDef *hall = motor->system.const_h.Hall_htimx->Instance;
    uint32_t time = hall->CNT;
    hall->CNT = 0;
    hall_event(motor, phase, time);
}

void motor_rotor_sim_step(MotorParam *motor, int8_t dir)
{
    if (!motor_rotor_is_sim(motor)) return;
    const uint32_t c = (motor->rotor.curr > 5) ? 0U : motor->rotor.curr;
    const uint8_t next = (uint8_t)((dir >= 0) ? ((c + 1U) % 6U) : ((c + 5U) % 6U));
    // 程式直接執行霍爾事件 (取代硬體捕獲中斷): 轉子扇區 curr 前進 / 後退一格
    soft_hall_event(motor, next);
}

/**
 * @brief SIM_AUTO / SIM_AUTO_HALL: 依 ref_rpm 推進模擬轉子電角度, 每跨過 60 度推進一次轉子扇區 (curr)
 *        每 PWM tick 電角度增量 = ref_omega (rad/s, 機械) * 極對數 * 齒輪比 * pwm_it_t
 * @return 模擬轉子本 tick 實際電角度變化 (rad, [-π, π))
 */
static float32_t sim_auto_upd(MotorParam *motor)
{
    MotorRotorParam *r = &motor->rotor;
    const MotorSystemParam *sys = &motor->system;
    const float32_t rad_prev = (float32_t)r->curr * PI_DIV(3) + r->sim_rad;
    r->sim_rad += motor->speed.ref_omega * sys->omega_to_elec * sys->pwm_it_t;
    if (r->sim_rad >= PI_DIV(3))
    {
        r->sim_rad -= PI_DIV(3);
        motor_rotor_sim_step(motor, 1);
    }
    else if (r->sim_rad < 0.0f)
    {
        r->sim_rad += PI_DIV(3);
        motor_rotor_sim_step(motor, -1);
    }
    // 每 tick 超過 60 度時 (轉速過高) 只推進一格, 餘量截斷
    VAR_CLAMPF(r->sim_rad, 0.0f, PI_DIV(3));

    // 本 tick 電角度變化 (換算至 [-π, π) 處理扇區 5 <-> 0 跨越)
    const float32_t rad_now = (float32_t)r->curr * PI_DIV(3) + r->sim_rad;
    return var_wrap_PN(rad_now - rad_prev, PI_MUL(2));
}

static void sensorless_V(MotorParam *motor)
{
    // 1. 若已經偵測到 ZCP，進入 30 度換相倒數階段
    if (motor->rotor.zcp.zcp_detected)
    {
        if (motor->rotor.zcp.delay_30deg_cnt > 0)
        {
            motor->rotor.zcp.delay_30deg_cnt--;
        }
        else
        {
            // 30 度倒數結束 -> 正式觸發換相！
            motor->rotor.zcp.zcp_detected = 0;
            motor->rotor.zcp.zcp_cnt = 0;
            
            // 程式直接執行霍爾事件 (換相 + 換相間隔 / 轉速回授)
            soft_hall_event(motor, motor_deg_get_next_phase(motor, motor->rotor.curr));
        }
        return;
    }

    // 5. 連續次數確認 (防單次開關雜訊)
    if (motor_deg_zcp_match(motor))
    {
        motor->rotor.zcp.zcp_cnt++;
        if (motor->rotor.zcp.zcp_cnt >= ZCP_CONFIRM_TIMES)
        {
            // ZCP 正式成立！
            motor->rotor.zcp.zcp_detected = 1;
            motor->rotor.zcp.zcp_cnt = 0;

            // 60度耗時約等於 ticks_since_comm，因此 30度延遲約為其一半
            // 扣除掉連續確認已消耗的 2 個 tick
            int32_t delay = (motor->rotor.ticks_since_comm >> 1) - ZCP_CONFIRM_TIMES;
            motor->rotor.zcp.delay_30deg_cnt = (delay > 0) ? (uint16_t)delay : 0;
        }
    }
    else
    {
        // 中斷連續性，雜訊清零
        motor->rotor.zcp.zcp_cnt = 0;
    }
}

/* ---------- Hall Test ---------- */

/**
 * @brief 記錄霍爾邊界對應的定子磁場角度 (由 motor_rotor_hall_test_cbi 以實際 Hall 呼叫)
 * @param dir   0:正轉(pos 遞增) 1:反轉(pos 遞減)
 * @param bound 邊界 k = pos k <-> pos k+1
 */
static inline void hall_bound_record(MotorParam *motor, uint8_t dir, uint8_t bound)
{
    if (bound > 5) return;
    motor->history.hall_bound[dir][bound] = motor->foc.d_rad;
    if (motor->history.hall_bound_cnt[dir][bound] < UINT16_MAX)
        motor->history.hall_bound_cnt[dir][bound]++;
}

void motor_rotor_hall_test_reset(MotorParam *motor)
{
    motor->history.hall_bound_last = MOTOR_HALL_OF;
}

void motor_rotor_hall_test_cbi(MotorParam *motor)
{
    // 磁場角 d_rad 須為模擬的精確角度 (SIM_AUTO / SIM_MANUAL); 其餘感測模式無校正意義
    const MotorSensorMode mode = motor->rotor.mode;
    if ((mode != MOTOR_SENSOR_SIM_AUTO) && (mode != MOTOR_SENSOR_SIM_MANUAL)) return;
    volatile uint8_t *last_p = &motor->history.hall_bound_last;
    uint8_t h = motor_rotor_hall_get(motor);
    if (h == MOTOR_HALL_OF) return;
    uint8_t last = *last_p;
    *last_p = h;
    switch (sector_step_dir(last, h))
    {
        case 1:  hall_bound_record(motor, 0, last); break;
        case -1: hall_bound_record(motor, 1, h);    break;
        default: break;
    }
}

/* ---------- Cb Inner ---------- */

void motor_rotor_hall_capture_cbi(MotorParam *motor)
{
    // 只有 HALL_EXTI / LESS_TEST (以霍爾運轉) 於捕獲中斷處理霍爾事件
    // HALL_PWM_T 於 PWM 週期處理 (同一執行情境內完成換相與轉速); SIM / LESS 已關閉捕獲中斷
    const MotorSensorMode mode = motor->rotor.mode;
    if ((mode == MOTOR_SENSOR_HALL_EXTI) || (mode == MOTOR_SENSOR_HALL_LESS_TEST))
        hardware_hall_event(motor);
}

void motor_rotor_pwm_cbi(MotorParam *motor)
{
    switch (motor->rotor.mode)
    {
        case MOTOR_SENSOR_UNINIT: return;
        case MOTOR_SENSOR_SIM_AUTO:
        {
            // 轉速回授 = 模擬轉子本 tick 實際角度變化 / (極對數 * 齒輪比 * pwm_it_t)
            const MotorSystemParam *sys = &motor->system;
            const float32_t d_rad = sim_auto_upd(motor);
            speed_fbk_iir(motor,
                d_rad / (sys->omega_to_elec * sys->pwm_it_t), sys->pwm_it_t);
            break;
        }
        case MOTOR_SENSOR_SIM_AUTO_HALL:
        {
            // 轉速由換相間隔估測 (soft_hall_event), FOC 角度走霍爾插值 (測試插值功能)
            (void)sim_auto_upd(motor);
            break;
        }
        case MOTOR_SENSOR_SIM_MANUAL: break;
        case MOTOR_SENSOR_HALL_PWM_T:
        {
            hardware_hall_event(motor);
            break;
        }
        case MOTOR_SENSOR_LESS_VOLTAGE:
        {
            sensorless_V(motor);
            break;
        }
        case MOTOR_SENSOR_LESS_CURRENT:
        {
            // sensorless_I(motor);
            break;
        }
        case MOTOR_SENSOR_HALL_LESS_TEST:
        {
            // 霍爾於捕獲中斷處理; 無感測角度於 FOC (vec_ctrl_bemf) 計算並與霍爾角度比較
            break;
        }
        default: return;
    }
}

void motor_rotor_stop_cbi(MotorParam *motor)
{
    MotorRotorParam *r = &motor->rotor;
    r->ticks_stop = HAL_GetTick();
    // 溢位後計時器自 0 重新計數, 下一個換相間隔不完整
    r->spd_skip   = 1;
    r->prev       = r->curr;
    MotorSpeedParam *s = &motor->speed;
    s->fbk_omega = 0.0f;
    s->fbk_rpm   = 0.0f;
}

#endif
