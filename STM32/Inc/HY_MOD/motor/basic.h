#pragma once
#include "main/config.h"
#ifdef HY_MOD_STM32_MOTOR

#include "HY_MOD/motor/default_config.h"

#include "HY_MOD/main/fn_state.h"
#include "HY_MOD/main/variable_cal.h"
#include "HY_MOD/motor/math/pid.h"
#include "HY_MOD/motor/math/clarke.h"
#include "HY_MOD/motor/math/park.h"
#include "HY_MOD/motor/math/svgendq.h"
#include "HY_MOD/adc/basic.h"
#include "cordic.h"

typedef struct MotorModelData
{
    // 磁極數
    uint32_t    pole;
    // 齒輪/減速比
    float32_t   gear;
    // 額定電壓 (V)
    float32_t   rated_voltage;
    // 額定電流 (A)
    float32_t   rated_current;
    // 額定轉矩 (N*m)
    float32_t   rated_torque;
    // 定子相電阻 (ohm)
    float32_t   rl;
    // 電氣時間常數 ()
    float32_t   tau;
    // 定子相電感 = rl * tau ()
    float32_t   ll;
    // 霍爾訊號與實際電角正轉補償 霍爾超前實際為負 (rad)
    float32_t   hall_angle_comp;
    //
    float32_t   deg_spd_Kp;
    //
    float32_t   deg_spd_Ki;
    //
    float32_t   foc_spd_Kp;
    //
    float32_t   foc_spd_Ki;
} MotorModelData;
extern const MotorModelData motor_agv;
extern const MotorModelData motor_42BLF01;

typedef struct MotorPwmNGpio
{
    uint32_t    MODEx;
    uint32_t    MODEx_0;
    uint32_t    MODEx_1;
} MotorPwmNGpio;

typedef struct MotorPhaseConst
{
    GPIOData        pwmn_gpio;
    uint32_t        pwm_ch;
    MotorPwmNGpio   pwmn_mode;
} MotorPhaseConst;

typedef struct MotorHallConst
{
    GPIOData    gpio;
    // uint32_t    tim_ch;
} MotorHallConst;

// 預寫好於 Core/Src/main/motor.c
typedef struct MotorConst
{
    // 馬達data sheet
    const MotorModelData    *model;
    // PWM timer
    TIM_HandleTypeDef       *PWM_htimx;
    const uint32_t          *PWM_tim_clk;
    union {
        struct {
            MotorPhaseConst PWM_u, PWM_v, PWM_w;
        };
        MotorPhaseConst     PWM_uvw[3];
    };
    uint32_t                PWM_mid_ch;
    // Hall timer
    TIM_HandleTypeDef       *Hall_htimx;
    uint32_t                *Hall_tim_clk;
    union {
        struct {
            MotorHallConst  Hall_a, Hall_b, Hall_c;
        };
        MotorHallConst      hall_abc[3];
    };
    uint32_t                Hall_tim_val_ch;
    HAL_TIM_ActiveChannel   Hall_Active_ch;
} MotorConst;

typedef struct MotorSystemParam
{
    // 不須透過計算的馬達控制常數 (編譯期決定)
    const MotorConst    const_h;
    /* ---- 以下由 motor_init() 依 const_h 計算 ---- */
    // 馬達母線電壓
    float32_t           V_bus;
    // 馬達基準電壓
    float32_t           V_base;

    float32_t           I_base_inv;
    //
    union {
        struct {
            volatile uint32_t
                *PWM_Addr_CCR_u,
                *PWM_Addr_CCR_v,
                *PWM_Addr_CCR_w;
        };
        volatile uint32_t       *PWM_Addr_CCR_uvw[3];
    };
    // PWM 計時器的實際計數頻率 (Hz, 例 170MHz) — 計數器每秒 +1 幾次
    // = PWM_timer_clock / (PSC + 1)
    float32_t           pwm_cnt_f;
    // PWM 計時器每個計數週期的時間 (秒/計數, 例 1/170MHz)
    // = (PSC + 1) / PWM_timer_clock
    // 注意: 非 PWM / FOC 控制週期, 控制週期為 pwm_it_t
    float32_t           pwm_cnt_t;
    // PWM 中斷頻率 (Hz, 例 20kHz) — 每秒 PWM 週期 / FOC 控制次數
    // = pwm_cnt_f / (ARR * 2) (中心對齊: 上數 ARR + 下數 ARR 為一週期)
    float32_t           pwm_it_f;
    // PWM 中斷週期 (秒, 例 50us) = FOC 控制週期 dt
    // = 1 / pwm_it_f = pwm_cnt_t * ARR * 2
    float32_t           pwm_it_t;
    //
    volatile uint32_t   *Hall_Addr_CCR;
    // 霍爾計時器的實際計數頻率
    // = HALL_timer_clock / (PSC + 1)
    float32_t           hall_freq;
    // 霍爾計時器每個計數週期的時間 (秒/計數)
    // = (PSC + 1) / HALL_timer_clock
    float32_t           hall_period;
    // 霍爾間隔 → 輸出軸轉速(omega) 轉換常數
    // OMEGA = [SPD_tim_f * 2 * pi / 60] / [6 × (POLE/2) × GEAR × htim_cnt]
    float32_t           omega_fbk;
    // 轉速回授一階 IIR 時間常數 (s) = 1 / (2π·MOTOR_SPD_IIR_FC), <= 0 不濾波
    float32_t           spd_iir_tau;
    /* ---- 以下由 motor_foc_init() 計算 ---- */
    // 阻抗基準 (ohm) = V_base / I_base
    float32_t           Z_base;
    // 輸出軸角速度 → 電角速度 = gear * pole / 2
    float32_t           omega_to_elec;
    // BEMF 定子電阻 (pu) = rl / Z_base
    float32_t           bemf_Rs_pu;
    // BEMF 離散微分電感增益 (pu) = ll / Z_base / pwm_it_t
    float32_t           bemf_Ls_dt_pu;
    // BEMF 一階 LPF 係數 = 1 - exp(-lpf_wc * pwm_it_t), lpf_wc <= 0 時為 1 (不濾波)
    float32_t           bemf_lpf_k;
} MotorSystemParam;

typedef enum MotorCtrlMode
{
    // 未初始化
    MOTOR_CTRL_UNINIT,
    // 初始化中
    MOTOR_CTRL_INIT,
    /**
     * 各模式標註:
     *   [ADC] 電流 ADC 的使用: 使用 = 參與控制 / 監測 = 只計算不影響輸出 / 忽略 = 不讀取
     *   [位置] 轉子位置來源: 感測 = 依 MotorSensorMode (Hall 腳或 SIM 模擬) / 忽略 = 不使用位置
     * 轉子位置一律由 MotorSensorMode 提供, 控制模式不自行推進角度 (120_I_F_SAME 除外);
     * 切換控制模式不會自動切換感測模式, 「建議」為建議搭配的 MotorSensorMode
     */
    // 上臂輸出測試 ( PWM = 1.0 )
    // [ADC 忽略] [位置 忽略]
    MOTOR_CTRL_TEST_HIGH,
    // 下臂輸出測試
    // [ADC 忽略] [位置 忽略]
    MOTOR_CTRL_TEST_LOW,
    // 上臂輸出測試 ( PWM = 0.3 )
    // [ADC 忽略] [位置 忽略]
    MOTOR_CTRL_TEST_WAVE,
    // 120度輸出 I-F 強拖固定
    // [ADC 忽略] [位置 感測]
    // 需確認: 仍由本模式每 ROTATE_I_F_SAME_T 自行步進模擬轉子 (建議 SIM_MANUAL, 勿搭配 SIM_AUTO)
    MOTOR_CTRL_120_I_F_SAME,
    // 120度輸出 I-F 強拖加速
    // [ADC 忽略] [位置 感測] 建議 SIM_AUTO
    MOTOR_CTRL_120_I_F_ACCE,
    // 120度輸出 全閉環控制
    // [ADC 忽略] [位置 感測]
    MOTOR_CTRL_120_NORMAL,
    // 120度輸出 DUTY開環控制
    // [ADC 忽略] [位置 感測]
    MOTOR_CTRL_120_DUTY,
    // 120度輸出 旋轉方向轉換
    // [ADC 忽略] [位置 感測]
    MOTOR_CTRL_120_DIREC_SW,
    // FOC輸出 霍爾邊界校正 ( 同 ROT_AUTO 以 Vd 開環拖動轉子, 並輪詢實際 Hall 記錄霍爾邊界 )
    // [ADC 監測] [位置 感測] 須 SIM_AUTO (流程見 HY_MOD/motor/_data_set.md)
    MOTOR_CTRL_FOC_HALL_TEST,
    // FOC 模擬測試 ( 不輸出: 照常計算 foc.final_duty 供觀察, 實際 PWM 固定 0.5 )
    // ( Vd = 0, Vq = ±MOTOR_FOC_VDQ_VOLTAGE, 不跑電流 / 速度環 )
    // [ADC 忽略] [位置 感測] 建議 SIM_AUTO / SIM_MANUAL
    // Hall 無效 (未接) 時角度視為 0 度, 不中止運算
    MOTOR_CTRL_FOC_SIM,
    // FOC輸出 啟動流程 (僅作為 ref_user):
    // 系統先以 MOTOR_CTRL_FOC_I_F_ACCE 加速 MOTOR_FOC_INIT_TICKS 週期, 完成後切入 MOTOR_CTRL_FOC_NORMAL
    MOTOR_CTRL_FOC_INIT,
    // FOC輸出 I-F 強拖加速 ( FOC 運算, 120 度輸出 )
    // [ADC 監測] [位置 感測]
    MOTOR_CTRL_FOC_I_F_ACCE,
    // FOC輸出 全閉環控制
    // [ADC 使用] [位置 感測]
    MOTOR_CTRL_FOC_NORMAL,
    // FOC輸出 轉子定位 ( 固定 0 度, Vd 開環 )
    // [ADC 監測] [位置 忽略]
    MOTOR_CTRL_FOC_POS,
    // FOC輸出 轉子位置開環 ( Vd 開環 )
    // [ADC 監測] [位置 感測] 建議 SIM_MANUAL
    MOTOR_CTRL_FOC_ROT_CMD,
    // FOC輸出 轉子位置開環 ( Vd 開環, 依感測模式的角度旋轉 )
    // [ADC 監測] [位置 感測] 建議 SIM_AUTO
    MOTOR_CTRL_FOC_ROT_AUTO,
    // FOC輸出 VD&VQ開環控制 ( Vd = 0, Vq 開環 )
    // [ADC 監測] [位置 感測] 建議 SIM_AUTO
    MOTOR_CTRL_FOC_OL_VDQ,
    // FOC輸出 速度開環 / Iq電流閉環控制 ( 轉矩模式 )
    // [ADC 使用] [位置 感測]
    MOTOR_CTRL_FOC_OL_IQ,
} MotorCtrlMode;

// Control Parameter
typedef struct MotorCtrlParam
{
    MotorCtrlMode   ref_user;
    MotorCtrlMode   ref_sys;
    MotorCtrlMode   ref_sys_temp;
} MotorCtrlParam;

typedef enum MotorRotateMode
{

    MOTOR_ROTATE_UNINIT,

    MOTOR_ROTATE_COAST,

    MOTOR_ROTATE_BREAK,

    MOTOR_ROTATE_NORMAL,

    MOTOR_ROTATE_LOCK,

    MOTOR_ROTATE_LOCK_FIN,
} MotorRotateMode;

// Rotate Parameter
typedef struct MotorRotateParam
{
    MotorRotateMode ref_user;
    MotorRotateMode ref_sys;
} MotorRotateParam;

typedef enum MotorSensorMode
{
    /**
     * SIM / LESS 模式共通: 關閉霍爾計時器的捕獲 / 觸發中斷, 每次換相由程式直接執行一次霍爾事件
     * (讀計時器 CNT 作為換相間隔後歸零 → 更新 curr 與轉速回授); 計時器溢位中斷 (停轉保護) 保留
     * SIM 模式的 Hall 腳只輪詢用於記錄霍爾邊界
     */
    MOTOR_SENSOR_UNINIT,
    // 模擬: 依 speed.ref_rpm (RPM) 自動旋轉, 每 60 度推進一次轉子扇區 (rotor.curr)
    // FOC 角度 = curr * 60度 + sim_rad (連續, 不經霍爾補償 / 插值)
    // 轉速回授由模擬轉子每 tick 的角度變化直接計算 (不經換相間隔估測)
    MOTOR_SENSOR_SIM_AUTO,
    // 模擬: 僅由 motor_rotor_sim_step() 手動推進轉子扇區 (每次 ±60 度)
    // 轉速由兩次推進的間隔計算
    MOTOR_SENSOR_SIM_MANUAL,
    // 模擬霍爾: 模擬轉子同 SIM_AUTO 依 ref_rpm 旋轉, 但只對外提供 60 度扇區 (如同實際霍爾)
    // 轉速由換相間隔估測, FOC 角度 = 扇區 + 插值 (不加 hall_angle_comp)
    // 用於測試補霍爾解析度 (插值) 功能, 誤差見 foc.rad_itpl_err
    MOTOR_SENSOR_SIM_AUTO_HALL,
    // Hall EXTI (霍爾邊緣觸發計時器中斷)
    MOTOR_SENSOR_HALL_EXTI,
    // Hall 於 PWM 週期取樣
    MOTOR_SENSOR_HALL_PWM_T,
    // 無感測: 反電動勢過零點 (讀電壓 ADC)
    MOTOR_SENSOR_LESS_VOLTAGE,
    // 無感測: 電流 (未實作)
    MOTOR_SENSOR_LESS_CURRENT,
    // 無感測測試: 以實際霍爾運轉 (同 HALL_EXTI: 捕獲中斷換相 + FOC 插值 + hall_angle_comp),
    // 同時以 BEMF 估測器 (foc.bemf) 計算轉子角度, 與霍爾角度比較 (僅 FOC 路徑)
    // 估測器的方向 / LPF 相位補償改用自身角度變化估測的 omega_est (不依賴霍爾轉速)
    // 誤差見 foc.bemf.rad_err / rad_err_avg / rad_err_max
    MOTOR_SENSOR_HALL_LESS_TEST,
} MotorSensorMode;

typedef struct MotorADCData
{
    AdcModelParam   adc;
    // 一階 IIR 低通截止頻率 (Hz), <= 0 不濾波 (於 Core/Src/main/motor.c 設定)
    float32_t       iir_fc;
    // 一階 IIR 係數 alpha = 1 - exp(-2π·fc/fs), 由 motor_init() 依 iir_fc 計算
    float32_t       iir_alpha;
    // 未濾波標么值
    float32_t       pu_raw;
    // IIR 濾波後標么值: pu += alpha * (pu_raw - pu)
    float32_t       pu;
} MotorADCData;

// 無感測 (電壓過零點) 換相
#define ZCP_CONFIRM_TIMES       2       // 連續確認 2 次
typedef struct MotorVZcpParam
{
    uint32_t    zcp_cnt;            // 連續確認計數
    uint32_t    zcp_detected;       // 過零點偵測完成標記
    uint32_t    delay_30deg_cnt;    // 30度換相延遲倒數
} MotorVZcpParam;

// Hall Parameter
#define MOTOR_HALL_OF 7
typedef struct MotorRotorParam
{
    // 位置取得模式
    volatile MotorSensorMode        mode;
    // 下一個換相間隔不完整 (停轉溢位 / 切換模式後), 只確認方向, 不納入轉速回授
    volatile uint8_t                spd_skip;
    // 目前轉子位置(標么整數); SIM 模式下即模擬轉子的位置 (由 motor_rotor_sim_step 推進)
    volatile uint32_t   curr;
    // 上次轉子位置(標么整數)
    volatile uint32_t   prev;
    // SIM_AUTO 模擬轉子於目前扇區 (curr) 內的電角度 [0, π/3)
    float32_t           sim_rad;
    // 錯誤跳變次數
    uint32_t            wrong;
    // 正確跳變累計
    uint32_t            right;
    // I-F 強拖跳變週期 (僅 MOTOR_CTRL_120_I_F_SAME)
    uint32_t            I_F_trigger_T;
    // Hall timer AutoReload
    uint32_t            tim_ar;
    // 停轉時間
    uint32_t            ticks_stop;
    // 自上次換相經過的 PWM tick 數 (消磁遮蔽 / ZCP 30度延遲用)
    uint32_t            ticks_since_comm;
    // 無感測 (電壓過零點) 換相 (MOTOR_SENSOR_LESS_VOLTAGE)
    MotorVZcpParam      zcp;
} MotorRotorParam;

// SPD Parameter
typedef struct MotorSpeedParam
{
    /**
     * @brief 目的轉速 (RPM)，由 motor_set_speed() 設定
     *
     * 下列特殊 MotorCtrlMode 中不作為轉速，而是借用為開環給定值 (pu)：
     * @brief - MOTOR_CTRL_120_I_F_SAME / MOTOR_CTRL_120_DUTY
     *     → deg.load_duty_val = clamp(|ref_rpm|, 0, 1)         (PWM duty)
     * @brief - MOTOR_CTRL_FOC_OL_IQ
     *     → pi_Iq_h.reference = clamp(ref_rpm, 0, 1)           (Iq 電流命令, 例 0.4f)
     *
     * 注意：上述模式下 ref_omega 仍會被換算 (ref_rpm * RPM_TO_OMEGA)，但不具物理意義
     *
     * FOC 開環電壓模式 (POS / ROT_CMD / ROT_AUTO / HALL_TEST / OL_VDQ / SIM) 的電壓固定為 MOTOR_FOC_VDQ_VOLTAGE,
     * ref_rpm 為實際轉速 (搭配 MOTOR_SENSOR_SIM_AUTO 時即模擬轉速), 其正負決定方向
     */
    float32_t       ref_rpm;
    float32_t       ref_omega;
    float32_t       fbk_rpm;
    float32_t       fbk_omega;
    const float32_t save_stop_omega;
} MotorSpeedParam;

#define MOTOR_ADCS_CNT      6
#define MOTOR_ADCS_CNT_DIV2 (MOTOR_ADCS_CNT / 2)
typedef struct MotorADCParam
{
    union {
        struct {
            MotorADCData
                u_cur, v_cur, w_cur,
                u_vol, v_vol, w_vol;
        };
        MotorADCData uvw[MOTOR_ADCS_CNT];
    };
    // 應接近0
    float32_t   total_i;
    // 
    float32_t   avg_v;
} MotorADCParam;

typedef union MotorPhaseDuty
{
    struct {
        float32_t
            u_h, v_h, w_h,
            u_l, v_l, w_l;
    };
    float32_t uvw[6];
} MotorPhaseDuty;

// DEG Parameter
typedef struct MotorDEGParam
{
    // 120 度週期計數 (每次 motor_deg_120_load 遞增, 由 motor_set_ctrl_mode 切入 120 度 / FOC_I_F_ACCE 時歸零)
    uint32_t        ticks_tim;
    // 反轉
    uint32_t        reverse;
    // 速度環 (每 MOTOR_SPD_LOOP_DIV 次 ticks_tim 執行一次)
    PID_CTRL        pi_omega;
    // 電流環
    PID_CTRL        pi_current;
    // DEG duty值
    float32_t       load_duty_val;
    // 當前載入相位 id
    uint32_t        load_phase_id;
    // MOTOR_ROTATE_LOCK_FIN 鎖定相位 (進入 LOCK_FIN 時鎖存 rotor.curr)
    uint32_t        lock_phase_id;
    // DEG uvw duty
    MotorPhaseDuty  final_duty;
} MotorDEGParam;

/**
 * FOC 反電動勢 (BEMF) 估測 (αβ 電壓模型: e = v - R*i - L*di/dt)
 * 輸入為 clarke_h.ab (iαβ) 與上一週期 v_ab (vαβ), 僅 FOC 路徑使用 (vec_ctrl_bemf)
 * 120 度控制無連續 vαβ 且懸空相電流為 0, 改用 rotor.zcp 懸空相電壓過零偵測
 * 預先計算常數 (Z_base, Rs/Ls pu, LPF 係數) 見 MotorSystemParam
 */
typedef struct MotorBemfParam
{
    /* ---- 設定 (於 Core/Src/main/motor.c) ---- */
    // 低通濾波器截止角頻率 (rad/s), 例如 2*PI*150.0f, <= 0 不濾波
    float32_t   lpf_wc;
    /* ---- 運算狀態 ---- */
    // 濾波後的 alpha 軸反電動勢 (pu)
    float32_t   alpha;
    // 濾波後的 beta 軸反電動勢 (pu)
    float32_t   beta;
    // 上一週期 alpha 軸電流 (pu)
    float32_t   i_alpha_prev;
    // 上一週期 beta 軸電流 (pu)
    float32_t   i_beta_prev;
    /* ---- 監測 (debugger 觀察用) ---- */
    // 濾波前 alpha 軸反電動勢 (pu)
    float32_t   alpha_raw;
    // 濾波前 beta 軸反電動勢 (pu)
    float32_t   beta_raw;
    // 濾波後反電動勢幅值 |e| (pu), 約正比於電角速度
    float32_t   mag;
    // 使用的電角速度 (rad/s, 正負為方向): LESS_TEST 為 omega_est, 其餘由霍爾轉速換算
    float32_t   omega_e;
    // 由 BEMF 向量角度變化估測的電角速度 (rad/s, 經 bemf_lpf_k 濾波, 不依賴霍爾)
    float32_t   omega_est;
    // 上一週期 BEMF 向量角度 atan2(Eβ, Eα) (rad), 估測 omega_est 用
    float32_t   raw_prev;
    // LPF 相位落後補償 (rad) = sign(ωe) * atan(|ωe| / lpf_wc)
    float32_t   phase_comp;
    // 估算出的轉子電角度 [0, 2*PI)
    float32_t   rad;
    // 與霍爾角度差 rad - d_rad [-PI, PI)
    float32_t   rad_err;
    // [LESS_TEST] rad_err 平均 (一階 IIR, 係數 MOTOR_BEMF_ERR_AVG_K)
    float32_t   rad_err_avg;
    // [LESS_TEST] |rad_err| 峰值 (debugger 寫 0 重新統計)
    float32_t   rad_err_max;
    // 0: 下次執行只記錄電流不做微分 (重置後避免 di/dt 突波)
    // 1: 已記錄電流, 尚未有 BEMF 角度 (下次只記錄 raw_prev) / 2: 正常運算
    uint8_t     inited;
} MotorBemfParam;
// LESS_TEST: rad_err 平均的一階 IIR 係數 (每 PWM tick)
#define MOTOR_BEMF_ERR_AVG_K    0.001f

// FOC Parameter
typedef struct MotorFOCParam
{
    // FOC 週期計數 (每次 motor_foc_run 遞增, 由 motor_set_ctrl_mode 切入 FOC 時歸零)
    uint32_t            ticks_tim;
    // FOC_I_F_ACCE 階段遞增計數 (同 motor->ticks_init 用法, 新進入 FOC_I_F_ACCE 時歸零)
    // 達 MOTOR_FOC_INIT_TICKS: ref_user 為 FOC_INIT 則切入 FOC_NORMAL, 否則重置 FOC 狀態後重新計數
    uint32_t            ticks_init;

    /* ---- 角度 ---- */
    // 霍爾磁區角 pos * 60° (rad)
    float32_t           rotor_rad;
    // FOC 角度內插: 每 PWM tick 電角度增量 = fbk_omega * 極對數 * 齒輪比 * pwm_it_t
    // (僅 HALL_EXTI / HALL_PWM_T / SIM_AUTO_HALL, 於 vec_ctrl_park 計算)
    volatile float32_t  rad_itpl;
    // FOC 角度累積插值 rad_acc += rad_itpl; 過一霍爾中斷後重置
    float32_t           rad_acc;
    // SIM_AUTO_HALL: 插值角度 - 模擬轉子真實角度 (rad, [-π, π)), 驗證插值用
    float32_t           rad_itpl_err;
    // 轉子 d 軸電角 [0, 2π) (原 rotor_exp_rad), Park / 反 Park 使用
    float32_t           d_rad;
    // 轉子 q 軸電角 [0, 2π) = d_rad + π/2 (監測)
    float32_t           q_rad;
    // sin / cos(d_rad), Park 與反 Park 共用
    SIN_COS             dq_sc;

    /* ---- 電流 ---- */
    // Clarke: iabc -> iαβ (clarke_h.ab)
    CLARKE              clarke_h;
    // Park: iαβ -> Id / Iq (pu)
    DQ                  i_dq;
    // 速度環 (每 MOTOR_SPD_LOOP_DIV 次 ticks_tim 執行一次)
    PID_CTRL            pi_omega;
    PID_CTRL            pi_Id_h;
    PID_CTRL            pi_Iq_h;

    /* ---- 電壓 ---- */
    // 電壓命令 Vd / Vq (pu, 基準 V_base = Vbus/√3)
    DQ                  v_dq;
    // 反 Park: Vd/Vq -> Vα/Vβ (pu), 下一週期 BEMF 亦使用
    ALPHA_BETA          v_ab;
    // [監測] |Vαβ| (pu, 過調變縮放前)
    float32_t           Vref_s;
    // [監測] SVPWM 扇區 1~6 (0° 起逆時針, 0: 零向量)
    uint8_t             sector;
    // FOC duty
    MotorPhaseDuty      final_duty;

    // 反電動勢估測
    MotorBemfParam      bemf;
} MotorFOCParam;


// Id / Iq 監測: 環形緩衝長度 與 降採樣 (每 N 次 FOC 週期記錄一筆)
#define MOTOR_IDQ_REC_LEN   128
#define MOTOR_IDQ_REC_DIV   20

typedef struct MotorHistoryArray
{
    /**
     * Id / Iq 監測 (pu, 環形緩衝)
     * idq_head 為下一筆寫入位置, 最新一筆在 idq_head - 1
     * idq_hold = 1 時暫停記錄 (debugger 凍結觀察用)
     */
    volatile float32_t  id_fbk[MOTOR_IDQ_REC_LEN];
    volatile float32_t  iq_fbk[MOTOR_IDQ_REC_LEN];
    volatile float32_t  iq_ref[MOTOR_IDQ_REC_LEN];
    /**
     * HALL_TEST 霍爾邊界記錄 (d_rad, rad)
     * [dir 0:正轉(pos 遞增) 1:反轉(pos 遞減)][邊界 k: pos k <-> pos k+1]
     * 真實邊界 ≈ 正反轉平均 (抵消轉子落後磁場的角度)
     */
    volatile float32_t  hall_bound[2][6];
    volatile uint16_t   hall_bound_cnt[2][6];
    // Id / Iq 監測控制 (小欄位置尾, 避免 padding)
    volatile uint16_t   idq_head;
    volatile uint16_t   idq_div_cnt;
    volatile uint8_t    idq_hold;
    // 霍爾邊界記錄用: 上次輪詢的實際 Hall 扇區 (MOTOR_HALL_OF 為無效, 僅 FOC_HALL_TEST 更新)
    volatile uint8_t    hall_bound_last;
} MotorHistoryArray;

typedef struct MotorParam
{
    // 系統常數
    MotorSystemParam    system;
    // PWM 中斷計數
    uint32_t            ticks_tim;
    // PWM 中斷 MOTOR_CTRL_INIT 階段遞增計數
    uint32_t            ticks_init;
    // 馬達控制模式 (120度與foc以及細部)
    MotorCtrlParam      ctrl;
    // 馬達旋轉模式 (滑行與剎車等)
    MotorRotateParam    rotate;
    // 轉子 (含無感測 zcp)
    MotorRotorParam     rotor;
    // 轉速 (轉向: 從馬達尾端看向出軸, 逆時針 CCW 為正 = 由出軸端看順時針)
    MotorSpeedParam     speed;
    // ADC
    MotorADCParam       adc;
    // 120度控制
    MotorDEGParam       deg;
    // FOC控制
    MotorFOCParam       foc;
    // PWM load duty
    MotorPhaseDuty      final_duty;
    // 記錄用
    MotorHistoryArray   history;
} MotorParam;

#endif