MotorParameter
├── const_h (const MotorConst) // 常數
│   ├── model (const MotorModelData*) // 指向馬達規格參數 (來自型號定義)
│   │   ├── pole (uint8_t) // 極數
│   │   ├── gear (float32_t) // 減速比
│   │   ├── rated_current (float32_t) // 額定電流
│   │   ├── rl (float32_t) // 定子相電阻
│   │   ├── tau (float32_t) // 電氣時間常數
│   │   ├── ll (float32_t) // 定子相電感 (rl * tau)
│   │   ├── hall_angle_comp (float32_t) // 霍爾訊號與實際電角補償
│   │   ├── deg_spd_Kp (float32_t)
│   │   ├── deg_spd_Ki (float32_t)
│   │   ├── foc_spd_Kp (float32_t)
│   │   └── foc_spd_Ki (float32_t)
│   ├── Hall_GPIO (MotorPhaseGPIOData) // HALL PIN
│   │   ├── u / v / w (GPIOData)
│   │   └── uvw[3] (GPIOData)
│   ├── PWM_htimx (TIM_HandleTypeDef*) // PWM 定時器控制控制代碼
│   ├── PWM_tim_clk (uint32_t*) // PWM 定時器時脈
│   ├── PWM_TIM_CH_x (MotorPhasePwmCH) // PWM 通道配置
│   │   ├── u / v / w (uint32_t)
│   │   └── mid (uint32_t)
│   ├── PWMN_GPIO (MotorPhaseGPIOData) // PWM 互補通道 GPIO
│   │   └── u / v / w (GPIOData)
│   ├── PWMN_GPIO_set (MotorPhaseNPwmGPIO) // PWM 互補通道模式設定
│   │   └── u / v / w (MotorPwmNGpio)
│   │       ├── MODEx / MODEx_0 / MODEx_1 (uint32_t)
│   ├── Hall_htimx (TIM_HandleTypeDef*) // 霍爾計時器控制控制代碼
│   └── Hall_tim_clk (uint32_t*) // 霍爾計時器時脈
├── calcu_h (MotorCalcuConst) // 計算常數
│   ├── pwm_f (float32_t) // PWM 頻率
│   ├── pwm_T (float32_t) // PWM 每個計數週期的時間 (秒/計數)
│   ├── hall_f (float32_t) // 霍爾計時器的實際計數頻率
│   ├── hall_T (float32_t) // 霍爾計時器每個計數週期的時間 (秒/計數)
│   ├── pwm_it_f (float32_t) // PWM 中斷頻率
│   ├── pwm_it_t (float32_t) // PWM 中斷週期 = 1 / pwm_it_f (FOC 控制週期 dt)
│   ├── omega_fbk (float32_t) // 霍爾間隔 → 輸出軸轉速 (omega) 轉換常數
│   └── spd_iir_tau (float32_t) // 轉速回授 IIR 時間常數 = 1 / (2π·MOTOR_SPD_IIR_FC)
├── init_cnt (uint32_t) // 初始化計數器
├── ctrl_h (MotorCtrlParam) // 馬達控制模式 (120度與 FOC 以及細部)
│   ├── ref_ori (MotorCtrl) // 原始控制模式參考
│   └── ref_fix (MotorCtrl) // 修正後控制模式參考
├── rotate_h (MotorRotParam) // 馬達旋轉模式 (滑行與煞車等)
│   ├── ref_ori (MotorRot)
│   └── ref_fix (MotorRot)
├── speed_h (MotorSpdParame) // 轉速參數 (轉向: 從馬達尾端看向出軸, 逆時針 CCW 為正 = 由出軸端看順時針)
│   ├── ref_rpm (float32_t) // 目的轉速 (RPM)
│   ├── ref_omega (float32_t) // 目的角速度 (rad/s)
│   ├── fbk_rpm (float32_t) // 回授轉速 (RPM)
│   ├── fbk_omega (float32_t) // 回授角速度 (rad/s)
│   └── save_stop_omega (float32_t) // 安全停轉角速度阈值
├── ticks_tim (uint32_t) // 計時中斷計數
├── adc (MotorADC) // 電流 ADC 數據
│   ├── adc_u / adc_v / adc_w (AdcCurrentParameter*) // 各相 ADC 配置結構體指標
│   ├── adc_uvw[3] (AdcCurrentParameter*)
│   ├── u / v / w (float32_t) // 各相電流標么值 (Per-Unit)
│   ├── uvw[3] (float32_t)
│   └── total (float32_t) // 三相電流總和 (理論上應接近 0)
├── hall_h (MotorHallParam) // 霍爾感測器狀態
│   ├── spd_skip (volatile uint8_t) // 下一個換相間隔不完整 (停轉 / 切換模式後), 不納入轉速回授
│   ├── current (volatile uint8_t) // 目前霍爾狀態/相位
│   ├── last (uint8_t) // 上次霍爾狀態/相位
│   ├── wrong (volatile uint8_t) // 錯誤狀態標記
│   ├── virtual (volatile uint8_t) // 虛擬霍爾相位 (用於自動旋轉測試)
│   └── ticks_stop (uint32_t) // 停轉判定計時器
├── sless_h (MotorSLessParam) // 無感測器控制參數 (保留擴充用)
├── deg (MotorDEGParameter) // 120度方波控制參數
│   ├── ticks_tim (uint32_t) // 120 度週期計數 (速度環每 MOTOR_SPD_LOOP_DIV 次執行)
│   ├── reverse (bool) // 反轉標記
│   ├── duty_val (float32_t) // DEG 模式總占空比值
│   ├── duty_h (MotorPhaseDuty) // DEG 模式三相個別占空比
│   │   └── u / v / w / uvw[3] (float32_t)
│   ├── pi_omega (PI_CTRL) // 速度環 PI 控制器
│   └── pi_current (PI_CTRL) // 電流環 PI 控制器
├── foc (MotorFOCParameter) // FOC 核心控制參數
│   ├── ticks_tim (uint32_t) // FOC 週期計數 (每次 motor_foc_run 遞增, 切入 FOC 時歸零)
│   ├── ticks_init (uint32_t) // FOC_I_F_ACCE 階段遞增計數 (達 MOTOR_FOC_INIT_TICKS: FOC_INIT 則切入 FOC_NORMAL)
│   ├── rotor_rad (float32_t) // 霍爾磁區角 pos·60°
│   ├── rad_itpl (volatile float32_t) // FOC 角度內插增量 = fbk_omega·極對數·齒輪比·pwm_it_t (僅 HALL_EXTI / HALL_PWM_T / SIM_AUTO_HALL)
│   ├── rad_acc (float32_t) // 內插角度累積值 (過下一個霍爾中斷後重置)
│   ├── rad_itpl_err (float32_t) // SIM_AUTO_HALL: 插值角度 - 模擬真實角度
│   ├── d_rad (float32_t) // 轉子 d 軸電角 [0, 2π) (原 rotor_exp_rad)
│   ├── q_rad (float32_t) // [監測] 轉子 q 軸電角 = d_rad + π/2
│   ├── dq_sc (SIN_COS) // sin/cos(d_rad), Park 與反 Park 共用
│   ├── clarke_h (CLARKE) // iabc -> iαβ (.Alpha/.Beta 或整包 .ab)
│   ├── i_dq (DQ) // Park 輸出 Id / Iq (pu)
│   ├── pi_omega (PI_CTRL) // FOC 速度環 PI 控制器
│   ├── pi_Id_h (PI_CTRL) // D 軸電流 PI 控制器
│   ├── pi_Iq_h (PI_CTRL) // Q 軸電流 PI 控制器
│   ├── v_dq (DQ) // 電壓命令 Vd / Vq (pu, 基準 Vbus/√3)
│   ├── v_ab (ALPHA_BETA) // 反 Park 輸出 Vα / Vβ (pu), 下一週期 BEMF 亦使用
│   ├── Vref_s (float32_t) // [監測] |Vαβ| (pu, 過調變縮放前)
│   ├── sector (uint8_t) // [監測] SVPWM 扇區 1~6 (0: 零向量)
│   ├── final_duty (MotorPhaseDuty) // FOC 最終輸出的三相占空比
│   │   └── u / v / w / uvw[3] (float32_t)
│   └── bemf (MotorBemfParam) // 反電動勢估測 (αβ 電壓模型 e = v - R*i - L*di/dt), 常數見 system.Z_base / bemf_*
│       ├── lpf_wc (float32_t) // [設定] LPF 截止角頻率 (rad/s), <= 0 不濾波
│       ├── alpha / beta (float32_t) // 濾波後 αβ 反電動勢 (pu)
│       ├── i_alpha_prev / i_beta_prev (float32_t) // 上一週期 αβ 電流 (pu, 差分用)
│       ├── alpha_raw / beta_raw (float32_t) // [監測] 濾波前 αβ 反電動勢 (pu)
│       ├── mag (float32_t) // [監測] |e| (pu)
│       ├── omega_e (float32_t) // [監測] 使用的電角速度 (rad/s): LESS_TEST 為 omega_est, 其餘霍爾換算
│       ├── omega_est (float32_t) // [監測] BEMF 角度變化估測的電角速度 (rad/s, 不依賴霍爾)
│       ├── raw_prev (float32_t) // 上一週期 BEMF 向量角度 (估測 omega_est 用)
│       ├── phase_comp (float32_t) // [監測] LPF 相位補償 (rad)
│       ├── rad (float32_t) // [監測] 估算轉子電角度 [0, 2π)
│       ├── rad_err (float32_t) // [監測] rad - d_rad [-π, π)
│       ├── rad_err_avg (float32_t) // [監測] LESS_TEST: rad_err 一階 IIR 平均
│       ├── rad_err_max (float32_t) // [監測] LESS_TEST: |rad_err| 峰值 (寫 0 重新統計)
│       └── inited (uint8_t) // 0: 下次只記錄電流 (避免 di/dt 突波) / 1: 只記錄角度 / 2: 正常
├── duty_load (MotorPhaseDuty) // 最終載入定時器暫存器的 PWM 占空比數據
│   └── u / v / w / uvw[3] (float32_t)
└── history (MotorHistoryArray) // 歷史數據記錄 (debugger 觀察用)
    ├── id_fbk / iq_fbk / iq_ref[MOTOR_IDQ_REC_LEN] (volatile float32_t) // Id/Iq 環形緩衝 (每 MOTOR_IDQ_REC_DIV 次 FOC 記一筆)
    ├── idq_head (uint16_t) // 下一筆寫入位置 (最新 = head - 1)
    ├── idq_div_cnt (uint16_t) // 降採樣計數
    ├── idq_hold (uint8_t) // 1: 暫停記錄
    ├── hall_bound[2][6] / hall_bound_cnt[2][6] // HALL_TEST 霍爾邊界角度 [正/反轉][邊界 k]
    └── hall_bound_last (volatile uint8_t) // 霍爾邊界記錄用: 上次輪詢的實際 Hall 扇區 (SIM + HALL_TEST)