#pragma once
#include "HY_MOD/motor/basic.h"
#ifdef HY_MOD_STM32_MOTOR

/**
 * @brief 切換轉子位置感測模式 (霍爾中斷、PWM取樣、模擬步進或無感測)
 * 
 * @param motor 馬達控制參數結構體指標
 * @param mode  目標感測模式
 */
void motor_set_rotor_mode(MotorParam *motor, MotorSensorMode mode);
/**
 * @brief 讀取硬體三相霍爾 GPIO 腳位並轉換為標么電角度扇區 (0~5)
 * 
 * @param motor 馬達控制參數結構體指標
 * @return uint8_t 轉子電角度扇區索引 (無效霍爾訊號回傳 10)
 */
uint8_t motor_rotor_hall_get(MotorParam *motor);
/**
 * @brief 設定霍爾定時器自動重裝載值 (ARR / Overflow)
 * 
 * @param motor 馬達控制參數結構體指標
 * @param of    自動重裝載計數值
 */
void motor_rotor_set_overflow(MotorParam *motor, uint32_t of);
/**
 * @brief 目前是否為模擬感測模式 (MOTOR_SENSOR_SIM_AUTO / SIM_MANUAL / SIM_AUTO_HALL)
 */
bool motor_rotor_is_sim(const MotorParam *motor);
/**
 * @brief 模擬模式下推進虛擬霍爾一格 (±60 度) 並軟體觸發霍爾計時器
 *        SIM_MANUAL 由外部 (例: CAN 指令) 呼叫; SIM_AUTO / SIM_AUTO_HALL 由內部依 ref_rpm 呼叫; 非 SIM 模式無作用
 * 
 * @param motor 馬達控制參數結構體指標
 * @param dir   >= 0: 正轉 (+60 度), < 0: 反轉 (-60 度)
 */
void motor_rotor_sim_step(MotorParam *motor, int8_t dir);
/**
 * @brief 霍爾邊界校正: 作廢上次 Hall 讀值 (下一次讀值只作為起點, 不當成跳變)
 *        切入 MOTOR_CTRL_FOC_HALL_TEST 與切換感測模式時呼叫
 *
 * @param motor 馬達控制參數結構體指標
 */
void motor_rotor_hall_test_reset(MotorParam *motor);
/**
 * @brief 霍爾邊界校正 (僅 MOTOR_CTRL_FOC_HALL_TEST, 於 FOC 運算後呼叫)
 *        輪詢實際 Hall 腳, 實際霍爾跳變時以本週期磁場角 d_rad 記錄霍爾邊界
 *        (history.hall_bound / hall_bound_cnt), 須搭配 SIM_AUTO / SIM_MANUAL
 *
 * @param motor 馬達控制參數結構體指標
 */
void motor_rotor_hall_test_cbi(MotorParam *motor);
/**
 * @brief 內部霍爾定時器中斷處理程序 (更新扇區、記錄換相間隔並換算角速度回授)
 * 
 * @param motor 馬達控制參數結構體指標
 */
void motor_rotor_hall_capture_cbi(MotorParam *motor);
/**
 * @brief 內部 PWM 週期位置更新程序 (用於以 PWM 中斷為週期的霍爾取樣或無感觀測器更新)
 * 
 * @param motor 馬達控制參數結構體指標
 */
void motor_rotor_pwm_cbi(MotorParam *motor);
/**
 * @brief 內部轉子停機重置程序 (速度回授歸零, 下一個換相間隔不納入回授)
 * 
 * @param motor 馬達控制參數結構體指標
 */
void motor_rotor_stop_cbi(MotorParam *motor);

#endif