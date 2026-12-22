#include "HY_MOD/motor/callback.h"
#ifdef HY_MOD_STM32_MOTOR

#include "main/_main.h"
#include "HY_MOD/motor/rotor.h"
#include "HY_MOD/motor/ctrl.h"
#include "HY_MOD/motor/main.h"
#include "HY_MOD/fdcan/pkt_write.h"

__weak void motor_start_spin(MotorParam *motor)
{
    // motor_set_ctrl_mode(motor, MOTOR_CTRL_FOC_SIM);
    // motor_set_rotor_mode(motor, MOTOR_SENSOR_SIM_AUTO_HALL);
    // motor_set_rotate_mode(motor, MOTOR_ROTATE_NORMAL);
    // motor_set_speed(motor, 1.0f);
    motor_set_ctrl_mode(motor, MOTOR_CTRL_FOC_NORMAL);
    motor_set_rotor_mode(motor, MOTOR_SENSOR_HALL_LESS_TEST);
    motor_set_rotate_mode(motor, MOTOR_ROTATE_NORMAL);
    motor_set_speed(motor, 100.0f);
}

/**
 * void HAL_TIM_PeriodElapsedCallback_OWN(TIM_HandleTypeDef *htim)
 */
void motor_hall_overflow_cb(MotorParam *motor)
{
    motor_rotor_stop_cbi(motor);
    motor_deg_stop_cbi(motor);
    motor_foc_stop_cbi(motor);
}

/**
 * void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
 */
void motor_hall_capture_cb(MotorParam *motor)
{
    // 換相 / 轉速 / FOC 插值歸零 皆於 rotor.c hall_event 內完成 (與程式霍爾事件共用)
    motor_rotor_hall_capture_cbi(motor);
}

static inline void rotate_status_upd(MotorParam *motor)
{
    // if (HAL_GetTick() - motor->fdcan_alive >= 1000)
    // {
    //     motor_set_rotate_mode(motor, MOTOR_ROTATE_COAST);
    // }

    if (motor->ctrl.ref_sys == MOTOR_CTRL_INIT) return;
    // 反轉保護中且使用者仍要求 NORMAL: rotate.ref_sys 與切回原模式由 ctrl_deg 管理, 不介入
    // (使用者改要求 COAST / BREAK / LOCK 時照常處理, 中止反轉流程)
    if ((motor->ctrl.ref_sys == MOTOR_CTRL_120_DIREC_SW) &&
        (motor->rotate.ref_user == MOTOR_ROTATE_NORMAL)) return;

    const MotorRotateMode prev = motor->rotate.ref_sys;
    motor->rotate.ref_sys = motor->rotate.ref_user;
    switch (motor->rotate.ref_sys)
    {
    	case MOTOR_ROTATE_UNINIT: return;
        case MOTOR_ROTATE_COAST:
        case MOTOR_ROTATE_BREAK:
        case MOTOR_ROTATE_LOCK_FIN:
        {
            // COAST / LOCK_FIN 的 duty 由 motor_deg_120_load 每週期覆寫, BREAK 為全下臂 (duty 無作用)
            // 不再設 load_duty_val = 0.5: 恢復 NORMAL 後速度環降頻, 會先以 0.5 輸出最多 MOTOR_SPD_LOOP_DIV 週期
            motor_switch_ctrl_system(motor, MOTOR_CTRL_120_NORMAL);
            break;
        }
        case MOTOR_ROTATE_LOCK:
        {
            motor->rotate.ref_sys = MOTOR_ROTATE_BREAK;
            if (fabsf(motor->speed.fbk_omega) < motor->speed.save_stop_omega)
            {
                motor->rotate.ref_sys = MOTOR_ROTATE_LOCK_FIN;
                // 剛進入 LOCK_FIN: 鎖存目前轉子位置作為鎖定相位
                if (prev != MOTOR_ROTATE_LOCK_FIN)
                    motor->deg.lock_phase_id = (motor->rotor.curr > 5) ? 0U : motor->rotor.curr;
            }
            motor_switch_ctrl_system(motor, MOTOR_CTRL_120_NORMAL);
            break;
        }
        case MOTOR_ROTATE_NORMAL:
        {
            // 速度環已移至 motor_deg_120_load / motor_foc_run (MOTOR_SPD_LOOP_DIV 降頻)
            if (prev != MOTOR_ROTATE_NORMAL)
            {
                // 由停止 / 滑行 / 煞車恢復: 期間速度環未執行, 積分已過時 -> 重置
                PID_reset(&motor->deg.pi_omega);
                motor->deg.load_duty_val = 0.0f;
                motor_foc_reset(motor);
            }
            // 模式相同時 motor_switch_ctrl_system 直接返回
            motor_switch_ctrl_system(motor, motor->ctrl.ref_user);
            break;
        }
    }
}

/**
 * 20kHz
 * void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
 */
#define ROTATE_I_F_SAME_T 10000
void motor_pwm_cb(MotorParam *motor)
{
    // PWM tick 計數 (置於最前: 本次中斷內各處讀到同一值, 且不受日後提早 return 影響)
    uint32_t *t = &motor->ticks_tim;
    if (++(*t) >= PWM_TIM_IT_CNT_MAX) (*t) = 0;

    // ADC 取值
    motor_adcs_inject(motor);
    // 轉子
    motor_rotor_pwm_cbi(motor);
    // 換相後計數 (須在 motor_adcs_calculate 的消磁遮蔽判斷之前)
    motor->rotor.ticks_since_comm++;
    // ADC 運算更新
    motor_adcs_calculate(motor);

    MotorRotorParam *r = &motor->rotor;

    if ((*t) % 200 == 0) rotate_status_upd(motor);
#ifdef HY_MOD_STM32_FDCAN
    // 馬達資料回報: 中斷內記錄並建包, fdcan_main 只負責轉送
    if (((*t) % MOTOR_DATA_RET_DIV == 0) && fdcan_h.motor_ret_en)
        fdcan_motor_data_build(&fdcan_h, motor);
#endif

    switch (motor->ctrl.ref_sys)
    {
    	case MOTOR_CTRL_UNINIT: break;
        case MOTOR_CTRL_INIT:
        {
            motor->ticks_init++;
            if (motor->ticks_init >= 20000)
            {
                motor->ticks_init = 0;
                motor_adcs_init(motor);
                motor_start_spin(motor);
            }
            break;
        }
        case MOTOR_CTRL_TEST_HIGH:
        case MOTOR_CTRL_TEST_LOW:
        case MOTOR_CTRL_TEST_WAVE:
        {
            motor_deg_test(motor);
            break;
        }
        case MOTOR_CTRL_120_I_F_SAME:
        {
            motor_deg_120_load(motor, r->curr);

            // 需確認: 本模式仍自行步進虛擬霍爾 (其餘模式的轉子位置已移交 MotorSensorMode)
            // 須搭配 SIM 感測模式 (建議 SIM_MANUAL); 搭配 SIM_AUTO 會與其自動推進重複

            r->I_F_trigger_T = ROTATE_I_F_SAME_T;
            if ((*t) % r->I_F_trigger_T == 0)
            {
                // 方向同 motor_deg_get_next_phase (依 deg.reverse)
                motor_rotor_sim_step(motor, motor->deg.reverse ? -1 : 1);
            }
            break;
        }
        case MOTOR_CTRL_120_I_F_ACCE:
        // 轉子位置由 MotorSensorMode 提供 (建議 SIM_AUTO, 依 ref_rpm 推進)
        case MOTOR_CTRL_120_NORMAL:
        case MOTOR_CTRL_120_DUTY:
        case MOTOR_CTRL_120_DIREC_SW: // 反轉保護於 motor_deg_120_load 內處理
        {
            motor_deg_120_load(motor, r->curr);
            break;
        }
        case MOTOR_CTRL_FOC_INIT: // 僅作為 ref_user, 系統實際以 FOC_I_F_ACCE 運行
        case MOTOR_CTRL_FOC_I_F_ACCE:
        {
            // FOC 照常運算 (角度 / 電流 / BEMF 狀態先跑起來), 輸出仍用 120 度
            motor_foc_run(motor);
            motor_deg_120_load(motor, r->curr);
            if (++motor->foc.ticks_init >= MOTOR_FOC_INIT_TICKS)
            {
                motor_foc_reset(motor);
                if (motor->ctrl.ref_user == MOTOR_CTRL_FOC_INIT)
                {
                    // 加速完成: 之後 rotate_status_upd 依 ref_user 維持 FOC_NORMAL
                    motor->ctrl.ref_user = MOTOR_CTRL_FOC_NORMAL;
                    motor_switch_ctrl_system(motor, MOTOR_CTRL_FOC_NORMAL);
                }
                else
                {
                    // 直接指定 FOC_I_F_ACCE: 停留並重新計數
                    motor->foc.ticks_init = 0;
                }
            }
            break;
        }
        case MOTOR_CTRL_FOC_SIM:
        {
            // 模擬: 照常計算 (foc.final_duty 可觀察), 不載入; 實際輸出固定 0.5 (三相等電位, 無電壓)
            motor_foc_run(motor);
            for (uint8_t i = 0; i < 6; i++)
                motor->final_duty.uvw[i] = 0.5f;
            motor_timer_load(motor);
            break;
        }
        case MOTOR_CTRL_FOC_NORMAL:
        case MOTOR_CTRL_FOC_POS:
        case MOTOR_CTRL_FOC_ROT_CMD:
        case MOTOR_CTRL_FOC_ROT_AUTO:
        case MOTOR_CTRL_FOC_OL_VDQ:
        case MOTOR_CTRL_FOC_OL_IQ:
        {
            motor_foc_run(motor);
            motor_foc_load(motor);
            break;
        }
        case MOTOR_CTRL_FOC_HALL_TEST:
        {
            // 輸出同 ROT_AUTO, 另以本週期磁場角 d_rad 對照實際 Hall 記錄霍爾邊界
            motor_foc_run(motor);
            motor_foc_load(motor);
            motor_rotor_hall_test_cbi(motor);
            break;
        }
    }
}

#endif
