#include "HY_MOD/fdcan/pkt_write.h"
#ifdef HY_MOD_STM32_FDCAN

#include "main/_main.h"
#include "HY_MOD/fdcan/pkt_read.h"
#include "HY_MOD/fdcan/main.h"
#include "HY_MOD/main/variable_cal.h"

Result fdcan_pkt_write_test(FdcanParametar *fdcan)
{
    FdcanPkt pkt = {0};
    fdcan_pkt_set_id(&pkt, FDCAN_TEST_ID);
    RESULT_CHECK_HANDLE(fdcan_pkt_set_len(&pkt, 2 + sizeof(float32_t)));
    pkt.data[0] = 0xAA;
    var_u32_to_u8_be(fdcan->tim_tick, pkt.data + 1);
    pkt.data[5] = 0xAA;
    RESULT_CHECK_HANDLE(fdcan_ring_push(&fdcan->tx_buf, &pkt, 0));
    return RESULT_OK(fdcan);
}

#ifdef MCU_MOTOR_CTRL

/**
 * @brief 記錄當下馬達資料並建包, 推入 motor_tx_buf (於 motor_pwm_cb 中斷內呼叫)
 * @note  滿時丟棄新封包 (drop = 1), 不移動讀取端指標, 以維持單生產者單消費者無鎖安全
 *
 * CAN_ID_WHEEL_RET (左 0x100 / 右 0x101), 28 bytes, 大端序:
 * | bytes | 欄位    | 型別 | 說明                       |
 * | 0-3   | tick    | u32  | 時間戳 (fdcan->tim_tick)   |
 * | 4-7   | rpm_ref | f32  | 轉速命令 (RPM)             |
 * | 8-11  | rpm_fbk | f32  | 轉速回授 (RPM)             |
 * | 12-15 | id_ref  | f32  | d 軸電流命令 (pu)          |
 * | 16-19 | id_fbk  | f32  | d 軸電流回授 (pu)          |
 * | 20-23 | iq_ref  | f32  | q 軸電流命令 (pu)          |
 * | 24-27 | iq_fbk  | f32  | q 軸電流回授 (pu)          |
 */
#define MOTOR_DATA_PKT_LEN  (sizeof(uint32_t) + sizeof(float32_t) * 6)
Result fdcan_motor_data_build(FdcanParametar *fdcan, MotorParam *motor)
{
    FdcanPkt pkt = {0};
    fdcan_pkt_set_id(&pkt, CAN_ID_WHEEL_RET);
    RESULT_CHECK_RET_RES(fdcan_pkt_set_len(&pkt, MOTOR_DATA_PKT_LEN));

    const MotorFOCParam *foc = &motor->foc;
    var_u32_to_u8_be(fdcan->tim_tick,           pkt.data);
    var_f32_to_u8_be(motor->speed.ref_rpm,      pkt.data + 4);
    var_f32_to_u8_be(motor->speed.fbk_rpm,      pkt.data + 8);
    var_f32_to_u8_be(foc->pi_Id_h.reference,    pkt.data + 12);
    var_f32_to_u8_be(foc->pi_Id_h.feedback,     pkt.data + 16);
    var_f32_to_u8_be(foc->pi_Iq_h.reference,    pkt.data + 20);
    var_f32_to_u8_be(foc->pi_Iq_h.feedback,     pkt.data + 24);

    RESULT_CHECK_RET_RES(fdcan_ring_push(&fdcan->motor_tx_buf, &pkt, 1));
    return RESULT_OK(fdcan);
}

#endif

#ifdef MCU_VEHICLE_MAIN

static Result fdcan_pkt_write_motor(FdcanParametar *fdcan, MotorParam *motor)
{
    FdcanPkt pkt = {0};
    fdcan_pkt_set_id(&pkt, motor->fdcan_id);
    RESULT_CHECK_HANDLE(fdcan_pkt_set_len(&pkt, 2 + sizeof(float32_t)));
    pkt.data[0] = motor->mode_ref;
    pkt.data[1] = motor->reverse_ref;
    float32_t spd = (float32_t)motor->value_ref * motor->rpm_max * 0.01f;
    VAR_CLAMPF(spd, 0.0f, motor->rpm_max);
    var_f32_to_u8_be(spd, pkt.data + 2);
    RESULT_CHECK_HANDLE(fdcan_ring_push(&fdcan->tx_buf, &pkt, 0));
    return RESULT_OK(pkt);
}

Result fdcan_vehicle_motor_send(FdcanParametar *fdcan, VehicleParameter *vehicle)
{
    fdcan_pkt_write_motor(fdcan, &vehicle->motor_left);
    fdcan_pkt_write_motor(fdcan, &vehicle->motor_right);
    return RESULT_OK(fdcan);
}

#endif

#ifdef MCU_SENSOR

#include "HY_MOD/rfid/basic.h"

Result fdcan_pkt_write_hall_uss(FdcanParametar *fdcan)
{
    FdcanPkt pkt = {0};
    fdcan_pkt_set_id(&pkt, CAN_ID_HALL_ALL_FBK);
    RESULT_CHECK_HANDLE(fdcan_pkt_set_len(&pkt, 4));
    pkt.data[0] = adchall_direction.state;
    pkt.data[1] = adchall_track_left.state;
    pkt.data[2] = adchall_track_right.state;
    pkt.data[3] = us_sensor_head.status;
    return RESULT_OK(fdcan);
}

Result fdcan_pkt_write_rfid(FdcanParametar *fdcan)
{
    FdcanPkt pkt = {0};
    fdcan_pkt_set_id(&pkt, CAN_ID_RFID_FBK);
    RESULT_CHECK_HANDLE(fdcan_pkt_set_len(&pkt, 1 + 4));
    pkt.data[0] = rfid_h.new_card;
    rfid_h.new_card = 0;
    memcpy(pkt.data + 1, rfid_h.uid.uidByte, 4);
    return RESULT_OK(fdcan);
}
#endif

#endif