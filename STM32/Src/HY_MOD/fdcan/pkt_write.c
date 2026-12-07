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

Result fdcan_motor_rpm_send(FdcanParametar *fdcan, MotorParameter *motor)
{
    FdcanPkt pkt = {0};
    fdcan_pkt_set_id(&pkt, CAN_ID_WHEEL_RET_RPM);
    RESULT_CHECK_HANDLE(fdcan_pkt_set_len(&pkt, sizeof(uint32_t) + sizeof(float32_t) * 2));

    var_u32_to_u8_be(fdcan->tim_tick, pkt.data);
    
    var_f32_to_u8_be(motor->speed.ref_omega, pkt.data + 4);
    var_f32_to_u8_be(motor->speed.fbk_omega, pkt.data + 8);

    RESULT_CHECK_HANDLE(fdcan_ring_push(&fdcan->tx_buf, &pkt, 0));
    return RESULT_OK(fdcan);
}

Result fdcan_motor_idq_send(FdcanParametar *fdcan, MotorParameter *motor, uint8_t idq_sel)
{
    FdcanPkt pkt = {0};
    fdcan_pkt_set_id(&pkt, CAN_ID_WHEEL_RET_IDQ);
    RESULT_CHECK_HANDLE(fdcan_pkt_set_len(&pkt, sizeof(uint32_t) + sizeof(float32_t) * 10));

    var_u32_to_u8_be(fdcan->tim_tick, pkt.data);
    // 取最近 10 筆: idq_sel = 0 為較舊 5 筆, idq_sel = 5 為最新 5 筆
    const MotorHistoryArray *h = &motor->history;
    uint16_t idx = (uint16_t)((h->idq_head + MOTOR_IDQ_REC_LEN - 10U + idq_sel) % MOTOR_IDQ_REC_LEN);
    uint8_t j;
    for (j = 0; j < 5; j++)
    {
        var_f32_to_u8_be(h->id_fbk[idx], pkt.data + 4 + j * 4);
        var_f32_to_u8_be(h->iq_fbk[idx], pkt.data + 4 + (j + 5) * 4);
        if (++idx >= MOTOR_IDQ_REC_LEN) idx = 0;
    }

    RESULT_CHECK_HANDLE(fdcan_ring_push(&fdcan->tx_buf, &pkt, 0));
    return RESULT_OK(fdcan);
}

#endif

#ifdef MCU_VEHICLE_MAIN

static Result fdcan_pkt_write_motor(FdcanParametar *fdcan, MotorParameter *motor)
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