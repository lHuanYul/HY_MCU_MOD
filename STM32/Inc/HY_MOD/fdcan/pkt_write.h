#pragma once
#include "HY_MOD/fdcan/basic.h"
#ifdef HY_MOD_STM32_FDCAN

Result fdcan_pkt_write_test(FdcanParametar *fdcan);

#ifdef MCU_MOTOR_CTRL
#include "HY_MOD/motor/basic.h"

Result fdcan_motor_data_build(FdcanParametar *fdcan, MotorParam *motor);
#endif

#ifdef MCU_VEHICLE_MAIN
#include "HY_MOD/vehicle/basic.h"

Result fdcan_pkt_write_motor(FdcanPkt *pkt, MotorParam *motor);
Result fdcan_vehicle_motor_send(FdcanParametar *fdcan, VehicleParameter *vehicle);
#endif

#ifdef MCU_SENSOR
#include "main/adc_hall.h"
#include "HY_MOD/rfid/main.h"
#include "HY_MOD/us_sensor/main.h"

Result fdcan_pkt_write_hall_uss(FdcanParametar *fdcan);
Result fdcan_pkt_write_rfid(FdcanParametar *fdcan);
#endif

#endif