#include "HY_MOD/motor/basic.h"
#ifdef HY_MOD_STM32_MOTOR

/* ---------- Motor datasheets ---------- */

/**
 * Max 36V 150Hz
 * HALL:  U:Yellow V:Green W:Blue
 * MOTOR: U:Green  V:Blue  W:Yellow
 * Kt = Ke = rated_torque / rated_current
 */
const MotorModelData motor_agv = {
    .pole = 20,
    .gear = 4.4f,
    .rated_voltage = 36.0f,
    .rated_current = 8.0f,
    .rated_torque  = 14.5f,
    // 線間電阻 R_uv = 0.5 Ω → 相電阻 Rs = R_uv / 2
    // 示波器量測: u、v 串接 R_shunt = 1 Ω, 量得 τ' = 0.47 ms (含 R_shunt)
    // L_M = (2Rs + R_shunt) * τ' / 2 ≈ 0.35 mH, 馬達本身 τ = L_M / Rs ≈ 1.41 ms
    .rl  = 0.5f / 2.0f,
    .tau = (0.5f + 1.0f) * 0.00047f / 0.5f,
    .ll  = (0.5f + 1.0f) * 0.00047f / 2.0f,
    .hall_angle_comp = PI_DIV(6) * 9.0f,  // 270°
    // 速度環 2 kHz (MOTOR_SPD_LOOP_DIV = 10); 原 100 Hz 時 Ki: deg 0.02 / foc 0.05, 現 / 20
    .deg_spd_Kp = 0.05f,
    .deg_spd_Ki = 0.001f,
    .foc_spd_Kp = 0.01f,
    .foc_spd_Ki = 0.00025f,
};

// HALL  U:Yellow V:Green W:Blue
// MOTOR U:Yellow V:Green W:Blue
const MotorModelData motor_42BLF01 = {
    .pole = 8,
    .gear = 1.0f,
    // MOTOR_42BLF01_PEAK_I 5.7f
    .rated_voltage = 36.0f, // ?
    .rated_current = 1.9f,
    .rl = 2.2f / 2.0f,
    .tau = 0.0011f,
    .ll = (2.2f / 2.0f) * 0.0011f,
    .hall_angle_comp = PI_DIV(6) * 10.0f, // 300°
    // 速度環 2 kHz (MOTOR_SPD_LOOP_DIV = 10); 原 100 Hz 時 deg Ki 0.006, 現 / 20
    .deg_spd_Kp = 0.006f,
    .deg_spd_Ki = 0.0003f,
    .foc_spd_Kp = 0.0f,
    .foc_spd_Ki = 0.0f,
};

#endif
