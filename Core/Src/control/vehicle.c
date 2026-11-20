#include "control/vehicle.h"

#include <math.h>

/*
 * The wheel table is the entire wiring of the chassis: one row per wheel
 * position, holding the motor id that drives it. Moving a motor connector or
 * swapping two wheels is a data change here plus a row in driver/motor.c, not a
 * change to the kinematics.
 *
 * Wheel positions follow the wiring: A = right-rear, B = right-front,
 * C = left-front, D = left-rear.
 */
typedef struct {
    motor_id_t lf;
    motor_id_t rf;
    motor_id_t lr;
    motor_id_t rr;
} WheelMap;

static const WheelMap s_wheels = {
    .lf = MOTOR_C,
    .rf = MOTOR_B,
    .lr = MOTOR_D,
    .rr = MOTOR_A,
};

#define TWO_PI 6.2831853f
#define WHEEL_MAX_V (MOTOR_MAX_RPM * TWO_PI * WHEEL_RADIUS / 60.0f)  // 单轮线速度上限 m/s
#define V_MAX WHEEL_MAX_V
#define W_MAX (V_MAX / (LX + LY))                     // rad/s
#define RAD_TO_RPM (60.0f / (TWO_PI * WHEEL_RADIUS))  // 线速度 m/s → RPM

void Vehicle_SetVelocity(float vx_n, float vy_n, float wz_n) {
    /* 1) 输入饱和 */
    if (vx_n > 1.0f)
        vx_n = 1.0f;
    else if (vx_n < -1.0f)
        vx_n = -1.0f;
    if (vy_n > 1.0f)
        vy_n = 1.0f;
    else if (vy_n < -1.0f)
        vy_n = -1.0f;
    if (wz_n > 1.0f)
        wz_n = 1.0f;
    else if (wz_n < -1.0f)
        wz_n = -1.0f;

    /* 2) 归一化量 → 物理量 */
    const float vx = vx_n * V_MAX;
    const float vy = vy_n * V_MAX;
    const float wz = wz_n * W_MAX;
    const float R = LX + LY;

    /* 3) 全向轮运动学 */
    float LF_rpm = (vx - vy - wz * R) * RAD_TO_RPM;
    float RF_rpm = (vx + vy - wz * R) * RAD_TO_RPM;
    float LR_rpm = (vx + vy + wz * R) * RAD_TO_RPM;
    float RR_rpm = (vx - vy + wz * R) * RAD_TO_RPM;

    /* 4) 四轮统一限幅 */
    float max_rpm = fmaxf(fmaxf(fabsf(LF_rpm), fabsf(RF_rpm)), fmaxf(fabsf(LR_rpm), fabsf(RR_rpm)));
    if (max_rpm > MOTOR_MAX_RPM) {
        float scale = MOTOR_MAX_RPM / max_rpm;
        LF_rpm *= scale;
        RF_rpm *= scale;
        LR_rpm *= scale;
        RR_rpm *= scale;
    }

    /* 5) 轮位 → 电机。左侧电机（C/D）的正转方向与车体前进方向相反，符号在这里
     *    抵消；编码器方向是同一件事的另一半，在 motor.c 那一行里。 */
    Motor_SetTargetRpm(s_wheels.lf, -LF_rpm);
    Motor_SetTargetRpm(s_wheels.rf, RF_rpm);
    Motor_SetTargetRpm(s_wheels.lr, -LR_rpm);
    Motor_SetTargetRpm(s_wheels.rr, RR_rpm);
}
