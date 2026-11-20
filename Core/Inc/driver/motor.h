#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/*
 * One id per wheel motor.
 *
 * The ids index the channel table in driver/motor.c: PWM timer and channel,
 * direction pin, encoder timer, encoder direction, counts per revolution and
 * the PID gains all come from that row. Adding a wheel is one row plus one id,
 * so the order is part of the interface - append a new motor at the end.
 *
 * The ids are also the order of the wheel telemetry on the wire (A/B/C/D).
 */
typedef enum {
    MOTOR_A = 0,
    MOTOR_B = 1,
    MOTOR_C = 2,
    MOTOR_D = 3,
    MOTOR_COUNT = 4
} motor_id_t;

/* TIM8 runs at 167.936 MHz with ARR 8400, so 8400 counts is one full PWM
 * period, and 100 RPM is what a wheel is allowed to turn. */
#define MOTOR_MAX_ARR 8400
#define MOTOR_MAX_RPM 100

typedef struct {
    /** Bit n is set when wheel n has a valid feedback source. */
    uint8_t present_mask;
    /** Wheel speed in RPM, in id order. */
    float rpm[MOTOR_COUNT];
} MotorTelemetry;

/** Starts every configured channel and its encoder, then the 10 ms task. */
void Motor_Init(void);

/** Writes a wheel speed target in RPM, clamped to the motor limit. */
void Motor_SetTargetRpm(motor_id_t id, float rpm);

/** Writes a raw compare value for calibration, clamped to +-MOTOR_MAX_ARR. */
void Motor_SetPWM(motor_id_t id, int arr);

/** 10 ms tick from the TIM10 interrupt: latches every encoder count. */
void Motor_10ms_Tick(void);

/** Copies the measured wheel speeds, in id order. */
void Motor_GetTelemetry(MotorTelemetry* telemetry);

#endif /* MOTOR_H */
