#ifndef __MOTOR_H
#define __MOTOR_H
#include <stdbool.h>

#include "control/pid.h"
#include "stm32f4xx_hal.h"

typedef struct {
    TIM_HandleTypeDef* in1_htim;
    uint32_t in1_channel;
    GPIO_TypeDef* in2_gpiox;
    uint16_t in2_gpiopin;

    TIM_HandleTypeDef* encoder_htim;
    bool encoder_reversed;

    uint16_t CPR;  // Counts Per Revolution
} Motor_Def;
typedef struct {
    Motor_Def def;
    PID_Handle pid;
    bool braking;
    float target_rpm;
    float current_rpm;

    int16_t enc_counter;
} Motor_Handle;

#define MOTOR_MAX_ARR 8400
#define MOTOR_MAX_RPM 100
#define NUM_OF_MOTORS 4

/** Wheels reported over the wire, in A/B/C/D order. */
#define MOTOR_WHEEL_COUNT 4

typedef struct {
    /** Bit n is set when wheel n has a valid feedback source. */
    uint8_t present_mask;
    float rpm[MOTOR_WHEEL_COUNT];
} MotorTelemetry;

void Motor_Init(void);
void Motor_SetPWM(Motor_Handle* hmotor, int arr);
int16_t Motor_ConsumeCounter(Motor_Handle* hmotor);
void Motor_10ms_Tick();
void Motor_GetTelemetry(MotorTelemetry* telemetry);

extern Motor_Handle MotorA_Handle;
extern Motor_Handle MotorB_Handle;
extern Motor_Handle MotorC_Handle;
extern Motor_Handle MotorD_Handle;
#endif