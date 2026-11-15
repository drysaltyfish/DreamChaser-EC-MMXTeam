#include "servo.h"

#include "main.h"

#define SERVO_TIMER (&htim9)

static uint32_t Servo_Channel(servo_channel_t channel) {
    return (channel == SERVO_CHANNEL_PITCH) ? TIM_CHANNEL_2 : TIM_CHANNEL_1;
}

void Servo_Init(void) {
    __HAL_TIM_SET_COMPARE(SERVO_TIMER, TIM_CHANNEL_1, 0u);
    __HAL_TIM_SET_COMPARE(SERVO_TIMER, TIM_CHANNEL_2, 0u);

    if (HAL_TIM_PWM_Start(SERVO_TIMER, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_PWM_Start(SERVO_TIMER, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }
}

void Servo_SetPulse(servo_channel_t channel, uint16_t pulse_us) {
    if (pulse_us < SERVO_PULSE_MIN_US) {
        pulse_us = SERVO_PULSE_MIN_US;
    } else if (pulse_us > SERVO_PULSE_MAX_US) {
        pulse_us = SERVO_PULSE_MAX_US;
    }

    __HAL_TIM_SET_COMPARE(SERVO_TIMER, Servo_Channel(channel), pulse_us);
}

void Servo_Disable(void) {
    __HAL_TIM_SET_COMPARE(SERVO_TIMER, TIM_CHANNEL_1, 0u);
    __HAL_TIM_SET_COMPARE(SERVO_TIMER, TIM_CHANNEL_2, 0u);
}
