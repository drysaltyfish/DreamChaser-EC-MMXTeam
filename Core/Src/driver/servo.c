#include "driver/servo.h"

#include <stddef.h>

#include "app/app_config.h"
#include "main.h"

/*
 * The channel table is the entire configuration of the servo bank: one row per
 * servo. Adding a servo is one row here plus one id in servo.h - the timer,
 * channel, travel, pulse endpoints and direction all come from the row, so a
 * second timer (the arm will need TIM5, TIM9 has only two channels) is a data
 * change rather than a rewrite.
 *
 * The pulse endpoints are the calibration knobs. A linkage that uses a smaller
 * travel, for example a pitch servo limited to 1500..2500 us, only changes its
 * own row.
 */
typedef struct {
    TIM_HandleTypeDef* htim;
    uint32_t channel;
    int16_t angle_min; /* 0.01 degree units, may be negative */
    int16_t angle_max;
    uint16_t pulse_min_us;
    uint16_t pulse_max_us;
    bool inverted; /* swaps the pulse direction against the angle */
} ServoChannel;

static const ServoChannel s_servos[SERVO_COUNT] = {
    [SERVO_GIMBAL_YAW] =
        {
            .htim = &htim9,
            .channel = TIM_CHANNEL_1,
            .angle_min = APP_GIMBAL_PAN_MIN,
            .angle_max = APP_GIMBAL_PAN_MAX,
            .pulse_min_us = SERVO_PULSE_MIN_US,
            .pulse_max_us = SERVO_PULSE_MAX_US,
            .inverted = false,
        },
    [SERVO_GIMBAL_PITCH] =
        {
            .htim = &htim9,
            .channel = TIM_CHANNEL_2,
            .angle_min = APP_GIMBAL_TILT_MIN,
            .angle_max = APP_GIMBAL_TILT_MAX,
            .pulse_min_us = SERVO_PULSE_MIN_US,
            .pulse_max_us = SERVO_PULSE_MAX_US,
            .inverted = false,
        },
};

static const ServoChannel* ChannelOf(servo_id_t id) {
    if ((uint32_t)id >= (uint32_t)SERVO_COUNT) {
        return NULL;
    }
    return &s_servos[id];
}

static uint16_t ClampPulse(const ServoChannel* servo, int32_t pulse_us) {
    if (pulse_us < (int32_t)servo->pulse_min_us) {
        return servo->pulse_min_us;
    }
    if (pulse_us > (int32_t)servo->pulse_max_us) {
        return servo->pulse_max_us;
    }
    return (uint16_t)pulse_us;
}

/* Linear map from the servo travel onto its pulse range. A zero-width travel
 * degenerates to the minimum pulse instead of dividing by zero. */
static uint16_t AngleToPulse(const ServoChannel* servo, int16_t angle) {
    int32_t minimum = servo->angle_min;
    int32_t maximum = servo->angle_max;
    int32_t span = maximum - minimum;
    if (span <= 0) {
        return servo->pulse_min_us;
    }

    int32_t clamped = angle;
    if (clamped < minimum) {
        clamped = minimum;
    } else if (clamped > maximum) {
        clamped = maximum;
    }

    int32_t travelled = clamped - minimum;
    if (servo->inverted) {
        travelled = span - travelled;
    }

    int32_t pulse_span = (int32_t)servo->pulse_max_us - (int32_t)servo->pulse_min_us;
    return ClampPulse(servo, (int32_t)servo->pulse_min_us + travelled * pulse_span / span);
}

void Servo_Init(void) {
    for (uint32_t i = 0u; i < (uint32_t)SERVO_COUNT; i++) {
        const ServoChannel* servo = &s_servos[i];
        __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, 500u);
        if (HAL_TIM_PWM_Start(servo->htim, servo->channel) != HAL_OK) {
            Error_Handler();
        }
    }
}

void Servo_SetAngle(servo_id_t id, int16_t angle) {
    const ServoChannel* servo = ChannelOf(id);
    if (servo == NULL) {
        return;
    }
    __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, AngleToPulse(servo, angle));
}

void Servo_SetPulse(servo_id_t id, uint16_t pulse_us) {
    const ServoChannel* servo = ChannelOf(id);
    if (servo == NULL) {
        return;
    }
    __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, ClampPulse(servo, pulse_us));
}
