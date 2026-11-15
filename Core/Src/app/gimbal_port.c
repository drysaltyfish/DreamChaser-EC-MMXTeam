#include "app/gimbal_port.h"

#include "app/app_config.h"
#include "servo.h"

/*
 * Servo pulse endpoints for the two gimbal axes. The defaults cover a
 * standard 180-degree servo; adjust them if the mechanical linkage uses a
 * smaller range (for example pitch = 1500..2500 us).
 */
#define GIMBAL_YAW_PULSE_MIN_US SERVO_PULSE_MIN_US
#define GIMBAL_YAW_PULSE_MAX_US SERVO_PULSE_MAX_US
#define GIMBAL_PITCH_PULSE_MIN_US SERVO_PULSE_MIN_US
#define GIMBAL_PITCH_PULSE_MAX_US SERVO_PULSE_MAX_US

static uint16_t AngleToPulse(int16_t angle, int16_t minimum, int16_t maximum, uint16_t pulse_min,
                             uint16_t pulse_max) {
    if (angle <= minimum) {
        return pulse_min;
    }
    if (angle >= maximum) {
        return pulse_max;
    }

    int32_t span = (int32_t)maximum - (int32_t)minimum;
    int32_t pulse_span = (int32_t)pulse_max - (int32_t)pulse_min;
    return (uint16_t)((int32_t)pulse_min + ((int32_t)angle - (int32_t)minimum) * pulse_span / span);
}

void GimbalPort_Init(void) { Servo_Init(); }

void GimbalPort_Write(int16_t pan, int16_t tilt) {
    uint16_t yaw = AngleToPulse(pan, APP_GIMBAL_PAN_MIN, APP_GIMBAL_PAN_MAX, GIMBAL_YAW_PULSE_MIN_US,
                                GIMBAL_YAW_PULSE_MAX_US);
    uint16_t pitch = AngleToPulse(tilt, APP_GIMBAL_TILT_MIN, APP_GIMBAL_TILT_MAX,
                                  GIMBAL_PITCH_PULSE_MIN_US, GIMBAL_PITCH_PULSE_MAX_US);

    Servo_SetPulse(SERVO_CHANNEL_YAW, yaw);
    Servo_SetPulse(SERVO_CHANNEL_PITCH, pitch);
}

void GimbalPort_Disable(void) { Servo_Disable(); }
