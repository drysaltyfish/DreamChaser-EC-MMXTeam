#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

/* Standard hobby servos: 50 Hz refresh, 500..2500 us pulse width. */
#define SERVO_PULSE_MIN_US 500u
#define SERVO_PULSE_MAX_US 2500u

typedef enum {
    SERVO_CHANNEL_YAW = 0,
    SERVO_CHANNEL_PITCH = 1
} servo_channel_t;

/** Starts TIM9 CH1/CH2 with 0% duty so the servos stay idle until commanded. */
void Servo_Init(void);

/** Writes a pulse width in microseconds; values outside 500..2500 are clamped. */
void Servo_SetPulse(servo_channel_t channel, uint16_t pulse_us);

/** Removes the pulses from both channels (0% duty). */
void Servo_Disable(void);

#endif /* SERVO_H */
