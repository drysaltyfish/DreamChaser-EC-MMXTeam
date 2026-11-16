#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include <stdint.h>

/* Standard hobby servos: 50 Hz refresh, 500..2500 us pulse width.
 *
 * The per-servo travel, pulse endpoints and direction are not here: they are
 * rows in the channel table in driver/servo.c. */
#define SERVO_PULSE_MIN_US 500u
#define SERVO_PULSE_MAX_US 2500u

/**
 * One id per physical servo.
 *
 * The ids index the channel table in driver/servo.c, so the order is part of
 * the interface: append a new servo at the end and add the matching row.
 * The gimbal contributes two rows today; the arm adds its own when it lands.
 *
 * The bank has no release call on purpose. A hobby servo only lets go when it
 * loses power, so the firmware never drives a compare back to 0 after the first
 * pulse has been written: the channel keeps its last compare value and the servo
 * keeps holding. Returning to a home position is a normal angle command from the
 * host, not an electrical release.
 */
typedef enum {
    SERVO_GIMBAL_YAW = 0,
    SERVO_GIMBAL_PITCH = 1,
    SERVO_COUNT = 2
} servo_id_t;

/** Starts every configured channel at 0% duty, so all servos stay idle. */
void Servo_Init(void);

/** Writes an absolute angle in 0.01 degree units, clamped to the servo travel. */
void Servo_SetAngle(servo_id_t id, int16_t angle);

/** Writes a raw pulse width for calibration, clamped to the servo pulse range. */
void Servo_SetPulse(servo_id_t id, uint16_t pulse_us);

#endif /* SERVO_H */
