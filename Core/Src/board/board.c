#include "board/board.h"

#include "driver/motor.h"
#include "driver/servo.h"

void Board_10msTick(void) {
    /* Interrupt context: latch the four encoder counts and wake the motor task.
     * Anything else that needs a 10 ms cadence - a servo ramp, the arm's own
     * sampling - goes on the next line, which is why this indirection exists. */
    Motor_10ms_Tick();
    static uint32_t counter = 1;

    static uint32_t tick = 0;
    if (counter++ % 100 == 0) {
        tick = (tick + 1) % 17;
        Servo_SetPulse(SERVO_GIMBAL_PITCH, tick * 100 + 500);
        Servo_SetPulse(SERVO_GIMBAL_YAW, tick * 100 + 500);
    }
}
