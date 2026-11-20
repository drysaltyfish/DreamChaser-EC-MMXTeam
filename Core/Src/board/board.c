#include "board/board.h"

#include "driver/motor.h"

void Board_10msTick(void) {
    /* Interrupt context: latch the four encoder counts and wake the motor task.
     * Anything else that needs a 10 ms cadence - a servo ramp, the arm's own
     * sampling - goes on the next line, which is why this indirection exists. */
    Motor_10ms_Tick();
}
