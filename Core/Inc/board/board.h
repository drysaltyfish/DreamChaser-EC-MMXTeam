#ifndef BOARD_H
#define BOARD_H

/*
 * The only surface a CubeMX-generated file may call.
 *
 * main.c owns the peripheral init, the clock tree and the interrupt vectors.
 * It is regenerated from Fusai.ioc, so after the one edit that introduced this
 * header it is off limits: everything it needs from the application arrives
 * here instead.
 *
 *   TIM10 update interrupt -> Board_10msTick()
 *   weak StartDefaultTask  -> tasks/default_task.c
 *
 * Adding work to the 10 ms tick means adding a call inside Board_10msTick, not
 * another line in main.c. That is the whole point of this seam.
 */

/** 10 ms tick, called from the TIM10 update interrupt. Runs in interrupt context. */
void Board_10msTick(void);

#endif /* BOARD_H */
