#ifndef ARM_PORT_H
#define ARM_PORT_H

#include "motion/arm.h"

/*
 * Adapter from the arm model to the servo bank.
 *
 * The binding ("joint N is driven by this servo id") lives in arm_port.c as one
 * row per joint, exactly like the gimbal's two-row mapping. The servo rows are
 * bound to TIM5/TIM12; this table decides which joint lands on which servo id,
 * so swapping two channels is this table plus the servo rows, nothing else.
 */
void ArmPort_Write(const int16_t angles[ARM_JOINT_COUNT]);

#endif /* ARM_PORT_H */
